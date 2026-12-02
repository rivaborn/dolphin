// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

// ppcref: the reference CPU for wiirecomp's differential test (wiirecomp CLAUDE.md rule 9; coding_workflow KB
// wii-decompile-and-port/14). Dolphin's interpreter, unchanged, executes one Broadway instruction at a time on a state
// given in wiirecomp's Cpu layout (runtime/cpu.h), with a window of guest memory around it, and returns the state
// after. A process reads fixed-size little-endian records on stdin and answers each on stdout, so one process serves
// a whole test run (tools/test_ppcref.py and the differential test drive it).
//
// Request:  u32 'PPCR', u32 insn, u32 pc, u8 cpu[CPU_SIZE], u32 mem_addr, u32 mem_len (<= 64 KiB), u8 mem[mem_len]
// Reply:    u32 'PPCA', u32 status, u32 exceptions, u32 npc, u8 cpu[CPU_SIZE], u8 mem[mem_len]
//   status 0: executed; exceptions: Dolphin's EXCEPTION_* bits raised (a trap: program; a bad address: DSI)
//   status 1: the request was malformed (the reply's other fields are zero)
// Addresses are effective, translated through the SDK's standard BATs (SetStandardBATs; MSR[IR] and [DR] are forced on), so the window and the
// instruction's effective addresses must lie in MEM1 or MEM2; wiirecomp's effective addresses map the same way
// (ea & 0x3FFFFFFF).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "Common/CommonTypes.h"
#include "Common/Config/Config.h"
#include "Common/MsgHandler.h"
#include "Core/ConfigManager.h"
#include "Core/Core.h"
#include "Core/CoreTiming.h"
#include "Core/HW/Memmap.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/PowerPC.h"
#include "Core/System.h"

namespace
{
// wiirecomp runtime/cpu.h (offsets fixed by its asserts)
constexpr size_t CPU_SIZE = 768;
constexpr size_t O_GPR = 0, O_LR = 128, O_CTR = 132, O_CR = 136, O_FPSCR = 140, O_SO = 144, O_OV = 145,
                 O_CA = 146, O_BC = 147, O_MSR = 148, O_SRR0 = 152, O_SRR1 = 156, O_GQR = 160, O_HID2 = 192,
                 O_HID4 = 196, O_FPR = 256;
constexpr u32 MAGIC_IN = 0x52435050, MAGIC_OUT = 0x41435050;  // "PPCR", "PPCA" as little-endian u32s
constexpr u32 MAX_MEM = 0x10000;

template <typename T>
T Get(const u8* p, size_t off)
{
  T v;
  std::memcpy(&v, p + off, sizeof v);
  return v;
}
template <typename T>
void Put(u8* p, size_t off, T v)
{
  std::memcpy(p + off, &v, sizeof v);
}

void ToDolphin(PowerPC::PowerPCState& s, const u8* c)
{
  for (int i = 0; i < 32; i++)
    s.gpr[i] = Get<u32>(c, O_GPR + 4 * i);
  LR(s) = Get<u32>(c, O_LR);
  CTR(s) = Get<u32>(c, O_CTR);
  s.cr.Set(Get<u32>(c, O_CR));
  UReg_XER xer{};
  xer.Hex = (u32(Get<u8>(c, O_SO) != 0) << 31) | (u32(Get<u8>(c, O_OV) != 0) << 30) |
            (u32(Get<u8>(c, O_CA) != 0) << 29) | (Get<u8>(c, O_BC) & 0x7F);
  s.SetXER(xer);
  s.msr.Hex = Get<u32>(c, O_MSR) | 0x30u;  // (translation on, through the SDK's standard BATs: SetStandardBATs)
  SRR0(s) = Get<u32>(c, O_SRR0);
  SRR1(s) = Get<u32>(c, O_SRR1);
  for (int i = 0; i < 8; i++)
    s.spr[SPR_GQR0 + i] = Get<u32>(c, O_GQR + 4 * i);
  s.spr[SPR_HID2] = Get<u32>(c, O_HID2);
  s.spr[SPR_HID4] = Get<u32>(c, O_HID4);
  for (int i = 0; i < 32; i++)
    s.ps[i].SetBoth(Get<u64>(c, O_FPR + 16 * i), Get<u64>(c, O_FPR + 16 * i + 8));
  s.fpscr.Hex = Get<u32>(c, O_FPSCR);
  PowerPC::RoundingModeUpdated(s);
}

void FromDolphin(const PowerPC::PowerPCState& s, u8* c)
{
  for (int i = 0; i < 32; i++)
    Put<u32>(c, O_GPR + 4 * i, s.gpr[i]);
  Put<u32>(c, O_LR, LR(s));
  Put<u32>(c, O_CTR, CTR(s));
  Put<u32>(c, O_CR, s.cr.Get());
  const u32 xer = s.GetXER().Hex;
  Put<u8>(c, O_SO, (xer >> 31) & 1);
  Put<u8>(c, O_OV, (xer >> 30) & 1);
  Put<u8>(c, O_CA, (xer >> 29) & 1);
  Put<u8>(c, O_BC, xer & 0x7F);
  Put<u32>(c, O_FPSCR, s.fpscr.Hex);
  Put<u32>(c, O_MSR, s.msr.Hex);
  Put<u32>(c, O_SRR0, SRR0(s));
  Put<u32>(c, O_SRR1, SRR1(s));
  for (int i = 0; i < 8; i++)
    Put<u32>(c, O_GQR + 4 * i, s.spr[SPR_GQR0 + i]);
  Put<u32>(c, O_HID2, s.spr[SPR_HID2]);
  Put<u32>(c, O_HID4, s.spr[SPR_HID4]);
  for (int i = 0; i < 32; i++)
  {
    Put<u64>(c, O_FPR + 16 * i, s.ps[i].PS0AsU64());
    Put<u64>(c, O_FPR + 16 * i + 8, s.ps[i].PS1AsU64());
  }
}

// Dolphin's alerts (panic, assertion) on stderr instead of a message box nobody can see (the process would wait on it
// forever)
bool AlertToStderr(const char* caption, const char* text, bool yes_no, Common::MsgType)
{
  std::fprintf(stderr, "[ppcref] alert: %s: %s\n", caption, text);
  std::fflush(stderr);
  return yes_no;
}

// PPCREF_TRACE=1: each start-up and shutdown step on stderr
void Trace(const char* what)
{
  static const bool on = std::getenv("PPCREF_TRACE") != nullptr;
  if (on)
    std::fprintf(stderr, "[ppcref] %s\n", what);
}

// The BATs the SDK's OS sets at start (and wiirecomp's GUEST_MASK assumes): 0x80000000 and 0xC0000000 (256 MiB each)
// to physical 0 (MEM1 and the hardware), 0x90000000 and 0xD0000000 to physical 0x10000000 (MEM2), for data and code.
void SetStandardBATs(Core::System& system)
{
  auto& s = system.GetPPCState();
  const u32 upper[4] = {0x80001FFF, 0xC0001FFF, 0x90001FFF, 0xD0001FFF};
  const u32 lower[4] = {0x00000002, 0x0000002A, 0x10000002, 0x1000002A};  // (PP=2 read/write; WIMG: I and G uncached)
  for (int i = 0; i < 4; i++)
  {
    s.spr[SPR_DBAT0U + 2 * i] = upper[i];
    s.spr[SPR_DBAT0L + 2 * i] = lower[i];
    s.spr[SPR_IBAT0U + 2 * i] = upper[i];
    s.spr[SPR_IBAT0L + 2 * i] = lower[i] & ~0x28u;
  }
  system.GetMMU().DBATUpdated();
  system.GetMMU().IBATUpdated();
}

bool ReadAll(void* p, size_t n)
{
  return std::fread(p, 1, n, stdin) == n;
}
}  // namespace

int main()
{
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  Common::RegisterMsgAlertHandler(AlertToStderr);
  // this thread runs the CPU: RoundingModeUpdated (and other state changes) assert it
  Core::DeclareAsCPUThread();
  auto& system = Core::System::GetInstance();
  Config::Init();
  Trace("config");
  SConfig::Init();
  Trace("sconfig");
  system.SetIsWii(true);
  system.GetMemory().Init();
  Trace("memory");
  system.GetPowerPC().Init(PowerPC::CPUCore::Interpreter);
  Trace("powerpc");
  system.GetCoreTiming().Init();
  Trace("coretiming");
  SetStandardBATs(system);
  Trace("bats");
  auto& ppc = system.GetPPCState();
  auto& memory = system.GetMemory();
  auto& interpreter = system.GetInterpreter();

  std::vector<u8> cpu(CPU_SIZE), mem;
  while (true)
  {
    u32 head[3];
    if (!ReadAll(head, sizeof head))
      break;
    u32 mem_head[2] = {};
    const bool ok = head[0] == MAGIC_IN && ReadAll(cpu.data(), CPU_SIZE) && ReadAll(mem_head, sizeof mem_head) &&
                    mem_head[1] <= MAX_MEM;
    if (!ok)
    {
      const u32 bad[4] = {MAGIC_OUT, 1, 0, 0};
      std::fwrite(bad, 1, sizeof bad, stdout);
      std::fflush(stdout);
      break;  // (the stream is out of step: stop)
    }
    const u32 insn = head[1], pc = head[2], mem_addr = mem_head[0], mem_len = mem_head[1];
    mem.resize(mem_len);
    if (mem_len && !ReadAll(mem.data(), mem_len))
      break;
    if (mem_len)
      memory.CopyToEmu(mem_addr & 0x3FFFFFFF, mem.data(), mem_len);
    ToDolphin(ppc, cpu.data());
    ppc.pc = pc;
    ppc.npc = pc + 4;
    ppc.Exceptions = 0;
    UGeckoInstruction inst;
    inst.hex = insn;
    Interpreter::RunInterpreterOp(interpreter, inst);
    FromDolphin(ppc, cpu.data());
    if (mem_len)
      memory.CopyFromEmu(mem.data(), mem_addr & 0x3FFFFFFF, mem_len);
    const u32 reply[4] = {MAGIC_OUT, 0, ppc.Exceptions, ppc.npc};
    std::fwrite(reply, 1, sizeof reply, stdout);
    std::fwrite(cpu.data(), 1, CPU_SIZE, stdout);
    if (mem_len)
      std::fwrite(mem.data(), 1, mem_len, stdout);
    std::fflush(stdout);
  }
  Trace("shutdown");
  system.GetCoreTiming().Shutdown();
  system.GetPowerPC().Shutdown();
  system.GetMemory().Shutdown();
  SConfig::Shutdown();
  Config::Shutdown();
  return 0;
}
