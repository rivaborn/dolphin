// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

// The RE API (ReApi.h). Ported from our Eden fork's src/core/re_api/re_api.cpp: the same transport
// and command names; the hooks are Dolphin's own (the JIT block cache, the IPC request path, the
// breakpoint check, the TAS input override).

#include "Core/ReApi/ReApi.h"

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#ifdef _WIN32
#include <WinSock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#define closesocket close
#endif

#include <fmt/format.h>

#include "Common/Config/Config.h"
#include "Common/Debug/Threads.h"
#include "Common/Logging/Log.h"
#include "Common/SocketContext.h"
#include "Core/Config/MainSettings.h"
#include "Core/ConfigManager.h"
#include "Core/Core.h"
#include "Core/HW/GCPad.h"
#include "Core/HW/Memmap.h"
#include "Core/HW/Wiimote.h"
#include "Core/HW/WiimoteEmu/Extension/Extension.h"
#include "Core/HW/WiimoteEmu/WiimoteEmu.h"
#include "Core/IOS/Device.h"
#include "Core/IOS/IOS.h"
#include "Core/Movie.h"
#include "Core/PowerPC/BreakPoints.h"
#include "Core/PowerPC/PowerPC.h"
#include "Core/State.h"
#include "Core/System.h"
#include "InputCommon/ControllerEmu/ControlGroup/Attachments.h"
#include "InputCommon/InputConfig.h"
#include "VideoCommon/FrameDumper.h"
#include "VideoCommon/PerformanceMetrics.h"
#include "VideoCommon/VideoConfig.h"

namespace ReApi
{
std::atomic_bool coverage_enabled{false};
std::atomic_bool ios_enabled{false};
std::atomic_bool probes_enabled{false};

namespace
{
Core::System* g_system = nullptr;

std::string Error(std::string_view message)
{
  std::string escaped;
  for (const char c : message)
  {
    if (c == '"' || c == '\\')
      escaped += '\\';
    escaped += (c == '\n' || c == '\r') ? ' ' : c;
  }
  return fmt::format("{{\"ok\":false,\"error\":\"{}\"}}", escaped);
}

std::string Quote(std::string_view s)
{
  std::string out = "\"";
  for (const char c : s)
  {
    if (c == '"' || c == '\\')
      out += '\\';
    if (static_cast<unsigned char>(c) < 0x20)
      out += fmt::format("\\u{:04x}", static_cast<unsigned char>(c));
    else
      out += c;
  }
  return out + "\"";
}

u32 Number(const std::string& s)
{
  return static_cast<u32>(std::stoull(s, nullptr, 0));
}

// Guest memory as the CPU sees it with the SDK's standard BATs: 0x80000000/0xC0000000 map MEM1,
// 0x90000000/0xD0000000 MEM2, both cached and uncached; the physical address is the low 30 bits.
// Returns how many bytes could be copied (stops at the end of a memory region).
size_t CopyGuest(u32 address, void* out, size_t size)
{
  auto& memory = g_system->GetMemory();
  const std::span<u8> span = memory.GetSpanForAddress(address & 0x3FFFFFFF);
  const size_t n = std::min(size, span.size());
  if (n != 0)
    std::memcpy(out, span.data(), n);
  return n;
}

std::optional<u32> Read32(u32 address)
{
  u8 b[4];
  if (CopyGuest(address, b, 4) != 4)
    return std::nullopt;
  return (u32(b[0]) << 24) | (u32(b[1]) << 16) | (u32(b[2]) << 8) | u32(b[3]);
}

// The guest's stack back chain from sp: each frame's word 0 is the caller's sp, word 1 (of the
// caller's frame) the LR saved there. Walked by the API itself, never by asking the game.
std::vector<u32> BackChain(u32 sp, size_t max)
{
  std::vector<u32> out;
  for (size_t i = 0; i < 64 && out.size() < max; i++)
  {
    const auto next = Read32(sp);
    if (!next || *next == 0 || *next == 0xFFFFFFFF || *next <= sp)
      break;
    const auto lr = Read32(*next + 4);
    if (!lr)
      break;
    out.push_back(*lr);
    sp = *next;
  }
  return out;
}

std::string Hex(u32 v)
{
  return fmt::format("\"{:#010x}\"", v);
}

// ---- coverage
std::mutex coverage_mutex;
std::set<u32> coverage;

std::string Coverage(const std::string& sub, const std::string& arg)
{
  if (sub == "start")
    coverage_enabled = true;
  else if (sub == "stop")
    coverage_enabled = false;
  else if (sub == "reset")
  {
    std::scoped_lock lock{coverage_mutex};
    coverage.clear();
  }
  else if (sub == "dump")
  {
    std::ofstream f(arg, std::ios::binary);
    if (!f)
      return Error("cannot write " + arg);
    std::scoped_lock lock{coverage_mutex};
    for (const u32 a : coverage)
      f.write(reinterpret_cast<const char*>(&a), sizeof(a));  // little-endian u32, sorted
    return fmt::format("{{\"ok\":true,\"count\":{},\"path\":{}}}", coverage.size(), Quote(arg));
  }
  else if (sub != "count")
    return Error("coverage start|stop|reset|count|dump <path>");
  std::scoped_lock lock{coverage_mutex};
  return fmt::format(
      "{{\"ok\":true,\"enabled\":{},\"count\":{},\"note\":\"addresses of instructions in blocks the "
      "JIT compiled (cleared when Dolphin flushes its cache, so a code region is counted once)\"}}",
      coverage_enabled.load(), coverage.size());
}

// ---- IOS requests
struct IosEntry
{
  u64 count = 0;
  u32 pc = 0;
  u32 first_frame = 0;
  std::vector<u32> backtrace;
};
std::mutex ios_mutex;
// (device, command, ioctl, lr) -> entry
std::map<std::tuple<std::string, u32, u32, u32>, IosEntry> ios_log;
std::vector<std::tuple<std::string, u32, u32, u32>> ios_order;  // first time each key was seen
std::map<u32, std::string> fd_names;  // the fds the guest opened, as the API saw the opens

const char* CommandName(u32 command)
{
  switch (command)
  {
  case IOS::HLE::IPC_CMD_OPEN:
    return "open";
  case IOS::HLE::IPC_CMD_CLOSE:
    return "close";
  case IOS::HLE::IPC_CMD_READ:
    return "read";
  case IOS::HLE::IPC_CMD_WRITE:
    return "write";
  case IOS::HLE::IPC_CMD_SEEK:
    return "seek";
  case IOS::HLE::IPC_CMD_IOCTL:
    return "ioctl";
  case IOS::HLE::IPC_CMD_IOCTLV:
    return "ioctlv";
  default:
    return "?";
  }
}

std::string Ios(const std::string& sub, const std::string& arg)
{
  if (sub == "start")
    ios_enabled = true;
  else if (sub == "stop")
    ios_enabled = false;
  else if (sub == "reset")
  {
    std::scoped_lock lock{ios_mutex};
    ios_log.clear();
    ios_order.clear();
  }
  else if (sub == "dump")
  {
    std::ofstream f(arg);
    if (!f)
      return Error("cannot write " + arg);
    std::scoped_lock lock{ios_mutex};
    f << "[\n";
    bool first = true;
    for (const auto& key : ios_order)
    {
      const auto& [device, command, ioctl, lr] = key;
      const IosEntry& e = ios_log.at(key);
      f << (first ? "" : ",\n")
        << fmt::format("{{\"device\":{},\"command\":\"{}\",\"ioctl\":{},\"lr\":{},\"pc\":{},"
                       "\"count\":{},\"first_frame\":{},\"backtrace\":[",
                       Quote(device), CommandName(command), ioctl, Hex(lr), Hex(e.pc), e.count,
                       e.first_frame);
      for (size_t i = 0; i < e.backtrace.size(); i++)
        f << (i ? "," : "") << Hex(e.backtrace[i]);
      f << "]}";
      first = false;
    }
    f << "\n]\n";
    return fmt::format("{{\"ok\":true,\"entries\":{},\"path\":{}}}", ios_order.size(), Quote(arg));
  }
  else if (sub != "count")
    return Error("ios start|stop|reset|count|dump <path>");
  std::scoped_lock lock{ios_mutex};
  u64 total = 0;
  for (const auto& [key, e] : ios_log)
    total += e.count;
  return fmt::format("{{\"ok\":true,\"enabled\":{},\"entries\":{},\"requests\":{}}}",
                     ios_enabled.load(), ios_log.size(), total);
}

// ---- probes
struct ProbeRecord
{
  u32 address;
  u32 frame;
  std::array<u32, 32> r;
  u32 lr, ctr, cr;
  std::array<double, 4> f;  // f1-f4 (ps0), the usual float arguments
};
std::mutex probe_mutex;
std::map<u32, std::pair<u64, u64>> probes;  // address -> (hits, max hits; 0: unlimited)
std::vector<ProbeRecord> probe_log;
constexpr size_t PROBE_LOG_MAX = 1'000'000;

std::string ProbeCommand(const std::string& sub, const std::string& arg)
{
  auto& breakpoints = g_system->GetPowerPC().GetBreakPoints();
  if (sub == "add")
  {
    if (!Config::Get(Config::MAIN_ENABLE_DEBUGGING))
      return Error("Dolphin checks breakpoints only with debugging enabled: launch with "
                   "-C Dolphin.Interface.DebugModeEnabled=True");
    std::istringstream in(arg);
    std::string a;
    u64 max = 0;
    in >> a >> max;
    const u32 address = Number(a);
    {
      std::scoped_lock lock{probe_mutex};
      probes[address] = {0, max};
    }
    probes_enabled = true;
    // log_on_hit and no break: the game runs on; CheckBreakPoints calls ProbeHit
    Core::RunOnCPUThread(
        *g_system, [&breakpoints, address] { breakpoints.Add(address, false, true, std::nullopt); },
        true);
    return "{\"ok\":true}";
  }
  if (sub == "del")
  {
    const u32 address = Number(arg);
    {
      std::scoped_lock lock{probe_mutex};
      probes.erase(address);
    }
    Core::RunOnCPUThread(*g_system, [&breakpoints, address] { breakpoints.Remove(address); }, true);
    return "{\"ok\":true}";
  }
  if (sub == "clear")
  {
    std::vector<u32> addresses;
    {
      std::scoped_lock lock{probe_mutex};
      for (const auto& [a, p] : probes)
        addresses.push_back(a);
      probes.clear();
      probe_log.clear();
    }
    Core::RunOnCPUThread(
        *g_system,
        [&breakpoints, addresses] {
          for (const u32 a : addresses)
            breakpoints.Remove(a);
        },
        true);
    probes_enabled = false;
    return "{\"ok\":true}";
  }
  std::scoped_lock lock{probe_mutex};
  if (sub == "list")
  {
    std::string out = "{\"ok\":true,\"probes\":[";
    bool first = true;
    for (const auto& [a, p] : probes)
    {
      out += fmt::format("{}{{\"address\":{},\"hits\":{}}}", first ? "" : ",", Hex(a), p.first);
      first = false;
    }
    return out + fmt::format("],\"records\":{}}}", probe_log.size());
  }
  if (sub == "dump")  // one JSON object per line
  {
    std::ofstream f(arg);
    if (!f)
      return Error("cannot write " + arg);
    for (const auto& rec : probe_log)
    {
      f << fmt::format("{{\"address\":{},\"frame\":{},\"r\":[", Hex(rec.address), rec.frame);
      for (size_t i = 0; i < rec.r.size(); i++)
        f << (i ? "," : "") << Hex(rec.r[i]);
      f << fmt::format("],\"lr\":{},\"ctr\":{},\"cr\":{},\"f1_4\":[{},{},{},{}]}}\n", Hex(rec.lr),
                       Hex(rec.ctr), Hex(rec.cr), rec.f[0], rec.f[1], rec.f[2], rec.f[3]);
    }
    return fmt::format("{{\"ok\":true,\"records\":{}}}", probe_log.size());
  }
  return Error("probe add <addr> [max hits] | del <addr> | list | clear | dump <path>");
}

// ---- input: values that override what the mapped controller reports, per (group, control)
std::mutex input_mutex;
// target ("wiimote", "nunchuk", "gcpad") -> (group, control) -> value
std::map<std::string, std::map<std::pair<std::string, std::string>, double>> input_values;
bool input_installed = false;

ControllerEmu::InputOverrideFunction OverrideFor(const std::string& target)
{
  return [target](std::string_view group, std::string_view control,
                  ControlState state) -> std::optional<ControlState> {
    std::scoped_lock lock{input_mutex};
    const auto t = input_values.find(target);
    if (t == input_values.end())
      return std::nullopt;
    const auto v = t->second.find({std::string(group), std::string(control)});
    if (v == t->second.end())
      return std::nullopt;
    return v->second;
  };
}

void InstallInputOverrides()
{
  if (input_installed)
    return;
  input_installed = true;
  auto* wiimote = static_cast<WiimoteEmu::Wiimote*>(Wiimote::GetConfig()->GetController(0));
  wiimote->SetInputOverrideFunction(OverrideFor("wiimote"));
  auto* attachments = static_cast<ControllerEmu::Attachments*>(
      wiimote->GetWiimoteGroup(WiimoteEmu::WiimoteGroup::Attachments));
  attachments->GetAttachmentList()[WiimoteEmu::ExtensionNumber::NUNCHUK]->SetInputOverrideFunction(
      OverrideFor("nunchuk"));
  Pad::GetConfig()->GetController(0)->SetInputOverrideFunction(OverrideFor("gcpad"));
}

std::string Input(const std::string& line)
{
  std::istringstream in(line);
  std::string target, group, control, value;
  u32 ms = 100;
  in >> target;
  if (target == "clear")
  {
    std::scoped_lock lock{input_mutex};
    input_values.clear();
    return "{\"ok\":true}";
  }
  in >> group >> control >> value;
  if ((target != "wiimote" && target != "nunchuk" && target != "gcpad") || control.empty() ||
      value.empty())
  {
    return Error("input <wiimote|nunchuk|gcpad> <group> <control> <value>|tap [ms]|clear "
                 "(groups and controls as in Dolphin's mapping: Buttons A, D-Pad Up, IR X, "
                 "Stick Y; a value from -1 to 1) | input clear");
  }
  // (a group name with spaces is written with '_': Motion_Plus)
  std::replace(group.begin(), group.end(), '_', ' ');
  InstallInputOverrides();
  const std::pair<std::string, std::string> key{group, control};
  if (value == "clear")
  {
    std::scoped_lock lock{input_mutex};
    input_values[target].erase(key);
  }
  else if (value == "tap")
  {
    in >> ms;
    {
      std::scoped_lock lock{input_mutex};
      input_values[target][key] = 1.0;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    std::scoped_lock lock{input_mutex};
    input_values[target].erase(key);
  }
  else
  {
    std::scoped_lock lock{input_mutex};
    input_values[target][key] = std::stod(value);
  }
  return "{\"ok\":true}";
}

// ---- the other commands
std::string Status()
{
  const Core::State state = Core::GetState(*g_system);
  const char* name = state == Core::State::Running  ? "running" :
                     state == Core::State::Paused   ? "paused" :
                     state == Core::State::Starting ? "starting" :
                     state == Core::State::Stopping ? "stopping" :
                                                      "uninitialized";
  // the GPU: the backend's adapter list and the index in use (an index past the list's end makes Dolphin
  // take adapter 0 silently, so a run checks the name here)
  std::string adapters = "[";
  for (size_t i = 0; i < g_backend_info.Adapters.size(); i++)
    adapters += (i ? "," : "") + Quote(g_backend_info.Adapters[i]);
  adapters += "]";
  return fmt::format("{{\"ok\":true,\"state\":\"{}\",\"game_id\":{},\"title_id\":\"{:016x}\","
                     "\"wii\":{},\"frame\":{},\"fps\":{:.2f},\"vps\":{:.2f},\"coverage\":{},"
                     "\"ios\":{},\"probes\":{},\"adapter\":{},\"adapters\":{}}}",
                     name, Quote(SConfig::GetInstance().GetGameID()),
                     SConfig::GetInstance().GetTitleID(), g_system->IsWii(),
                     g_system->GetMovie().GetCurrentFrame(), g_perf_metrics.GetFPS(),
                     g_perf_metrics.GetVPS(), coverage_enabled.load(), ios_enabled.load(),
                     probes_enabled.load(), g_Config.iAdapter, adapters);
}

// The REL modules the SDK's OS has linked: the list at 0x800030C8 (OSModuleInfo: id, next, prev,
// numSections, sectionInfoOffset, nameOffset, nameSize, version; section entries {offset|exec bit,
// size}). The DOL itself is module 0 and not in the list.
std::string Modules()
{
  const Core::CPUThreadGuard guard(*g_system);
  std::string out = "{\"ok\":true,\"modules\":[";
  auto m = Read32(0x800030C8);
  bool first = true;
  for (int n = 0; m && *m != 0 && n < 512; n++)
  {
    const u32 id = Read32(*m).value_or(0);
    const u32 sections = Read32(*m + 0x0C).value_or(0);
    const u32 section_info = Read32(*m + 0x10).value_or(0);
    out += fmt::format("{}{{\"id\":{},\"info\":{},\"sections\":[", first ? "" : ",", id, Hex(*m));
    for (u32 i = 0; i < sections && i < 64; i++)
    {
      const u32 offset = Read32(section_info + i * 8).value_or(0);
      const u32 size = Read32(section_info + i * 8 + 4).value_or(0);
      if (size == 0)
        continue;
      out += fmt::format("{{\"index\":{},\"address\":{},\"size\":{},\"exec\":{}}},", i,
                         Hex(offset & ~1u), size, (offset & 1) != 0);
    }
    if (out.back() == ',')
      out.pop_back();
    out += "]}";
    first = false;
    m = Read32(*m + 4);
  }
  return out + "]}";
}

std::string Threads()
{
  const Core::CPUThreadGuard guard(*g_system);
  const Common::Debug::Threads threads =
      g_system->GetPowerPC().GetDebugInterface().GetThreads(guard);
  std::string out = "{\"ok\":true,\"threads\":[";
  bool first = true;
  for (const auto& t : threads)
  {
    const auto ctx = t->GetContext(guard);
    const u32 sp = ctx.gpr ? (*ctx.gpr)[1] : 0;
    out += fmt::format("{}{{\"address\":{},\"state\":{},\"suspended\":{},\"priority\":{},"
                       "\"stack_start\":{},\"stack_end\":{},\"sp\":{},\"lr\":{},\"name\":{}}}",
                       first ? "" : ",", Hex(t->GetAddress()), t->GetState(), t->IsSuspended(),
                       t->GetEffectivePriority(), Hex(t->GetStackStart()), Hex(t->GetStackEnd()),
                       Hex(sp), Hex(ctx.lr.value_or(0)), Quote(t->GetSpecific(guard)));
    first = false;
  }
  return out + "]}";
}

// backtrace <thread address>: a saved thread's back chain; "backtrace cpu": the running code's
std::string Backtrace(const std::string& which)
{
  const Core::CPUThreadGuard guard(*g_system);
  const auto& ppc = g_system->GetPPCState();
  u32 sp = 0, pc = 0, lr = 0;
  if (which == "cpu" || which.empty())
  {
    sp = ppc.gpr[1];
    pc = ppc.pc;
    lr = LR(ppc);
  }
  else
  {
    const u32 address = Number(which);
    const Common::Debug::Threads threads =
        g_system->GetPowerPC().GetDebugInterface().GetThreads(guard);
    const auto it = std::find_if(threads.begin(), threads.end(),
                                 [address](const auto& t) { return t->GetAddress() == address; });
    if (it == threads.end())
      return Error("no thread at that address (see threads)");
    const auto ctx = (*it)->GetContext(guard);
    sp = ctx.gpr ? (*ctx.gpr)[1] : 0;
    pc = ctx.srr0.value_or(0);
    lr = ctx.lr.value_or(0);
  }
  std::string out = fmt::format("{{\"ok\":true,\"pc\":{},\"lr\":{},\"sp\":{},\"frames\":[", Hex(pc),
                                Hex(lr), Hex(sp));
  const auto frames = BackChain(sp, 32);
  for (size_t i = 0; i < frames.size(); i++)
    out += (i ? "," : "") + Hex(frames[i]);
  return out + "]}";
}

std::string Regs()
{
  const Core::CPUThreadGuard guard(*g_system);
  const auto& ppc = g_system->GetPPCState();
  std::string out = fmt::format("{{\"ok\":true,\"pc\":{},\"lr\":{},\"ctr\":{},\"cr\":{},\"msr\":{},"
                                "\"srr0\":{},\"srr1\":{},\"r\":[",
                                Hex(ppc.pc), Hex(LR(ppc)), Hex(CTR(ppc)), Hex(ppc.cr.Get()),
                                Hex(ppc.msr.Hex), Hex(SRR0(ppc)), Hex(SRR1(ppc)));
  for (int i = 0; i < 32; i++)
    out += (i ? "," : "") + Hex(ppc.gpr[i]);
  out += "],\"gqr\":[";
  for (int i = 0; i < 8; i++)
    out += (i ? "," : "") + Hex(ppc.spr[SPR_GQR0 + i]);
  return out + "]}";
}

std::string Read(u32 address, u32 length)
{
  if (length > (1u << 20))
    return Error("at most 1 MiB per read");
  std::vector<u8> data(length);
  const Core::CPUThreadGuard guard(*g_system);
  const size_t n = CopyGuest(address, data.data(), length);
  std::string hex;
  hex.reserve(n * 2);
  for (size_t i = 0; i < n; i++)
    hex += fmt::format("{:02x}", data[i]);
  return fmt::format("{{\"ok\":true,\"address\":{},\"length\":{},\"hex\":\"{}\"}}", Hex(address), n,
                     hex);
}

std::string Find(const std::string& args)
{
  std::istringstream in(args);
  std::string a, b, pattern_hex;
  u32 max = 64;
  in >> a >> b >> pattern_hex >> max;
  const u32 start = Number(a), end = Number(b);
  if (end <= start || pattern_hex.empty() || pattern_hex.size() % 2)
    return Error("find <start> <end> <hex> [max]");
  std::vector<u8> pattern;
  for (size_t i = 0; i < pattern_hex.size(); i += 2)
    pattern.push_back(static_cast<u8>(std::stoul(pattern_hex.substr(i, 2), nullptr, 16)));
  std::vector<u8> data(end - start);
  const Core::CPUThreadGuard guard(*g_system);
  const size_t n = CopyGuest(start, data.data(), data.size());
  std::string out = "{\"ok\":true,\"matches\":[";
  u32 found = 0;
  for (auto it = data.begin(); found < max;)
  {
    it = std::search(it, data.begin() + n, pattern.begin(), pattern.end());
    if (it == data.begin() + n)
      break;
    out += (found ? "," : "") + Hex(start + static_cast<u32>(it - data.begin()));
    found++;
    ++it;
  }
  return out + fmt::format("],\"scanned\":{}}}", n);
}

std::string Screenshot(const std::string& path)
{
  if (path.empty())
    return Error("screenshot <path.png>");
  if (!g_frame_dumper)
    return Error("no renderer");
  {
    const Core::CPUThreadGuard guard(*g_system);
    g_frame_dumper->SaveScreenshot(path);  // written at the next presented frame
  }
  return fmt::format("{{\"ok\":true,\"path\":{},\"note\":\"written at the next frame\"}}",
                     Quote(path));
}

std::string StateCommand(const std::string& sub, const std::string& path)
{
  if (path.empty())
    return Error("state save|load <path>");
  if (sub == "save")
    State::SaveAs(*g_system, path, true);
  else if (sub == "load")
    State::LoadAs(*g_system, path);
  else
    return Error("state save|load <path>");
  return "{\"ok\":true}";
}

std::string Handle(const std::string& line)
{
  std::istringstream in(line);
  std::string cmd, a, b;
  in >> cmd >> a;
  std::getline(in >> std::ws, b);
  try
  {
    if (cmd == "help")
    {
      return "{\"ok\":true,\"commands\":\"status modules threads backtrace regs read find coverage "
             "ios probe pause resume framestep screenshot state input\"}";
    }
    if (cmd == "status")
      return Status();
    if (Core::GetState(*g_system) == Core::State::Uninitialized)
      return Error("no game running");
    if (cmd == "modules")
      return Modules();
    if (cmd == "threads")
      return Threads();
    if (cmd == "backtrace")
      return Backtrace(a);
    if (cmd == "regs")
      return Regs();
    if (cmd == "read")
      return Read(Number(a), Number(b));
    if (cmd == "find")
      return Find(a + " " + b);
    if (cmd == "coverage")
      return Coverage(a, b);
    if (cmd == "ios")
      return Ios(a, b);
    if (cmd == "probe")
      return ProbeCommand(a, b);
    if (cmd == "screenshot")
      return Screenshot(a + (b.empty() ? "" : " " + b));
    if (cmd == "state")
      return StateCommand(a, b);
    if (cmd == "input")
      return Input(a + " " + b);
    if (cmd == "pause")
    {
      Core::SetState(*g_system, Core::State::Paused);
      return "{\"ok\":true}";
    }
    if (cmd == "resume")
    {
      Core::SetState(*g_system, Core::State::Running);
      return "{\"ok\":true}";
    }
    if (cmd == "framestep")
    {
      Core::DoFrameStep(*g_system);
      return "{\"ok\":true}";
    }
  }
  catch (const std::exception& e)
  {
    return Error(e.what());
  }
  return Error("unknown command; try help");
}

// The API's own start-up and errors, also into DOLPHIN_RE_API_LOG when set (Dolphin's log may be off, and
// a file log is lost when the process is killed: this one is flushed at each line)
template <typename... Args>
void Note(fmt::format_string<Args...> format, Args&&... args)
{
  const std::string line = fmt::format(format, std::forward<Args>(args)...);
  NOTICE_LOG_FMT(CORE, "{}", line);
  if (const char* path = std::getenv("DOLPHIN_RE_API_LOG"); path != nullptr && *path != '\0')
  {
    if (FILE* f = std::fopen(path, "a"))
    {
      std::fprintf(f, "%s\n", line.c_str());
      std::fclose(f);
    }
  }
}

int SocketError()
{
#ifdef _WIN32
  return WSAGetLastError();
#else
  return errno;
#endif
}

void Serve(u16 port)
{
  Common::SocketContext socket_context;
  Note("RE API: starting on 127.0.0.1:{}", port);
  const auto listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (listener == static_cast<decltype(listener)>(-1))
  {
    Note("RE API: socket() failed: error {}", SocketError());
    return;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // loopback only
#ifndef _WIN32
  // (POSIX: rebind at once after a restart. Not on Windows, where SO_REUSEADDR lets a socket take a
  // port another one holds, and a reserved port answers 10013 instead of 10048.)
  int reuse = 1;
  setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse),
             sizeof(reuse));
#endif
  if (bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
      listen(listener, 1) != 0)
  {
    Note("RE API: cannot listen on 127.0.0.1:{}: error {}", port, SocketError());
    closesocket(listener);
    return;
  }
  Note("RE API listening on 127.0.0.1:{}", port);
  while (true)
  {
    const auto client = accept(listener, nullptr, nullptr);
    if (client == static_cast<decltype(client)>(-1))
      continue;
    std::string buffer;
    char chunk[4096];
    bool open = true;
    while (open)
    {
      const auto n = recv(client, chunk, sizeof(chunk), 0);
      if (n <= 0)
        break;
      buffer.append(chunk, static_cast<size_t>(n));
      size_t eol;
      while ((eol = buffer.find('\n')) != std::string::npos)
      {
        std::string line = buffer.substr(0, eol);
        buffer.erase(0, eol + 1);
        if (!line.empty() && line.back() == '\r')
          line.pop_back();
        const std::string reply = Handle(line) + "\n";
        if (send(client, reply.data(), static_cast<int>(reply.size()), 0) < 0)
        {
          open = false;
          break;
        }
      }
    }
    closesocket(client);
  }
}

void Heartbeat(std::string path)
{
  const auto start = std::chrono::steady_clock::now();
  while (true)
  {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const std::string tmp = path + ".tmp";
    if (FILE* f = std::fopen(tmp.c_str(), "w"))
    {
      std::fprintf(f, "%llu %.1f %.2f\n",
                   static_cast<unsigned long long>(g_system->GetMovie().GetCurrentFrame()),
                   seconds, g_perf_metrics.GetFPS());
      std::fflush(f);
      std::fclose(f);
      std::remove(path.c_str());
      std::rename(tmp.c_str(), path.c_str());
    }
  }
}

bool EnvOn(const char* name)
{
  const char* v = std::getenv(name);
  return v != nullptr && *v == '1';
}

// DOLPHIN_RE_BOOT_DUMP=<folder>: the state the game's first instruction sees (the boot, BS2 emulation and the
// apploader, has run; pc is the game's entry): regs.txt (pc, MSR, GPRs, FPRs as bits, CR, XER, LR, CTR, FPSCR and every
// SPR that is not zero) and mem1.bin / mem2.bin (the physical memories as they are). The recompiler's loader is checked
// against it (wiirecomp KB wii 02). Game-derived: written only into the folder given, never anywhere else.
void BootDump(Core::System& system, const std::string& folder)
{
  const auto& s = system.GetPPCState();
  auto& memory = system.GetMemory();
  if (FILE* f = std::fopen((folder + "/regs.txt").c_str(), "w"))
  {
    std::fprintf(f, "pc %08x\nmsr %08x\ncr %08x\nxer %08x\nlr %08x\nctr %08x\nfpscr %08x\n", s.pc, s.msr.Hex,
                 s.cr.Get(), s.GetXER().Hex, LR(s), CTR(s), s.fpscr.Hex);
    for (int i = 0; i < 32; i++)
      std::fprintf(f, "r%d %08x\n", i, s.gpr[i]);
    for (int i = 0; i < 32; i++)
      std::fprintf(f, "f%d %016llx %016llx\n", i, static_cast<unsigned long long>(s.ps[i].PS0AsU64()),
                   static_cast<unsigned long long>(s.ps[i].PS1AsU64()));
    for (int i = 0; i < 1024; i++)
    {
      if (s.spr[i] != 0)
        std::fprintf(f, "spr%d %08x\n", i, s.spr[i]);
    }
    std::fclose(f);
  }
  const auto dump = [&](const char* name, u32 phys, u32 size) {
    std::vector<u8> buf(size);
    memory.CopyFromEmu(buf.data(), phys, size);
    if (FILE* f = std::fopen((folder + "/" + name).c_str(), "wb"))
    {
      std::fwrite(buf.data(), 1, buf.size(), f);
      std::fclose(f);
    }
  };
  dump("mem1.bin", 0, memory.GetRamSizeReal());
  if (system.IsWii())
    dump("mem2.bin", 0x10000000, memory.GetExRamSizeReal());
  Note("RE API: boot state dumped into {} (pc {:08x})", folder, s.pc);
}
}  // namespace

void StartIfRequested(Core::System& system)
{
  g_system = &system;
  if (const char* folder = std::getenv("DOLPHIN_RE_BOOT_DUMP"); folder != nullptr && *folder != '\0')
  {
    static std::once_flag dumped;
    std::call_once(dumped, [&system, folder] { BootDump(system, folder); });
  }
  static std::once_flag started;
  std::call_once(started, [] {
    if (const char* hb = std::getenv("DOLPHIN_HEARTBEAT"); hb != nullptr && *hb != '\0')
      std::thread(Heartbeat, std::string(hb)).detach();
    const char* port = std::getenv("DOLPHIN_RE_API_PORT");
    if (port == nullptr || *port == '\0')
      return;
    Note("RE API: DOLPHIN_RE_API_PORT={}", port);
    coverage_enabled = EnvOn("DOLPHIN_RE_COVERAGE");
    ios_enabled = EnvOn("DOLPHIN_RE_IOS");
    std::thread(Serve, static_cast<u16>(std::strtoul(port, nullptr, 10))).detach();
  });
}

void RecordCode(u32 address)
{
  std::scoped_lock lock{coverage_mutex};
  coverage.insert(address);
}

void RecordIos(Core::System& system, u32 request_address)
{
  auto& memory = system.GetMemory();
  const auto& ppc = system.GetPPCState();
  const u32 command = memory.Read_U32(request_address);
  const u32 fd = memory.Read_U32(request_address + 8);
  u32 ioctl = 0;
  std::string device;
  std::scoped_lock lock{ios_mutex};
  if (command == IOS::HLE::IPC_CMD_OPEN)
  {
    device = memory.GetString(memory.Read_U32(request_address + 0x0C));
  }
  else
  {
    // the device: from the kernel's fd table (opens the API did not see, e.g. before it started)
    if (auto* ios = system.GetIOS())
    {
      if (auto dev = ios->GetDeviceByFileDescriptor(fd))
        device = dev->GetDeviceName();
    }
    if (device.empty())
      device = fmt::format("fd{}", fd);
    if (command == IOS::HLE::IPC_CMD_IOCTL || command == IOS::HLE::IPC_CMD_IOCTLV)
      ioctl = memory.Read_U32(request_address + 0x0C);
  }
  auto key = std::make_tuple(device, command, ioctl, LR(ppc));
  auto [it, inserted] = ios_log.try_emplace(key);
  it->second.count++;
  if (inserted)
  {
    it->second.pc = ppc.pc;
    it->second.first_frame = static_cast<u32>(system.GetMovie().GetCurrentFrame());
    it->second.backtrace = BackChain(ppc.gpr[1], 8);
    ios_order.push_back(std::move(key));
  }
}

void ProbeHit(const PowerPC::PowerPCState& ppc)
{
  std::scoped_lock lock{probe_mutex};
  const auto it = probes.find(ppc.pc);
  if (it == probes.end())
    return;  // a breakpoint someone else set
  if (probe_log.size() < PROBE_LOG_MAX)
  {
    ProbeRecord rec{};
    rec.address = ppc.pc;
    rec.frame = static_cast<u32>(g_system->GetMovie().GetCurrentFrame());
    std::copy(std::begin(ppc.gpr), std::end(ppc.gpr), rec.r.begin());
    rec.lr = LR(ppc);
    rec.ctr = CTR(ppc);
    rec.cr = ppc.cr.Get();
    for (int i = 0; i < 4; i++)
      rec.f[i] = ppc.ps[i + 1].PS0AsDouble();
    probe_log.push_back(rec);
  }
  it->second.first++;
  if (it->second.second != 0 && it->second.first >= it->second.second)
  {
    // at the limit: the breakpoint goes when the CPU thread next runs host jobs
    const u32 address = ppc.pc;
    Core::RunOnCPUThread(
        *g_system,
        [address] { g_system->GetPowerPC().GetBreakPoints().Remove(address); }, false);
  }
}
}  // namespace ReApi
