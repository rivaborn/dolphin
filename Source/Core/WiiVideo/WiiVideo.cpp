// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

// WiiVideo.dll: Dolphin's video core for wiirecomp (milestone M6; coding_workflow KB
// wii-decompile-and-port/14). A recompiled Wii game's runtime owns the CPU, MEM1/MEM2 and the rest
// of the hardware; this library runs the part of Dolphin that turns the game's GX command stream
// into frames: the command processor, the pixel engine, the GPU FIFO and a video back end. The
// runtime forwards its CP/PE/PI/VI MMIO accesses and write-gather pipe writes, advances the clock
// (the GPU runs inside CoreTiming events, single core, on the caller's thread), and receives the CP
// and PE interrupts through a callback (the wiirecomp hook in ProcessorInterfaceManager::SetInterrupt).
// Later parts in the same library: Dolphin's emulated Bluetooth (wv_bt_*) and the audio side
// (wv_audio_*: the DSP interface with DSPHLE, the audio interface, the mixer and a sound stream; the
// DSP and audio DMA events SystemTimers would schedule run here; the DSP and AI interrupts go
// through the same hook).
// The interface is plain C: wiivideo_api.h. Made like PpcRef (DolphinLib + the unit tests' host
// stubs, Config/SConfig, an alert handler that never shows a box, DeclareAsCPUThread).

#include "WiiVideo/wiivideo_api.h"

#include <algorithm>
#include <cctype>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <Windows.h>
#endif

#include <fmt/format.h>
#include <fmt/ranges.h>

#include "AudioCommon/AudioCommon.h"
#include "AudioCommon/Mixer.h"
#include "Common/CommonPaths.h"
#include "Common/CommonTypes.h"
#include "Common/Config/Config.h"
#include "Common/FileUtil.h"
#include "Common/HookableEvent.h"
#include "Common/Logging/LogManager.h"
#include "Common/MsgHandler.h"
#include "Common/Version.h"
#include "Common/WindowSystemInfo.h"
#include "Core/Config/GraphicsSettings.h"
#include "Core/Config/MainSettings.h"
#include "Core/ConfigLoaders/BaseConfigLoader.h"
#include "Core/ConfigManager.h"
#include "Core/Core.h"
#include "Core/CoreTiming.h"
#include "Core/DSPEmulator.h"
#include "Core/FifoPlayer/FifoDataFile.h"
#include "Core/FifoPlayer/FifoRecorder.h"
#include "Core/HW/AudioInterface.h"
#include "Core/HW/DSP.h"
#include "Core/HW/DSPHLE/DSPHLE.h"
#include "Core/HW/GPFifo.h"
#include "Core/HW/MMIO.h"
#include "Core/HW/Memmap.h"
#include "Core/HW/ProcessorInterface.h"
#include "Core/HW/SystemTimers.h"
#include "Core/HW/VideoInterface.h"
#include "Core/HW/WII_IPC.h"
#include "Core/HW/Wiimote.h"
#include "Core/HW/WiimoteEmu/Extension/Nunchuk.h"
#include "Core/HW/WiimoteEmu/WiimoteEmu.h"
#include "Core/IOS/IOS.h"
#include "Core/IOS/USB/Bluetooth/BTEmu.h"
#include "Core/IOS/USB/Bluetooth/WiimoteDevice.h"
#include "Core/SysConf.h"
#include "Core/System.h"
#include "InputCommon/ControllerEmu/ControlGroup/Attachments.h"
#include "InputCommon/ControllerEmu/StickGate.h"
#include "InputCommon/InputConfig.h"
#include "VideoBackends/Vulkan/CommandBufferManager.h"
#include "VideoBackends/Vulkan/VulkanContext.h"
#include "VideoCommon/AbstractGfx.h"
#include "VideoCommon/TextureConfig.h"
#include "VideoCommon/AsyncRequests.h"
#include "VideoCommon/CommandProcessor.h"
#include "VideoCommon/Fifo.h"
#include "VideoCommon/FrameDumper.h"
#include "VideoCommon/VideoBackendBase.h"
#include "VideoCommon/VideoConfig.h"
#include "VideoCommon/VideoEvents.h"

extern std::atomic<int> g_wv_gpu_idle_sleep_us;  // (VideoCommon/Fifo.cpp)
extern std::atomic<bool> g_wv_fifo_reset_sync;   // (WII-15; VideoCommon/Fifo.cpp)
extern std::atomic<u64> g_wv_fifo_resets;
extern std::atomic<int> g_wv_test_stall_ms;
extern std::atomic<bool> g_wv_xfb_trace;        // (LARECOMP_XFB_TRACE; VideoCommon/Fifo.cpp)
extern std::atomic<int> g_wv_test_stall_every_s;
extern std::atomic<u64> g_wv_test_stalls;

namespace
{
WvConfig s_cfg{};
bool s_initialized = false;
bool s_video_initialized = false;
// The video thread (LARECOMP_GX_THREAD=1: Dolphin's dual core): the back end is initialised, runs the
// FIFO (Fifo::RunGpuLoop) and is shut down on it; the caller's thread is the CPU thread only.
// Without it (the default) the caller's thread is both, as before.
bool s_dual = false;
std::thread s_video_thread;
std::atomic<u64> s_present_count{0};
Common::EventHook s_present_hook;
std::string s_version;
std::string s_audio_backend;  // (WvConfig.audio_backend, copied: the host's string may not outlive wv_init)

// ---- audio (wv_audio_*): Dolphin's DSP interface with DSPHLE, its audio interface, its sound stream
bool s_audio_initialized = false;
CoreTiming::EventType* s_dsp_event = nullptr;
CoreTiming::EventType* s_audio_dma_event = nullptr;
WvAudioStats s_audio_stats{};
std::string s_sound_backend;  // (the back end in use)
u32 s_host_causes = 0;        // (the causes raised to the host, for the rise counts)
u16 s_mail_to_dsp_high = 0;
bool s_mail_from_dsp_new = false;  // (a high half read with bit 15 set: the low half's read takes it)

// WV_TRACE=1: each start-up and shutdown step on stderr (as PPCREF_TRACE in PpcRef)
void Trace(const char* what)
{
  static const bool on = std::getenv("WV_TRACE") != nullptr;
  if (on)
  {
    std::fprintf(stderr, "[wiivideo] %s%c", what, 10);
    std::fflush(stderr);
  }
}

void Fatal(const std::string& text)
{
  if (s_cfg.fatal)
    s_cfg.fatal(text.c_str());
}

// Dolphin's alerts (panic, assertion) to the host, never a message box nobody can see (the process
// would wait on it forever)
bool AlertToHost(const char* caption, const char* text, bool yes_no, Common::MsgType)
{
  Fatal(fmt::format("{}: {}", caption ? caption : "", text ? text : ""));
  return yes_no;
}

void InterruptToHost(u32 cause, bool set)
{
  const u32 rising = set ? (cause & ~s_host_causes) : 0;
  if (rising & WV_INT_DSP)
    s_audio_stats.dsp_interrupts++;
  if (rising & WV_INT_AI)
    s_audio_stats.ai_interrupts++;
  s_host_causes = set ? (s_host_causes | cause) : (s_host_causes & ~cause);
  if (s_cfg.set_interrupt)
    s_cfg.set_interrupt(cause, set ? 1 : 0);
}

class HostLogListener final : public Common::Log::LogListener
{
public:
  void Log(Common::Log::LogLevel level, const char* msg) override
  {
    if (s_cfg.log)
      s_cfg.log(static_cast<int>(level), msg);
  }
};

std::string DllDirectory()
{
#ifdef _WIN32
  HMODULE module = nullptr;
  if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                              GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                          reinterpret_cast<LPCWSTR>(&DllDirectory), &module))
  {
    return ".";
  }
  wchar_t path[MAX_PATH];
  const DWORD n = GetModuleFileNameW(module, path, MAX_PATH);
  std::wstring w(path, n);
  const size_t slash = w.find_last_of(L"\\/");
  if (slash != std::wstring::npos)
    w.resize(slash);
  const int len = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
  std::string out(len > 0 ? len - 1 : 0, '\0');
  if (len > 1)
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, out.data(), len, nullptr, nullptr);
  return out;
#else
  return ".";
#endif
}

void SetUpLogging()
{
  using namespace Common::Log;
  LogManager::Init();
  LogManager* log = LogManager::GetInstance();
  log->EnableListener(LogListener::FILE_LISTENER, false);
  log->EnableListener(LogListener::CONSOLE_LISTENER, false);
  log->RegisterListener(LogListener::LOG_WINDOW_LISTENER, std::make_unique<HostLogListener>());
  log->EnableListener(LogListener::LOG_WINDOW_LISTENER, s_cfg.log != nullptr);
  int level = s_cfg.log_level > 0 ? s_cfg.log_level : static_cast<int>(LogLevel::LWARNING);
  if (level > static_cast<int>(LogLevel::LDEBUG))
    level = static_cast<int>(LogLevel::LDEBUG);
  log->SetConfigLogLevel(static_cast<LogLevel>(level));
  for (LogType type : {LogType::VIDEO, LogType::COMMANDPROCESSOR, LogType::PIXELENGINE,
                       LogType::PROCESSORINTERFACE, LogType::GPFIFO, LogType::VIDEOINTERFACE,
                       LogType::MEMMAP, LogType::HOST_GPU, LogType::FRAMEDUMP, LogType::CORE,
                       LogType::POWERPC, LogType::COMMON, LogType::IOS, LogType::IOS_WIIMOTE,
                       LogType::WIIMOTE, LogType::IOS_FS, LogType::AUDIO, LogType::AUDIO_INTERFACE,
                       LogType::DSPHLE, LogType::DSP_MAIL, LogType::DSPINTERFACE})
  {
    log->SetEnable(type, true);
  }
}

void CreateUserDirectories()
{
  for (unsigned int index : {D_USER_IDX, D_CONFIG_IDX, D_CACHE_IDX, D_SHADERCACHE_IDX, D_LOGS_IDX,
                             D_SCREENSHOTS_IDX, D_DUMP_IDX, D_DUMPFRAMES_IDX, D_DUMPTEXTURES_IDX,
                             D_LOAD_IDX, D_HIRESTEXTURES_IDX, D_SHADERS_IDX, D_GRAPHICSMOD_IDX})
  {
    File::CreateFullPath(File::GetUserPath(index));
  }
}

// ---- Bluetooth (wv_bt_*): Dolphin's BTEmu in a kernel of its own (EmulationKernel's external
// constructor: no other device, nothing written to guest memory, replies to the host)
constexpr const char* BT_DEVICE = "/dev/usb/oh1/57e/305";
constexpr u64 BT_IOS_TITLE = 0x0000000100000024;  // (IOS36; the device does not depend on it)
bool s_bt_initialized = false;
bool s_bt_open = false;
CoreTiming::EventType* s_bt_update_event = nullptr;
s64 s_bt_period = 0;

struct WiimoteInputState
{
  WvWiimoteInput in{};
  bool set = false;        // (wv_wiimote_input was called: its extension is the one plugged in)
  bool overrides = false;  // (the override functions are installed)
};
WiimoteInputState s_wiimote_input[4];

std::shared_ptr<IOS::HLE::BluetoothEmuDevice> BtDevice()
{
  auto* ios = Core::System::GetInstance().GetIOS();
  if (!ios)
    return nullptr;
  return std::static_pointer_cast<IOS::HLE::BluetoothEmuDevice>(ios->GetDeviceByName(BT_DEVICE));
}

// Dolphin's input override functions for remote `index`: the values wv_wiimote_input set, per
// (group, control) as Dolphin's mapping names them
// The motion groups' override (Dynamics.cpp, re-api): Shake X Y Z 0..1, Swing X (right) Y (up)
// Z (forward) and Tilt X (roll right) Y (forward) -1..1, from WvWiimoteInput.motion. `nc`: the
// Nunchuk's bits (WV_MOTION_NC_*) shifted down to the remote's.
std::optional<ControlState> MotionOverride(u32 motion, std::string_view group,
                                           std::string_view control, float roll = 0.0f)
{
  using R = ControllerEmu::ReshapableInput;
  const int axis = control == R::X_INPUT_OVERRIDE ? 0 :
                   control == R::Y_INPUT_OVERRIDE ? 1 :
                   control == R::Z_INPUT_OVERRIDE ? 2 :
                                                    -1;
  if (axis < 0)
    return std::nullopt;
  const auto on = [&](u32 bit) -> ControlState { return (motion & bit) ? 1.0 : 0.0; };
  if (group == "Shake")
    return on(WV_MOTION_SHAKE);
  if (group == "Swing")
  {
    if (axis == 1)
      return on(WV_MOTION_SWING_UP) - on(WV_MOTION_SWING_DOWN);
    if (axis == 2)
      return on(WV_MOTION_PUSH) - on(WV_MOTION_PULL);
    return 0.0;
  }
  if (group == "Tilt")
  {
    if (axis != 0)
      return 0.0;
    if (motion & (WV_MOTION_TWIST_L | WV_MOTION_TWIST_R))
      return on(WV_MOTION_TWIST_R) - on(WV_MOTION_TWIST_L);
    return std::clamp<ControlState>(roll, -1.0, 1.0);
  }
  return std::nullopt;
}

std::optional<ControlState> WiimoteOverride(int index, std::string_view group,
                                            std::string_view control)
{
  using W = WiimoteEmu::Wiimote;
  const WvWiimoteInput& in = s_wiimote_input[index].in;
  if (group == "Shake" || group == "Swing" || group == "Tilt")
    return MotionOverride(in.motion & 0xFFu, group, control, in.roll);
  const auto bit = [&](u32 mask) -> ControlState { return (in.buttons & mask) ? 1.0 : 0.0; };
  if (group == W::BUTTONS_GROUP)
  {
    if (control == W::A_BUTTON)
      return bit(WV_WM_A);
    if (control == W::B_BUTTON)
      return bit(WV_WM_B);
    if (control == W::ONE_BUTTON)
      return bit(WV_WM_ONE);
    if (control == W::TWO_BUTTON)
      return bit(WV_WM_TWO);
    if (control == W::MINUS_BUTTON)
      return bit(WV_WM_MINUS);
    if (control == W::PLUS_BUTTON)
      return bit(WV_WM_PLUS);
    if (control == W::HOME_BUTTON)
      return bit(WV_WM_HOME);
    return std::nullopt;
  }
  if (group == W::DPAD_GROUP)
  {
    if (control == "Up")
      return bit(WV_WM_UP);
    if (control == "Down")
      return bit(WV_WM_DOWN);
    if (control == "Left")
      return bit(WV_WM_LEFT);
    if (control == "Right")
      return bit(WV_WM_RIGHT);
    return std::nullopt;
  }
  if (group == W::IR_GROUP)
  {
    // (off screen: Cursor's hidden state, x NaN)
    if (control == ControllerEmu::ReshapableInput::X_INPUT_OVERRIDE)
      return in.ir_visible ? ControlState(std::clamp(in.ir_x, -1.0f, 1.0f)) :
                             std::numeric_limits<ControlState>::quiet_NaN();
    if (control == ControllerEmu::ReshapableInput::Y_INPUT_OVERRIDE)
      return in.ir_visible ? ControlState(std::clamp(in.ir_y, -1.0f, 1.0f)) : 0.0;
    return std::nullopt;
  }
  return std::nullopt;
}

std::optional<ControlState> NunchukOverride(int index, std::string_view group,
                                            std::string_view control)
{
  using N = WiimoteEmu::Nunchuk;
  const WvWiimoteInput& in = s_wiimote_input[index].in;
  if (group == "Shake" || group == "Swing" || group == "Tilt")
    return MotionOverride((in.motion >> 8) & 0xFFu, group, control);
  if (group == N::BUTTONS_GROUP)
  {
    if (control == N::C_BUTTON)
      return (in.nunchuk_buttons & WV_NC_C) ? 1.0 : 0.0;
    if (control == N::Z_BUTTON)
      return (in.nunchuk_buttons & WV_NC_Z) ? 1.0 : 0.0;
    return std::nullopt;
  }
  if (group == N::STICK_GROUP)
  {
    if (control == ControllerEmu::ReshapableInput::X_INPUT_OVERRIDE)
      return ControlState(std::clamp(in.stick_x, -1.0f, 1.0f));
    if (control == ControllerEmu::ReshapableInput::Y_INPUT_OVERRIDE)
      return ControlState(std::clamp(in.stick_y, -1.0f, 1.0f));
    return std::nullopt;
  }
  return std::nullopt;
}

WiimoteEmu::Wiimote* EmulatedWiimote(int index)
{
  return static_cast<WiimoteEmu::Wiimote*>(Wiimote::GetConfig()->GetController(index));
}

void InstallOverrides(int index)
{
  if (s_wiimote_input[index].overrides)
    return;
  s_wiimote_input[index].overrides = true;
  s_wiimote_input[index].in.ir_visible = 1;  // (no input yet: no buttons, the pointer centred)
  auto* wiimote = EmulatedWiimote(index);
  wiimote->SetInputOverrideFunction(
      [index](std::string_view group, std::string_view control,
              ControlState) { return WiimoteOverride(index, group, control); });
  auto* attachments = static_cast<ControllerEmu::Attachments*>(
      wiimote->GetWiimoteGroup(WiimoteEmu::WiimoteGroup::Attachments));
  attachments->GetAttachmentList()[WiimoteEmu::ExtensionNumber::NUNCHUK]->SetInputOverrideFunction(
      [index](std::string_view group, std::string_view control,
              ControlState) { return NunchukOverride(index, group, control); });
}

void SelectExtension(int index, int extension)
{
  auto* attachments = static_cast<ControllerEmu::Attachments*>(
      EmulatedWiimote(index)->GetWiimoteGroup(WiimoteEmu::WiimoteGroup::Attachments));
  attachments->SetSelectedAttachment(extension == WV_EXT_NUNCHUK ?
                                         WiimoteEmu::ExtensionNumber::NUNCHUK :
                                         WiimoteEmu::ExtensionNumber::NONE);
}

void ScheduleBtUpdate(Core::System& system, s64 cycles_late)
{
  system.GetCoreTiming().ScheduleEvent(s_bt_period - cycles_late, s_bt_update_event);
}

void ShutdownBluetooth(Core::System& system)
{
  if (!s_bt_initialized)
    return;
  Trace("bluetooth shutdown");
  system.GetCoreTiming().RemoveAllEvents(s_bt_update_event);
  system.SetIOS(nullptr);
  Wiimote::ShutdownEmulatedOnly();
  for (auto& w : s_wiimote_input)
    w = {};
  s_bt_initialized = false;
  s_bt_open = false;
}

// ---- audio
// Dolphin's names for the sound back ends ("Null" is ours for its "No Audio Output")
std::string SoundBackendName(const std::string& name)
{
  if (name.empty())
    return AudioCommon::GetDefaultSoundBackend();
  if (name == "Null" || name == "null" || name == "None" || name == "none")
    return BACKEND_NULLSOUND;
  if (name == "WASAPI" || name == "wasapi")
    return BACKEND_WASAPI;
  return name;
}

// SystemTimers' AudioDMACallback period: 32 bytes of 16-bit stereo at the DMA rate (AIDFR)
s64 AudioDMAPeriod(Core::System& system)
{
  return static_cast<s64>(static_cast<u64>(system.GetSystemTimers().GetTicksPerSecond()) *
                          system.GetAudioInterface().GetAIDSampleRateDivisor() /
                          (Mixer::FIXED_SAMPLE_RATE_DIVIDEND * 4 / 32));
}

// SystemTimers' DSPCallback: the DSP's slice (HLE: its uCode's Update), every DSP_UpdateRate ticks
void DSPEvent(Core::System& system, u64, s64 cycles_late)
{
  auto& dsp = system.GetDSP();
  const s64 rate = dsp.GetDSPEmulator()->DSP_UpdateRate();
  dsp.UpdateDSPSlice(static_cast<int>(rate - cycles_late));
  system.GetCoreTiming().ScheduleEvent(rate - cycles_late, s_dsp_event);
}

// SystemTimers' AudioDMACallback: 32 bytes from the audio DMA to the mixer (silence when disabled)
void AudioDMAEvent(Core::System& system, u64, s64 cycles_late)
{
  constexpr u32 AUDIO_DMA_CONTROL_LEN = 0x0C005036;
  if (system.GetMemory().GetMMIOMapping()->Read<u16>(system, AUDIO_DMA_CONTROL_LEN) & 0x8000)
    s_audio_stats.audio_dma_blocks++;
  system.GetDSP().UpdateAudioDMA();
  system.GetCoreTiming().ScheduleEvent(AudioDMAPeriod(system) - cycles_late, s_audio_dma_event);
}

// The mail counts, from the register accesses (32-bit accesses are the two halves, high first)
void CountDSPWrite(u32 phys, u32 v, int size)
{
  if (phys == 0x0C005000 && size == 2)
  {
    s_mail_to_dsp_high = static_cast<u16>(v);
    return;
  }
  u32 mail;
  if (phys == 0x0C005002 && size == 2)
    mail = (static_cast<u32>(s_mail_to_dsp_high) << 16) | (v & 0xFFFF);
  else if (phys == 0x0C005000 && size == 4)
    mail = v;
  else
    return;
  s_audio_stats.mails_to_dsp++;
  s_audio_stats.last_mail_to_dsp = mail;
  if ((mail >> 16) == 0xBABE)
    s_audio_stats.ax_command_lists++;
}

void CountDSPRead(u32 phys, u32 v, int size)
{
  if (phys == 0x0C005004 && size == 2)
  {
    s_mail_from_dsp_new = (v & 0x8000) != 0;
    if (s_mail_from_dsp_new)
      s_audio_stats.last_mail_from_dsp = (v & 0xFFFF) << 16;
    return;
  }
  if (phys == 0x0C005006 && size == 2 && s_mail_from_dsp_new)
  {
    s_mail_from_dsp_new = false;
    s_audio_stats.mails_from_dsp++;
    s_audio_stats.last_mail_from_dsp |= v & 0xFFFF;
    return;
  }
  if (phys == 0x0C005004 && size == 4 && (v & 0x80000000))
  {
    s_mail_from_dsp_new = false;
    s_audio_stats.mails_from_dsp++;
    s_audio_stats.last_mail_from_dsp = v;
  }
}

void ShutdownAudio(Core::System& system)
{
  if (!s_audio_initialized)
    return;
  Trace("audio shutdown");
  system.GetCoreTiming().RemoveAllEvents(s_dsp_event);
  system.GetCoreTiming().RemoveAllEvents(s_audio_dma_event);
  system.GetDSP().Shutdown();
  system.GetAudioInterface().Shutdown();
  AudioCommon::ShutdownSoundStream(system);
  s_audio_initialized = false;
  s_audio_stats = {};
  s_host_causes = 0;
}

void ShutdownAll(Core::System& system)
{
  Trace("shutdown");
  if (s_video_initialized)
  {
    if (s_dual)
    {
      // (as Core::EmuThread ends: the loop is told to stop, then the thread shuts the back end down)
      system.GetFifo().ExitGpuLoop();
      if (s_video_thread.joinable())
        s_video_thread.join();
      Trace("video thread joined");
    }
    else
    {
      g_video_backend->Shutdown();
    }
    s_video_initialized = false;
  }
  s_present_hook.reset();
  ShutdownBluetooth(system);
  ShutdownAudio(system);
  system.GetProcessorInterface().SetExternalInterruptHook(nullptr);
  if (system.GetMemory().IsInitialized())
    system.GetMemory().Shutdown();
  system.GetCoreTiming().Shutdown();
  g_Config.Shutdown();
  SConfig::Shutdown();
  Common::Log::LogManager::Shutdown();
  Config::Shutdown();
  Common::RegisterMsgAlertHandler(nullptr);
  s_initialized = false;
  Trace("shutdown done");
}
}  // namespace

extern "C" {

WV_API int wv_init(const WvConfig* cfg)
{
  // (a host built before ios_reply passes the shorter struct: accepted, without Bluetooth)
  if (cfg == nullptr || cfg->struct_size < offsetof(WvConfig, ios_reply) || cfg->mem1 == nullptr ||
      cfg->mem2 == nullptr || cfg->user_dir == nullptr || cfg->user_dir[0] == '\0')
  {
    if (cfg != nullptr && cfg->fatal)
      cfg->fatal("wv_init: bad arguments (struct_size, mem1, mem2 and user_dir are required)");
    return -1;
  }
  if (s_initialized)
  {
    if (cfg->fatal)
      cfg->fatal("wv_init: already initialised");
    return -2;
  }
  s_cfg = {};
  std::memcpy(&s_cfg, cfg, std::min<size_t>(cfg->struct_size, sizeof(WvConfig)));
  s_cfg.struct_size = sizeof(WvConfig);
  s_audio_backend = s_cfg.audio_backend ? s_cfg.audio_backend : "";
  s_cfg.audio_backend = nullptr;
  s_present_count = 0;
  s_initialized = true;

  Common::RegisterMsgAlertHandler(AlertToHost);
  Trace("alert handler");
  // This thread runs the CPU side and, single core, the GPU: state changes assert both.
  {
    const char* dual = std::getenv("LARECOMP_GX_THREAD");
    s_dual = dual != nullptr && dual[0] != '\0' && dual[0] != '0';
    if (const char* xt = std::getenv("LARECOMP_XFB_TRACE"); xt != nullptr && xt[0] == '1')
      g_wv_xfb_trace.store(true, std::memory_order_relaxed);
  }
  Core::DeclareAsCPUThread();
  if (!s_dual)
    Core::DeclareAsGPUThread();

  // Directories: the user directory is the caller's own folder, never the user's Dolphin folder.
  // (the Sys directory first: the executable is the runtime's, not beside Dolphin's Sys)
  File::SetHostSysDirectory(cfg->sys_dir && cfg->sys_dir[0] ? std::string(cfg->sys_dir) :
                                                              DllDirectory() + DIR_SEP "Sys");
  std::string user_dir = cfg->user_dir;
  File::CreateFullPath(user_dir + DIR_SEP);
  File::SetUserPath(D_USER_IDX, user_dir);
  CreateUserDirectories();
  Trace("directories");

  Config::Init();
  // The base layer: Dolphin.ini and GFX.ini in <user_dir>/Config (absent: defaults). The video
  // settings can be tuned there. Without a base layer Config::SetBaseOrCurrent crashes.
  Config::AddLayer(ConfigLoaders::GenerateBaseConfigLoader());
  Trace("config");
  SetUpLogging();
  Trace("logging");
  SConfig::Init();
  g_Config.Init();
  Trace("sconfig");

  // Single core: the GPU runs from CoreTiming events on this thread (Fifo::RunGpuOnCpu).
  // Dual core (LARECOMP_GX_THREAD=1): the GPU runs on the video thread (Fifo::RunGpuLoop).
  Config::SetCurrent(Config::MAIN_CPU_THREAD, s_dual);
  Config::SetCurrent(Config::MAIN_SYNC_GPU, false);
  Config::SetCurrent(Config::MAIN_MMU, false);
  // The runtime paces itself: Dolphin never sleeps to hold real time (presentation included).
  Config::SetCurrent(Config::MAIN_EMULATION_SPEED, 0.0f);
  Config::SetCurrent(Config::MAIN_GFX_BACKEND,
                     std::string(cfg->backend && cfg->backend[0] ? cfg->backend : "Null"));
  Config::SetCurrent(Config::GFX_ADAPTER, cfg->adapter);

  auto& system = Core::System::GetInstance();
  system.SetIsWii(true);
  system.Initialize();  // (reads MAIN_CPU_THREAD and MAIN_MMU)
  Trace("system");

  // The parts of HW::Init the video side needs, in its order.
  system.GetCoreTiming().Init();
  Trace("coretiming");
  system.GetSystemTimers().PreInit();  // (the Wii CPU clock, 729 MHz)
  Trace("systemtimers");
  system.GetVideoInterface().Init();
  Trace("vi");
  system.GetProcessorInterface().Init();
  Trace("pi");
  // (PI::Init sets the reset-switch and VI causes, as at power-on; the runtime owns those)
  system.GetProcessorInterface().m_interrupt_cause = 0;
  system.GetProcessorInterface().SetExternalInterruptHook(InterruptToHost);
  system.GetMemory().InitExternal(static_cast<u8*>(cfg->mem1), static_cast<u8*>(cfg->mem2));
  Trace("memory");
  system.GetGPFifo().Init();
  Trace("gpfifo");

  // The video back end (it initialises the command processor, the FIFO and the pixel engine).
  WindowSystemInfo wsi;
  if (cfg->hwnd != nullptr)
    wsi = WindowSystemInfo(WindowSystemType::Windows, nullptr, cfg->hwnd, cfg->hwnd);
  VideoBackendBase::PopulateBackendInfo(wsi);
  Trace("backend info");
  // The adapter by name (s_cfg: zero when the host's struct ends before the field): its index in the
  // list the back end just made, then the back end's information again for that adapter.
  if (s_cfg.adapter_name != nullptr && s_cfg.adapter_name[0] != '\0')
  {
    const auto lower = [](std::string s) {
      std::transform(s.begin(), s.end(), s.begin(),
                     [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
      return s;
    };
    const std::string want = lower(s_cfg.adapter_name);
    const std::vector<std::string>& list = g_backend_info.Adapters;
    int found = -1;
    for (size_t i = 0; i < list.size() && found < 0; i++)
    {
      if (lower(list[i]).find(want) != std::string::npos)
        found = static_cast<int>(i);
    }
    if (found < 0)
    {
      Fatal(fmt::format("wv_init: no adapter of the '{}' back end matches '{}' (adapters: {})",
                        g_video_backend->GetConfigName(), s_cfg.adapter_name,
                        list.empty() ? std::string("none") : fmt::format("{}", fmt::join(list, "; "))));
      ShutdownAll(system);
      return -4;
    }
    Config::SetCurrent(Config::GFX_ADAPTER, found);
    VideoBackendBase::PopulateBackendInfo(wsi);
    INFO_LOG_FMT(VIDEO, "WiiVideo: adapter {} ({}) for '{}'", found, list[found],
                 s_cfg.adapter_name);
  }
  s_cfg.adapter_name = nullptr;  // (the host's string: not kept)
  g_video_backend->PrepareWindow(wsi);
  Trace("prepare window");
  AsyncRequests::GetInstance()->SetPassthrough(!s_dual);
  bool video_ok = false;
  if (s_dual)
  {
    // As Core::EmuThread in dual core: the thread that initialises the back end is the one that runs
    // the GPU loop and shuts the back end down. The CPU thread's requests (XFB output, EFB access)
    // reach it as AsyncRequests events; its interrupts reach the CPU thread as CoreTiming events.
    std::promise<bool> ready;
    std::future<bool> ready_future = ready.get_future();
    s_video_thread = std::thread([&system, wsi, &ready]() mutable {
      Common::SetCurrentThreadName("WiiVideo GPU");
      Core::DeclareAsGPUThread();
      const bool ok = g_video_backend->Initialize(wsi);
      ready.set_value(ok);
      if (!ok)
        return;
      system.GetFifo().RunGpuLoop();
      g_video_backend->Shutdown();
    });
    video_ok = ready_future.get();
    if (!video_ok && s_video_thread.joinable())
      s_video_thread.join();
  }
  else
  {
    video_ok = g_video_backend->Initialize(wsi);
  }
  if (!video_ok)
  {
    Fatal(fmt::format("wv_init: the video back end '{}' failed to initialise",
                      g_video_backend->GetConfigName()));
    ShutdownAll(system);
    return -3;
  }
  s_video_initialized = true;
  Trace("video back end");
  // (the GPU-sync event: CoreTiming then runs the GPU)
  system.GetFifo().Prepare();
  Trace("fifo prepare");
  if (s_dual)
  {
    // The loop sleeps after this long without work (LARECOMP_GX_THREAD_SPIN_US; default 300;
    // 0: Dolphin's busy loop, a whole core).
    int spin_us = 300;
    if (const char* spin = std::getenv("LARECOMP_GX_THREAD_SPIN_US"); spin != nullptr && spin[0] != '\0')
      spin_us = std::atoi(spin);
    g_wv_gpu_idle_sleep_us.store(spin_us < 0 ? 0 : spin_us, std::memory_order_relaxed);
    // The FIFO reset (GXAbortFrame) waits for this thread (WII-15); LARECOMP_GX_THREAD_RESET_SYNC=0
    // is Dolphin's way. LARECOMP_GX_THREAD_TEST_STALL_MS=<n> (with ..._EVERY_S, default 60) stalls
    // the loop in the middle of a pass, to make a game's frame watchdog fire on demand.
    if (const char* v = std::getenv("LARECOMP_GX_THREAD_RESET_SYNC"); v != nullptr && v[0] == '0')
      g_wv_fifo_reset_sync.store(false, std::memory_order_relaxed);
    if (const char* v = std::getenv("LARECOMP_GX_THREAD_TEST_STALL_MS"); v != nullptr && v[0] != '\0')
    {
      g_wv_test_stall_ms.store(std::max(0, std::atoi(v)), std::memory_order_relaxed);
      if (const char* e = std::getenv("LARECOMP_GX_THREAD_TEST_STALL_EVERY_S");
          e != nullptr && e[0] != '\0')
        g_wv_test_stall_every_s.store(std::max(1, std::atoi(e)), std::memory_order_relaxed);
      NOTICE_LOG_FMT(VIDEO, "WiiVideo: TEST: the GPU thread stalls {} ms every {} s "
                            "(LARECOMP_GX_THREAD_TEST_STALL_MS)",
                     g_wv_test_stall_ms.load(), g_wv_test_stall_every_s.load());
    }
    if (!g_wv_fifo_reset_sync.load())
      NOTICE_LOG_FMT(VIDEO, "WiiVideo: the FIFO reset does not wait for the GPU thread "
                            "(LARECOMP_GX_THREAD_RESET_SYNC=0)");
    system.GetFifo().EmulatorState(true);  // (the loop does nothing while "paused")
    NOTICE_LOG_FMT(VIDEO, "WiiVideo: the GPU runs on its own thread (LARECOMP_GX_THREAD); it sleeps "
                          "after {} us without work", spin_us);
  }

  s_present_hook = system.GetVideoEvents().after_present_event.Register(
      [](const PresentInfo&) { s_present_count.fetch_add(1, std::memory_order_relaxed); });

  INFO_LOG_FMT(VIDEO, "WiiVideo initialised: back end {}, {}", g_video_backend->GetConfigName(),
               wv_version());
  return 0;
}

WV_API int wv_adapters(char* names, int size, int* in_use)
{
  if (!s_initialized)
    return -1;
  const std::vector<std::string>& list = g_backend_info.Adapters;
  if (names != nullptr && size > 0)
  {
    std::string all;
    for (const std::string& name : list)
      all += name + "\n";
    const size_t n = std::min(all.size(), static_cast<size_t>(size - 1));
    std::memcpy(names, all.data(), n);
    names[n] = '\0';
  }
  if (in_use != nullptr)
    *in_use = Config::Get(Config::GFX_ADAPTER);
  return static_cast<int>(list.size());
}

WV_API int wv_hdr_output(void)
{
  if (!s_initialized || g_gfx == nullptr)
    return -1;
  const SurfaceInfo info = g_gfx->GetSurfaceInfo();
  if (info.width == 0)
    return -1;
  return info.format == AbstractTextureFormat::RGBA16F ? 1 : 0;
}

// The host's overlay: VKGfx::PresentBackbuffer calls g_wv_overlay_hook inside the swap chain's render pass.
extern "C++"
{
namespace Vulkan
{
extern void (*g_wv_overlay_hook)(VkCommandBuffer cmd, VkRenderPass pass, VkFormat format, u32 width,
                                 u32 height);
}
}
static WvOverlayFn s_overlay_fn;
static void* s_overlay_user;
static void OverlayQueueIdle()
{
  if (Vulkan::g_command_buffer_mgr)
    Vulkan::g_command_buffer_mgr->WaitForWorkerThreadIdle();
}
static void OverlayHook(VkCommandBuffer cmd, VkRenderPass pass, VkFormat format, u32 width, u32 height)
{
  const WvOverlayFn fn = s_overlay_fn;
  if (fn == nullptr || Vulkan::g_vulkan_context == nullptr)
    return;
  WvOverlayInfo info = {};
  info.struct_size = sizeof(info);
  info.queue_family = Vulkan::g_vulkan_context->GetGraphicsQueueFamilyIndex();
  info.instance = Vulkan::g_vulkan_context->GetVulkanInstance();
  info.physical_device = Vulkan::g_vulkan_context->GetPhysicalDevice();
  info.device = Vulkan::g_vulkan_context->GetDevice();
  info.queue = Vulkan::g_vulkan_context->GetGraphicsQueue();
  info.render_pass = (void*)pass;
  info.command_buffer = cmd;
  info.format = static_cast<int32_t>(format);
  info.width = width;
  info.height = height;
  info.image_count = 3;
  info.queue_idle = OverlayQueueIdle;
  fn(&info, s_overlay_user);
}
WV_API void wv_set_overlay(WvOverlayFn fn, void* user)
{
  s_overlay_user = user;
  s_overlay_fn = fn;
  Vulkan::g_wv_overlay_hook = fn != nullptr ? OverlayHook : nullptr;
}

extern "C++"
{
namespace VideoCommon
{
extern std::atomic<u64> g_wv_pipelines_built;
extern std::atomic<u64> g_wv_pipeline_stall_us;
bool WvShaderWorkPending();
}  // namespace VideoCommon
}
WV_API int wv_shader_status(WvShaderStatus* out)
{
  if (!s_initialized || out == nullptr || out->struct_size < sizeof(WvShaderStatus))
    return -1;
  out->built = VideoCommon::g_wv_pipelines_built.load();
  out->stall_us = VideoCommon::g_wv_pipeline_stall_us.load();
  out->pending = VideoCommon::WvShaderWorkPending() ? 1 : 0;
  return 0;
}

WV_API void wv_bind_cpu_thread(void)
{
  Core::DeclareAsCPUThread();
  if (!s_dual)
    Core::DeclareAsGPUThread();
}

WV_API void wv_shutdown(void)
{
  if (!s_initialized)
    return;
  ShutdownAll(Core::System::GetInstance());
}

WV_API uint32_t wv_mmio_read(uint32_t phys, int size)
{
  if (!s_initialized)
    return 0;
  phys &= 0x0FFFFFFF;
  auto& system = Core::System::GetInstance();
  if (!MMIO::IsMMIOAddress(phys, true))
    return 0;
  MMIO::Mapping* mmio = system.GetMemory().GetMMIOMapping();
  u32 v;
  switch (size)
  {
  case 1:
    v = mmio->Read<u8>(system, phys);
    break;
  case 2:
    v = mmio->Read<u16>(system, phys);
    break;
  case 4:
    v = mmio->Read<u32>(system, phys);
    break;
  default:
    return 0;
  }
  if (s_audio_initialized && (phys & 0xFFFFF000) == 0x0C005000)
    CountDSPRead(phys, v, size);
  return v;
}

WV_API void wv_mmio_write(uint32_t phys, uint32_t v, int size)
{
  if (!s_initialized)
    return;
  phys &= 0x0FFFFFFF;
  if ((phys & ~0x1Fu) == GPFifo::GATHER_PIPE_PHYSICAL_ADDRESS)
  {
    wv_wgp_write(v, size);
    return;
  }
  auto& system = Core::System::GetInstance();
  if (!MMIO::IsMMIOAddress(phys, true))
    return;
  if (s_audio_initialized && (phys & 0xFFFFF000) == 0x0C005000)
    CountDSPWrite(phys, v, size);
  MMIO::Mapping* mmio = system.GetMemory().GetMMIOMapping();
  switch (size)
  {
  case 1:
    mmio->Write<u8>(system, phys, static_cast<u8>(v));
    break;
  case 2:
    mmio->Write<u16>(system, phys, static_cast<u16>(v));
    break;
  case 4:
    mmio->Write<u32>(system, phys, v);
    break;
  default:
    break;
  }
}

WV_API void wv_wgp_write(uint32_t v, int size)
{
  if (!s_initialized)
    return;
  auto& gpfifo = Core::System::GetInstance().GetGPFifo();
  switch (size)
  {
  case 1:
    gpfifo.Write8(static_cast<u8>(v));
    break;
  case 2:
    gpfifo.Write16(static_cast<u16>(v));
    break;
  case 4:
    gpfifo.Write32(v);
    break;
  default:
    break;
  }
}

WV_API void wv_advance(uint64_t cpu_ticks)
{
  if (!s_initialized)
    return;
  Core::System::GetInstance().GetCoreTiming().AdvanceTo(static_cast<s64>(cpu_ticks));
}

WV_API void wv_output_xfb(uint32_t addr, uint32_t width, uint32_t stride, uint32_t height,
                          uint64_t ticks)
{
  if (!s_initialized || addr == 0)
    return;
  g_video_backend->Video_OutputXFB(addr, width, stride, height, ticks);
}

WV_API uint64_t wv_present_count(void)
{
  return s_present_count.load(std::memory_order_relaxed);
}

WV_API int wv_screenshot(const char* png_path)
{
  if (!s_initialized || png_path == nullptr || !g_frame_dumper)
    return -1;
  g_frame_dumper->SaveScreenshot(png_path);  // written at the next presented frame
  return 0;
}

WV_API int wv_fifo_record(const char* dff_path, int frames)
{
  if (!s_initialized || dff_path == nullptr || frames <= 0)
    return -1;
  auto& recorder = Core::System::GetInstance().GetFifoRecorder();
  if (recorder.IsRecording())
    return -1;
  std::string path = dff_path;
  recorder.StartRecording(frames, [path, &recorder] {
    FifoDataFile* file = recorder.GetRecordedFile();
    if (file == nullptr || !file->Save(path))
      Fatal(fmt::format("wv_fifo_record: failed to write {}", path));
    else
      INFO_LOG_FMT(VIDEO, "WiiVideo: FIFO log written to {}", path);
  });
  return 0;
}

WV_API int wv_bt_init(void)
{
  if (!s_initialized || s_cfg.ios_reply == nullptr)
  {
    Fatal("wv_bt_init: not initialised, or WvConfig.ios_reply missing");
    return -1;
  }
  if (s_bt_initialized)
    return 0;
  auto& system = Core::System::GetInstance();
  if (system.GetIOS() != nullptr)
  {
    Fatal("wv_bt_init: an IOS kernel already exists");
    return -2;
  }
  // the emulated remotes first: the device's WiimoteDevices take their sources at construction
  Wiimote::InitializeEmulatedOnly();
  Trace("wiimotes");
  system.SetIOS(std::make_unique<IOS::HLE::EmulationKernel>(
      system, BT_IOS_TITLE, [](u32 address, s32 result) {
        if (s_cfg.ios_reply)
          s_cfg.ios_reply(address, result);
      }));
  if (!BtDevice())
  {
    Fatal("wv_bt_init: the Bluetooth device was not created");
    system.SetIOS(nullptr);
    Wiimote::ShutdownEmulatedOnly();
    return -2;
  }
  Trace("bluetooth device");
  // Dolphin's IPC_HLE period (SystemTimers: 1500 updates a second of emulated time)
  s_bt_period = static_cast<s64>(system.GetSystemTimers().GetTicksPerSecond() / 1500);
  s_bt_update_event = system.GetCoreTiming().RegisterEvent(
      "WiiVideoBluetoothUpdate", [](Core::System& system_, u64, s64 cycles_late) {
        if (s_bt_open)
        {
          if (auto bt = BtDevice())
            bt->Update();
        }
        ScheduleBtUpdate(system_, cycles_late);
      });
  ScheduleBtUpdate(system, 0);
  s_bt_initialized = true;
  INFO_LOG_FMT(IOS_WIIMOTE, "WiiVideo: emulated Bluetooth ready ({})", BT_DEVICE);
  return 0;
}

WV_API int wv_bt_dinf(void* out, uint32_t size)
{
  if (!s_bt_initialized || out == nullptr)
    return -1;
  SysConf sysconf{Core::System::GetInstance().GetIOS()->GetFS()};
  const SysConf::Entry* entry = sysconf.GetEntry("BT.DINF");
  if (entry == nullptr || entry->bytes.size() > size)
    return -1;
  std::memcpy(out, entry->bytes.data(), entry->bytes.size());
  return static_cast<int>(entry->bytes.size());
}

WV_API int wv_bt_open(void)
{
  if (!s_bt_initialized && wv_bt_init() != 0)
    return -1;
  // (Device::Open only marks the device active: the update event runs it while open)
  s_bt_open = true;
  return 0;
}

WV_API int wv_bt_close(void)
{
  if (!s_bt_initialized)
    return -1;
  if (auto bt = BtDevice())
    bt->Close(0);  // (BTEmu's Close: the endpoints and the scan state cleared)
  s_bt_open = false;
  return 0;
}

WV_API int32_t wv_bt_ioctlv(uint32_t request_address)
{
  if (!s_bt_initialized)
    return -4;  // (IPC_EINVAL)
  auto bt = BtDevice();
  auto& system = Core::System::GetInstance();
  const IOS::HLE::IOCtlVRequest request{system, request_address & 0x1FFFFFFF};
  const std::optional<IOS::HLE::IPCReply> reply = bt->IOCtlV(request);
  if (!reply)
    return WV_BT_PENDING;
  return reply->return_value;
}

WV_API void wv_bt_update(void)
{
  if (!s_bt_initialized || !s_bt_open)
    return;
  if (auto bt = BtDevice())
    bt->Update();
}

WV_API void wv_gpio_out(uint32_t flags)
{
  if (!s_initialized)
    return;
  Core::System::GetInstance().GetWiiIPC().SetGPIOOutFlagsExternal(flags);
}

WV_API int wv_wiimote_connect(int index, int connected)
{
  if (!s_bt_initialized || index < 0 || index >= 4)
    return -1;
  auto bt = BtDevice();
  if (!bt)
    return -1;
  InstallOverrides(index);
  if (connected)
  {
    if (!s_wiimote_input[index].set)
      SelectExtension(index, WV_EXT_NUNCHUK);
    if (WiimoteCommon::GetHIDWiimoteSource(index) == nullptr)
    {
      // (as WiimoteDevice's constructor does for a source it is given)
      EmulatedWiimote(index)->SetWiimoteDeviceIndex(static_cast<u8>(index));
      Wiimote::SetSourceExternal(index, WiimoteSource::Emulated);  // (SetSource: Activate(true))
    }
    else
    {
      bt->AccessWiimoteByIndex(index)->Activate(true);
    }
  }
  else
  {
    bt->AccessWiimoteByIndex(index)->Activate(false);
  }
  return 0;
}

WV_API void wv_wiimote_input(int index, const WvWiimoteInput* in)
{
  if (!s_bt_initialized || index < 0 || index >= 4)
    return;
  InstallOverrides(index);
  WiimoteInputState& st = s_wiimote_input[index];
  const int old_extension = st.set ? st.in.extension : -1;
  st.in = {};
  st.in.ir_visible = 1;
  if (in != nullptr)
    std::memcpy(&st.in, in, std::min<size_t>(in->struct_size, sizeof(WvWiimoteInput)));
  st.in.struct_size = sizeof(WvWiimoteInput);
  st.set = true;
  if (st.in.extension != old_extension)
    SelectExtension(index, st.in.extension);
}

WV_API int wv_audio_init(void)
{
  if (!s_initialized)
  {
    Fatal("wv_audio_init: not initialised");
    return -1;
  }
  if (s_audio_initialized)
    return 0;
  auto& system = Core::System::GetInstance();
  const std::string backend = SoundBackendName(s_audio_backend);
  const std::vector<std::string> available = AudioCommon::GetSoundBackends();
  if (std::find(available.begin(), available.end(), backend) == available.end())
  {
    Fatal(fmt::format("wv_audio_init: the sound back end '{}' is not available in this build ({})",
                      backend, fmt::join(available, ", ")));
    return -2;
  }
  Config::SetCurrent(Config::MAIN_AUDIO_BACKEND, backend);
  Config::SetCurrent(Config::MAIN_DSP_HLE, true);
  // (WvConfig.dump_audio: Dolphin's own dump, started by PostInitSoundStream and completed by
  // ShutdownSoundStream; a shorter host struct leaves it 0)
  Config::SetCurrent(Config::MAIN_DUMP_AUDIO, s_cfg.dump_audio != 0);

  // Core::EmuThread's order: the sound stream, then (HW::Init) the AI and the DSP, then the DSP
  // emulator's Initialize, then PostInitSoundStream (after the AI set the mixer's input rates)
  AudioCommon::InitSoundStream(system);
  Trace("sound stream");
  system.GetAudioInterface().Init();
  Trace("audio interface");
  system.GetDSP().Init(true);
  if (!system.GetDSP().GetDSPEmulator()->Initialize(true, false))
  {
    Fatal("wv_audio_init: the DSP (HLE) failed to initialise");
    system.GetDSP().Shutdown();
    AudioCommon::ShutdownSoundStream(system);
    return -3;
  }
  Trace("dsp");
  AudioCommon::PostInitSoundStream(system);
  system.GetMemory().RegisterMMIOAudio();

  // The two SystemTimers events the DSP and the audio need (SystemTimers::Init is not run here)
  auto& core_timing = system.GetCoreTiming();
  if (s_dsp_event == nullptr)
  {
    s_dsp_event = core_timing.RegisterEvent("WiiVideoDSP", DSPEvent);
    s_audio_dma_event = core_timing.RegisterEvent("WiiVideoAudioDMA", AudioDMAEvent);
  }
  core_timing.ScheduleEvent(0, s_dsp_event);
  core_timing.ScheduleEvent(AudioDMAPeriod(system), s_audio_dma_event);

  s_audio_stats = {};
  s_sound_backend = backend;
  s_audio_initialized = true;
  INFO_LOG_FMT(AUDIO, "WiiVideo: DSP (HLE) and audio interface ready, sound back end {}", backend);
  return 0;
}

WV_API int wv_audio_stats(WvAudioStats* out)
{
  if (out == nullptr || !s_audio_initialized)
    return -1;
  WvAudioStats st = s_audio_stats;
  st.struct_size = sizeof(WvAudioStats);
  auto* dsp = Core::System::GetInstance().GetDSP().GetDSPEmulator();
  st.ucode_crc = dsp ? static_cast<DSP::HLE::DSPHLE*>(dsp)->GetUCodeCRC() : 0;
  st.sound_backend = s_sound_backend.c_str();
  const u32 n = std::min<u32>(out->struct_size, sizeof(WvAudioStats));
  std::memcpy(out, &st, n);
  out->struct_size = n;
  return 0;
}

WV_API int wv_debug_state(char* out, int size)
{
  if (!s_initialized || !s_video_initialized || out == nullptr || size <= 0)
    return 0;
  auto& system = Core::System::GetInstance();
  auto& cp = system.GetCommandProcessor();
  auto& f = cp.GetFifo();
  const auto r = std::memory_order_relaxed;
  const std::string text = fmt::format(
      "cp: base {:08x} end {:08x} write {:08x} read {:08x} distance {} hi {} lo {} breakpoint {:08x}\n"
      "cp: control {:04x} read-enable {} link {} bp-enable {} | ints enabled: bp {} overflow {} "
      "underflow {} | flags: bp {} hi {} lo {}\n"
      "cp: interrupt line {} (Dolphin's PI cause {:08x}, causes given to the host {:08x}), the GPU "
      "loop waits for the CPU thread: {}; GPU thread: {}\n"
      "cp: FIFO resets that waited for the GPU thread (GXAbortFrame) {}; test stalls {}\n",
      f.CPBase.load(r), f.CPEnd.load(r), f.CPWritePointer.load(r), f.CPReadPointer.load(r),
      f.CPReadWriteDistance.load(r), f.CPHiWatermark, f.CPLoWatermark,
      f.CPBreakpoint.load(r), cp.ControlRegisterHex(), f.bFF_GPReadEnable.load(r),
      f.bFF_GPLinkEnable.load(r), f.bFF_BPEnable.load(r), f.bFF_BPInt.load(r),
      f.bFF_HiWatermarkInt.load(r), f.bFF_LoWatermarkInt.load(r), f.bFF_Breakpoint.load(r),
      f.bFF_HiWatermark.load(r), f.bFF_LoWatermark.load(r), cp.IsInterruptSet() ? 1 : 0,
      system.GetProcessorInterface().m_interrupt_cause, s_host_causes,
      cp.IsInterruptWaiting() ? "yes" : "no", s_dual ? "its own" : "the caller's",
      g_wv_fifo_resets.load(r), g_wv_test_stalls.load(r));
  const int n = std::min(static_cast<int>(text.size()), size - 1);
  std::memcpy(out, text.data(), n);
  out[n] = '\0';
  return n;
}

WV_API const char* wv_version(void)
{
  if (s_version.empty())
    s_version = fmt::format("{} ({})", Common::GetScmDescStr(), Common::GetScmRevGitStr());
  return s_version.c_str();
}

}  // extern "C"
