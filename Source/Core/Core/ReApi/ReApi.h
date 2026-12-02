// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <atomic>

#include "Common/CommonTypes.h"

namespace Core
{
class System;
}
namespace PowerPC
{
struct PowerPCState;
}

// Reverse-engineering API: a localhost TCP server with a line protocol (one command per line, one
// JSON reply per line), the same protocol and command names as the RE API in our Eden, Lichii and
// RPCS3 forks, so the clients are shared (coding_workflow knowledge/wii-decompile-and-port/
// 10-dolphin-automation.md). Enabled by the environment variable DOLPHIN_RE_API_PORT; with it unset
// the hooks cost one relaxed atomic load each.
//
// Commands: help, status, modules, threads, backtrace <thread addr>, regs, read <addr> <len>,
// find <start> <end> <hex> [max], coverage start|stop|reset|count|dump <path>,
// ios start|stop|reset|count|dump <path>, probe add <addr> [max]|del <addr>|list|clear|dump <path>,
// pause, resume, framestep, screenshot <path.png>, state save|load <path>,
// input <wiimote|nunchuk|gcpad> <group> <control> <value>|tap [ms]|clear, input clear.
//
// Other variables: DOLPHIN_RE_COVERAGE=1 and DOLPHIN_RE_IOS=1 start recording at boot;
// DOLPHIN_HEARTBEAT=<file> rewrites "<frame> <seconds> <fps>" into the file once a second.
namespace ReApi
{
// Starts the server once per process if DOLPHIN_RE_API_PORT is set (and the heartbeat if
// DOLPHIN_HEARTBEAT is). Called from the emu thread after boot; safe to call on every boot.
void StartIfRequested(Core::System& system);

extern std::atomic_bool coverage_enabled;
extern std::atomic_bool ios_enabled;
extern std::atomic_bool probes_enabled;

// From the JIT block cache when a block is compiled (the first time that code runs): the guest
// address of each of its instructions.
void RecordCode(u32 address);

// From the IPC registers' write handler (on the CPU thread, the moment the PPC hands IOS a
// request): the request's address. Records device, command, ioctl number, caller and back chain.
void RecordIos(Core::System& system, u32 request_address);

// From the breakpoint check for a log-on-hit breakpoint the API owns: records the registers.
// The game runs on (Dolphin checks breakpoints only with debugging enabled: see `probe`).
void ProbeHit(const PowerPC::PowerPCState& ppc_state);
}  // namespace ReApi
