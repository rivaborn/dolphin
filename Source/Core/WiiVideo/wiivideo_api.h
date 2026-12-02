/* Copyright 2026 Dolphin Emulator Project
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * wiivideo_api.h: the C interface of WiiVideo.dll, Dolphin's video core (CP, PE, the GPU FIFO, the
 * video back ends) built as a library for wiirecomp, a static recompiler of Wii games (coding_workflow
 * KB wii-decompile-and-port/14, milestone M6). A recompiled game's runtime owns the CPU, memory and
 * the other hardware; it hands this library its MEM1/MEM2, forwards the video MMIO and write-gather
 * pipe accesses, advances the clock, and receives the CP/PE interrupts through a callback.
 *
 * Plain C, no C++ types: the runtime copies this header. Every function must be called from the
 * thread that called wv_init (or the one passed through wv_bind_cpu_thread): Dolphin's GPU runs on
 * that thread (single core, the GPU is driven from CoreTiming events inside wv_advance).
 */
#ifndef WIIVIDEO_API_H
#define WIIVIDEO_API_H

#include <stdint.h>

#ifdef _WIN32
#ifdef WIIVIDEO_BUILD
#define WV_API __declspec(dllexport)
#else
#define WV_API __declspec(dllimport)
#endif
#else
#define WV_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Interrupt causes, as in the PI interrupt cause register (0x0C003000) */
#define WV_INT_PE_TOKEN 0x200u
#define WV_INT_PE_FINISH 0x400u
#define WV_INT_CP 0x800u

/* Sizes the host memory must have (Wii retail) */
#define WV_MEM1_SIZE 0x01800000u /* 24 MiB, physical 0x00000000 */
#define WV_MEM2_SIZE 0x04000000u /* 64 MiB, physical 0x10000000 */

/* Log levels (Dolphin's): 1 notice, 2 error, 3 warning, 4 info, 5 debug */
typedef void (*WvSetInterruptFn)(uint32_t cause, int set);
typedef void (*WvLogFn)(int level, const char *text);
typedef void (*WvFatalFn)(const char *text);

typedef struct WvConfig
{
  uint32_t struct_size; /* sizeof(WvConfig) */
  void *mem1;           /* WV_MEM1_SIZE bytes of host memory: guest physical 0x00000000 (big-endian data) */
  void *mem2;           /* WV_MEM2_SIZE bytes: guest physical 0x10000000 */
  void *hwnd;           /* the render window (HWND), or NULL: headless (the Null back end, or Vulkan offscreen) */
  const char *sys_dir;  /* Dolphin's Sys folder; NULL: "Sys" beside WiiVideo.dll */
  const char *user_dir; /* a folder of the caller's own (config, logs, shader cache, dumps); required */
  const char *backend;  /* "Null" or "Vulkan" (any Dolphin back end name); NULL: "Null" */
  int adapter;          /* GPU adapter index for Vulkan (0: the first) */
  int log_level;        /* the highest Dolphin log level forwarded to log (0: warnings, 3) */
  WvSetInterruptFn set_interrupt; /* a WV_INT_* cause raised (set=1) or cleared (set=0); may be NULL */
  WvLogFn log;                    /* Dolphin's log lines; may be NULL */
  WvFatalFn fatal;                /* Dolphin's alerts (panic, assertion; never a message box); may be NULL */
} WvConfig;

/* Initialise. 0 on success; a negative code (and a message through cfg->fatal) on failure:
 * -1 bad arguments, -2 already initialised, -3 the video back end failed. */
WV_API int wv_init(const WvConfig *cfg);
/* Declare the calling thread as Dolphin's CPU and GPU thread (when it is not the one that called wv_init) */
WV_API void wv_bind_cpu_thread(void);
WV_API void wv_shutdown(void);

/* MMIO through Dolphin's mapping: CP 0x0C000000, PE 0x0C001000, VI 0x0C002000, PI 0x0C003000, MI
 * 0x0C004000 (physical; the 0xCC.. effective form is accepted). size is 1, 2 or 4. A write to the
 * write-gather pipe (0x0C008000) goes to wv_wgp_write. Other blocks are not mapped (read 0). */
WV_API uint32_t wv_mmio_read(uint32_t phys, int size);
WV_API void wv_mmio_write(uint32_t phys, uint32_t v, int size);
/* A write to the write-gather pipe (size 1, 2 or 4; v in the low bits, written big-endian) */
WV_API void wv_wgp_write(uint32_t v, int size);
/* Run every event due up to the given CPU tick count (729 MHz on Wii: the time base x 12); the GPU
 * processes the FIFO in these events. The count must not go backwards. */
WV_API void wv_advance(uint64_t cpu_ticks);
/* Present the XFB at physical addr (the VI's field output) */
WV_API void wv_output_xfb(uint32_t addr, uint32_t width, uint32_t stride, uint32_t height, uint64_t ticks);
/* Frames presented so far */
WV_API uint64_t wv_present_count(void);
/* Request a PNG of the next presented frame (written then, asynchronously). 0 if requested. */
WV_API int wv_screenshot(const char *png_path);
/* Record the next `frames` frames of GPU commands to a Dolphin FIFO log (.dff), written when the
 * recording ends. 0 if started; -1 if a recording is already running. */
WV_API int wv_fifo_record(const char *dff_path, int frames);
/* The fork's revision ("<git describe> (<commit>)") */
WV_API const char *wv_version(void);

#ifdef __cplusplus
}
#endif

#endif /* WIIVIDEO_API_H */
