/* Copyright 2026 Dolphin Emulator Project
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * wv_smoke.c: the smoke test of WiiVideo.dll (wiirecomp milestone M6, step 1). Loads the DLL, hands
 * it 24 MiB + 64 MiB of host memory, initialises the Null back end, sets up the CP and PI FIFO
 * registers as GXInit does, pushes GX commands through the write-gather pipe and checks that
 * Dolphin's command processor consumed them: the FIFO drained, BP writes to the PE token registers
 * reached the pixel engine (token register, PE token and finish interrupts through the callback),
 * no alert. Last, an unknown opcode (0x18) must raise exactly one alert: the check above means
 * something.
 *
 * Build (MSVC):  cl /nologo /W3 wv_smoke.c /Fe:wv_smoke.exe
 * Build (clang): clang -O1 -o wv_smoke.exe wv_smoke.c
 * Run:           wv_smoke.exe <path\to\WiiVideo.dll> <user dir> [sys dir]
 * Exit code 0 when every check passes.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <windows.h>

#include "../wiivideo_api.h"

typedef int (*PFN_init)(const WvConfig *);
typedef void (*PFN_void)(void);
typedef uint32_t (*PFN_mmio_read)(uint32_t, int);
typedef void (*PFN_mmio_write)(uint32_t, uint32_t, int);
typedef void (*PFN_wgp_write)(uint32_t, int);
typedef void (*PFN_advance)(uint64_t);
typedef uint64_t (*PFN_present_count)(void);
typedef const char *(*PFN_version)(void);

static PFN_mmio_read p_read;
static PFN_mmio_write p_write;
static PFN_wgp_write p_wgp;
static PFN_advance p_advance;

static int s_fatal_count;
static int s_irq_set[0x1000];
static int s_irq_clear[0x1000];
static int s_failures;
static uint64_t s_ticks;

static void on_interrupt(uint32_t cause, int set)
{
  if (cause < 0x1000)
  {
    if (set)
      s_irq_set[cause]++;
    else
      s_irq_clear[cause]++;
  }
}

static void on_log(int level, const char *text)
{
  if (level <= 3) /* notice, error, warning */
    fprintf(stderr, "[dolphin %d] %s", level, text);
}

static void on_fatal(const char *text)
{
  s_fatal_count++;
  fprintf(stderr, "[dolphin alert] %s\n", text);
}

static void check(int ok, const char *what, unsigned long long got, unsigned long long want)
{
  printf("%s %-58s got 0x%llx want 0x%llx\n", ok ? "PASS" : "FAIL", what, got, want);
  if (!ok)
    s_failures++;
}

/* CP registers (16-bit) */
#define CP 0x0C000000u
#define CP_CTRL (CP + 0x02)
#define CP_CLEAR (CP + 0x04)
#define CP_BASE_LO (CP + 0x20)
#define CP_BASE_HI (CP + 0x22)
#define CP_END_LO (CP + 0x24)
#define CP_END_HI (CP + 0x26)
#define CP_HIWM_LO (CP + 0x28)
#define CP_HIWM_HI (CP + 0x2A)
#define CP_LOWM_LO (CP + 0x2C)
#define CP_LOWM_HI (CP + 0x2E)
#define CP_DIST_LO (CP + 0x30)
#define CP_DIST_HI (CP + 0x32)
#define CP_WP_LO (CP + 0x34)
#define CP_WP_HI (CP + 0x36)
#define CP_RP_LO (CP + 0x38)
#define CP_RP_HI (CP + 0x3A)
/* PE (16-bit) */
#define PE_CTRL 0x0C00100Au
#define PE_TOKEN 0x0C00100Eu
/* PI (32-bit) */
#define PI_FIFO_BASE 0x0C00300Cu
#define PI_FIFO_END 0x0C003010u
#define PI_FIFO_WPTR 0x0C003014u

static void w16(uint32_t a, uint32_t v)
{
  p_write(a, v & 0xFFFF, 2);
}
static uint32_t r16(uint32_t a)
{
  return p_read(a, 2);
}
static void w32pair(uint32_t lo, uint32_t v) /* a CP 32-bit register as two halves, hi first */
{
  w16(lo + 2, v >> 16);
  w16(lo, v & 0xFFFF);
}
static uint32_t r32pair(uint32_t lo)
{
  return (r16(lo + 2) << 16) | r16(lo);
}

static void bp_write(uint8_t reg, uint32_t value)
{
  p_wgp(0x61, 1);
  p_wgp(((uint32_t)reg << 24) | (value & 0x00FFFFFF), 4);
}

/* Pad the pipe to a 32-byte boundary with GX NOPs (the gather pipe bursts in 32-byte blocks) */
static void pad_nops(int *count)
{
  while (*count % 32)
  {
    p_wgp(0x00, 1);
    (*count)++;
  }
}

static void advance(uint64_t by)
{
  s_ticks += by;
  p_advance(s_ticks);
}

int main(int argc, char **argv)
{
  const char *dll = argc > 1 ? argv[1] : "WiiVideo.dll";
  const char *user_dir = argc > 2 ? argv[2] : "wv_smoke_user";
  const char *sys_dir = argc > 3 ? argv[3] : NULL;
  setvbuf(stdout, NULL, _IONBF, 0);

  HMODULE h = LoadLibraryA(dll);
  if (!h)
  {
    printf("FAIL LoadLibrary(%s): error %lu\n", dll, GetLastError());
    return 2;
  }
#define LOAD(var, type, name)                                                                        \
  type var = (type)(void *)GetProcAddress(h, name);                                                  \
  if (!var)                                                                                          \
  {                                                                                                  \
    printf("FAIL GetProcAddress(%s)\n", name);                                                      \
    return 2;                                                                                        \
  }
  LOAD(p_init, PFN_init, "wv_init")
  LOAD(p_shutdown, PFN_void, "wv_shutdown")
  LOAD(p_bind, PFN_void, "wv_bind_cpu_thread")
  LOAD(p_r, PFN_mmio_read, "wv_mmio_read")
  LOAD(p_w, PFN_mmio_write, "wv_mmio_write")
  LOAD(p_g, PFN_wgp_write, "wv_wgp_write")
  LOAD(p_a, PFN_advance, "wv_advance")
  LOAD(p_present, PFN_present_count, "wv_present_count")
  LOAD(p_version, PFN_version, "wv_version")
  if (!GetProcAddress(h, "wv_output_xfb") || !GetProcAddress(h, "wv_screenshot") ||
      !GetProcAddress(h, "wv_fifo_record"))
  {
    printf("FAIL an export is missing\n");
    return 2;
  }
  p_read = p_r;
  p_write = p_w;
  p_wgp = p_g;
  p_advance = p_a;
  printf("WiiVideo %s\n", p_version());

  uint8_t *mem1 = (uint8_t *)calloc(1, WV_MEM1_SIZE);
  uint8_t *mem2 = (uint8_t *)calloc(1, WV_MEM2_SIZE);
  if (!mem1 || !mem2)
    return 2;

  WvConfig cfg;
  memset(&cfg, 0, sizeof cfg);
  cfg.struct_size = sizeof cfg;
  cfg.mem1 = mem1;
  cfg.mem2 = mem2;
  cfg.hwnd = NULL;
  cfg.sys_dir = sys_dir;
  cfg.user_dir = user_dir;
  cfg.backend = "Null";
  cfg.adapter = 0;
  cfg.log_level = 3;
  cfg.set_interrupt = on_interrupt;
  cfg.log = on_log;
  cfg.fatal = on_fatal;

  DWORD t0 = GetTickCount();
  int rc = p_init(&cfg);
  printf("wv_init -> %d (%lu ms)\n", rc, (unsigned long)(GetTickCount() - t0));
  if (rc != 0)
    return 1;
  p_bind(); /* (same thread: a no-op, but it must be callable) */
  check(s_fatal_count == 0, "no alert during init", s_fatal_count, 0);

  /* GXInit-like FIFO set-up: a 64 KiB FIFO in MEM1 at physical 0x00200000 */
  const uint32_t base = 0x00200000, size = 0x10000, end = base + size - 4;
  w16(CP_CTRL, 0);   /* reads off, link off */
  w16(CP_CLEAR, 3);  /* clear the watermark interrupts */
  w32pair(CP_BASE_LO, base);
  w32pair(CP_END_LO, end);
  w32pair(CP_HIWM_LO, size - 0x4000);
  w32pair(CP_LOWM_LO, size / 2);
  w32pair(CP_DIST_LO, 0);
  w32pair(CP_WP_LO, base);
  w32pair(CP_RP_LO, base);
  p_write(PI_FIFO_BASE, base, 4);
  p_write(PI_FIFO_END, end, 4);
  p_write(PI_FIFO_WPTR, base, 4);
  w16(CP_CTRL, 0x11); /* GPReadEnable | GPLinkEnable */

  check(r32pair(CP_BASE_LO) == base, "CP FIFO base reads back", r32pair(CP_BASE_LO), base);
  check(r32pair(CP_END_LO) == (end & ~0x1Fu), "CP FIFO end reads back (32-byte aligned)", r32pair(CP_END_LO),
        end & ~0x1Fu);
  check(r32pair(CP_HIWM_LO) == size - 0x4000, "CP high watermark reads back", r32pair(CP_HIWM_LO), size - 0x4000);
  check(r32pair(CP_LOWM_LO) == size / 2, "CP low watermark reads back", r32pair(CP_LOWM_LO), size / 2);
  check(p_read(PI_FIFO_BASE, 4) == base, "PI FIFO base reads back", p_read(PI_FIFO_BASE, 4), base);
  check(r16(CP_CTRL) == 0x11, "CP control reads back", r16(CP_CTRL), 0x11);

  /* 1. GX NOPs and a BP write of the PE token (no interrupt) */
  int n = 0;
  for (int i = 0; i < 4; i++, n++)
    p_wgp(0x00, 1); /* GX NOP */
  bp_write(0x47, 0x1234); /* BPMEM_PE_TOKEN_ID */
  n += 5;
  pad_nops(&n);
  check(p_read(PI_FIFO_WPTR, 4) == base + 32, "PI write pointer advanced by one burst", p_read(PI_FIFO_WPTR, 4),
        base + 32);
  check(memcmp(mem1 + base, "\0\0\0\0\x61\x47\x00\x12\x34", 9) == 0, "the burst landed in MEM1 (big-endian)",
        mem1[base + 4], 0x61);
  advance(100000);
  check(r32pair(CP_DIST_LO) == 0, "CP read/write distance back to 0 (consumed)", r32pair(CP_DIST_LO), 0);
  check(r32pair(CP_RP_LO) == r32pair(CP_WP_LO), "CP read pointer caught up with write pointer", r32pair(CP_RP_LO),
        r32pair(CP_WP_LO));
  check(r16(PE_TOKEN) == 0x1234, "PE token register = 0x1234 (BP write executed)", r16(PE_TOKEN), 0x1234);
  check(s_irq_set[WV_INT_PE_TOKEN] == 0, "no PE token interrupt for a plain token", s_irq_set[WV_INT_PE_TOKEN], 0);

  /* 2. Token with interrupt and draw done (finish), with the PE interrupts enabled */
  w16(PE_CTRL, 0x3); /* token and finish interrupt enable */
  n = 0;
  bp_write(0x48, 0xABCD); /* BPMEM_PE_TOKEN_INT_ID */
  bp_write(0x45, 0x02);   /* BPMEM_SETDRAWDONE */
  n += 10;
  pad_nops(&n);
  advance(100000);
  check(r16(PE_TOKEN) == 0xABCD, "PE token register = 0xABCD", r16(PE_TOKEN), 0xABCD);
  check(s_irq_set[WV_INT_PE_TOKEN] >= 1, "PE token interrupt raised through the callback", s_irq_set[WV_INT_PE_TOKEN],
        1);
  check(s_irq_set[WV_INT_PE_FINISH] >= 1, "PE finish interrupt raised through the callback",
        s_irq_set[WV_INT_PE_FINISH], 1);
  w16(PE_CTRL, 0x3 | 0x4 | 0x8); /* acknowledge both */
  check(s_irq_clear[WV_INT_PE_TOKEN] >= 1, "PE token interrupt cleared on acknowledge", s_irq_clear[WV_INT_PE_TOKEN],
        1);
  check(s_irq_clear[WV_INT_PE_FINISH] >= 1, "PE finish interrupt cleared on acknowledge",
        s_irq_clear[WV_INT_PE_FINISH], 1);
  check(r32pair(CP_DIST_LO) == 0, "CP read/write distance 0 after the second batch", r32pair(CP_DIST_LO), 0);
  check(s_fatal_count == 0, "no alert (no unknown opcode) so far", s_fatal_count, 0);

  /* 3. Negative control: an unknown opcode must raise one alert */
  n = 0;
  p_wgp(0x18, 1);
  n++;
  pad_nops(&n);
  advance(100000);
  check(s_fatal_count == 1, "unknown opcode 0x18 raised one alert (control)", s_fatal_count, 1);

  /* 4. Informational: an XFB output with no EFB copy behind it (the Null back end) */
  {
    typedef void (*PFN_xfb)(uint32_t, uint32_t, uint32_t, uint32_t, uint64_t);
    PFN_xfb p_xfb = (PFN_xfb)(void *)GetProcAddress(h, "wv_output_xfb");
    p_xfb(0x00300000, 640, 640 * 2, 480, s_ticks); /* (stride in bytes: YUYV, 2 per pixel) */
    advance(100000);
    check(s_fatal_count == 1, "no alert from wv_output_xfb", s_fatal_count, 1);
  }
  printf("presents: %llu, ticks: %llu\n", (unsigned long long)p_present(), (unsigned long long)s_ticks);
  t0 = GetTickCount();
  p_shutdown();
  printf("wv_shutdown (%lu ms)\n", (unsigned long)(GetTickCount() - t0));
  free(mem1);
  free(mem2);
  printf("%s: %d failure(s)\n", s_failures ? "FAILED" : "PASSED", s_failures);
  return s_failures ? 1 : 0;
}
