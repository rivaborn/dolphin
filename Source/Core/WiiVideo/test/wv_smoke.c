/* Copyright 2026 Dolphin Emulator Project
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * wv_smoke.c: the smoke test of WiiVideo.dll (wiirecomp milestone M6, step 1). Loads the DLL, hands
 * it 24 MiB + 64 MiB of host memory, initialises the Null back end, sets up the CP and PI FIFO
 * registers as GXInit does, pushes GX commands through the write-gather pipe and checks that
 * Dolphin's command processor consumed them: the FIFO drained, BP writes to the PE token registers
 * reached the pixel engine (token register, PE token and finish interrupts through the callback),
 * no alert. Last, an unknown opcode (0x18) must raise exactly one alert: the check above means
 * something. Then Bluetooth (wv_bt_*): Dolphin's emulated host controller writes its pairing
 * records (BT.DINF), answers an HCI reset through the reply callback (the Command Complete event in
 * the waiting event buffer, then the command itself), and once page scan is enabled the connected
 * emulated Wii Remote pages the console (an HCI Connection Request, from the update run inside
 * wv_advance). Then audio (wv_audio_*): the DSP ROM's boot mail 0x8071FEED after a reset through
 * the DSP registers, its answer to a mail, an ARAM DMA into MEM2, the audio DMA and AI interrupts.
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

/* Bluetooth: the replies the device gives later (WvConfig.ios_reply) */
static uint32_t s_reply_addr[16];
static int32_t s_reply_result[16];
static int s_replies;

static void on_ios_reply(uint32_t request_address, int32_t result)
{
  if (s_replies < 16)
  {
    s_reply_addr[s_replies] = request_address;
    s_reply_result[s_replies] = result;
  }
  s_replies++;
}

static uint8_t *s_mem1;
static void be32(uint32_t a, uint32_t v)
{
  s_mem1[a] = (uint8_t)(v >> 24), s_mem1[a + 1] = (uint8_t)(v >> 16), s_mem1[a + 2] = (uint8_t)(v >> 8),
  s_mem1[a + 3] = (uint8_t)v;
}

/* An IOS ioctlv request block at req (physical, MEM1): command 7, fd 0, the ioctlv number, the
 * vectors {address, size} at vec */
static void ioctlv_request(uint32_t req, uint32_t number, uint32_t in_count, uint32_t io_count, uint32_t vec,
                           const uint32_t *vectors)
{
  memset(s_mem1 + req, 0, 0x40);
  be32(req, 7);
  be32(req + 0x0C, number);
  be32(req + 0x10, in_count);
  be32(req + 0x14, io_count);
  be32(req + 0x18, vec);
  for (uint32_t i = 0; i < 2 * (in_count + io_count); i++)
    be32(vec + 4 * i, vectors[i]);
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
  cfg.ios_reply = on_ios_reply;
  cfg.audio_backend = "Null"; /* (no sound device needed) */
  s_mem1 = mem1;

  DWORD t0 = GetTickCount();
  int rc = p_init(&cfg);
  printf("wv_init -> %d (%lu ms)\n", rc, (unsigned long)(GetTickCount() - t0));
  if (rc != 0)
    return 1;
  p_bind(); /* (same thread: a no-op, but it must be callable) */
  check(s_fatal_count == 0, "no alert during init", s_fatal_count, 0);
  {
    /* the adapter list (the window step): the Null back end has none; the call must be there */
    typedef int (*PFN_adapters)(char *, int, int *);
    PFN_adapters p_adapters = (PFN_adapters)(void *)GetProcAddress(h, "wv_adapters");
    char names[256] = "x";
    int in_use = -1;
    int n = p_adapters ? p_adapters(names, (int)sizeof names, &in_use) : -2;
    check(n == 0 && names[0] == '\0' && in_use == 0, "wv_adapters: none for Null, index 0", (unsigned)n, 0);
  }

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
  /* 5. Bluetooth: the emulated host controller answers an HCI reset (the event through the interrupt
   * endpoint, the command's own completion), both through the reply callback */
  {
    typedef int (*PFN_int)(void);
    typedef int32_t (*PFN_ioctlv)(uint32_t);
    typedef int (*PFN_dinf)(void *, uint32_t);
    typedef int (*PFN_connect)(int, int);
    typedef void (*PFN_input)(int, const WvWiimoteInput *);
    LOAD(p_bt_init, PFN_int, "wv_bt_init")
    LOAD(p_bt_dinf, PFN_dinf, "wv_bt_dinf")
    LOAD(p_bt_open, PFN_int, "wv_bt_open")
    LOAD(p_bt_ioctlv, PFN_ioctlv, "wv_bt_ioctlv")
    LOAD(p_bt_update, PFN_void, "wv_bt_update")
    LOAD(p_wm_connect, PFN_connect, "wv_wiimote_connect")
    LOAD(p_wm_input, PFN_input, "wv_wiimote_input")
    if (!GetProcAddress(h, "wv_bt_close") || !GetProcAddress(h, "wv_gpio_out"))
    {
      printf("FAIL a Bluetooth export is missing\n");
      return 2;
    }
    const int fatal_before = s_fatal_count;
    rc = p_bt_init();
    check(rc == 0, "wv_bt_init", (unsigned)rc, 0);
    static uint8_t dinf[0x1000];
    const int dn = p_bt_dinf(dinf, sizeof dinf);
    check(dn == 0x461, "BT.DINF size", (unsigned)dn, 0x461);
    /* ConfPads: num_registered, then registered[10] {bdaddr[6], name[64]}: remote 1 is
     * 00:00:79:19:02:11 (stored reversed), "Nintendo RVL-CNT-01" */
    check(dn > 0x50 && dinf[1] == 0x00 && dinf[3] == 0x79 && dinf[6] == 0x11 &&
              memcmp(dinf + 7, "Nintendo RVL-CNT-01", 19) == 0,
          "BT.DINF: remote 1's address and name", dinf[6], 0x11);
    check(dinf[0] >= 4, "BT.DINF: remotes registered", dinf[0], 5);
    check(p_bt_open() == 0, "wv_bt_open", 0, 0);

    /* the HCI event buffer: ioctlv 2 (interrupt), endpoint 0x81, length 0x40 */
    const uint32_t intr = 0x00101000, ivec = 0x00101100, iep = 0x00101200, ilen = 0x00101204, ibuf = 0x00101300;
    s_mem1[iep] = 0x81;
    s_mem1[ilen] = 0x00, s_mem1[ilen + 1] = 0x40;
    const uint32_t iv[] = {iep, 1, ilen, 2, ibuf, 0x40};
    ioctlv_request(intr, 2, 2, 1, ivec, iv);
    int32_t r = p_bt_ioctlv(intr);
    check(r == WV_BT_PENDING && s_replies == 0, "HCI event buffer pending (no reply yet)", (uint32_t)r,
          WV_BT_PENDING);

    /* HCI_Reset: ioctlv 0 (control message), request type 0x20, length 3 (little-endian), data 03 0C 00 */
    const uint32_t ctrl = 0x00102000, cvec = 0x00102100, cin = 0x00102200, cdata = 0x00102300;
    memset(s_mem1 + cin, 0, 0x40);
    s_mem1[cin] = 0x20;     /* request type */
    s_mem1[cin + 0x10] = 3; /* length 3, little-endian */
    s_mem1[cdata] = 0x03, s_mem1[cdata + 1] = 0x0C, s_mem1[cdata + 2] = 0x00;
    uint32_t cv[] = {cin, 1, cin + 4, 1, cin + 8, 2, cin + 0x0C, 2, cin + 0x10, 2, cdata, 3};
    ioctlv_request(ctrl, 0, 5, 1, cvec, cv);
    r = p_bt_ioctlv(ctrl);
    check(r == WV_BT_PENDING, "HCI reset: answered through the callback", (uint32_t)r, WV_BT_PENDING);
    check(s_replies == 2, "two replies (the event, the command)", s_replies, 2);
    check(s_reply_addr[0] == intr && s_reply_result[0] == 6, "reply 1: the event buffer, 6 bytes", s_reply_addr[0],
          intr);
    check(s_reply_addr[1] == ctrl && s_reply_result[1] == 3, "reply 2: the command, its length 3",
          (uint32_t)s_reply_result[1], 3);
    check(memcmp(s_mem1 + ibuf, "\x0e\x04\x01\x03\x0c\x00", 6) == 0, "event: Command Complete, HCI_Reset, status 0",
          s_mem1[ibuf], 0x0e);

    /* remote 1 connected with a Nunchuk, no buttons: it pages only once the stack enables page
     * scan, so nothing is sent yet; the device's update runs in wv_advance */
    check(p_wm_connect(0, 1) == 0, "wv_wiimote_connect(0, 1)", 0, 0);
    p_wm_input(0, NULL);
    advance(729000000 / 10); /* 0.1 s: 150 device updates, 20 input reports' worth */
    p_bt_update();
    check(s_replies == 2, "no further reply without an event buffer or page scan", s_replies, 2);
    /* the stack enables page scan (HCI_Write_Scan_Enable 0x0C1A, 3): with an event buffer waiting,
     * the remote pages: an HCI Connection Request (0x04) from 0n:00:79:19:02:11, class 00 04 48 */
    ioctlv_request(intr, 2, 2, 1, ivec, iv);
    p_bt_ioctlv(intr);
    s_mem1[cdata] = 0x1A, s_mem1[cdata + 1] = 0x0C, s_mem1[cdata + 2] = 0x01, s_mem1[cdata + 3] = 0x03;
    s_mem1[cin + 0x10] = 4;
    cv[11] = 4;
    ioctlv_request(ctrl, 0, 5, 1, cvec, cv);
    p_bt_ioctlv(ctrl);
    check(s_replies == 4 && s_mem1[ibuf] == 0x0e && s_mem1[ibuf + 3] == 0x1A,
          "Write_Scan_Enable: Command Complete", s_replies, 4);
    ioctlv_request(intr, 2, 2, 1, ivec, iv);
    p_bt_ioctlv(intr);
    advance(729000000 / 10);
    check(s_replies == 5 && s_reply_addr[4] == intr, "the remote paged: an event delivered", s_replies, 5);
    check(s_mem1[ibuf] == 0x04 && s_mem1[ibuf + 2] == 0x11 && s_mem1[ibuf + 7] == 0x00 && s_mem1[ibuf + 9] == 0x04 &&
              s_mem1[ibuf + 10] == 0x48,
          "event: Connection Request from remote 1", s_mem1[ibuf], 0x04);
    check(p_wm_connect(4, 1) == -1, "wv_wiimote_connect(4): bad index (control)", (unsigned)-1, (unsigned)-1);
    check(s_fatal_count == fatal_before, "no alert from Bluetooth", s_fatal_count, fatal_before);
  }

  /* 6. Audio (wv_audio_*): the DSP interface with DSPHLE, the audio interface, the Null sound
   * stream. The ROM's boot mail after a reset, the ROM's answer to a mail, an ARAM DMA (ARAM is MEM2)
   * with its interrupt, the audio DMA's AID interrupt and blocks, the AI's sample counter and
   * interrupt; all through the registers, the interrupts through the callback. */
  {
    typedef int (*PFN_int)(void);
    typedef int (*PFN_stats)(WvAudioStats *);
    LOAD(p_audio_init, PFN_int, "wv_audio_init")
    LOAD(p_audio_stats, PFN_stats, "wv_audio_stats")
    const int fatal_before = s_fatal_count;
    WvAudioStats st;
    memset(&st, 0, sizeof st);
    st.struct_size = sizeof st;
    check(p_audio_stats(&st) == -1, "wv_audio_stats before wv_audio_init: -1 (control)", 0, 0);
    rc = p_audio_init();
    check(rc == 0, "wv_audio_init (Null sound back end)", (unsigned)rc, 0);
    check(p_audio_init() == 0, "wv_audio_init again: idempotent", 0, 0);
#define DSP_MBOX_TO_HI 0x0C005000u
#define DSP_MBOX_TO_LO 0x0C005002u
#define DSP_MBOX_FROM_HI 0x0C005004u
#define DSP_MBOX_FROM_LO 0x0C005006u
#define DSP_CONTROL 0x0C00500Au
#define AR_MMADDR 0x0C005020u
#define AR_ARADDR 0x0C005024u
#define AR_CNT 0x0C005028u
#define AUDIO_DMA_START 0x0C005030u
#define AUDIO_DMA_CONTROL_LEN 0x0C005036u
#define AI_CONTROL 0x0D006C00u
#define AI_SAMPLE_COUNTER 0x0D006C08u
#define AI_INTERRUPT_TIMING 0x0D006C0Cu
    /* the DSP halted after init: no mail visible */
    check((r16(DSP_CONTROL) & 0x0004) != 0, "DSP_CONTROL: halted after init", r16(DSP_CONTROL), 0x0804);
    check(r16(DSP_MBOX_FROM_HI) == 0, "no mail from the halted DSP", r16(DSP_MBOX_FROM_HI), 0);
    /* reset with DSPInit kept, halt cleared (the SDK's DSPInit/__DSP_boot_task): the ROM's 0x8071FEED */
    w16(DSP_CONTROL, 0x0801);
    advance(1000);
    const uint32_t hi = r16(DSP_MBOX_FROM_HI), lo = r16(DSP_MBOX_FROM_LO);
    check(hi == 0x8071 && lo == 0xFEED, "the DSP ROM's boot mail 0x8071FEED after reset", (hi << 16) | lo,
          0x8071FEEDu);
    check((r16(DSP_MBOX_FROM_HI) & 0x8000) == 0, "the mail taken: bit 31 cleared", r16(DSP_MBOX_FROM_HI), 0x0071);
    /* a mail the ROM does not expect (not 0x80F3xxxx): it answers 0xFEEExxxx */
    w16(DSP_MBOX_TO_HI, 0x9234);
    w16(DSP_MBOX_TO_LO, 0x5678);
    check(r16(DSP_MBOX_TO_HI) == 0x1234, "CPU->DSP mailbox: bit 31 cleared once the DSP took the mail",
          r16(DSP_MBOX_TO_HI), 0x1234);
    advance(1000);
    const uint32_t hi2 = r16(DSP_MBOX_FROM_HI), lo2 = r16(DSP_MBOX_FROM_LO);
    check(((hi2 << 16) | lo2) == 0xFEEE5678u, "the ROM's answer 0xFEEE5678", (hi2 << 16) | lo2, 0xFEEE5678u);
    p_audio_stats(&st);
    check(st.ucode_crc == 0 && st.mails_from_dsp == 2 && st.mails_to_dsp == 1,
          "stats: the ROM uCode, 2 mails read, 1 sent", st.mails_from_dsp, 2);
    /* an ARAM DMA, MEM1 -> ARAM (MEM2 on the Wii), 64 bytes, with the ARAM interrupt enabled */
    for (int i = 0; i < 64; i++)
      mem1[0x00400000 + i] = (uint8_t)(0xA0 + i);
    w16(DSP_CONTROL, 0x0800 | 0x0040); /* ARAM_mask */
    p_write(AR_MMADDR, 0x00400000, 4);
    p_write(AR_ARADDR, 0x00001000, 4);
    p_write(AR_CNT, 64, 4); /* dir 0: MRAM -> ARAM; the low half starts it */
    check(memcmp(mem2 + 0x1000, mem1 + 0x00400000, 64) == 0, "ARAM DMA: 64 bytes copied into MEM2", mem2[0x1000],
          0xA0);
    const int dsp_irq_before = s_irq_set[WV_INT_DSP];
    advance(10000); /* (Dolphin completes it (64 / 32) * 246 ticks later) */
    check(s_irq_set[WV_INT_DSP] == dsp_irq_before + 1, "ARAM DMA done: the DSP interrupt raised",
          s_irq_set[WV_INT_DSP], dsp_irq_before + 1);
    check((r16(DSP_CONTROL) & 0x0220) == 0x0020, "DSP_CONTROL: ARAM set, DMA state clear", r16(DSP_CONTROL), 0x0860);
    const int dsp_clr_before = s_irq_clear[WV_INT_DSP];
    w16(DSP_CONTROL, 0x0800 | 0x0040 | 0x0020); /* acknowledge */
    check(s_irq_clear[WV_INT_DSP] == dsp_clr_before + 1, "DSP interrupt cleared on acknowledge",
          s_irq_clear[WV_INT_DSP], dsp_clr_before + 1);
    /* the audio DMA: 4 blocks of 32 bytes from 0x00500000, AID enabled: the AID interrupt 200 ticks
     * after the start, then the blocks go out at the DMA rate (32 kHz: 4000 blocks a second) */
    w16(DSP_CONTROL, 0x0800 | 0x0010); /* AID_mask */
    p_write(AUDIO_DMA_START, 0x00500000, 4);
    w16(AUDIO_DMA_CONTROL_LEN, 0x8000 | 4);
    advance(729000000 / 100); /* 10 ms: 40 blocks */
    p_audio_stats(&st);
    /* (the callback gives levels: each relatch of the 4-block buffer sets the raised cause again) */
    check(s_irq_set[WV_INT_DSP] >= dsp_irq_before + 2 && st.dsp_interrupts == 2, "audio DMA: the AID interrupt raised",
          st.dsp_interrupts, 2);
    check(st.audio_dma_blocks >= 38 && st.audio_dma_blocks <= 42, "audio DMA: ~40 blocks in 10 ms",
          st.audio_dma_blocks, 40);
    w16(AUDIO_DMA_CONTROL_LEN, 0); /* stop */
    w16(DSP_CONTROL, 0x0800 | 0x0008); /* acknowledge AID, all masks off */
    /* the AI: 48 kHz stream clock, playing, interrupt at sample 240 (5 ms) */
    p_write(AI_INTERRUPT_TIMING, 240, 4);
    p_write(AI_CONTROL, 0x01 | 0x02 | 0x04 | 0x20, 4); /* PSTAT, AISFR 48 kHz, AIINTMSK, SCRESET */
    const int ai_before = s_irq_set[WV_INT_AI];
    advance(729000000 / 1000); /* 1 ms: 48 samples */
    check(s_irq_set[WV_INT_AI] == ai_before, "AI: no interrupt before sample 240", s_irq_set[WV_INT_AI], ai_before);
    const uint32_t count1 = p_read(AI_SAMPLE_COUNTER, 4);
    check(count1 >= 46 && count1 <= 50, "AI sample counter ~48 after 1 ms", count1, 48);
    advance(729000000 / 100); /* 10 ms more */
    check(s_irq_set[WV_INT_AI] == ai_before + 1, "AI interrupt raised at sample 240", s_irq_set[WV_INT_AI],
          ai_before + 1);
    check((p_read(AI_CONTROL, 4) & 0x08) != 0, "AICR: AIINT set", p_read(AI_CONTROL, 4), 0x0F);
    const int ai_clr = s_irq_clear[WV_INT_AI];
    p_write(AI_CONTROL, 0x01 | 0x02 | 0x04 | 0x08, 4); /* acknowledge */
    check(s_irq_clear[WV_INT_AI] == ai_clr + 1, "AI interrupt cleared on acknowledge", s_irq_clear[WV_INT_AI],
          ai_clr + 1);
    check(p_read(0x0C006C08, 4) >= 500, "the AI's GameCube mirror 0x0C006C00 reads the same counter",
          p_read(0x0C006C08, 4), 528);
    p_audio_stats(&st);
    printf("audio: back end '%s', uCode %08x, mails %llu to / %llu from the DSP, %llu DSP and %llu AI interrupts, "
           "%llu DMA blocks\n",
           st.sound_backend ? st.sound_backend : "?", st.ucode_crc, (unsigned long long)st.mails_to_dsp,
           (unsigned long long)st.mails_from_dsp, (unsigned long long)st.dsp_interrupts,
           (unsigned long long)st.ai_interrupts, (unsigned long long)st.audio_dma_blocks);
    check(st.dsp_interrupts == 2 && st.ai_interrupts == 1, "stats: 2 DSP and 1 AI interrupt rises",
          st.dsp_interrupts * 16 + st.ai_interrupts, 0x21);
    check(s_fatal_count == fatal_before, "no alert from the audio side", s_fatal_count, fatal_before);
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
