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
/* An IOS request the emulated Bluetooth device answers later (wv_bt_*): the host writes the reply into
 * the request (result at +4, the command at +8, IPC_REPLY at +0) and raises its IPC interrupt, as for
 * one answered at once. Called on the caller's thread, inside a wv_* call (wv_bt_ioctlv, wv_advance,
 * wv_bt_update): possibly for the request wv_bt_ioctlv is running (it then returns WV_BT_PENDING). */
typedef void (*WvIosReplyFn)(uint32_t request_address, int32_t result);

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
  /* --- added with the Bluetooth device (a host built before it passes a smaller struct_size: no
   * Bluetooth) --- */
  WvIosReplyFn ios_reply; /* the emulated Bluetooth device's later replies; required for wv_bt_* */
  /* --- added with the audio devices (a host built before them passes a smaller struct_size: Dolphin's
   * default sound back end if it calls wv_audio_init) --- */
  const char *audio_backend; /* Dolphin's sound back end for wv_audio_init: NULL or "": Dolphin's default
                              * (Cubeb on Windows); "Null": no sound (Dolphin's "No Audio Output"); "Cubeb",
                              * "WASAPI", "OpenAL" */
  /* --- added with the window (a host built before it passes a smaller struct_size: `adapter` only) --- */
  const char *adapter_name; /* NULL or "": `adapter` by index. Otherwise the first adapter of the back
                             * end's list (wv_adapters) whose name contains this text (case ignored)
                             * is used and `adapter` is ignored; none matching: wv_init fails (-4) */
  /* --- added with the audio dump (a host built before it passes a smaller struct_size: no dump) --- */
  int dump_audio; /* 1: wv_audio_init starts Dolphin's audio dump (its [DSP] DumpAudio): the DSP's and the
                   * disc stream's samples as WAV files in <user_dir>/Dump/Audio/ (<game id>_<date>_dspdump.wav,
                   * _dtkdump.wav), written whatever the sound back end (also Null); the files are completed
                   * (their headers) by wv_shutdown. 0: none */
} WvConfig;

/* Initialise. 0 on success; a negative code (and a message through cfg->fatal) on failure:
 * -1 bad arguments, -2 already initialised, -3 the video back end failed, -4 no adapter matches
 * cfg->adapter_name. */
WV_API int wv_init(const WvConfig *cfg);
/* The back end's adapters (Dolphin's list, in the order GFX_ADAPTER indexes), once initialised: their
 * names, each ending in '\n', into names (size bytes, NUL-terminated, truncated to fit; names may be
 * NULL to count only). Returns the number of adapters and, through in_use (may be NULL), the index in
 * use; -1 when not initialised. The Null back end lists none. */
WV_API int wv_adapters(char *names, int size, int *in_use);
/* The window's output, once a frame has been presented: 1 HDR (Dolphin's scRGB swapchain, RGBA16F in
 * extended linear sRGB: GFX.ini [Enhancements] HDROutput and a surface that offers it), 0 SDR, -1 not
 * initialised or no window (the Null back end). Whether Windows then shows it in HDR is the display's
 * state, not this. */
WV_API int wv_hdr_output(void);
/* Declare the calling thread as Dolphin's CPU and GPU thread (when it is not the one that called wv_init) */
WV_API void wv_bind_cpu_thread(void);
WV_API void wv_shutdown(void);

/* MMIO through Dolphin's mapping: CP 0x0C000000, PE 0x0C001000, VI 0x0C002000, PI 0x0C003000, MI
 * 0x0C004000 (physical; the 0xCC.. effective form is accepted). size is 1, 2 or 4. A write to the
 * write-gather pipe (0x0C008000) goes to wv_wgp_write. After wv_audio_init also the DSP interface
 * 0x0C005000 and the AI 0x0D006C00 / 0x0C006C00. Other blocks are not mapped (read 0). */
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
/* ---- Bluetooth: Dolphin's emulated Bluetooth host controller (IOS /dev/usb/oh1/57e/305, BTEmu)
 * with its emulated Wii Remotes (WiimoteEmu), for a host that runs its own IOS. Requests are the
 * guest's IOS request blocks (physical addresses, as the PPC passes them to IOS); the device's
 * replies given later go to WvConfig.ios_reply. Dolphin updates the device 1500 times a second of
 * emulated time inside wv_advance (an HCI event or ACL packet waiting for the game's buffer, the
 * remotes' 200 Hz input reports). The remotes' input is what wv_wiimote_input sets (Dolphin's
 * controller input overrides): no host keyboard or controller is read. */

/* The result wv_bt_ioctlv returns when the device answers later (through ios_reply; the same value as
 * wiirecomp's IOS_PENDING) */
#define WV_BT_PENDING 0x7FFFFFFF

/* Create the device and the four emulated remotes (none connected). Dolphin writes its pairing
 * records (BT.DINF: four remotes, 0n:00:79:19:02:11, "Nintendo RVL-CNT-01") into the SYSCONF of
 * its own NAND under user_dir; wv_bt_dinf gives them to the host for its SYSCONF. Idempotent.
 * 0 on success; -1 not initialised or no ios_reply; -2 the device failed (a message through fatal). */
WV_API int wv_bt_init(void);
/* Copy the BT.DINF bytes (0x461) into out. Returns the size, or -1 (not initialised, or size too small). */
WV_API int wv_bt_dinf(void *out, uint32_t size);
/* The guest opened / closed the device (wv_bt_init first if needed). 0 on success. */
WV_API int wv_bt_open(void);
WV_API int wv_bt_close(void);
/* Run an ioctlv (USBV0: 0 control message (HCI command), 1 bulk (ACL), 2 interrupt (HCI event)) on the
 * guest's request block. Returns the IOS result, or WV_BT_PENDING: the reply comes through ios_reply
 * (possibly already, during this call). The device has no ioctl. */
WV_API int32_t wv_bt_ioctlv(uint32_t request_address);
/* Run the device's update now (it also runs inside wv_advance) */
WV_API void wv_bt_update(void);
/* The Hollywood GPIO outputs (GPIO_OUT, 0x0D8000E0) as the guest last wrote them: the sensor bar's
 * power is bit 0x100. The emulated camera sees the sensor bar only while it is on. */
WV_API void wv_gpio_out(uint32_t flags);

/* Core buttons, as the Wii Remote reports them */
#define WV_WM_LEFT 0x0001u
#define WV_WM_RIGHT 0x0002u
#define WV_WM_DOWN 0x0004u
#define WV_WM_UP 0x0008u
#define WV_WM_PLUS 0x0010u
#define WV_WM_TWO 0x0100u
#define WV_WM_ONE 0x0200u
#define WV_WM_B 0x0400u
#define WV_WM_A 0x0800u
#define WV_WM_MINUS 0x1000u
#define WV_WM_HOME 0x8000u
/* Nunchuk buttons (WvWiimoteInput.nunchuk_buttons) */
#define WV_NC_C 0x1u
#define WV_NC_Z 0x2u
/* Extensions */
#define WV_EXT_NONE 0
#define WV_EXT_NUNCHUK 1
/* Motion (WvWiimoteInput.motion), through Dolphin's emulated motion groups (Shake, Swing, Tilt), each
 * held while its bit is set, as a mapped key held in Dolphin: a shake oscillates at the group's
 * frequency (6 Hz by default), a swing moves the remote its configured distance and back when the bit
 * clears, a tilt rolls it to the configured angle. */
#define WV_MOTION_SHAKE 0x01u      /* the remote shaken (Shake X Y Z) */
#define WV_MOTION_PUSH 0x02u       /* the remote thrust toward the screen (Swing Forward) */
#define WV_MOTION_PULL 0x04u       /* the remote pulled back (Swing Backward) */
#define WV_MOTION_TWIST_L 0x08u    /* the remote rolled left (Tilt Left) */
#define WV_MOTION_TWIST_R 0x10u    /* the remote rolled right (Tilt Right) */
#define WV_MOTION_SWING_UP 0x20u   /* the remote swung up (Swing Up) */
#define WV_MOTION_SWING_DOWN 0x40u /* the remote swung down (Swing Down) */
#define WV_MOTION_NC_SHAKE 0x100u  /* the Nunchuk shaken (its Shake X Y Z) */
#define WV_MOTION_NC_PUSH 0x200u   /* the Nunchuk thrust forward (its Swing Forward) */
#define WV_MOTION_NC_PULL 0x400u   /* the Nunchuk pulled back (its Swing Backward) */
#define WV_MOTION_NC_TWIST_L 0x800u  /* the Nunchuk rolled left (its Tilt Left) */
#define WV_MOTION_NC_TWIST_R 0x1000u /* the Nunchuk rolled right (its Tilt Right) */
#define WV_MOTION_NC_UP 0x2000u      /* the Nunchuk swung up (its Swing Up) */
#define WV_MOTION_NC_DOWN 0x4000u    /* the Nunchuk swung down (its Swing Down) */
/* (each WV_MOTION_NC_* is its remote twin shifted left by 8) */

typedef struct WvWiimoteInput
{
  uint32_t struct_size;     /* sizeof(WvWiimoteInput) */
  uint32_t buttons;         /* WV_WM_* */
  int ir_visible;           /* 0: the pointer is off screen */
  float ir_x, ir_y;         /* the pointer: -1 (left, bottom) .. 1 (right, top), 0 0 the centre */
  int extension;            /* WV_EXT_*: the attachment plugged in */
  float stick_x, stick_y;   /* the Nunchuk's stick, -1 .. 1 */
  uint32_t nunchuk_buttons; /* WV_NC_* */
  uint32_t motion;          /* WV_MOTION_* (appended: a shorter struct_size means no motion) */
  float roll;               /* the remote's roll, -1 (left) .. 1 (right) of Tilt's configured angle, used
                             * while neither WV_MOTION_TWIST_* bit is set: a twist of any size, for a
                             * control that follows the angle (a dial). Appended: absent means 0 */
} WvWiimoteInput;

/* Connect (1) or disconnect (0) remote `index` (0..3), as pressing a button on a real one; it pages
 * the console once the guest's stack enables page scan. Connecting selects the Nunchuk attachment
 * unless wv_wiimote_input said otherwise. 0 on success, -1 bad index or Bluetooth not initialised. */
WV_API int wv_wiimote_connect(int index, int connected);
/* The remote's input from now on (until the next call). NULL: no buttons, pointer centred. */
WV_API void wv_wiimote_input(int index, const WvWiimoteInput *in);

/* ---- Audio: Dolphin's DSP interface (0x0C005000: the mailboxes, DSP_CONTROL, the ARAM DMA (ARAM is
 * MEM2 on the Wii), the audio DMA) with its high-level DSP (DSPHLE and its uCodes: ROM, INIT, AX,
 * AXWii, ...), and its audio interface (0x0D006C00 and the 0x0C006C00 mirror: AICR, volume, the sample
 * counter, the interrupt timing), with sound out through Dolphin's mixer and sound stream (the back end
 * WvConfig.audio_backend names). The DSP and AI interrupts (WV_INT_DSP, WV_INT_AI) come through
 * set_interrupt. Dolphin runs the DSP 1000 times a second of emulated time, the audio DMA 32 bytes at
 * a time at the DMA rate (4 kHz at 32 kHz) and the AI's counter event, all inside wv_advance: the host
 * advances to "now" before each DSP / AI register access, so the counter and the mail it reads are
 * current. */
#define WV_INT_AI 0x20u
#define WV_INT_DSP 0x40u

/* Initialise the sound stream, the audio interface and the DSP (HLE), and map their registers into
 * wv_mmio_*. Idempotent. 0 on success; -1 not initialised; -2 the sound back end is not one this
 * build has; -3 the DSP failed (a message through fatal). */
WV_API int wv_audio_init(void);

typedef struct WvAudioStats
{
  uint32_t struct_size;        /* sizeof(WvAudioStats), set by the caller */
  uint32_t ucode_crc;          /* the DSP's running uCode: its hash (AXWii 0x347112ba, ...), 0 the ROM's,
                                * 1 INIT, 0xFFFFFFFF none */
  uint64_t mails_to_dsp;       /* mails the CPU sent (the low half written) */
  uint64_t mails_from_dsp;     /* mails the CPU read (a high half with bit 15 set, then the low half) */
  uint64_t ax_command_lists;   /* mails 0xBABExxxx: AX command lists announced */
  uint64_t dsp_interrupts;     /* rises of the DSP interface's PI cause */
  uint64_t ai_interrupts;      /* rises of the audio interface's PI cause */
  uint64_t audio_dma_blocks;   /* 32-byte blocks the audio DMA sent to the mixer while enabled */
  uint32_t last_mail_to_dsp, last_mail_from_dsp;
  const char *sound_backend;   /* the sound back end in use */
} WvAudioStats;
/* Fill out (up to out->struct_size). 0, or -1 when audio is not initialised. */
WV_API int wv_audio_stats(WvAudioStats *out);

/* The host's overlay (its in-game menu, an FPS label): fn is called on the thread that presents, once per
 * presented frame, with the swap chain image bound in a render pass that is already begun; it records its draws
 * into command_buffer and returns (it must not end the pass). Vulkan back end only. NULL removes it.
 * queue_idle: call it before the host submits to the queue itself (a font upload): it waits for the back
 * end's own submit thread. The handles are VkInstance, VkPhysicalDevice, VkDevice, VkQueue, VkRenderPass,
 * VkCommandBuffer; format is a VkFormat (VK_FORMAT_R16G16B16A16_SFLOAT = 97 when the output is scRGB HDR). */
typedef struct WvOverlayInfo
{
  uint32_t struct_size;
  uint32_t queue_family;
  void *instance, *physical_device, *device, *queue;
  void *render_pass;
  void *command_buffer;
  int32_t format;
  uint32_t width, height;
  uint32_t image_count;
  void (*queue_idle)(void);
} WvOverlayInfo;
typedef void (*WvOverlayFn)(const WvOverlayInfo *info, void *user);
WV_API void wv_set_overlay(WvOverlayFn fn, void *user);

/* Shader builds, for the host's "Compiling shaders" notice: pipelines built since the start, the microseconds the
 * drawing thread waited for the ones built in place (the stutter), and 1 while background builds are queued.
 * 0, or -1 before wv_init. */
typedef struct WvShaderStatus
{
  uint32_t struct_size;
  uint32_t pending;
  uint64_t built;
  uint64_t stall_us;
} WvShaderStatus;
WV_API int wv_shader_status(WvShaderStatus *out);

/* The command processor's FIFO and interrupt state as text, for a stalled game (any thread, no lock:
 * a snapshot): pointers, distance, watermarks, the enables, the interrupt line and whether the GPU
 * loop waits for the CPU thread to take an interrupt. Returns the length written (0: not started). */
WV_API int wv_debug_state(char *out, int size);

/* The fork's revision ("<git describe> (<commit>)") */
WV_API const char *wv_version(void);

#ifdef __cplusplus
}
#endif

#endif /* WIIVIDEO_API_H */
