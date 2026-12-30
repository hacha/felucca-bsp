/* SPDX-License-Identifier: GPL-3.0-only */
/* USB video (UVC 1.0, FELUCCA_UVC): the stream and the video class requests, #included by usb.c (after e0_send, before
 * ep0_service). Derived from Synthesthetic's firmware/src/usb.c (https://github.com/michaeljsmalley/synthesthetic,
 * GPL-3.0-only; its video part by the Synthesthetic contributors), for the Rasterbloom branch of fm1-base: the frames
 * come from the app (uvc_send), not a video core; no camera controls. A GPL file: a firmware built with FELUCCA_UVC
 * is GPL-3.0 as a whole.
 *
 * One MJPEG frame at a time goes out on EP4 (isochronous, UVC_PKT-byte packets, at most one per 1 ms frame), each
 * packet a 2-byte payload header (EOH | FID, EOF on the last) and up to UVC_PKT - 2 bytes of the JPEG. A frame starts
 * no sooner than the frame interval (33 ms) after the last one started, on the clock.
 *
 * The app's side (the main loop, core 0; the poll is TIMER5's ISR on the same core):
 *   uvc_on()        the computer is taking the picture (the streaming interface's alt 1)
 *   uvc_send(p, n)  a whole JPEG to send next: 1 taken, 0 a frame already waits (or n is 0). p stays the app's
 *                   until uvc_busy(p) is 0: it is copied out packet by packet
 *   uvc_busy(p)     p waits or is being sent
 *   uvc.frames      frames sent whole */
#include "uvc_desc.h"

static void e0_send(const uint8_t *p, uint16_t len, uint16_t wlen);   /* (usb.c, after ep1_config) */

#define UVC_PROBE_LEN 26u                              /* UVC 1.0 probe / commit block */
#define UVC_FRAME_TICKS (UVC_INTERVAL / 10u * FM1_TICKS_PER_US)   /* the frame interval on fm1_ticks */
#define UVC_STALL_POLLS 200u                           /* polls a queued packet may wait (20 ms at 10 kHz; uvc.wait: a byte) */
#if FELUCCA_USB_LAYOUT == 1
#error "FELUCCA_UVC: the video function follows the audio one (FELUCCA_USB_LAYOUT 0, 2 or 3)"
#endif
#define UVC_VC_IF AUD_NIF                              /* after the audio function, before the console */
#define UVC_VS_IF (AUD_NIF + 1)

static uint8_t ep4vid[UVC_PKT] __attribute__((aligned(4)));
static struct {
    volatile uint8_t alt;        /* VS interface setting: 1 = the host streams */
    uint8_t fid;                 /* frame id bit of the frame being sent (toggles per frame) */
    uint8_t e0_rx;               /* SET_CUR PROBE / COMMIT: its data stage pending */
    uint8_t queued, wait;        /* a packet queued since the stream started; polls it has waited */
    uint32_t off;                /* bytes of the frame already sent */
    uint32_t t_start;            /* fm1_ticks when the frame started */
    const uint8_t *src;          /* the frame being sent, and its length */
    uint32_t len;
    uint32_t starts, frames, pkts, missed, stalls;   /* diagnostics */
} uvc;
static const uint8_t *volatile uvc_pend;       /* the app's next frame (0: none); the poll takes it */
static volatile uint32_t uvc_pend_len;
static const uint8_t *volatile uvc_cur;        /* the frame being sent (0: none): the app's until it is done */

static int uvc_on(void) { return usb.up && usb.config && uvc.alt; }

static int uvc_send(const uint8_t *p, uint32_t n)
{
    if (uvc_pend || !n || !uvc_on())
        return 0;
    uvc_pend_len = n;
    __asm__ volatile("" ::: "memory");                 /* the JPEG and its length before the pointer */
    uvc_pend = p;
    return 1;
}

static int uvc_busy(const uint8_t *p) { return p && (uvc_pend == p || uvc_cur == p); }   /* (pend first: it moves to cur) */

static void uvc_ep4_reset(void)                        /* drop a queued packet; isochronous mode */
{
    sie_wr(S_INDEX, 4);
    sie_wr(S_TXCSR1, 0x48);                            /* ClrDataTog + FlushFIFO */
    sie_wr(S_TXCSR2, 0);
    sie_wr(S_TXCSR1, 0);
    sie_wr(S_TXCSR2, 0x40);                            /* ISO */
}

static void uvc_ep4_config(void)                       /* SET_CONFIGURATION 1 (usb.c's ep1_config) */
{
    fm1_usb_ep4_txbuf(ep4vid);
    sie_wr(S_INDEX, 4);
    sie_wr(S_TXMAXP, 0xFF);
    uvc_ep4_reset();
    fm1_usb_ep_enable(1u << 4);
}

static void uvc_probe_fill(uint8_t *b)                 /* the probe / commit block: our one format, frame and packet */
{
    uint32_t i;
    for (i = 0; i < UVC_PROBE_LEN; i++)
        b[i] = 0;
    b[0] = 1;                                          /* bmHint: dwFrameInterval fixed */
    b[2] = 1;                                          /* bFormatIndex */
    b[3] = 1;                                          /* bFrameIndex */
    b[4] = (uint8_t)UVC_INTERVAL;
    b[5] = (uint8_t)(UVC_INTERVAL >> 8);
    b[6] = (uint8_t)(UVC_INTERVAL >> 16);
    b[7] = (uint8_t)(UVC_INTERVAL >> 24);
    b[18] = (uint8_t)UVC_MAX_FRAME;
    b[19] = (uint8_t)(UVC_MAX_FRAME >> 8);
    b[20] = (uint8_t)(UVC_MAX_FRAME >> 16);
    b[21] = (uint8_t)(UVC_MAX_FRAME >> 24);
    b[22] = (uint8_t)UVC_PKT;
    b[23] = (uint8_t)(UVC_PKT >> 8);
}

static void uvc_frame_drop(void)                       /* the frame being sent is abandoned: its buffer is the app's */
{
    if (uvc.off)
        uvc.fid ^= 1u;                                 /* (the next frame a new FID: the host drops the partial one) */
    uvc.off = 0;
    uvc.src = 0;
    uvc.len = 0;
    uvc_cur = 0;
}

static void uvc_stream(uint32_t alt)                   /* SET_INTERFACE, configuration, bus reset */
{
    uvc_frame_drop();
    uvc_pend = 0;                                      /* (a stopped stream holds none of the app's buffers) */
    uvc.alt = (uint8_t)alt;
    uvc.fid = 0;
    uvc.queued = 0;
    uvc.wait = 0;
    uvc.t_start = fm1_ticks() - UVC_FRAME_TICKS;       /* the first frame goes at once */
    if (alt)
        uvc.starts++;
}

static uint32_t uvc_packet_next(uint8_t *dst)          /* the next packet into dst: 0 = nothing this poll */
{
    uint32_t n, last, i;
    const uint8_t *p;
    if (uvc.off == 0) {
        if (fm1_ticks() - uvc.t_start < UVC_FRAME_TICKS)
            return 0;                                  /* the gap between frames */
        p = uvc_pend;
        if (!p)
            return 0;                                  /* no new frame: the host shows the last one */
        uvc.len = uvc_pend_len;
        uvc_cur = p;
        uvc_pend = 0;
        uvc.src = p;
        uvc.t_start = fm1_ticks();
    }
    n = uvc.len - uvc.off;
    if (n > UVC_PKT - 2u)
        n = UVC_PKT - 2u;
    last = uvc.off + n >= uvc.len;
    dst[0] = 2;
    dst[1] = (uint8_t)(0x80u | uvc.fid | (last ? 0x02u : 0u));   /* EOH, FID, EOF on the last */
    p = uvc.src + uvc.off;
    for (i = 0; i < n; i++)
        dst[2u + i] = p[i];
    uvc.off += n;
    if (last) {
        uvc.off = 0;
        uvc.fid ^= 1u;
        uvc.frames++;
        uvc.src = 0;
        uvc_cur = 0;                                   /* the app's buffer again */
    }
    return n + 2u;
}

/* the poll (TIMER5, every 10 kHz tick in fm1-base): queue the next packet as soon as the last has gone (TxPktRdy clear) */
static void uvc_service(void)
{
    uint32_t csr, n;
    if (!usb.up || !usb.config || !uvc.alt)
        return;
    sie_wr(S_INDEX, 4);
    csr = sie_rd(S_TXCSR1);
    if (csr & 0x01u) {                                 /* still queued */
        if (uvc.wait < 255u && ++uvc.wait == UVC_STALL_POLLS) {
            uvc.stalls++;                              /* the host stopped taking packets (alt still 1) */
            uvc_frame_drop();
        }
        return;
    }
    if (uvc.queued && (csr & 0x04u))
        uvc.missed++;                                  /* UnderRun: an IN token found nothing queued */
    n = uvc_packet_next(ep4vid);
    if (!n)
        return;
    uvc.queued = 1;
    uvc.wait = 0;
    fm1_usb_ep4_send(ep4vid, n);
    sie_wr(S_TXCSR1, 0x01);                            /* TxPktRdy (and UnderRun cleared) */
    uvc.pkts++;
}

/* a class request to the video interfaces (setup s): what ep0_service does next */
enum { UVC_R_STALL, UVC_R_ACK, UVC_R_SENT, UVC_R_DATA };
static int uvc_setup(const uint8_t *s, uint32_t wlength)
{
    static uint8_t probe[UVC_PROBE_LEN];
    static const uint8_t plen[2] = {UVC_PROBE_LEN, 0}, info = 0x03;
    if (s[4] != UVC_VS_IF || (s[3] != 1u && s[3] != 2u))
        return UVC_R_STALL;                            /* the VC interface has no controls; VS: PROBE and COMMIT only */
    switch (s[1]) {
    case 0x01:                                         /* SET_CUR: the block follows (one format, frame, interval:
                                                        * whatever the host asks, it gets ours) */
        if (s[0] != 0x21u)
            return UVC_R_STALL;
        if (!wlength)
            return UVC_R_ACK;
        uvc.e0_rx = 1;
        return UVC_R_DATA;
    case 0x81:                                         /* GET_CUR, MIN, MAX, DEF: the block */
    case 0x82:
    case 0x83:
    case 0x87:
        uvc_probe_fill(probe);
        e0_send(probe, UVC_PROBE_LEN, (uint16_t)wlength);
        return UVC_R_SENT;
    case 0x85:                                         /* GET_LEN */
        e0_send(plen, 2, (uint16_t)wlength);
        return UVC_R_SENT;
    case 0x86:                                         /* GET_INFO: get and set */
        e0_send(&info, 1, (uint16_t)wlength);
        return UVC_R_SENT;
    default:
        return UVC_R_STALL;
    }
}
