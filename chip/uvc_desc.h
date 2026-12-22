/* SPDX-License-Identifier: GPL-3.0-only */
/* USB video (UVC 1.0, FELUCCA_UVC): the descriptors usb.c puts into its configuration. Derived from Synthesthetic's
 * firmware/src/uvc_desc.h (https://github.com/michaeljsmalley/synthesthetic, GPL-3.0-only, by the Synthesthetic
 * contributors), for the Rasterbloom branch of fm1-base: no processing unit (no camera controls), a frame size the
 * build sets. A GPL file: a firmware built with FELUCCA_UVC is GPL-3.0 as a whole (MPL-2.0 section 3.3).
 *
 * One camera input terminal, one output terminal, one MJPEG format, one UVC_W x UVC_H frame at 30 fps, one
 * isochronous IN endpoint of UVC_PKT bytes on EP4 (the USB audio input's: a build has one or the other); no status
 * endpoint (optional in the class). The shape follows JieLi's own full-speed UVC device for this controller.
 *
 *   UVC_DESC_BLOCK(vc, istr)   the bytes: IAD, VC interface vc + header + terminals, VS interface vc + 1 alt 0 +
 *                              input header + MJPEG format + frame + colour matching, VS alt 1 + endpoint
 *   UVC_DESC_LEN               their count */
#pragma once

#ifndef UVC_W
#define UVC_W 320u                                     /* the picture the computer gets (the app's JPEG's size) */
#endif
#ifndef UVC_H
#define UVC_H 240u
#endif
#define UVC_PKT 1016u                                  /* isochronous packet (full speed: up to 1023): 2-byte header + 1014 */
#define UVC_INTERVAL 333333u                           /* 100 ns units: 30 fps */
#define UVC_MAX_FRAME 32768u                           /* dwMaxVideoFrameSize: the JPEG's cap (30 a second fit in 1014 x 33) */
#define UVC_MIN_BPS 1000000u
#define UVC_MAX_BPS 8112000u                           /* 1014 B/ms */
#define UVC_CLOCK 48000000u                            /* dwClockFrequency: informational */
#define UVC_U16(v) ((v) & 0xFFu), (((v) >> 8) & 0xFFu)
#define UVC_U32(v) ((v) & 0xFFu), (((v) >> 8) & 0xFFu), (((v) >> 16) & 0xFFu), (((v) >> 24) & 0xFFu)

#define UVC_NIF 2                                      /* video control, video streaming */
#define UVC_VC_CS_LEN (13 + 18 + 9)                    /* header, camera terminal, output terminal: 40 */
#define UVC_VS_CS_LEN (14 + 11 + 30 + 6)               /* input header, MJPEG format, frame, colour: 61 */
#define UVC_DESC_LEN (8 + 9 + UVC_VC_CS_LEN + 9 + UVC_VS_CS_LEN + 9 + 7)   /* 143 */

#define UVC_DESC_BLOCK(vc, istr)                                                                            \
    8, 0x0B, (vc), 2, 0x0E, 0x03, 0x00, (istr),                /* IAD: video interface collection, VC + VS */ \
    9, 4, (vc), 0, 0, 0x0E, 0x01, 0x00, (istr),                /* VC interface, no status endpoint */         \
    13, 0x24, 0x01, 0x00, 0x01, UVC_U16(UVC_VC_CS_LEN), UVC_U32(UVC_CLOCK), 1, (vc) + 1,   /* VC header 1.00 */ \
    18, 0x24, 0x02, 1, 0x01, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0,   /* camera terminal 1, no controls */ \
    9, 0x24, 0x03, 2, 0x01, 0x01, 0, 1, 0,                     /* output terminal 2: USB streaming, from 1 */  \
    9, 4, (vc) + 1, 0, 0, 0x0E, 0x02, 0x00, 0,                 /* VS interface alt 0: no bandwidth */          \
    14, 0x24, 0x01, 1, UVC_U16(UVC_VS_CS_LEN), 0x84, 0, 2, 0, 0, 0, 1, 0,   /* VS input header: EP4, OT 2 */  \
    11, 0x24, 0x06, 1, 1, 0, 1, 0, 0, 0, 0,                    /* MJPEG format 1: one frame, default 1 */      \
    30, 0x24, 0x07, 1, 0, UVC_U16(UVC_W), UVC_U16(UVC_H), UVC_U32(UVC_MIN_BPS), UVC_U32(UVC_MAX_BPS),           \
        UVC_U32(UVC_MAX_FRAME), UVC_U32(UVC_INTERVAL), 1, UVC_U32(UVC_INTERVAL),   /* frame 1, 30 fps */        \
    6, 0x24, 0x0D, 1, 1, 4,                                    /* colour: sRGB primaries, BT.601 matrix */     \
    9, 4, (vc) + 1, 1, 1, 0x0E, 0x02, 0x00, 0,                 /* VS interface alt 1: the stream */            \
    7, 5, 0x84, 0x05, UVC_U16(UVC_PKT), 1,                     /* EP4 IN isochronous async, 1 ms */
