/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

#ifndef VIZ_MODEL_OUTLINE_MSG_PAYLOAD_H
#define VIZ_MODEL_OUTLINE_MSG_PAYLOAD_H

/*! @brief Complete display outline for one spacecraft and its attached parts. */
typedef struct
{
    int color[4];      //!< [-] RGBA channels, each in [0, 255].
    double width;      //!< [px] Outer width in display-scaled pixels. Zero disables the outline.
    double blinkHz;    //!< [Hz] Blink rate in display time. Zero gives a steady outline.
    int useSpriteEdge; //!< [-] Set to 1 to follow the current sprite edge instead of the other fields.
} VizModelOutlineMsgPayload;

#endif
