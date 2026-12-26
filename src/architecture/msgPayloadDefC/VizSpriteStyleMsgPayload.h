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

#ifndef VIZ_SPRITE_STYLE_MSG_PAYLOAD_H
#define VIZ_SPRITE_STYLE_MSG_PAYLOAD_H

/*! @brief Complete appearance of a geometric spacecraft sprite. Colors include alpha. */
typedef struct
{
    int fillColor[4];   //!< [-] Fill RGBA channels, each in [0, 255].
    int edgeColor[4];   //!< [-] Outline RGBA channels, each in [0, 255].
    double edgeWidth;   //!< [px] Nonnegative outline width. Zero disables the outline.
    double fillBlinkHz; //!< [Hz] Fill modulation in display time. Zero gives a steady fill.
    double edgeBlinkHz; //!< [Hz] Outline modulation in display time. Zero gives a steady outline.
    int size;           //!< [-] Size from 1 to 20. Zero inherits the global spacecraft size.
} VizSpriteStyleMsgPayload;

#endif
