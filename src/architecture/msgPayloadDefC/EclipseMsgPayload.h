/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef eclipseSimMsg_h
#define eclipseSimMsg_h

//! @brief Eclipse illumination message definition.
typedef struct
{
    //! Fraction of illumination due to eclipse. 0 = fully shadowed, 1 = fully illuminated.
    double shadowFactor;
} EclipseMsgPayload;

#ifdef SWIG
// Each SWIG module that includes this header has its own Python payload class.
%pythoncode %{
from Basilisk.utilities.eclipsePayloadAlias import addIlluminationFactorAlias
addIlluminationFactorAlias(EclipseMsgPayload)
%}
#endif

//! illuminationFactor alias to be used instead of shadowFactor. shadowFactor will be deprecated by
#ifndef BSK_DISABLE_ILLUMINATIONFACTOR_ALIAS
#define illuminationFactor shadowFactor
#endif

#endif /* eclipseSimMsg_h */
