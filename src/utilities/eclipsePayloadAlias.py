#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#

"""Python names for the field of ``EclipseMsgPayload``.

Every SWIG module that includes ``EclipseMsgPayload.h`` creates its own Python
proxy class, and the most recently imported one is used for payloads returned by
message readers. The header therefore calls :func:`addIlluminationFactorAlias`
on each of these classes.
"""

from Basilisk.utilities import deprecated

_REMOVAL_DATE = "2026/12/31"


def addIlluminationFactorAlias(payloadClass):
    """Add ``illuminationFactor`` to a proxy class and deprecate ``shadowFactor``.

    :param payloadClass: SWIG proxy class of ``EclipseMsgPayload``
    """
    field = payloadClass.shadowFactor
    originalInit = payloadClass.__init__

    def initWithAlias(self, *args, illuminationFactor=..., shadowFactor=..., **kwargs):
        if shadowFactor is not ...:
            deprecated.deprecationWarn(
                "EclipseMsgPayload(shadowFactor=...)",
                _REMOVAL_DATE,
                "Use EclipseMsgPayload(illuminationFactor=...) instead.",
            )
            illuminationFactor = shadowFactor
        originalInit(self, *args, **kwargs)
        if illuminationFactor is not ...:
            field.fset(self, illuminationFactor)

    def warnShadowFactor():
        deprecated.deprecationWarn(
            "EclipseMsgPayload.shadowFactor",
            _REMOVAL_DATE,
            "Use EclipseMsgPayload.illuminationFactor instead (0=fully eclipsed, 1=fully sunlit).",
        )

    def getShadowFactor(self):
        warnShadowFactor()
        return field.fget(self)

    def setShadowFactor(self, value):
        warnShadowFactor()
        field.fset(self, value)

    payloadClass.__init__ = initWithAlias
    payloadClass.illuminationFactor = property(field.fget, field.fset)
    payloadClass.shadowFactor = property(getShadowFactor, setShadowFactor)
