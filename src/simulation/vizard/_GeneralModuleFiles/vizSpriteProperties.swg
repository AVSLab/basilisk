// Copyright (c) 2026 Autonomous Vehicle Systems Lab, University of Colorado at Boulder
// SPDX-License-Identifier: ISC

// SWIG can return either module's proxy for the shared visualization structures.
// Both need the payload definition so a style getter returns the member by reference.
%include "architecture/msgPayloadDefC/VizSpriteStyleMsgPayload.h"

%pythoncode %{
def _spriteProperty(original):
    def assign(self, value):
        original.fset(self, value)
        # A plain string clears the style from an earlier setSprite() assignment.
        style = getattr(value, "spriteStyle", None)
        if style is not None:
            self.spriteStyle = style
        self.hasSpriteStyle = style is not None
    return property(original.fget, assign)

VizSettings.defaultSpacecraftSprite = _spriteProperty(VizSettings.defaultSpacecraftSprite)
VizSpacecraftData.spacecraftSprite = _spriteProperty(VizSpacecraftData.spacecraftSprite)
%}
