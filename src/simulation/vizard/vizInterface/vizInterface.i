/*
Copyright (c) 2016, Autonomous Vehicle Systems Lab, Univeristy of Colorado at Boulder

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

%module vizInterface

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
   #include "vizInterface.h"
   #include "simulation/vizard/_GeneralModuleFiles/vizStructures.h"
%}

%include "swig_deprecated.i"

%pythoncode %{
from Basilisk.architecture.swig_common_model import *
%}
%include "std_string.i"
%include "swig_conly_data.i"
%include "swig_eigen.i"

%include "sys_model.i"
%include "std_vector.i"

// Instantiate templates used by example
namespace std {
    %template(PointLineConfig) vector<PointLine, allocator<PointLine> >;
    %template(LocationConfig) vector<LocationPbMsg, allocator<LocationPbMsg> >;
    %template(CustomModelConfig) vector<CustomModel, allocator<CustomModel> >;
    %template(ActuatorGuiSettingsConfig) vector<ActuatorGuiSettings, allocator<ActuatorGuiSettings> >;
    %template(InstrumentGuiSettingsConfig) vector<InstrumentGuiSettings, allocator<InstrumentGuiSettings> >;
    %template(KeepOutInConeConfig) vector<KeepOutInCone, allocator<KeepOutInCone> >;
    %template(StdCameraConfig) vector<StdCameraSettings, allocator<StdCameraSettings> >;
    %template(VizSCVector) vector<VizSpacecraftData, allocator<VizSpacecraftData> >;
    %template(ThrClusterVector) vector<ThrClusterMap, allocator<ThrClusterMap> >;
    %template(GravBodyInfoVector) vector<GravBodyInfo, allocator<GravBodyInfo> >;
    %template(GenericSensorVector) vector<GenericSensor *, allocator<GenericSensor *> >;
    %template(LightVector) vector<Light *, allocator<Light *> >;
    %template(LocationLinkVector) vector<VizLocationLink *, allocator<VizLocationLink *> >;
    %template(TransceiverVector) vector<Transceiver *, allocator<Transceiver *> >;
    %template(GenericStorageVector) vector<GenericStorage *, allocator<GenericStorage *> >;
    %template(MultiShapeVector) vector<MultiShape *, allocator<MultiShape *> >;
    %template(EllipsoidVector) vector<Ellipsoid *, allocator<Ellipsoid *> >;
    %template(QuadMapVector) vector<QuadMap *, allocator<QuadMap *> >;
    %template(VizEventDialogVector) vector<VizEventDialog *, allocator<VizEventDialog *> >;
    %template(VizEventReplyVector) vector<VizEventReply, allocator<VizEventReply> >;
}

// Retain each Python source on the native reader created inside C++.
%pythonappend VizInterface::addCamMsgToModule %{
    self.cameraConfInMsgs[-1]._install_keepalive(tmpMsg)
%}
%include "vizInterface.h"
%include "simulation/vizard/_GeneralModuleFiles/vizStructures.h"

// Dan Padilha: Include the reactionWheelSupport to ensure that SWIG knows about the
// RWModels enum, and can correctly interpret it as an integer and destroy it
// without leaking memory. This needs to be imported here because of the way
// that Basilisk is built, which causes copies of types to be scattered across
// different modules. This means that instead of a model using the correct
// message type of `Basilisk.architecture.messaging.RWConfigLogMsgPayload`, they
// use `Basilisk.simulation.vizInterface.RWConfigLogMsgPayload` instead... :(
// TODO: We should clean up the SWIG build system so such issues don't occur.
%include "simulation/dynamics/reactionWheels/reactionWheelSupport.h"

%include "architecture/msgPayloadDefC/CameraConfigMsgPayload.h"
struct CameraConfigMsg_C;
%include "architecture/msgPayloadDefC/RWConfigLogMsgPayload.h"
struct RWConfigLogMsg_C;
%include "architecture/msgPayloadDefC/VizModelOutlineMsgPayload.h"
%include "architecture/msgPayloadDefC/VizSpriteStyleMsgPayload.h"
%include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
struct SCStatesMsg_C;
%include "architecture/msgPayloadDefC/SCMassPropsMsgPayload.h"
struct SCMassPropsMsg_C;
%include "architecture/msgPayloadDefC/CameraImageMsgPayload.h"
struct CameraImageMsg_C;
%include "architecture/msgPayloadDefC/SpicePlanetStateMsgPayload.h"
struct SpicePlanetStateMsg_C;
%include "architecture/msgPayloadDefC/RWSpeedMsgPayload.h"
struct RWSpeedMsg_C;
%include "architecture/msgPayloadDefC/EpochMsgPayload.h"
struct EpochMsg_C;

%include "architecture/msgPayloadDefCpp/CSSConfigLogMsgPayload.h"
%include "architecture/msgPayloadDefCpp/THROutputMsgPayload.h"
%include "architecture/msgPayloadDefCpp/ChargeMsmMsgPayload.h"
%include "architecture/msgPayloadDefCpp/VizUserInputMsgPayload.h"

%pythoncode %{
import sys

mod = sys.modules[__name__]

# Preserve the historical string setters, including direct assignment to
# viz.settings.defaultSpacecraftSprite. Plain strings clear any earlier style.
def _spriteProperty(original):
    def assign(self, value):
        original.fset(self, value)
        style = getattr(value, "spriteStyle", None)
        if style is not None:
            self.spriteStyle = style
        self.hasSpriteStyle = style is not None
    return property(original.fget, assign)

VizSettings.defaultSpacecraftSprite = _spriteProperty(VizSettings.defaultSpacecraftSprite)
VizSpacecraftData.spacecraftSprite = _spriteProperty(VizSpacecraftData.spacecraftSprite)


# ------ Deprecated variable/structure list ------ #
# Remove from here when support is expired.
mod.MultiShape = _DeprecatedWrapper(
    mod.MultiShape,
    targetName="MultiShape",
    deprecatedFields={"radius": "dimensions"},
    typeConversion="scalarTo3D",
    removalDate="2026/03/07"
)

# when removing, also remove line 1649 that sets settings explicitly in src/utilities/vizSupport.py
mod.VizSettings = _DeprecatedWrapper(
    mod.VizSettings,
    targetName="VizSettings",
    deprecatedFields={"customGUIScale": "customGUIReferenceHeight"},
    typeConversion="useDefaultDouble",
    removalDate="2026/05/27"
)

protectAllClasses(sys.modules[__name__])
%}
