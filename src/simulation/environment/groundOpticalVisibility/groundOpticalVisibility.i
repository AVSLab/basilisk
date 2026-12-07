/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

%module groundOpticalVisibility

%{
#include "groundOpticalVisibility.h"
%}

%include "sys_model.i"
%include "groundOpticalVisibility.h"

%include "architecture/msgPayloadDefC/GroundStateMsgPayload.h"
struct GroundStateMsg_C;
%include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
struct SCStatesMsg_C;
%include "architecture/msgPayloadDefC/SpicePlanetStateMsgPayload.h"
struct SpicePlanetStateMsg_C;
%include "architecture/msgPayloadDefC/EclipseMsgPayload.h"
struct EclipseMsg_C;
%include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
struct DeviceStatusMsg_C;

%pythoncode %{
import sys

protectAllClasses(sys.modules[__name__])
%}
