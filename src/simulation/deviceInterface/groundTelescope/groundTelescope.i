/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

%module groundTelescope

%{
#include "groundTelescope.h"
%}

%include "sys_model.i"
%include "groundTelescope.h"

%include "architecture/msgPayloadDefC/AccessMsgPayload.h"
struct AccessMsg_C;
%include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
struct DeviceStatusMsg_C;
%include "architecture/msgPayloadDefC/HingedRigidBodyMsgPayload.h"
struct HingedRigidBodyMsg_C;

%pythoncode %{
import sys
from Basilisk.architecture.messaging import _msgKeepAlive


def _retaining_input(port):
    """Keep borrowed producers alive through the mount's next source comparison."""
    def get(model):
        def subscribe(source):
            # Resolve the actual owner before the reader borrows the message storage.
            owner = (source._redirection_owner() if hasattr(source, "_redirection_owner")
                     else _msgKeepAlive._retention_target(source))
            reader = port.fget(model)
            reader.subscribeTo(source)
            reader._set_source_owner(owner)

        reader = port.fget(model)
        reader.subscribeTo = subscribe
        return reader

    return property(get)


GroundTelescope.accessInMsg = _retaining_input(GroundTelescope.accessInMsg)
GroundTelescope.visibilityInMsg = _retaining_input(GroundTelescope.visibilityInMsg)

protectAllClasses(sys.modules[__name__])
%}
