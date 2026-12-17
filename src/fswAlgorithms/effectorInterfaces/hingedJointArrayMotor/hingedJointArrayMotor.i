/*
 ISC License

 Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado Boulder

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

%module hingedJointArrayMotor

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
    #include "hingedJointArrayMotor.h"
%}

%include "std_vector.i"
// Reuse the messaging vector registration for the shared joint payloads.
%template() std::vector<double, std::allocator<double>>;

%pythoncode %{
    from Basilisk.architecture.swig_common_model import *
%}
%include "std_string.i"
%include "swig_conly_data.i"

%include "sys_model.i"
%include "swig_eigen.i"
%include "hingedJointArrayMotor.h"

%include "architecture/msgPayloadDefCpp/MJSysMassMatrixMsgPayload.h"
%include "architecture/msgPayloadDefCpp/MJJointReactionsMsgPayload.h"
%include "architecture/msgPayloadDefCpp/JointArrayStateMsgPayload.h"
%include "architecture/msgPayloadDefC/ScalarJointStateMsgPayload.h"
struct ScalarJointStateMsg_C;
%include "architecture/msgPayloadDefC/SingleActuatorMsgPayload.h"
struct SingleActuatorMsg_C;

%pythoncode %{
import sys
protectAllClasses(sys.modules[__name__])
%}
