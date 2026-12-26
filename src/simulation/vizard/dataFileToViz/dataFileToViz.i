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

%module dataFileToViz

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
   #include "dataFileToViz.h"
   #include "simulation/vizard/_GeneralModuleFiles/vizStructures.h"
%}

%pythoncode %{
from Basilisk.architecture.swig_common_model import *
%}

%include "swig_conly_data.i"
%include "std_string.i"
%include "sys_model.i"
%include "std_vector.i"
// vizStructures.h exposes Eigen members (e.g. ThrClusterMap::thrOffset); without
// the Eigen typemaps SWIG emits an un-destructed Eigen proxy on access
// (memory leak, issue #422).
%include "swig_eigen.i"

%include "dataFileToViz.h"
%include "simulation/vizard/_GeneralModuleFiles/vizStructures.h"
%include "simulation/vizard/_GeneralModuleFiles/vizSpriteProperties.swg"
%include "simulation/vizard/_GeneralModuleFiles/vizSizeFactors.swg"

%include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
struct SCStatesMsg_C;
// RWConfigLogMsgPayload exposes the RWModels enum; include its definition so SWIG
// has a destructor for it instead of leaking a proxy (memory leak, issue #422).
%include "simulation/dynamics/reactionWheels/reactionWheelSupport.h"
%include "architecture/msgPayloadDefC/RWConfigLogMsgPayload.h"
struct RWConfigLogMsg_C;
%include "architecture/msgPayloadDefCpp/THROutputMsgPayload.h"
struct THROutputMsg_C;

// Instantiate templates used by example
namespace std {
    %template(VizThrConfig) vector<ThrClusterMap, allocator<ThrClusterMap> >;
    %template(ThrClusterMapVectorVector) vector <vector <ThrClusterMap, allocator<ThrClusterMap> >, allocator<vector<ThrClusterMap>> >;
    %template(THROutputMsgOutMsgsVector) vector<Message<THROutputMsgPayload>, allocator<Message<THROutputMsgPayload>> >;
    %template(THROutputMsgOutMsgsPtrVector) vector<Message<THROutputMsgPayload>*, allocator<Message<THROutputMsgPayload>*> >;
    %template(THROutputMsgInMsgsVector) vector<ReadFunctor<THROutputMsgPayload>, allocator<ReadFunctor<THROutputMsgPayload>> >;
    %template(THROutputOutMsgsVectorVector) vector <vector <Message<THROutputMsgPayload>*, allocator<Message<THROutputMsgPayload>*> >, allocator<vector <Message<THROutputMsgPayload>*>> >;
    %template(RWConfigLogMsgOutMsgsVector) vector<Message<RWConfigLogMsgPayload>, allocator<Message<RWConfigLogMsgPayload>> >;
    %template(RWConfigLogMsgOutMsgsPtrVector) vector<Message<RWConfigLogMsgPayload>*, allocator<Message<RWConfigLogMsgPayload>*> >;
    %template(RWConfigLogMsgInMsgsVector) vector<ReadFunctor<RWConfigLogMsgPayload>, allocator<ReadFunctor<RWConfigLogMsgPayload>> >;
    %template(RWConfigLogMsgInMsgsVectorVector) vector <vector <Message<RWConfigLogMsgPayload>*, allocator<Message<RWConfigLogMsgPayload>*> >, allocator<vector <Message<RWConfigLogMsgPayload>*>> >;

}

%pythoncode %{
import sys
from Basilisk.architecture.messaging import _msgKeepAlive
# These classes replace the messaging wrappers in SWIG's shared type table.
_msgKeepAlive.preserveCppPointerVectorOwner(THROutputMsgOutMsgsPtrVector)
_msgKeepAlive.preserveCppPointerVectorOwner(RWConfigLogMsgOutMsgsPtrVector)
protectAllClasses(sys.modules[__name__])
%}
