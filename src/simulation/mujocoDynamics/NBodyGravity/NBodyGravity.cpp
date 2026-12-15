/*
 ISC License

 Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#include "NBodyGravity.h"

#include <algorithm>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include "architecture/utilities/stateExtrapolation.h"
#include "simulation/dynamics/_GeneralModuleFiles/gravityEffector.h"

namespace {
std::shared_ptr<GravityModel> getGravityModel(const GravitySource& source)
{
    return source.gravBody ? source.gravBody->gravityModel : source.model;
}

bool isCentral(const GravitySource& source)
{
    return source.gravBody ? source.gravBody->isCentralBody : source.isCentralBody;
}

ReadFunctor<SpicePlanetStateMsgPayload>* stateReader(GravitySource& source)
{
    // A linked override takes precedence even before its first write.
    if (source.stateInMsg.isLinked()) {
        return &source.stateInMsg;
    }
    return source.gravBody && source.gravBody->planetBodyInMsg.isLinked() ? &source.gravBody->planetBodyInMsg : nullptr;
}

[[noreturn]] void missingEphemeris(BSKLogger& logger, const std::string& tag, const std::string& name)
{
    logger.bskError("Source has no ephemeris input in a multiple-source configuration. "
                    "NBodyGravity '%s', source '%s'.",
                    tag.c_str(),
                    name.c_str());
}
} // namespace

Eigen::Vector3d NBodyGravity::SourcePose::acceleration(const Eigen::Vector3d& displacement_N) const
{
    return dcm_PN.transpose() * model->computeField(dcm_PN * displacement_N);
}

NBodyGravity::SourcePose::SourcePose(NBodyGravity& gravity, GravitySource& source, std::optional<uint64_t> taskTick)
    : model(getGravityModel(source))
    , central(isCentral(source))
{
    auto* reader = gravity.checkedStateReader(source);
    if (!model) {
        gravity.bskLogger.bskError("Cannot compute acceleration without a gravity model in NBodyGravity '%s'.",
                                   gravity.ModelTag.c_str());
    }
    if (source.gravBody && !model->matchesBodyMu(source.gravBody->mu)) {
        gravity.bskLogger.bskError("Gravity model is not initialized for this body. Model muBody differs from body mu. "
                                   "Call initBody() for a standalone body or Reset() for registered sources. "
                                   "NBodyGravity '%s', body '%s'.",
                                   gravity.ModelTag.c_str(),
                                   source.gravBody->planetName.c_str());
    }
    if (!reader) {
        return;
    }
    auto sample = (*reader)();
    const double dt = taskTick ? MJScene::getDynamicsTimeOffset(*taskTick, reader->timeWritten()) : 0.0; // [s]
    position = Eigen::Vector3d(sample.PositionVector);
    dcm_PN = c2DArray2EigenMatrix3d(sample.J20002Pfix);
    if (dcm_PN.isZero()) { // Position-only ephemerides are inertially aligned.
        dcm_PN.setIdentity();
    }
    if (dt != 0.0) {
        position += dt * Eigen::Vector3d(sample.VelocityVector);
        const Eigen::Matrix3d dcm_NP = dcm_PN.transpose();
        const auto spin = planetSpin(dcm_NP, c2DArray2EigenMatrix3d(sample.J20002Pfix_dot).transpose());
        dcm_PN = advanceDcm(dcm_NP, spin, dt).transpose();
    }
}

const NBodyGravity::SourcePose* NBodyGravity::sampleSources(std::vector<SourcePose>& poses,
                                                            std::optional<uint64_t> taskTick)
{
    // Trial stages can share a timestamp. Reuse storage, but read every source again.
    poses.clear();
    poses.reserve(sources.size()); // Keep the central pose pointer stable during insertion.
    const SourcePose* central = nullptr;
    for (auto& [_, source] : sources) {
        const auto& pose = poses.emplace_back(*this, source, taskTick);
        if (pose.central && !central) {
            central = &pose;
        }
    }
    return central;
}

Eigen::Vector3d NBodyGravity::targetAcceleration(const std::vector<SourcePose>& poses,
                                                 const SourcePose* central,
                                                 const SCStatesMsgPayload& target)
{
    const Eigen::Vector3d origin = central ? central->position : Eigen::Vector3d::Zero();
    const Eigen::Vector3d targetPosition(target.r_BN_N);
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    for (const auto& source : poses) {
        const Eigen::Vector3d sourceToOrigin = origin - source.position;
        acceleration += source.acceleration(sourceToOrigin + targetPosition);
        if (central && !source.central) {
            // Subtract this source's acceleration on the moving central body at the same stage.
            acceleration -= source.acceleration(sourceToOrigin);
        }
    }
    return acceleration;
}

ReadFunctor<SpicePlanetStateMsgPayload>* NBodyGravity::checkedStateReader(GravitySource& source)
{
    auto* reader = stateReader(source);
    if (!reader && sources.size() <= 1) {
        return nullptr;
    }
    if (reader && reader->isWritten()) {
        return reader;
    }

    // The multiple-source connection requirement applies only to registered sources.
    const auto entry =
        std::find_if(sources.begin(), sources.end(), [&source](const auto& item) { return &item.second == &source; });
    if (!reader && entry == sources.end()) {
        return nullptr;
    }
    if (!reader) {
        missingEphemeris(bskLogger, ModelTag, entry->first);
    }
    const char* name = entry == sources.end() ? "<unregistered>" : entry->first.c_str();
    const char* input = reader == &source.stateInMsg ? "stateInMsg" : "planetBodyInMsg";
    bskLogger.bskError(
        "Linked %s has not been written. NBodyGravity '%s', source '%s'.", input, ModelTag.c_str(), name);
}

void NBodyGravity::Reset(uint64_t CurrentSimNanos [[maybe_unused]])
{
    std::string errorPrefix = "In NBodyGravity '" + ModelTag + "': ";
    for (auto&& [name, target] : targets) {
        if (!target.centerOfMassStateInMsg.isLinked()) {
            bskLogger.bskError(
                "%sTarget '%s' centerOfMassStateInMsg is not linked!", errorPrefix.c_str(), name.c_str());
        }

        if (!target.massPropertiesInMsg.isLinked()) {
            bskLogger.bskError("%sTarget '%s' massPropertiesInMsg is not linked!", errorPrefix.c_str(), name.c_str());
        }
    }

    // Check ownership before initializing any model. Initializing a shared instance
    // from a second body would overwrite the first body's parameters.
    std::map<const GravityModel*, std::string> firstSource;
    for (auto&& [name, source] : sources) {
        if (sources.size() > 1 && !stateReader(source)) {
            missingEphemeris(bskLogger, ModelTag, name);
        }

        const auto gravityModel = getGravityModel(source);
        if (!gravityModel) {
            bskLogger.bskError("%sSource '%s' has no gravity model!", errorPrefix.c_str(), name.c_str());
        }
        if (source.gravBody) {
            const auto [first, inserted] = firstSource.emplace(gravityModel.get(), name);
            if (!inserted && sources.at(first->second).gravBody != source.gravBody) {
                bskLogger.bskError("Distinct bodies cannot share a gravity model. "
                                   "NBodyGravity '%s', sources '%s' and '%s'.",
                                   ModelTag.c_str(),
                                   first->second.c_str(),
                                   name.c_str());
            }
        }
    }

    bool foundCentralSource = false;
    for (auto&& [name, source] : sources) {
        const auto gravityModel = getGravityModel(source);
        auto error = source.gravBody ? gravityModel->initializeParameters(*source.gravBody)
                                     : gravityModel->initializeParameters();
        if (error) {
            bskLogger.bskError("%sWhile initializing source '%s' gravity model: %s",
                               errorPrefix.c_str(),
                               name.c_str(),
                               error->c_str());
        }

        if (gravityModel->dependsOnOrientation() && !stateReader(source)) {
            bskLogger.bskLog(BSK_WARNING,
                             "%sSource '%s' uses an orientation-dependent gravity model, but no "
                             "ephemeris input is connected. The body will be treated as non-rotating.",
                             errorPrefix.c_str(),
                             name.c_str());
        }

        if (isCentral(source)) {
            if (foundCentralSource) {
                bskLogger.bskError("%sMore than one central body!", errorPrefix.c_str());
            }
            foundCentralSource = true;
        }
    }
}

void NBodyGravity::UpdateState(uint64_t CurrentSimNanos)
{
    if (targets.empty()) {
        return;
    }
    // Validate and sample every source before publishing a force for any target.
    const auto* central = sampleSources(sourcePoses, CurrentSimNanos);
    for (auto&& [_, target] : targets) {
        auto targetStatePayload = target.centerOfMassStateInMsg();
        Eigen::Matrix3d dcm_BN = std::invoke([&]() {
            double dcm_BN[3][3];
            MRP2C(targetStatePayload.sigma_BN, dcm_BN);
            return cArray2EigenMatrix3d(*dcm_BN);
        });

        auto gravity_N = targetAcceleration(sourcePoses, central, targetStatePayload);
        auto gravity_B = dcm_BN * gravity_N;

        auto massPropPayload = target.massPropertiesInMsg();
        Eigen::Vector3d force_B = massPropPayload.massSC * gravity_B;

        ForceAtSiteMsgPayload forcePayload;
        std::copy_n(force_B.data(), 3, forcePayload.force_S);
        target.massFixedForceOutMsg.write(&forcePayload, moduleID, CurrentSimNanos);
    }
}

GravitySource& NBodyGravity::addGravitySource(std::string name,
                                              std::shared_ptr<GravityModel> gravityModel,
                                              bool isCentralBody)
{
    auto [source, actuallyEmplaced] =
        this->sources.emplace(name, GravitySource{ gravityModel, {}, isCentralBody, nullptr });

    if (!actuallyEmplaced) {
        bskLogger.bskError("Cannot use repeated source name: %s", name.c_str());
    }

    return source->second;
}

GravitySource& NBodyGravity::addGravitySource(std::string name, std::shared_ptr<GravBodyData> gravBody)
{
    if (!gravBody) {
        bskLogger.bskError("Cannot add source '%s' from a null GravBodyData.", name.c_str());
    }

    auto [source, actuallyEmplaced] =
        this->sources.emplace(name, GravitySource{ nullptr, {}, false, std::move(gravBody) });

    if (!actuallyEmplaced) {
        bskLogger.bskError("Cannot use repeated source name: %s", name.c_str());
    }

    return source->second;
}

GravityTarget& NBodyGravity::addGravityTarget(std::string name)
{
    // Obscure addition strategy required so that we build in place the
    // GravityTarget. This avoids copying the `Message<...>` in GravityTarget,
    // which proved to cause weird bugs (multiple messages pointing to the same
    // address in memory for their payload).
    auto [target, actuallyEmplaced] =
        this->targets.emplace(std::piecewise_construct, std::forward_as_tuple(name), std::forward_as_tuple());

    if (!actuallyEmplaced) {
        bskLogger.bskError("Cannot use repeated target name: %s", name.c_str());
    }

    return target->second;
}

GravityTarget& NBodyGravity::addGravityTarget(std::string name, MJSite& site)
{
    auto& target = addGravityTarget(name);

    /* Tie the state outMsg of the site to the inMsg of the gravity target */
    target.centerOfMassStateInMsg.subscribeTo(&site.stateOutMsg);

    /* Create a new actuator on the site, then tie the force outMsg of
    the gravity target to the actuator force inMsg */
    std::string actuatorName = ModelTag + "_gravity_target_at_" + name;
    auto& actuator = site.getBody().getSpec().getScene().addForceActuator(actuatorName, site.getName());
    actuator.forceInMsg.subscribeTo(&target.massFixedForceOutMsg);
    return target;
}

GravityTarget& NBodyGravity::addGravityTarget(std::string name, MJBody& body)
{
    auto& target = addGravityTarget(std::move(name), body.getCenterOfMass());
    target.massPropertiesInMsg.subscribeTo(&body.massPropertiesOutMsg);
    return target;
}

Eigen::Vector3d NBodyGravity::computeAccelerationFromSource(GravitySource& source, Eigen::Vector3d r_J2000)
{
    const SourcePose pose(*this, source, std::nullopt);
    return pose.acceleration(r_J2000 - pose.position);
}

Eigen::Vector3d NBodyGravity::computeAccelerationOnTarget(GravityTarget& target)
{
    std::vector<SourcePose> poses;
    const auto* central = sampleSources(poses, std::nullopt);
    return targetAcceleration(poses, central, target.centerOfMassStateInMsg());
}
