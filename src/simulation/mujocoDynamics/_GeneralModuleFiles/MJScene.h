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

#ifndef MJSCENE_H
#define MJSCENE_H

#include "simulation/dynamics/_GeneralModuleFiles/stateRegistry.h"
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>

#include "MJActuator.h"
#include "MJBody.h"
#include "MJEquality.h"
#include "MJGeomInfo.h"
#include "MJJoint.h"
#include "MJSite.h"
#include "MJSpec.h"
#include "MJUtils.h"
#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "architecture/_GeneralModuleFiles/sys_model_task.h"
#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefCpp/MJSceneStateMsgPayload.h"
#include "simulation/dynamics/_GeneralModuleFiles/dynamicObject.h"
#include "simulation/dynamics/_GeneralModuleFiles/stateData.h"

#include <vector>

class MJFwdKinematics;

/**
 * @brief Represents a dynamic object that solves multi-body dynamics through MuJoCo.
 *
 * The `MJScene` class defines a multi-body system where bodies are connected
 * by joints, allowing forces and torques to act at specific points or joints.
 * The state of the system is advanced in time through integration, with forward
 * kinematics transforming joint states into body positions and orientations.
 *
 * Reset registers joint positions, joint velocities, mass, activation, and task-model
 * states in the common DynParamManager. Checked buffer segments connect joint storage
 * to MuJoCo qpos/qvel arrays. Quaternion records use an immutable update policy chosen
 * before topology is finalized. Integrators only see that state contract.
 *
 * Before a dynamics callback, the scene copies the candidate state to MuJoCo and
 * refreshes required model quantities. Tasks then evaluate drift or diffusion.
 * Scene mutation and recompilation are blocked while raw model/data pointers are in
 * use. MJSpec replaces compiled model/data and then updates wrapper bindings.
 */
class MJScene : public DynamicObject
{
  public:
    /**
     * @brief Constructs an MJScene object using an XML string.
     *
     * For a detailed reference on the XML format, see:
     * https://mujoco.readthedocs.io/en/stable/XMLreference.html
     *
     * @param xmlString The XML string defining the MuJoCo model.
     * @param files Optional additional files for the model.
     */
    MJScene(std::string xmlString, const std::vector<std::string>& files = {});

    /**
     * @brief Creates an MJScene object from a file.
     *
     * The file's content are read, then passed to the constructor
     * of this class.
     *
     * @param fileName The name of the file containing the MuJoCo XML.
     * @return An MJScene object.
     */
    static MJScene fromFile(const std::string& fileName);

    // Deleted copy and move operations
    MJScene(const MJScene&) = delete;
    MJScene(MJScene&&) = delete;
    MJScene& operator=(const MJScene&) = delete;
    MJScene& operator=(MJScene&&) = delete;

    /**
     * @brief Retrieves the names of all bodies in the scene.
     *
     * This method does not trigger model recompilation, so it
     * can safely be called before initialization.
     *
     * @return A vector of body names.
     */
    std::vector<std::string> getBodyNames() const;

    /**
     * @brief Retrieves the parent body name of a given body.
     *
     * Returns the string @c "world" if the body's direct parent is the
     * worldbody. Throws @c std::invalid_argument if no body with the
     * given name exists. This method does not trigger model recompilation,
     * so it can safely be called before initialization.
     *
     * @param bodyName The name of the body.
     * @return The parent body's name, or @c "world" if the parent is the worldbody.
     * @throw std::invalid_argument If the body does not exist.
     */
    std::string getBodyParentName(const std::string& bodyName) const;

    /**
     * @brief Retrieves geometry information for all geoms in the scene.
     *
     * Each entry describes a geom's shape, size, position, orientation,
     * and color, along with which body it belongs to. This method does
     * not trigger model recompilation.
     *
     * @return A vector of `MJGeomInfo` structs.
     */
    std::vector<MJGeomInfo> getGeomInfos() const;

    /**
     * @brief Retrieves a body by name.
     *
     * @param name The name of the body.
     * @return A reference to the `MJBody`.
     * @throw std::invalid_argument If the body does not exist.
     */
    MJBody& getBody(const std::string& name);

    /**
     * @brief Retrieves a site by name.
     *
     * @param name The name of the site.
     * @return A reference to the `MJSite`.
     * @throw std::invalid_argument If the site does not exist.
     */
    MJSite& getSite(const std::string& name);

    /**
     * @brief Retrieves an equality constraint by name.
     *
     * @param name The name of the equality constraint.
     * @return A reference to the `MJEquality`.
     * @throw std::invalid_argument If the equality does not exist.
     */
    MJEquality& getEquality(const std::string& name);

    /**
     * @brief Retrieves a single-input actuator by name.
     *
     * See the documentation on `MJSingleActuator` for details.
     *
     * @param name The name of the actuator.
     * @return A reference to the `MJSingleActuator`.
     */
    MJSingleActuator& getSingleActuator(const std::string& name);

    /**
     * @brief Retrieves a force actuator by name.
     *
     * See the documentation on `MJForceActuator` for details.
     *
     * @param name The name of the actuator.
     * @return A reference to the `MJForceActuator`.
     */
    MJForceActuator& getForceActuator(const std::string& name);

    /**
     * @brief Retrieves a torque actuator by name.
     *
     * See the documentation on `MJTorqueActuator` for details.
     *
     * @param name The name of the actuator.
     * @return A reference to the `MJTorqueActuator`.
     */
    MJTorqueActuator& getTorqueActuator(const std::string& name);

    /**
     * @brief Retrieves a force-torque actuator by name.
     *
     * See the documentation on `MJForceTorqueActuator` for details.
     *
     * @param name The name of the actuator.
     * @return A reference to the `MJForceTorqueActuator`.
     */
    MJForceTorqueActuator& getForceTorqueActuator(const std::string& name);

    /**
     * @brief Adds a single-input actuator acting on a joint (`MJSingleActuator`).
     *
     * This actuator will impart a force and/or torque at the given joint.
     *
     * @param name The name of the actuator.
     * @param joint The joint to attach the actuator.
     * @return Reference to the created `MJSingleActuator`.
     */
    MJSingleActuator& addJointSingleActuator(const std::string& name, const std::string& joint);

    /**
     * @brief Adds a single-input actuator acting on a joint (`MJSingleActuator`).
     *
     * This actuator will impart a force and/or torque at the given joint.
     *
     * @param name The name of the actuator.
     * @param joint The joint to attach the actuator.
     * @return Reference to the created `MJSingleActuator`.
     */
    MJSingleActuator& addJointSingleActuator(const std::string& name, const MJJoint& joint);

    /**
     * @brief Adds a single-input actuator (`MJSingleActuator`).
     *
     * This actuator will impart a force and/or torque at the given site.
     *
     * The `gear` argument defines how the single input of the actuator
     * (the control value of this actuator is a single value) maps into
     * a force and/or torque. For example:
     *
     *  - For `gear={1,0,0,0,0,0}` and `ctrl=10`, the actuator will impart
     *    10 N of force along the X-axis of the `site` reference frame.
     *  - For `gear={1,0,0,0,1,0}` and `ctrl=10`, the actuator will impart
     *    10 N of force along the X-axis of the `site` reference frame and
     *    10 Nm of torque along the Y-axis of the same reference frame.
     *
     * @param name The name of the actuator.
     * @param site The site to attach the actuator.
     * @param gear The gear parameters for the actuator.
     * @return Reference to the created `MJSingleActuator`.
     */
    MJSingleActuator& addSingleActuator(const std::string& name, const std::string& site, const Eigen::Vector6d& gear);

    /**
     * @brief Adds a single-input actuator (`MJSingleActuator`).
     *
     * This actuator will impart a force and/or torque at the given site.
     *
     * The `gear` argument defines how the single input of the actuator
     * (the control value of this actuator is a single value) maps into
     * a force and/or torque. For example:
     *
     *  - For `gear={1,0,0,0,0,0}` and `ctrl=10`, the actuator will impart
     *    10 N of force along the X-axis of the `site` reference frame.
     *  - For `gear={1,0,0,0,1,0}` and `ctrl=10`, the actuator will impart
     *    10 N of force along the X-axis of the `site` reference frame and
     *    10 Nm of torque along the Y-axis of the same reference frame.
     *
     * @param name The name of the actuator.
     * @param site The site to attach the actuator.
     * @param gear The gear parameters for the actuator.
     * @return Reference to the created `MJSingleActuator`.
     */
    MJSingleActuator& addSingleActuator(const std::string& name, const MJSite& site, const Eigen::Vector6d& gear);

    /**
     * @brief Adds a force actuator to the scene.
     *
     * This actuator can impart an arbitrary force vector at
     * the given site.
     *
     * This actuator takes three input controls: the force
     * magnitude along each axis of the site's reference frame
     * (`[f_x, f_y, f_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJForceActuator`.
     */
    MJForceActuator& addForceActuator(const std::string& name, const std::string& site);

    /**
     * @brief Adds a force actuator to the scene.
     *
     * This actuator can impart an arbitrary force vector at
     * the given site.
     *
     * This actuator takes three input controls: the force
     * magnitude along each axis of the site's reference frame
     * (`[f_x, f_y, f_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJForceActuator`.
     */
    MJForceActuator& addForceActuator(const std::string& name, const MJSite& site);

    /**
     * @brief Adds a torque actuator to the scene.
     *
     * This actuator can impart an arbitrary torque vector at
     * the given site.
     *
     * This actuator takes three input controls: the torque
     * magnitude along each axis of the site's reference frame
     * (`[t_x, t_y, t_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJTorqueActuator`.
     */
    MJTorqueActuator& addTorqueActuator(const std::string& name, const std::string& site);

    /**
     * @brief Adds a torque actuator to the scene.
     *
     * This actuator can impart an arbitrary torque vector at
     * the given site.
     *
     * This actuator takes three input controls: the torque
     * magnitude along each axis of the site's reference frame
     * (`[t_x, t_y, t_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJTorqueActuator`.
     */
    MJTorqueActuator& addTorqueActuator(const std::string& name, const MJSite& site);

    /**
     * @brief Adds a force-torque actuator to the scene.
     *
     * This actuator can impart an arbitrary force and torque
     * vectors at the given site.
     *
     * This actuator takes six input controls: the force and
     * torque magnitude along each axis of the site's reference
     * frame (`[f_x, f_y, f_z, t_x, t_y, t_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJForceTorqueActuator`.
     */
    MJForceTorqueActuator& addForceTorqueActuator(const std::string& name, const std::string& site);

    /**
     * @brief Adds a force-torque actuator to the scene.
     *
     * This actuator can impart an arbitrary force and torque
     * vectors at the given site.
     *
     * This actuator takes six input controls: the force and
     * torque magnitude along each axis of the site's reference
     * frame (`[f_x, f_y, f_z, t_x, t_y, t_z]`).
     *
     * @param name The name of the actuator.
     * @param site The site associated with the actuator.
     * @return A reference to the newly added `MJForceTorqueActuator`.
     */
    MJForceTorqueActuator& addForceTorqueActuator(const std::string& name, const MJSite& site);

    /**
     * @brief Adds a model to the dynamics task.
     *
     * The dynamics task of this dynamical object is called once
     * per integrator sub-step (so, it will be called 4 times if
     * using the RK4 integrator, for example). Models in the dynamics
     * task typically compute and apply forces and torques on the system
     * that depend on the simulation time or the state of the multi-body.
     *
     * Models in this task should contribute to computing ``f`` in:
     *
     * \f[
     *     dx = f(t,x)\,dt
     * \f]
     *
     * where ``x`` represents the state of this dynamic object.
     *
     * @warning `SysModel` added to the dynamics task should be memoryless.
     * That is, any output message computed should depend strictly on
     * input messages and the current time/states. Use getEvaluationTime() for
     * time-dependent dynamics. Integrator stages can run before zero or out of order.
     *
     * @param model The system model to add.
     * @param priority The priority of the model in the task list.
     */
    void AddModelToDynamicsTask(SysModel* model, int32_t priority = -1);

    /** @brief Read the MuJoCo clock used to evaluate dynamics.
     * @return Signed stage time during a drift or diffusion callback, or the accepted time after a step [s].
     */
    double getEvaluationTime() { return this->getMujocoData()->time; }

    /** @brief Compute the signed age of a message for a dynamics task, or for an ordinary scheduled update.
     * @param taskTick [ns] Timestamp passed to the model's UpdateState().
     * @param messageTick [ns] Timestamp of the source message.
     * @return Elapsed seconds from the message epoch to the fixed-stage tick when available, the
     * signed evaluation time for other dynamics stages, or the scheduled tick outside a dynamics task.
     */
    static double getDynamicsTimeOffset(uint64_t taskTick, uint64_t messageTick);

    /** @brief Adds a model to the diffusion dynamics task.
     *
     * This task and function are only relevant when the dynamics of
     * the system are stochastic.
     *
     * Similar to ``AddModelToDynamicsTask``, except that models in this
     * task contribute to computing ``g`` in:
     *
     * \f[
     *     dx = f(t,x)\,dt + g(t,x)\,dW
     * \f]
     *
     * where ``x`` is the state of the system, ``f`` represents the
     * drift term of the dynamics (classic time derivative), and
     * ``g`` is the diffusion term of the dynamics (which evaluates
     * the impact of the random 'noise' ``W`` on the dynamics).
     */
    void AddModelToDiffusionDynamicsTask(SysModel* model, int32_t priority = -1);

    /**
     * @brief Adds forward kinematics to the dynamics task.
     *
     * The state of the multi-body is given by the state of its joints.
     * However, we are usually interested in positions/velocities of
     * sites. Forward kinematics is the process through which joint
     * states are transformed to site position/velocities. A forward
     * dynamics calculation is done by a special 'forward-kinematics'
     * model.
     *
     * The dynamics task of an `MJScene` comes preloaded with a 'forward-kinematics'
     * model at priority `MJScene::FWD_KINEMATICS_PRIORITY` (100). This high
     * tolerance means that, usually, whatever joint state is present at the
     * start of the dynamics task, it will be transformed into site position/velocity
     * such that subsequent models can query this information.
     *
     * Advance usage of this class might update the joint state of the
     * multi-body midway though its dynamics task. For example, this can
     * be used to simulate joints with prescribed states (not implemented
     * at the moment). In this case, one would have to add an additional
     * forward-kinematics models such that this updated joint state
     * is transformed into site position/velocity information and thus
     * subsequent models query the correct information.
     *
     * A safe practice is to always add forward-kinematics models after
     * updating the joint state.
     *
     * @param priority The priority of the forward kinematics in the task list.
     */
    void AddFwdKinematicsToDynamicsTask(int32_t priority);

    /**
     * @brief Adds forward kinematics to the diffusion dynamics task.
     *
     * See ``AddModelToDiffusionDynamicsTask`` and ``AddFwdKinematicsToDynamicsTask``.
     *
     * By default, the diffusion dynamics task has no forward kinematics
     * model, so one must be added if the diffusion term depends on the
     * forward kinematics of the multibody.
     */
    void AddFwdKinematicsToDiffusionDynamicsTask(int32_t priority);

    /**
     * @brief Calls `SelfInit` once on each model in either dynamics task.
     */
    void SelfInit() override;

    /**
     * @brief Registers dynamics state and calls `Reset` once on each model in
     * either dynamics task.
     *
     * @param CurrentSimNanos The current simulation time in nanoseconds.
     */
    void Reset(uint64_t CurrentSimNanos) override;

    /**
     * @brief Integrates the dynamics up to the given time and writes output messages.
     *
     * @param callTime The current simulation time.
     */
    void UpdateState(uint64_t callTime) override;

    /**
     * @brief Computes the equations of motion for the system.
     *
     * This evaluates the dynamics task for the given time, which should
     * update the control values of actuators, the positions of constrained
     * joints... These information is translated, through MuJoCo, into
     * first derivatives of the joint states and the mass of bodies.
     *
     * Computes ``f`` in:
     *
     * \f[
     *     dx = f(t,x)\,dt
     * \f]
     *
     * where ``x`` represents the current state of the dynamics.
     *
     * @param t The current simulation time in seconds.
     * @param timeStep The integration time step.
     */
    void equationsOfMotion(double t, double timeStep) override;

    /**
     * @brief Computes the diffusion of the dynamics of the system.
     *
     * Only relevant for systems with stochastic dynamics.
     *
     * Computes ``g`` in:
     *
     * \f[
     *     dx = f(t,x)\,dt + g(t,x)\,dW
     * \f]
     *
     * where ``x`` represents the current state of the dynamics.
     */
    void equationsOfMotionDiffusion(double t, double timeStep) override;

    /**
     * @brief Prepares the system before actual integration.
     *
     * @param callTimeNanos The current simulation time.
     */
    void preIntegration(uint64_t callTimeNanos) override;

    /**
     * @brief Finalizes the system after integration.
     *
     * This performs forward kinematics on the final integrated
     * states. It may also perform an extra call to the equations
     * of motion if the `extraEoMCall` flag is `true`. This
     * can be useful if users want to record simulation values
     * that are computed during the dynamics task depending
     * on the final state.
     *
     * @param callTimeNanos The current simulation time.
     */
    void postIntegration(uint64_t callTimeNanos) override;

    /**
     * @brief Marks the model as needing recompilation.
     *
     * This should be called everytime one performs an action that
     * renders the existing MuJoCo model stale, such as when adding/deleting
     * bodies/sites/actuators...
     */
    void markAsNeedingToRecompileModel() { spec.markAsNeedingToRecompileModel(); }

    /**
     * @brief Checks if MuJoCo model constants are stale.
     *
     * MuJoCo model constants are values that are computed once
     * and cached on the MuJoCo model from other 'constant' values
     * input by the user. In MuJoCo, the mass of bodies is a 'constant',
     * thus updating it requires us to recompute the dependent 'constants'.
     *
     * @return True if the model constants are stale.
     */
    bool areMujocoModelConstStale() { return mjModelConstStale; }

    /**
     * @brief Marks MuJoCo model constants as stale.
     *
     * Should be called everytime the mass of a body is updated.
     *
     * See `areMujocoModelConstStale`.
     */
    void markMujocoModelConstAsStale() { mjModelConstStale = true; }

    /**
     * @brief Checks if forward kinematics are stale.
     *
     * Kinematics (the position/velocity of bodies and sites) are
     * stale when the joint state of the muli-body changes (since
     * the former depends on the latter).
     *
     * If kinematics are stale, this means that the current values
     * in the site position/velocity are not up to date with the
     * current joint states.
     *
     * @return True if forward kinematics are stale.
     */
    bool areKinematicsStale() { return forwardKinematicsStale; }

    /**
     * @brief Marks forward kinematics as stale.
     *
     * Should be called every time the position or velocity
     * of a joint is updated.
     */
    void markKinematicsAsStale() { forwardKinematicsStale = true; }

    /**
     * @brief Writes forward kinematics output messages.
     *
     * Writes the site state output messages with the current
     * values stored in the MuJoCo data.
     *
     * @warning This does NOT update the MuJoCo data itself, so
     * the written messages may still be stale! If you want to
     * forward the kinematics AND write the messages, call `MJFwdKinematics::fwdKinematics`
     *
     * @param CurrentSimNanos The current simulation time in nanoseconds.
     */
    void writeFwdKinematicsMessages(uint64_t CurrentSimNanos);

    /**
     * @brief Saves the current MuJoCo model to a file.
     *
     * XML export compiles pending specification changes before writing the file.
     *
     * @param filename The name of the file to save the model.
     * @throws BasiliskError If XML compilation or writing fails.
     */
    void saveToFile(std::string filename);

    /**
     * @brief Retrieves the MuJoCo model.
     *
     * @return Pointer to the MuJoCo model.
     */
    mjModel* getMujocoModel() { return this->spec.getMujocoModel(); }

    /**
     * @brief Retrieves the MuJoCo data.
     *
     * @return Pointer to the MuJoCo data.
     */
    mjData* getMujocoData() { return this->spec.getMujocoData(); }

    /**
     * @brief Retrieves the actuation state data, or `nullptr` if the model has no
     * actuator activation states or is not yet initialized.
     */
    StateData* getActState();

    /**
     * @brief Retrieves the bulk mass state data (one entry per body), or
     * `nullptr` if not yet initialized.
     *
     * Bodies address their own entry through their MuJoCo body id.
     */
    StateData* getMassState();

    /**
     * @brief Prints MuJoCo model debug information to a file.
     *
     * @param path The file path for debug output.
     */
    void printMujocoModelDebugInfo(const std::string& path);

  public:
    static const int FWD_KINEMATICS_PRIORITY = 10000; ///< Priority for default forward kinematics model.

    /** @brief Flag to run the equations of motion after integration.
     *
     * If `true`, calls `equationsOfMotion` once after integration has
     * finished, thus using the appropriate states. This won't impact
     * the dynamics of the object. However, it will re-compute any
     * messages output by the dynamics task with the final, proper,
     * state, which can be useful if users want to record messages
     * output by the models in this task. It will also recompute the
     * derivative of the states, which again can be useful if recording
     * accelerations.
     */
    bool extraEoMCall = false;

    /** @brief Flag to integrate free/ball-joint attitude quaternions at the full
     * order of the chosen Runge-Kutta method.
     *
     * If `false` (default), each attitude quaternion is advanced by a single
     * exponential map of the integrator's stage-averaged body rate. This is only
     * second-order accurate on SO(3) regardless of the RK method or any adaptive
     * tolerance (the error falls only as the task time step shrinks).
     *
     * If `true`, attitude quaternions are integrated as a four-component rate
     * `qdot = 0.5 * q (x) (0, omega)` evaluated per RK stage, so the attitude
     * inherits the method's full order (e.g. order 4 for RK4) and an adaptive
     * integrator's tolerance controls the attitude error. The result no longer
     * bit-matches MuJoCo's native stepper. Set before `InitializeSimulation`.
     */
    /** Select the qpos attitude policy before state topology is finalized. */
    void setHighOrderAttitudeIntegration(bool enabled);

    /** Return the configured qpos attitude policy mode. */
    bool getHighOrderAttitudeIntegration() const noexcept;

    Message<MJSceneStateMsgPayload>
        stateOutMsg; ///< Message with all the the scene's position, velocity, and actuators states.

    /**
     * @brief Returns the full position vector, matching the layout of
     * `mjData::qpos` (length `nq`).
     */
    Eigen::VectorXd assembleFullQpos();

    /** Companion to `assembleFullQpos`, for the qvel space (length `nv`). */
    Eigen::VectorXd assembleFullQvel();

  protected:
    /**
     * @brief Updates MuJoCo structs from the Basilisk `StateData` objects.
     */
    void updateMujocoArraysFromStates();

    /** Copy state buffers into already-compiled MuJoCo arrays. */
    void copyMujocoArraysFromStates(mjModel* model, mjData* data);

    /** Copy states and refresh mass-dependent MuJoCo constants. */
    void synchronizeMujocoFromStates(mjModel* model, mjData* data);

    /** Validate the complete bulk mass state before mutating MuJoCo. */
    void validateMujocoMassStates(const mjModel* model) const;

    /** Register MuJoCo-owned joint, mass, and activation state records. */
    std::array<size_t, 2> registerMujocoStates(const mjModel* model, bool highOrderAttitude);

    /** Register states requested by models on either dynamics task. */
    void registerTaskModelStates();

    /** Bind finalized joint buffer segments and seed or restore MuJoCo arrays. */
    void bindMujocoStateSegments(mjModel* model,
                                 mjData* data,
                                 bool topologyAlreadyFinalized,
                                 bool highOrderAttitude,
                                 const std::array<size_t, 2>& jointSlots);

    /** Reset each distinct model once and advance both task schedules. */
    void resetTaskModels(uint64_t currentSimNanos);

    /** Configure adaptive tolerances associated with MuJoCo state semantics. */
    void configureAdaptiveStateTolerances();

    /**
     * @brief Writes the values of the position, velocity, and actuators states to the `stateOutMsg` messages.
     *
     * @param CurrentSimNanos The current simulation time in nanoseconds.
     */
    void writeOutputStateMessages(uint64_t CurrentSimNanos);

    /** Write output using dimensions captured from the active compiled model. */
    void writeOutputStateMessages(uint64_t currentSimNanos, mjtSize nq, mjtSize nv, mjtSize na);

    /** Size staging output storage without mutating the published message. */
    void prepareOutputStateMessageStorage(mjtSize nq, mjtSize nv, mjtSize na);

    /** Fill already-sized pending output storage from finalized states. */
    void populateOutputStateMessagePayload(mjtSize nq, mjtSize nv, mjtSize na);

    /** Publish the already-prepared state payload. */
    void publishOutputStateMessage(uint64_t currentSimNanos);

  private:
    friend class MJSpec;
    friend class MJFwdKinematics;

    uint64_t stageTimestamp(double time) const;
    /** @brief Return the signed offset in seconds between a continuous stage and its callback tick.
     * @param time [s] Integrator stage time.
     * @param tick [ns] Callback timestamp from stageTimestamp().
     * @return The stage time minus the callback epoch in seconds.
     */
    double stageOffsetFromTick(double time, uint64_t tick) const;
    void validateIntegratedState() override;
    void publishIntegratedState(uint64_t tick) override;
    void runAcceptedStateCallbacks() override;
    bool canReuseAcceptedState();
    void evaluateDrift(double t, bool reuseAcceptedState);
    void publishAcceptedState();
    bool deferAcceptedCallbacks = false; //!< The integrator runs callbacks after every peer publishes.

    /** @brief Committed dimensions and joint kinds that a recompiled model must preserve.
     * These dimensions and addresses must match the fixed state layout.
     */
    struct MujocoTopology
    {
        bool registered = false;        ///< True after the first complete scene Reset.
        bool highOrderAttitude = false; ///< Quaternion derivative/policy mode captured at registration.
        mjtSize nq = 0;                 ///< Stored joint-position scalars.
        mjtSize nv = 0;                 ///< Joint-velocity scalars.
        mjtSize na = 0;                 ///< Actuator activation scalars.
        mjtSize nbody = 0;              ///< Body count, including the world body.
        std::vector<int> jointTypes;    ///< Joint kinds in compiled model order.

        /** @brief Capture model dimensions and the selected quaternion policy. */
        static MujocoTopology capture(const mjModel& model, bool highOrderAttitude);
        /** @brief Check dimensions and joint kinds without allocating. */
        bool matches(const mjModel& model) const noexcept;
    };

    /** Reject scene/spec topology changes while raw MuJoCo pointers are held. */
    void requireSceneMutationAllowed(const char* operation) const;

    /**
     * Copy changed joint states into MuJoCo and refresh position/velocity
     * quantities. Returns whether a refresh was performed.
     */
    bool updateForwardKinematicsFromStates(mjModel* model, mjData* data);

    /** Register and bind state storage against an already compiled model. */
    void registerAndBindDynamicsState(mjModel* model, mjData* data, bool topologyAlreadyFinalized);

    bool highOrderAttitudeIntegration = false;        ///< Requested quaternion policy, fixed with state topology.
    bool sceneMutationBlocked = false;                ///< Blocks mutation while callbacks borrow scene/model pointers.
    MJSceneStateMsgPayload outputStateMessagePayload; ///< Reusable pending payload, filled before publication.
    MujocoTopology modelTopology; ///< Accepted MuJoCo layout checked before replacement compilation commits.

    /** @brief Check a candidate compiled model against finalized state topology. */
    bool modelTopologyMatches(const mjModel& candidate) const;

  protected:
    MJSpec spec;                        ///< `MJSpec` (MuJoCo model specification wrapper) associated with this scene.
    bool mjModelConstStale = false;     ///< Flag indicating stale model constants.
    bool forwardKinematicsStale = true; ///< Flag indicating stale forward kinematics.
    bool firstDynamicsCall = true;      ///< Flag to track if this is the first equationsOfMotion evaluation.

    SysModelTask dynamicsTask; ///< Task managing models involved in the dynamics of this scene.
    SysModelTask
        dynamicsDiffusionTask; ///< Task managing models involved in the diffusion stochastic dynamics of this scene.
    std::vector<std::unique_ptr<SysModel>>
        ownedSysModel; ///< System models that should be cleared on this scene destruction.

    StateData* massState = nullptr;                ///< Bulk mass state (one entry per body).
    StateData* actState = nullptr;                 ///< Bulk actuator state (entire `act`).
    StateBufferSegment jointQposStateSegment;      ///< Joint-bound qpos buffer span.
    StateBufferSegment jointQvelStateSegment;      ///< Joint-bound qvel buffer span.
    StateBufferSegment jointQposDerivativeSegment; ///< Native qpos tangent span.
    StateBufferSegment jointQvelDerivativeSegment; ///< Joint qacc output span.
};

#endif
