/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef THRUSTER_MOUNT_FLOW_H
#define THRUSTER_MOUNT_FLOW_H

#include "simulation/dynamics/_GeneralModuleFiles/dynParamManager.h"
#include <Eigen/Core>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace thrusterMountFlow {
/** @brief Account for the flow of all nozzles that first match during one pose sample. */
class Sample
{
  public:
    /** @brief Weak references to the connected tanks' instantaneous flow updates. */
    using TankCallbacks = std::vector<std::weak_ptr<std::function<void(double)>>>;

    /** @brief Track the first matches during one pose sample.
     * @param frame Accepted parent frame.
     * @param callbacks Flow readers owned by the connected tanks.
     * @param time [s] Accepted parent time.
     */
    Sample(const DynParamManager::InertialFrame& frame, const TankCallbacks& callbacks, double time)
        : initialFlow(frame.initialMountFlow)
        , tanks(callbacks)
        , time(time)
    {
    }

    /** @brief Sample current leak and command inputs before enabling any new nozzles. */
    void beforeMatch()
    {
        if (!this->matched && this->initialFlow && !this->tanks.empty()) {
            this->refreshTanks();
            this->previousRate_B = this->initialFlow->sampleRate();
        }
        this->matched = true;
    }

    /** @brief Refresh instantaneous rates without changing the mass used in the completed interval.
     * @tparam UpdateFlow Callable accepting the sample time in seconds.
     * @param updateFlow Evaluate this thruster set's flow at the accepted time in seconds.
     */
    template<typename UpdateFlow>
    void afterMatches(UpdateFlow updateFlow) const
    {
        if (!this->matched) {
            return;
        }
        updateFlow(this->time);
        this->refreshTanks();
        if (this->previousRate_B) {
            this->initialFlow->applyChange(*this->previousRate_B);
        }
    }

  private:
    /** @brief Refresh each connected tank that is still alive. */
    void refreshTanks() const
    {
        for (const auto& callback : this->tanks) {
            if (const auto refresh = callback.lock()) {
                (*refresh)(this->time);
            }
        }
    }

    const std::optional<DynParamManager::InitialMountFlow>& initialFlow; //!< Parent callbacks at the reset epoch.
    const TankCallbacks& tanks;                                          //!< Tanks supplying this set of nozzles.
    double time;                                                         //!< [s] Accepted parent time.
    bool matched = false;                                                //!< At least one new mount was found.
    std::optional<Eigen::Vector3d> previousRate_B; //!< [m/s] Center-of-mass rate before the first match.
};
} // namespace thrusterMountFlow

#endif
