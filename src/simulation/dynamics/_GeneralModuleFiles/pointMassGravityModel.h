/*
 ISC License

 Copyright (c) 2023, Autonomous Vehicle Systems Lab, University of Colorado at
 Boulder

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

#ifndef POINT_MASS_GRAVITY_MODEL_H
#define POINT_MASS_GRAVITY_MODEL_H

#include "gravityModel.h"

#include <Eigen/Dense>
#include <optional>
#include <string>

class GravBodyData;

/**
 * The point mass gravity model
 */
class PointMassGravityModel : public GravityModel
{
  public:
    /** Does nothing, as the point-mass gravity model has no parameters other than
     * `muBody`, which must be set separately */
    std::optional<std::string> initializeParameters() override { return {}; };

    /** Reads the only necessary parameter (`muBody`) from the given `GravBodyData`*/
    std::optional<std::string> initializeParameters(const GravBodyData&) override;

    /** @brief Compute point-mass gravity acceleration.
     *
     * @param position_planetFixed Position relative to the body in its body-fixed frame [m].
     * @return Acceleration in the body-fixed frame [m/s^2]. A zero gravitational parameter
     * gives zero acceleration even at the origin.
     */
    Eigen::Vector3d computeField(const Eigen::Vector3d& position_planetFixed) const override;

    /** @brief Compute point-mass specific potential energy.
     *
     * @param positionWrtPlanet_N Position relative to the body in its body-fixed frame [m].
     * @return Specific potential energy `-muBody/r`, with zero at infinity [m^2/s^2].
     * A zero gravitational parameter gives zero potential energy even at the origin.
     * @note The historical parameter name is retained for Python keyword compatibility.
     *       This radial potential is independent of the position frame's orientation.
     */
    double computePotentialEnergy(const Eigen::Vector3d& positionWrtPlanet_N) const override;

    /** @brief Check the gravitational parameter copied during body initialization.
     * @param mu Current gravitational parameter of the body [m^3/s^2].
     * @return True if @c muBody equals @c mu exactly.
     */
    bool matchesBodyMu(double mu) const override { return this->muBody == mu; }

  public:
    double muBody = 0; /**< [m^3/s^2] Gravitation parameter for the planet */
};

#endif /* POINT_MASS_GRAVITY_MODEL_H */
