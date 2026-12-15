/*
 ISC License

 Copyright (c) 2023, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#include "pointMassGravityModel.h"
#include "gravityEffector.h"

std::optional<std::string> PointMassGravityModel::initializeParameters(const GravBodyData& body)
{
    this->muBody = body.mu;
    return this->initializeParameters();
}

Eigen::Vector3d PointMassGravityModel::computeField(const Eigen::Vector3d& position_planetFixed) const
{
    // A disabled source contributes nothing even at a coincident central body.
    if (this->muBody == 0.0) {
        return Eigen::Vector3d::Zero();
    }
    const double rMag = position_planetFixed.norm();
    return -position_planetFixed * this->muBody / (rMag * rMag * rMag);
}

double PointMassGravityModel::computePotentialEnergy(const Eigen::Vector3d& positionWrtPlanet_N) const
{
    if (this->muBody == 0.0) {
        return 0.0; // [m^2/s^2]
    }
    return -this->muBody / positionWrtPlanet_N.norm();
}
