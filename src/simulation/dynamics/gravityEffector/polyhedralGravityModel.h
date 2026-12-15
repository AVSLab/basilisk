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

#ifndef POLY_GRAVITY_MODEL_H
#define POLY_GRAVITY_MODEL_H

#include "simulation/dynamics/_GeneralModuleFiles/gravityModel.h"
#include <Eigen/Dense>
#include <optional>
#include <string>
#include <vector>

class GravBodyData;

/** @brief Constant-density polyhedral gravity model.
 *
 * In this class, a polyhedron is defined by its triangular facets.
 * Each facet is defined by three vertices (they are triangles), and
 * each vertex is defined by its position relative to the center of
 * mass of the body. The mesh must be closed and consistently outward oriented.
 * Signed tetrahedral volumes support bodies that are not star-shaped about
 * their center of mass.
 */
class PolyhedralGravityModel : public GravityModel
{
  public:
    /** @brief Initialize all parameters necessary for the computation of gravity.
     *
     * The attribute `muBody` must be set separately.
     * Previous facet and edge dyads are discarded on every call, including retries.
     *
     * @return An empty optional on success, or an error message if vertex or facet
     * data is missing, a vertex index is out of range, an edge is not shared by exactly
     * two distinct facets, or the total signed volume is non-positive or non-finite.
     * @note These checks do not validate non-degenerate geometry or local facet winding.
     */
    std::optional<std::string> initializeParameters() override;

    /** @brief Initialize all parameters using the body's gravitational parameter.
     *
     * The attribute `muBody` is read from the given `GravBodyData`.
     * Previous facet and edge dyads are discarded on every call, including retries.
     *
     * @param body Body supplying the gravitational parameter.
     * @return An empty optional on success, or an error message if vertex or facet
     * data is missing, a vertex index is out of range, an edge is not shared by exactly
     * two distinct facets, or the total signed volume is non-positive or non-finite.
     * @note These checks do not validate non-degenerate geometry or local facet winding.
     */
    std::optional<std::string> initializeParameters(const GravBodyData& body) override;

    /** @brief Compute polyhedral gravity acceleration.
     *
     * @param pos_BP_P Position relative to the body in its body-fixed frame [m].
     * @return Acceleration in the body-fixed frame [m/s^2].
     * @throw BasiliskError If initialization has not succeeded, mesh dimensions changed,
     * or a facet references a vertex outside the vertex table.
     */
    Eigen::Vector3d computeField(const Eigen::Vector3d& pos_BP_P) const override;

    /** @brief Compute polyhedral specific gravitational potential energy.
     *
     * @param pos_BP_P Position relative to the body in its body-fixed frame [m].
     * @return Specific potential energy, approaching `-muBody/r` at infinity [m^2/s^2].
     * @throw BasiliskError If initialization has not succeeded, mesh dimensions changed,
     * or a facet references a vertex outside the vertex table.
     * @note This is the negative of the positive potential in the Werner and Scheeres formulation.
     */
    double computePotentialEnergy(const Eigen::Vector3d& pos_BP_P) const override;

    /** Always returns true: the field is evaluated from the body's facet geometry
     * in the body-centred rotating frame, so it depends on the body orientation.
     *
     * A polyhedral model represents an irregular (generally non-axisymmetric)
     * shape, so the body orientation must be known to evaluate the field
     * correctly. Without a planet-orientation message the body is treated as
     * non-rotating, which produces spurious results (issue #1352).
     */
    bool dependsOnOrientation() const override { return true; }

    /** @brief Check the gravitational parameter copied during body initialization.
     * @param mu Current gravitational parameter of the body [m^3/s^2].
     * @return True if @c muBody equals @c mu exactly.
     */
    bool matchesBodyMu(double mu) const override { return this->muBody == mu; }

  private:
    /** @brief Check that the last initialization succeeded and mesh indices are safe to use.
     * @throw BasiliskError If the mesh is uninitialized, resized, or has invalid vertex indices.
     */
    void checkInitialized() const;

    /** @brief Build facet data and validate vertex indices and edge connectivity.
     * @return An empty optional on success, or an error message for invalid mesh connectivity.
     */
    std::optional<std::string> initializeFacets();
    void initializeEdges();

    /** @brief Record an edge without exceeding storage or overwriting a second facet.
     * @param edge Zero-based vertex indices of the edge.
     * @param[in,out] idxEdge Number of unique edges stored; incremented for a new edge.
     * @param idxFacet Zero-based index of the facet containing the edge.
     * @return An empty optional on success, or an error message for invalid edge connectivity.
     */
    std::optional<std::string> addEdge(Eigen::Vector2i edge, Eigen::Index& idxEdge, int idxFacet);

  public:
    double muBody = 0; /**< [m^3/s^2] Gravitation parameter for the planet */

    /**
     * This matrix contains the position of every vertex of this
     * polyhedron, in meters. Each row corresponds to a different
     * vertex, while each column corresponds to x, y, z respectively.
     */
    Eigen::MatrixX3d xyzVertex;

    /** @brief One-based vertex indices of the triangular facets.
     *
     * Each row contains three numbers, each corresponding to the
     * index of a vertex, as defined in xyzVertex. These three
     * vertices define a single facet of the polyhedron.
     *
     * Note that the order of the vertex index is important: the facets
     * must all be outward pointing and form a closed surface. Individual signed
     * tetrahedral volumes may be negative, but their total must be positive.
     */
    Eigen::MatrixX3i orderFacet;

  private:
    Eigen::Index initializedVertexCount = 0; ///< Zero until all facet and edge data are ready.

    double volPoly = 0; /**< [m^3] Volume of the polyhedral */

    /**
     * This matrix contains the outward normal of each facet [-].
     */
    Eigen::MatrixX3d normalFacet;

    /**
     * This matrix contains the center of each facet [m].
     */
    Eigen::MatrixX3d xyzFacet;

    /**
     * This matrix contains the vertex initial and final indexes
     * for each edge [-].
     */
    Eigen::MatrixXi edgeVertex;

    /**
     * This matrix contains the shared facet indexes for each
     * edge [-]
     */
    Eigen::MatrixXi edgeFacet;

    /**
     * This vector contains the length of each edge [m]
     */
    Eigen::VectorXd edgeLength;

    /**
     * The entries of this vector correspond to the
     * facet normal dyad product nf nf' [-]
     */
    std::vector<Eigen::Matrix3d> FfDyad;

    /**
     * The entries of this vector correspond to the
     * edge dyad product as nFA n12' + nFB n21'
     * (Figure 7 Werner&Scheeres 1996) [-]
     */
    std::vector<Eigen::Matrix3d> EeDyad;
};

#endif /* POLY_GRAVITY_MODEL_H */
