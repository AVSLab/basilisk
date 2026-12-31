/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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
#include "simulation/environment/spiceInterface/spiceInterface.h"
#include "SpiceUsr.h"
#include "architecture/messaging/ownedMessage.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include "architecture/utilities/simDefinitions.h"
#include "spiceInterface.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <sstream>
#include <string.h>
#include <utility>

namespace {
constexpr double julianDateJ2000 = 2451545.0; //!< [d] Julian date of the J2000 epoch
constexpr double secondsPerDay = 86400.0;     //!< [s] Seconds in a Julian day

/**
 * RAII guard for SPICE error mode.
 *
 * Sets SPICE error action to RETURN while the guard is alive so that
 * calls report failures via failed_c() instead of aborting. Restores
 * the previous error action on destruction. Printing is left untouched.
 */
struct SpiceErrorModeGuard
{
    char oldAction[32];

    SpiceErrorModeGuard()
    {
        erract_c("GET", sizeof(oldAction), oldAction);
        SpiceChar action[] = "RETURN";
        erract_c("SET", 0, action);
    }

    ~SpiceErrorModeGuard() { erract_c("SET", 0, oldAction); }
};

/**
 * Normalize a file system path to a canonical absolute string.
 *
 * Used to key kernels so that one physical file maps to a single
 * cache entry even if referenced through different relative paths.
 */
std::string absolutize(const std::filesystem::path& path)
{
    return std::filesystem::absolute(path).lexically_normal().string();
}

//! Uppercase-normalized body name, used as the reconstruction map key (case-insensitive).
std::string normalizeBodyName(const std::string& name)
{
    std::string out = name;
    std::transform(
        out.begin(), out.end(), out.begin(), [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
    return out;
}
}

/*! @brief Opt-in SPICE query reconstruction state for SpiceInterface (PIMPL).
 *
 * Holds, per planet and per channel, the reconstruction configuration and a rolling cache of
 * SPICE "knots", and does the interpolation/extrapolation. It lives entirely in this translation
 * unit so the SpiceInterface header carries only an opaque pointer (no Eigen/STL internals and no
 * SWIG guards). It reads the owning interface's frame/observer settings and logs through it, but
 * owns all reconstruction-specific state itself. */
class SpiceInterface::SpiceReconstruction
{
  public:
    //! Construct bound to the owning interface (used for frame/observer settings and logging).
    explicit SpiceReconstruction(SpiceInterface& owner)
        : owner(owner)
    {
    }

    /*! How a channel (position or orientation) of a planet is produced. */
    enum class ChannelMode
    {
        Exact,       //!< query SPICE at the exact time every call (the default)
        Reconstruct, //!< reconstruct from a coarse cached knot grid
        Disabled     //!< emit the trivial default (zero position / identity attitude), no SPICE query
    };

    /*! Reconstruction configuration for one channel. */
    struct ChannelCfg
    {
        ChannelMode mode = ChannelMode::Exact;               //!< how this channel is produced
        uint64_t knotStep = SpiceInterface::defaultKnotStep; //!< [ns] absolute-time knot spacing
        int nKnots = 2;                                      //!< stencil size / polynomial order; clamped to >= 1
        bool useVelocity = true; //!< match the SPICE velocity at each knot (Hermite) vs positions only (Lagrange)
        bool interpolate = true; //!< bracket with past+future knots (interp) vs past-only (extrapolation)
    };

    /*! One cached position knot: translation state at a knot epoch. */
    struct PosKnot
    {
        Eigen::Vector3d pos = Eigen::Vector3d::Zero(); //!< [m]
        Eigen::Vector3d vel = Eigen::Vector3d::Zero(); //!< [m/s]
        bool ok = false; //!< true once a SPICE query succeeded; a false (fallback) knot is re-queried
    };
    /*! One cached orientation knot: planet-fixed-relative-to-inertial DCM and angular velocity. */
    struct OrientKnot
    {
        Eigen::Matrix3d dcm = Eigen::Matrix3d::Identity(); //!< J20002Pfix
        Eigen::Vector3d omega = Eigen::Vector3d::Zero();   //!< [rad/s] Angular velocity in planet-fixed coordinates
        bool ok = false; //!< true once a SPICE query succeeded; a false (fallback) knot is re-queried
    };

    /*! Per-planet reconstruction state: independent position and orientation channels, each with
     * its own config and rolling knot cache. SPICE-query tallies live on the owning SpiceInterface
     * (SpiceInterface::spiceQueryCounts), so they cover the exact path as well as knot fills. */
    struct PlanetInterp
    {
        ChannelCfg posCfg;                      //!< position-channel configuration
        ChannelCfg orientCfg;                   //!< orientation-channel configuration
        std::map<long, PosKnot> posKnots;       //!< cached position knots, keyed by knot index
        std::map<long, OrientKnot> orientKnots; //!< cached orientation knots, keyed by knot index
        bool warnedOrientSpacing = false;       //!< warned about an ambiguous knot interval for this configuration
    };

    //! Look up (creating if absent) the entry for a planet name.
    PlanetInterp& entry(const std::string& planetName) { return this->planets[normalizeBodyName(planetName)]; }

    //! Find an existing entry, or nullptr if the planet is not configured.
    PlanetInterp* find(const std::string& planetName)
    {
        auto it = this->planets.find(normalizeBodyName(planetName));
        return (it == this->planets.end()) ? nullptr : &it->second;
    }

    //! Validate knotStep and set one channel of a planet to Reconstruct mode with the given knobs.
    //! A zero knotStep is rejected (logged, channel left unchanged), shared by the two setters.
    void configure(const std::string& planetName,
                   ChannelCfg PlanetInterp::* channel,
                   uint64_t knotStep,
                   int nKnots,
                   bool useVelocity,
                   bool interpolate)
    {
        if (knotStep == 0) {
            owner.bskLogger.bskError("spiceInterface: knotStep must be positive for planet '%s'.", planetName.c_str());
            return;
        }
        PlanetInterp& pi = entry(planetName);
        ChannelCfg& cfg = pi.*channel;
        cfg.mode = ChannelMode::Reconstruct;
        cfg.knotStep = knotStep;
        cfg.nKnots = std::max(1, nKnots);
        cfg.useVelocity = useVelocity;
        cfg.interpolate = interpolate;
        // Cached knots are keyed by integer index on the OLD grid, so a changed knotStep would make
        // those indices map to different epochs; drop this channel's cache so it re-queries fresh.
        if (channel == &PlanetInterp::posCfg) {
            pi.posKnots.clear();
        } else {
            pi.orientKnots.clear();
            pi.warnedOrientSpacing = false;
        }
    }

    //! Anchor the knot grid at the given init epoch (ET seconds past J2000) without touching the
    //! caches. Used when reconstruction is first enabled AFTER Reset has already set the epoch, so
    //! a setter called between two ExecuteSimulation() segments does not leave et0 at 0.
    void setEpoch(double et0) { this->et0 = et0; }

    //! Anchor the knot grid at the init epoch and clear every cache (called from Reset). Also
    //! validates configured names against the planets added, and warns if orientation
    //! reconstruction was requested for a body with no orientation frame.
    void reset(double et0, const std::vector<SpicePlanetStateMsgPayload>& planetData)
    {
        this->et0 = et0;
        std::vector<std::string> stale; // configured names not among the current planets
        for (auto& kv : this->planets) {
            kv.second.posKnots.clear();
            kv.second.orientKnots.clear();

            bool found = false, orientCapable = false;
            for (const auto& pd : planetData) {
                if (normalizeBodyName(pd.PlanetName) == kv.first) {
                    found = true;
                    orientCapable = (pd.computeOrient != 0);
                    break;
                }
            }
            // Misconfiguration is a warning, not a fatal error: leave the affected channel on the
            // exact/identity path and keep running (bskError would throw and abort the sim).
            if (!found) {
                owner.bskLogger.bskLog(BSK_WARNING,
                                       "spiceInterface: planet '%s' was configured "
                                       "for reconstruction but was not added via addPlanetNames; ignoring it.",
                                       kv.first.c_str());
                stale.push_back(kv.first);
            } else if (kv.second.orientCfg.mode == ChannelMode::Reconstruct && !orientCapable) {
                owner.bskLogger.bskLog(BSK_WARNING,
                                       "spiceInterface: planet '%s' orientation "
                                       "reconstruction was requested, but the body has no orientation frame "
                                       "(computeOrient is off); leaving orientation on the exact (identity) path.",
                                       kv.first.c_str());
                kv.second.orientCfg.mode = ChannelMode::Exact;
            }
        }
        // Drop configs for planets no longer present, so the map shrinks on reconfiguration
        // rather than re-warning about the same stale name every Reset.
        for (const auto& key : stale) {
            this->planets.erase(key);
        }
    }

    //! Local knot coordinate kf for sim time tNanos on a grid of knotStep ns, computed from
    //! integer nanoseconds so that a time exactly on a knot yields an exact integer kf (no
    //! double-rounding to the wrong interval, which matters when knotStep is a multiple of dt).
    static double knotCoord(uint64_t tNanos, uint64_t knotStep)
    {
        uint64_t k = tNanos / knotStep;       // exact integer floor for tNanos >= 0
        uint64_t rem = tNanos - k * knotStep; // exact remainder
        return static_cast<double>(k) + static_cast<double>(rem) / static_cast<double>(knotStep);
    }

    //! Fill position/velocity at sim time tNanos per the channel mode. Returns true if handled
    //! (Reconstruct or Disabled); false means the caller should run the exact SPICE path.
    bool position(PlanetInterp& pi, const std::string& planetName, uint64_t tNanos, double posOut[3], double velOut[3])
    {
        if (pi.posCfg.mode == ChannelMode::Exact) {
            return false;
        }
        if (pi.posCfg.mode == ChannelMode::Disabled) {
            posOut[0] = posOut[1] = posOut[2] = 0.0;
            velOut[0] = velOut[1] = velOut[2] = 0.0;
            return true;
        }

        const ChannelCfg& cfg = pi.posCfg;
        // Local knot coordinate (exact-integer at knot boundaries); kdSec is the knot spacing in
        // seconds, used to convert per-knot-unit derivatives back to per-second.
        const double kf = knotCoord(tNanos, cfg.knotStep);
        const double kdSec = static_cast<double>(cfg.knotStep) * NANO2SEC;
        std::vector<long> idx = buildStencil(kf, cfg.nKnots, cfg.interpolate);
        // If any stencil knot could not be queried (e.g. a look-ahead knot past kernel coverage),
        // do NOT interpolate through a bogus fallback: return false so the caller does an exact
        // SPICE query at the current time, which may still be within coverage.
        bool allOk = true;
        for (long i : idx) {
            allOk &= ensurePosKnot(pi, planetName, i, kdSec);
        }
        if (!allOk) {
            return false;
        }

        // Confluent Newton nodes: each knot repeated when matching velocity (Hermite), the
        // velocity scaled to knot-spacing units so the polynomial derivative is per-knot-unit.
        const int reps = cfg.useVelocity ? 2 : 1;
        const size_t nNodes = idx.size() * static_cast<size_t>(reps);
        std::vector<double> z;
        std::vector<Eigen::Vector3d> val, der;
        z.reserve(nNodes);
        val.reserve(nNodes);
        der.reserve(nNodes);
        for (long i : idx) {
            const PosKnot& kn = pi.posKnots.at(i); // ensured above; .at() fails loudly if not
            for (int r = 0; r < reps; ++r) {
                z.push_back(static_cast<double>(i));
                val.push_back(kn.pos);
                der.push_back(kn.vel * kdSec);
            }
        }
        Eigen::Vector3d dPos_dk;
        Eigen::Vector3d pos = newtonEval(newtonCoeffs(val, der, z), z, kf, &dPos_dk);
        // Emitted velocity = d/dt of the SAME polynomial that produced the position, so a
        // downstream Euler step stays self-consistent.
        Eigen::Vector3d vel = dPos_dk / kdSec;
        posOut[0] = pos[0];
        posOut[1] = pos[1];
        posOut[2] = pos[2];
        velOut[0] = vel[0];
        velOut[1] = vel[1];
        velOut[2] = vel[2];
        return true;
    }

    //! Fill DCM/DCM_dot at sim time tNanos per the channel mode. Returns true if handled
    //! (Reconstruct or Disabled); false means the caller should run the exact SPICE path.
    bool orientation(PlanetInterp& pi,
                     const std::string& planetName,
                     const std::string& planetFrame,
                     uint64_t tNanos,
                     double dcmOut[3][3],
                     double dcmDotOut[3][3])
    {
        if (pi.orientCfg.mode == ChannelMode::Exact) {
            return false;
        }
        if (pi.orientCfg.mode == ChannelMode::Disabled) {
            m33SetIdentity(dcmOut);
            m33SetZero(dcmDotOut);
            return true;
        }

        const ChannelCfg& cfg = pi.orientCfg;
        const double kf = knotCoord(tNanos, cfg.knotStep);
        const double kdSec = static_cast<double>(cfg.knotStep) * NANO2SEC;
        std::vector<long> idx = buildStencil(kf, cfg.nKnots, cfg.interpolate);
        // If any stencil knot could not be queried (e.g. a look-ahead knot past kernel coverage),
        // do NOT interpolate through a bogus fallback: return false so the caller does an exact
        // sxform query at the current time, which may still be within coverage.
        bool allOk = true;
        for (long i : idx) {
            allOk &= ensureOrientKnot(pi, planetName, planetFrame, i, kdSec);
        }
        if (!allOk) {
            return false;
        }

        // A PRV fit needs a continuous branch about its first knot. Keep the local pair when
        // the longer stencil could cross pi. If the pair itself is ambiguous, query SPICE.
        if (idx.size() > 2 && spansHalfTurn(pi, idx, kdSec)) {
            idx = buildStencil(kf, 2, cfg.interpolate);
        }
        if (idx.size() == 2 && spansHalfTurn(pi, idx, kdSec)) {
            if (!pi.warnedOrientSpacing) {
                owner.bskLogger.bskLog(BSK_WARNING,
                                       "spiceInterface: '%s' may rotate half a turn or more between orientation knots. "
                                       "Using exact SPICE for this interval. Reduce knotStep for reconstruction.",
                                       planetName.c_str());
                pi.warnedOrientSpacing = true;
            }
            return false;
        }

        // Base knot = the first stencil index, fixed for the WHOLE stencil. Lift each knot's
        // rotation to the tangent space about the base as a principal rotation vector (PRV) and
        // interpolate the PRV. The base must be constant across the stencil interval: PRV
        // polynomials taken about different bases are not equivalent for noncommuting rotations, so
        // a base that flipped mid-interval (e.g. "nearest knot", which switches at the half-knot)
        // would make the reconstructed DCM/rate jump there for a tumbler. Anchoring on idx[0]
        // instead keeps the reconstructed DCM a single smooth function of kf across the interval;
        // the rate is then a finite difference of THAT same function, keeping (dcm, dcmDot)
        // self-consistent without the delicate analytic PRV-rate -> omega inversion.
        const long base = idx[0];
        const Eigen::Matrix3d Cb = pi.orientKnots.at(base).dcm; // ensured above; .at() fails loudly

        const int reps = cfg.useVelocity ? 2 : 1;
        const size_t nNodes = idx.size() * static_cast<size_t>(reps);
        std::vector<double> z;
        std::vector<Eigen::Vector3d> theta, dtheta;
        z.reserve(nNodes);
        theta.reserve(nNodes);
        dtheta.reserve(nNodes);
        for (long i : idx) {
            const OrientKnot& kn = pi.orientKnots.at(i); // ensured above; .at() fails loudly
            Eigen::Matrix3d Rj = kn.dcm * Cb.transpose();
            double Rj_c[3][3];
            eigenMatrix3d2CArray(Rj, &Rj_c[0][0]);
            double theta_j_c[3];
            C2PRV(Rj_c, theta_j_c);
            Eigen::Vector3d theta_j(theta_j_c[0], theta_j_c[1], theta_j_c[2]);

            Eigen::Vector3d dtheta_j = Eigen::Vector3d::Zero();
            if (cfg.useVelocity) {
                // Rj has the same angular velocity as the knot because Cb is constant.
                // Map it to the PRV rate, using the B(0)=I limit at the base knot.
                if (theta_j.norm() < 1.0e-7) {
                    dtheta_j = kn.omega;
                } else {
                    Eigen::Vector3d omega = kn.omega;
                    dPRV(theta_j_c, omega.data(), dtheta_j.data());
                }
                dtheta_j *= kdSec;
            }

            for (int r = 0; r < reps; ++r) {
                z.push_back(static_cast<double>(i));
                theta.push_back(theta_j);
                dtheta.push_back(dtheta_j);
            }
        }

        // Newton coefficients depend only on the nodes, so build them ONCE and reuse across the
        // three DCM samples below (kf, kf +/- h) -- the O(n^2) divided-difference table is not
        // rebuilt per sample. Absolute planet-fixed DCM at local coordinate kfEval on this stencil:
        const std::vector<Eigen::Vector3d> coef = newtonCoeffs(theta, dtheta, z);
        auto dcmAt = [&](double kfEval) -> Eigen::Matrix3d {
            Eigen::Vector3d th = newtonEval(coef, z, kfEval, nullptr);
            double th_c[3] = { th[0], th[1], th[2] };
            double Rrel_c[3][3];
            PRV2C(th_c, Rrel_c);
            return c2DArray2EigenMatrix3d(Rrel_c) * Cb;
        };

        Eigen::Matrix3d dcm = dcmAt(kf);
        eigenMatrix3d2CArray(dcm, &dcmOut[0][0]);

        // J20002Pfix_dot = d(dcm)/dt via a central difference of the same interpolant on this
        // stencil (d/dt = d/dk / kdSec). h is in KNOT units (a fixed fraction of a knot), so it is
        // scale-invariant in knotStep: small enough to resolve the polynomial slope, large enough
        // to avoid float cancellation, independent of the absolute knot spacing. The node set
        // (theta, dtheta, z) is fixed for this call, so dcmAt is well-defined for kf +/- h even
        // when kf is near a knot boundary (the rate is consistent with the reconstruction used at
        // THIS call, which is what a downstream Euler sub-step consumes).
        const double h = 1.0e-5;
        Eigen::Matrix3d dcmDot = (dcmAt(kf + h) - dcmAt(kf - h)) / (2.0 * h * kdSec);
        eigenMatrix3d2CArray(dcmDot, &dcmDotOut[0][0]);
        return true;
    }

  private:
    //! Estimate angular travel from the attitudes and angular rates at successive knots.
    static bool spansHalfTurn(const PlanetInterp& pi, const std::vector<long>& idx, double stepSeconds)
    {
        double travel = 0.0; // [rad]
        for (size_t j = 1; j < idx.size(); ++j) {
            const OrientKnot& a = pi.orientKnots.at(idx[j - 1]);
            const OrientKnot& b = pi.orientKnots.at(idx[j]);
            // Transpose the relative DCM so the short arc has the sign of physical angular velocity.
            const Eigen::AngleAxisd arc(a.dcm * b.dcm.transpose());
            // The rotation axis has the same components in both endpoint frames.
            const double projected = 0.5 * stepSeconds * (a.omega.dot(arc.axis()) + b.omega.dot(arc.axis())); // [rad]
            // Along this axis the two candidate turns are angle and angle - 2*pi.
            // If the mean sampled rate favors the longer turn, the short arc is ambiguous.
            if (arc.angle() - projected >= MPI) {
                return true;
            }
            travel += std::max(arc.angle(), stepSeconds * std::max(a.omega.norm(), b.omega.norm()));
        }
        return travel >= MPI - 1.0e-12; // [rad] Allow for roundoff at a half-turn.
    }

    //! Query + cache position knot k (spkezr_c, metres). Re-queries a previously-failed
    //! (fallback) knot so a transient / out-of-coverage failure does not poison the cache.
    //! Returns true if knot k holds a good (successfully queried) sample.
    bool ensurePosKnot(PlanetInterp& pi, const std::string& planetName, long k, double stepSeconds)
    {
        auto it = pi.posKnots.find(k);
        if (it != pi.posKnots.end() && it->second.ok) {
            return true; // already have a good knot; a stored fallback (ok==false) falls through
        }
        const double et = this->et0 + static_cast<double>(k) * stepSeconds; // [s] past J2000
        double lighttime;
        double localState[6];
        // Reconstruction may request a future knot (interpolate=true); guard against a query past
        // kernel coverage aborting the process, exactly as SpiceKernel does elsewhere.
        SpiceErrorModeGuard guard;
        spkezr_c(planetName.c_str(),
                 et,
                 owner.referenceBase.c_str(),
                 "NONE",
                 owner.zeroBase.c_str(),
                 localState,
                 &lighttime);
        PosKnot kn;
        if (failed_c()) {
            reset_c();
            owner.bskLogger.bskLog(BSK_WARNING,
                                   "spiceInterface: position knot query failed for "
                                   "'%s' at ET %g; using zero state for that knot (will retry on later calls).",
                                   planetName.c_str(),
                                   et);
        } else {
            kn.pos = Eigen::Vector3d(localState[0], localState[1], localState[2]) * 1000.0;
            kn.vel = Eigen::Vector3d(localState[3], localState[4], localState[5]) * 1000.0;
            kn.ok = true;
        }
        pi.posKnots[k] = kn;
        owner.countSpiceQuery(planetName, true);
        evictKnots(pi.posKnots, pi.posCfg.nKnots, k);
        return kn.ok;
    }

    //! Query + cache orientation knot k (sxform_c). Re-queries a previously-failed (fallback)
    //! knot so a transient / out-of-coverage failure does not poison the cache.
    //! Returns true if knot k holds a good (successfully queried) sample.
    bool ensureOrientKnot(PlanetInterp& pi,
                          const std::string& planetName,
                          const std::string& planetFrame,
                          long k,
                          double stepSeconds)
    {
        auto it = pi.orientKnots.find(k);
        if (it != pi.orientKnots.end() && it->second.ok) {
            return true; // already have a good knot; a stored fallback (ok==false) falls through
        }
        double et = this->et0 + static_cast<double>(k) * stepSeconds; // [s]
        double aux[6][6];
        SpiceErrorModeGuard guard;
        sxform_c(owner.referenceBase.c_str(), planetFrame.c_str(), et, aux);
        OrientKnot kn;
        if (failed_c()) {
            reset_c();
            owner.bskLogger.bskLog(
                BSK_WARNING,
                "spiceInterface: orientation knot query failed for "
                "'%s' (frame %s) at ET %g; using identity for that knot (will retry on later calls).",
                planetName.c_str(),
                planetFrame.c_str(),
                et);
        } else {
            double C[3][3], Cdot[3][3];
            m66Get33Matrix(0, 0, aux, C);
            m66Get33Matrix(1, 0, aux, Cdot);
            kn.dcm = c2DArray2EigenMatrix3d(C);
            const Eigen::Matrix3d W = -c2DArray2EigenMatrix3d(Cdot) * kn.dcm.transpose(); // [1/s] [omega x]
            kn.omega = Eigen::Vector3d(W(2, 1), W(0, 2), W(1, 0));
            kn.ok = true;
        }
        pi.orientKnots[k] = kn;
        owner.countSpiceQuery(planetName, false);
        evictKnots(pi.orientKnots, pi.orientCfg.nKnots, k);
        return kn.ok;
    }

    //! Drop knots far from index k, keeping the live stencil plus a little slack.
    template<typename KnotMap>
    static void evictKnots(KnotMap& knots, int nKnots, long k)
    {
        static const size_t CACHE_SLACK = 4;
        const size_t cap = static_cast<size_t>(std::max(1, nKnots)) + CACHE_SLACK;
        while (knots.size() > cap) {
            long lo = knots.begin()->first;
            long hi = knots.rbegin()->first;
            if (std::abs(hi - k) >= std::abs(lo - k)) {
                knots.erase(hi);
            } else {
                knots.erase(lo);
            }
        }
    }

    //! Trailing (extrapolation) or centred (interpolation) stencil of nKnots indices around kf.
    static std::vector<long> buildStencil(double kf, int nKnots, bool interpolate)
    {
        long k = static_cast<long>(std::floor(kf)); // current interval is [k, k+1)
        int m = std::max(1, nKnots);
        // A single knot is the enclosing knot k for both modes (interp and extrap coincide);
        // the general interpolation formula below would otherwise pick the future knot k+1.
        // Interpolation centres the m knots on the interval [k, k+1] (start = k - (m-1)/2, so
        // m=2 -> [k, k+1], m=3 -> [k-1, k, k+1], m=4 -> [k-1..k+2]); extrapolation takes the m
        // trailing knots ending at k.
        long start;
        if (m == 1) {
            start = k;
        } else {
            start = interpolate ? (k - (m - 1) / 2) : (k - (m - 1));
        }
        std::vector<long> idx;
        idx.reserve(static_cast<size_t>(m));
        for (int j = 0; j < m; ++j) {
            idx.push_back(start + j);
        }
        return idx;
    }

    //! Newton divided-difference coefficients for the (possibly confluent) nodes ``z`` with values
    //! ``vals`` and, at confluent nodes, derivatives ``ders``. The coefficients depend only on the
    //! nodes, not on any evaluation point, so they are computed once and reused across evaluations
    //! (e.g. the 3 samples of the orientation-rate finite difference).
    static std::vector<Eigen::Vector3d> newtonCoeffs(const std::vector<Eigen::Vector3d>& vals,
                                                     const std::vector<Eigen::Vector3d>& ders,
                                                     const std::vector<double>& z)
    {
        const size_t n = z.size();
        std::vector<Eigen::Vector3d> prev(vals);
        std::vector<Eigen::Vector3d> coef{ prev[0] };
        for (size_t col = 1; col < n; ++col) {
            std::vector<Eigen::Vector3d> cur(n - col);
            for (size_t i = 0; i < n - col; ++i) {
                cur[i] = (z[i + col] == z[i]) ? ders[i] // confluent node -> analytic derivative
                                              : (prev[i + 1] - prev[i]) / (z[i + col] - z[i]);
            }
            coef.push_back(cur[0]);
            prev = std::move(cur);
        }
        return coef;
    }

    //! Horner evaluation of the Newton form (coefficients ``coef`` over nodes ``z``) at ``x``.
    //! When derivOut != nullptr, also returns d/dx via the product-rule Horner recurrence.
    static Eigen::Vector3d newtonEval(const std::vector<Eigen::Vector3d>& coef,
                                      const std::vector<double>& z,
                                      double x,
                                      Eigen::Vector3d* derivOut)
    {
        const size_t n = z.size();
        Eigen::Vector3d result = coef[n - 1];
        Eigen::Vector3d deriv = Eigen::Vector3d::Zero();
        for (size_t i = n - 1; i-- > 0;) {
            if (derivOut) {
                deriv = deriv * (x - z[i]) + result; // product rule, before updating result
            }
            result = result * (x - z[i]) + coef[i];
        }
        if (derivOut) {
            *derivOut = deriv;
        }
        return result;
    }

    SpiceInterface& owner;                       //!< back-reference for frame/observer/logger
    std::map<std::string, PlanetInterp> planets; //!< per-planet state, keyed by uppercase name
    double et0 = 0.0;                            //!< ET (s past J2000) at sim time 0
};

SpiceInterface::SpiceReconstruction& SpiceInterface::reconState()
{
    if (!this->recon) {
        this->recon = std::make_unique<SpiceReconstruction>(*this);
        // If Reset has already run (time data initialized), anchor the knot grid at the init epoch
        // now. Otherwise et0 stays 0 until Reset calls reset(); enabling reconstruction between two
        // ExecuteSimulation() segments would otherwise query knots at J2000 ET 0.
        if (this->timeDataInit) {
            this->recon->setEpoch(this->J2000ETInit);
        }
    }
    return *this->recon;
}

/*! This constructor initializes the variables that spice uses.  Most of them are
 not intended to be changed, but a couple are user configurable.
 */

SpiceInterface::SpiceInterface()
{
    SPICEDataPath = "";
    SPICELoaded = false;
    CallCounts = 0;
    J2000ETInit = 0;
    J2000Current = 0.0;
    julianDateCurrent = 0.0;
    GPSSeconds = 0.0;
    GPSWeek = 0;
    GPSRollovers = 0;
    timeDataInit = false;
    TAIGPSEpoch = 0.0;
    GPSEpochTime = "1980 January 6, 00:00:00.0";

    referenceBase = "j2000";
    zeroBase = "SSB";
    timeOutPicture = "MON DD,YYYY  HR:MN:SC.#### (UTC) ::UTC";

    //! - set default epoch time information
    char string[255];
    snprintf(string,
             255,
             "%4d/%02d/%02d, %02d:%02d:%04.1f (UTC)",
             EPOCH_YEAR,
             EPOCH_MONTH,
             EPOCH_DAY,
             EPOCH_HOUR,
             EPOCH_MIN,
             EPOCH_SEC);
    this->UTCCalInit = string;

    return;
}

// Defined here so SpiceReconstruction is complete when its owning pointer is destroyed.
SpiceInterface::~SpiceInterface() = default;

void SpiceInterface::clearKeeper()
{
    kclear_c();
}

/*! Reset the module to origina configuration values.

 */
/*! Reset the module to original configuration values. */
void SpiceInterface::Reset(uint64_t CurrenSimNanos)
{
    // Allow explicit kernels (full paths) to bypass SPICEDataPath requirement
    const bool hasExplicitKernels = !this->kernelPaths.empty();

    //! - Bail if the SPICEDataPath is not present
    if (!hasExplicitKernels && this->SPICEDataPath == "") {
        bskLogger.bskError("SPICE data path was not set.  No SPICE.");
    }

    //!- Load the SPICE kernels if they haven't already been loaded
    if (!this->SPICELoaded) {
        auto paths = this->kernelPaths;
        if (!hasExplicitKernels) {
            const std::filesystem::path directory(this->SPICEDataPath);
            for (const auto* name : { "naif0012.tls", "pck00010.tpc", "de-403-masses.tpc", "de442.bsp" }) {
                paths.push_back((directory / name).string());
            }
        }

        // A rejected load must release the files added by this attempt while
        // preserving kernels the caller loaded manually before Reset.
        std::vector<std::string> added;
        try {
            for (const auto& path : paths) {
                auto kernel = SpiceKernel::request(path, this->loadedKernels);
                if (!kernel->wasLoadSuccesful()) {
                    bskLogger.bskError("Unable to load SPICE kernel: %s", path.c_str());
                }
                if (this->loadedKernels.emplace(kernel->getPath(), kernel).second) {
                    added.push_back(kernel->getPath());
                }
            }
        } catch (...) {
            for (auto it = added.rbegin(); it != added.rend(); ++it) {
                this->loadedKernels.erase(*it);
            }
            throw;
        }
        this->SPICELoaded = true;
    }

    //! Set the zero time values that will be used to compute the system time
    this->initTimeData();
    this->J2000Current = this->J2000ETInit;
    this->timeDataInit = true;

    std::vector<SpicePlanetStateMsgPayload>::iterator planit;
    size_t c = 0;  // celestial object counter
    int autoFrame; // flag to set the frame automatically
    std::array<SpiceChar, charBufferSize> name{};
    SpiceBoolean frmFound;
    SpiceInt frmCode;
    for (planit = this->planetData.begin(); planit != planetData.end(); planit++) {
        autoFrame = 1;
        planit->computeOrient = 0; // turn off by default
        if (this->planetFrames.size() > 0) {
            if (c < this->planetFrames.size()) {
                if (this->planetFrames[c].length() > 0) {
                    planit->computeOrient = 1; // turn on as a custom name is provided
                    autoFrame = 0;
                }
            }
        }
        if (autoFrame > 0) {
            std::string planetFrame = planit->PlanetName;
            cnmfrm_c(planetFrame.c_str(), this->charBufferSize, &frmCode, name.data(), &frmFound);
            planit->computeOrient = frmFound; // set the flag to the Spice response on finding this frame
        }
        c++;
    }

    //! - Zero the SPICE-query tallies so each run counts from its own Reset, seeding an entry for
    //!   every known planet. A planet present but never queried (e.g. a disabled channel) then reads
    //!   {0, 0}; only a name that was never added reads {-1, -1}. The UpdateState below is part of
    //!   the run, so its queries are included.
    this->spiceQueryCounts.clear();
    for (const auto& pd : this->planetData) {
        this->spiceQueryCounts[normalizeBodyName(pd.PlanetName)] = { 0, 0 };
    }

    //! - Prepare reconstruction (if any planet is configured): anchor the knot grid at the init
    //!   epoch and clear every cache so a re-Reset starts fresh.
    if (this->recon) {
        this->recon->reset(this->J2000ETInit, this->planetData);
    }

    // - Call Update state so that the spice bodies are inputted into the messaging system on reset
    this->UpdateState(CurrenSimNanos);
}

/*! This method is used to initialize the zero-time that will be used to
 calculate all system time values in the Update method.  It also creates the
 output message for time data

 */
void SpiceInterface::initTimeData()
{
    std::string utcCalInit = this->UTCCalInit;
    /* set epoch information.  If provided, then the epoch message information should be used.  */
    if (this->epochInMsg.isLinked()) {
        // Read in the epoch message and set the internal time structure
        EpochMsgPayload epochMsg;
        epochMsg = this->epochInMsg();
        if (!this->epochInMsg.isWritten()) {
            bskLogger.bskError("The input epoch message name was set, but the message was never written.  Not using "
                               "the input message.");
        } else {
            // Set the epoch information from the input message
            // Keep the existing six decimal places when they represent the message exactly.
            constexpr double microsecondsPerSecond = 1.0e6; // [us/s]
            const double seconds = epochMsg.seconds;
            const int precision = std::round(seconds * microsecondsPerSecond) / microsecondsPerSecond == seconds
                                      ? 6
                                      : std::numeric_limits<double>::max_digits10;
            char string[charBufferSize];
            snprintf(string,
                     sizeof(string),
                     "%4d/%02d/%02d, %02d:%02d:%.*f (UTC)",
                     epochMsg.year,
                     epochMsg.month,
                     epochMsg.day,
                     epochMsg.hours,
                     epochMsg.minutes,
                     precision,
                     seconds);
            utcCalInit = string;
        }
    }

    //! - Get the TAI of the GPS epoch, which is fixed, so the conversion is done once here
    SpiceErrorModeGuard guard;
    double etGPSEpoch{};
    str2et_c(this->GPSEpochTime.c_str(), &etGPSEpoch);
    const double taiGPSEpoch = unitim_c(etGPSEpoch, "TDB", "TAI"); // [s]
    //! - Get the ephemeris time for the requested UTC date
    double etInit{};
    str2et_c(utcCalInit.c_str(), &etInit);
    if (failed_c()) {
        SpiceChar cause[SPICE_ERROR_LMSGLN];
        getmsg_c("LONG", sizeof(cause), cause);
        reset_c();
        bskLogger.bskError("SPICE epoch conversion failed: %s", cause);
    }
    this->UTCCalInit = std::move(utcCalInit);
    this->TAIGPSEpoch = taiGPSEpoch;
    this->J2000ETInit = etInit;
    if (this->J2000ETInit < etGPSEpoch) {
        bskLogger.bskLog(BSK_WARNING,
                         "The initial time is before the GPS epoch.  "
                         "The GPS time outputs are held at zero until the GPS epoch.");
    }
}

/*! This method computes the GPS time data for the current elapsed time.  GPS time
 is atomic time (TAI - 19 s), so the elapsed time since the GPS epoch is the
 difference of the TAI times at the current time and at the GPS epoch.  This
 elapsed time gives the GPS time (week, seconds, rollovers).

 */
void SpiceInterface::computeGPSData()
{
    //! - Take the elapsed atomic time since the GPS epoch, held at zero before the epoch
    double gpsElapsed = std::max(unitim_c(this->J2000Current, "TDB", "TAI") - this->TAIGPSEpoch, 0.0); // [s]
    const double secondsPerWeek = 604800.0;                                                            // [s]
    const uint64_t weeksPerRollover = 1024;
    //! - Scale the elapsed by a week's worth of seconds to get the total number of weeks
    uint64_t totalWeeks = static_cast<uint64_t>(gpsElapsed / secondsPerWeek);
    //! - Subtract out the weeks scaled up to seconds to get time in week, in floating point to avoid integer overflow
    this->GPSSeconds = gpsElapsed - static_cast<double>(totalWeeks) * secondsPerWeek; // [s]

    //! - Maximum GPS week is 1024 so get the rollovers and the week modulo 1024
    this->GPSRollovers = totalWeeks / weeksPerRollover;
    this->GPSWeek = static_cast<uint16_t>(totalWeeks % weeksPerRollover);
}

/*! This method takes the values computed in the model and outputs them.
 It packages up the internal variables into the output structure definitions
 and puts them out on the messaging system

 @param CurrentClock The current simulation time (used for time stamping)
 */
void SpiceInterface::writeOutputMessages(uint64_t CurrentClock)
{
    SpiceTimeMsgPayload OutputData;

    //! - Set the members of the time output message structure and write
    OutputData.J2000Current = this->J2000Current;
    OutputData.JulianDateCurrent = this->julianDateCurrent;
    OutputData.GPSSeconds = this->GPSSeconds;
    OutputData.GPSWeek = this->GPSWeek;
    OutputData.GPSRollovers = this->GPSRollovers;
    this->spiceTimeOutMsg.write(&OutputData, this->moduleID, CurrentClock);

    //! - Iterate through all of the planets that are on and write their outputs
    for (long unsigned int c = 0; c < this->planetStateOutMsgs.size(); c++) {
        this->planetStateOutMsgs[c]->write(&this->planetData[c], this->moduleID, CurrentClock);
    }

    //! - Iterate through all of the spacecraft that are on and write their outputs
    for (long unsigned int c = 0; c < this->scStateOutMsgs.size(); c++) {
        SCStatesMsgPayload scStateMsgData = {};
        v3Copy(this->scData[c].PositionVector, scStateMsgData.r_BN_N);
        v3Copy(this->scData[c].PositionVector, scStateMsgData.r_CN_N);
        v3Copy(this->scData[c].VelocityVector, scStateMsgData.v_BN_N);
        v3Copy(this->scData[c].VelocityVector, scStateMsgData.v_CN_N);
        C2MRP(this->scData[c].J20002Pfix, scStateMsgData.sigma_BN);
        this->scStateOutMsgs[c]->write(&scStateMsgData, this->moduleID, CurrentClock);

        AttRefMsgPayload attRefMsgData = {};
        C2MRP(this->scData[c].J20002Pfix, attRefMsgData.sigma_RN);
        this->attRefStateOutMsgs[c]->write(&attRefMsgData, this->moduleID, CurrentClock);

        TransRefMsgPayload transRefMsgData = {};
        v3Copy(this->scData[c].PositionVector, transRefMsgData.r_RN_N);
        v3Copy(this->scData[c].VelocityVector, transRefMsgData.v_RN_N);
        this->transRefStateOutMsgs[c]->write(&transRefMsgData, this->moduleID, CurrentClock);
    }
}

/*! This method is the interface point between the upper level simulation and
 the SPICE interface at runtime.  It calls all of the necessary lower level
 methods.

 @param CurrentSimNanos The current clock time for the simulation
 */
void SpiceInterface::UpdateState(uint64_t CurrentSimNanos)
{
    //! - Increment the J2000 elapsed time based on init value and Current sim
    this->J2000Current = this->J2000ETInit + static_cast<double>(CurrentSimNanos) * NANO2SEC;

    //! - Compute the current UTC Julian date from the UTC seconds past J2000
    double deltaET; // [s] ET - UTC
    deltet_c(this->J2000Current, "ET", &deltaET);
    double utcSeconds = this->J2000Current - deltaET; // [s] UTC seconds past J2000
    double utcDeltaET;                                // [s] ET - UTC when interpreting utcSeconds as a UTC epoch
    deltet_c(utcSeconds, "UTC", &utcDeltaET);
    const double leapSecondThreshold = 0.5; // [s] Distinguish a leap from roundoff in the periodic ET - TAI term.
    if (utcDeltaET - deltaET > leapSecondThreshold) {
        // During an inserted second, utcSeconds falls in the first second of the next day,
        // whose UTC offset is larger. Preserve SPICE JDUTC by holding at that midnight.
        utcSeconds = std::floor(utcSeconds);
    }
    this->julianDateCurrent = julianDateJ2000 + utcSeconds / secondsPerDay; // [d]
    //! Get GPS and Planet data and then write the message outputs. Reconstruction is allowed only
    //! on the planet pass (the raw sim time drives the knot grid; the spacecraft pass stays exact).
    this->computeGPSData();
    this->pullSpiceData(&this->planetData, CurrentSimNanos, true);
    this->pullSpiceData(&this->scData, CurrentSimNanos, false);
    this->writeOutputMessages(CurrentSimNanos);
}

/*! take a vector of planet name strings and create the vector of
    planet state output messages and the vector of planet state message payloads */
void SpiceInterface::addPlanetNames(std::vector<std::string> planetNames)
{
    std::vector<std::string>::iterator it;

    /* clear the planet state message and payload vectors */
    this->planetStateOutMsgs.clear();
    this->ownedPlanetStateOutMsgs.clear();
    this->planetData.clear();

    for (it = planetNames.begin(); it != planetNames.end(); it++) {
        addOwnedMessage(this->ownedPlanetStateOutMsgs, this->planetStateOutMsgs);

        SpicePlanetStateMsgPayload newPlanet = {};
        m33SetIdentity(newPlanet.J20002Pfix);
        if (it->size() >= MAX_BODY_NAME_LENGTH) {
            bskLogger.bskError("spiceInterface: planet name is %zu characters, but the SPICE payload name "
                               "supports at most %d characters.",
                               it->size(),
                               MAX_BODY_NAME_LENGTH - 1);
        }
        std::snprintf(newPlanet.PlanetName, sizeof(newPlanet.PlanetName), "%s", it->c_str());

        this->planetData.push_back(newPlanet);
    }

    return;
}

/*! take a vector of spacecraft name strings and create the vectors of
    spacecraft state output messages and the vector of spacecraft state message payloads */
void SpiceInterface::addSpacecraftNames(std::vector<std::string> spacecraftNames)
{
    std::vector<std::string>::iterator it;
    std::array<SpiceChar, charBufferSize> name{};
    SpiceBoolean frmFound;
    SpiceInt frmCode;

    /* clear the spacecraft state message and payload vectors */
    this->scStateOutMsgs.clear();
    this->ownedScStateOutMsgs.clear();
    this->attRefStateOutMsgs.clear();
    this->ownedAttRefStateOutMsgs.clear();
    this->transRefStateOutMsgs.clear();
    this->ownedTransRefStateOutMsgs.clear();
    this->scData.clear();

    for (it = spacecraftNames.begin(); it != spacecraftNames.end(); it++) {
        /* append to spacecraft related output messages */
        addOwnedMessage(this->ownedScStateOutMsgs, this->scStateOutMsgs);

        addOwnedMessage(this->ownedAttRefStateOutMsgs, this->attRefStateOutMsgs);

        addOwnedMessage(this->ownedTransRefStateOutMsgs, this->transRefStateOutMsgs);

        SpicePlanetStateMsgPayload newSpacecraft = {};
        m33SetIdentity(newSpacecraft.J20002Pfix);
        if (it->size() >= MAX_BODY_NAME_LENGTH) {
            bskLogger.bskError("spiceInterface: spacecraft name is %zu characters, but the SPICE payload name "
                               "supports at most %d characters.",
                               it->size(),
                               MAX_BODY_NAME_LENGTH - 1);
        }
        std::snprintf(newSpacecraft.PlanetName, sizeof(newSpacecraft.PlanetName), "%s", it->c_str());

        std::string planetFrame = *it;
        cnmfrm_c(planetFrame.c_str(), this->charBufferSize, &frmCode, name.data(), &frmFound);
        newSpacecraft.computeOrient = frmFound;
        this->scData.push_back(newSpacecraft);
    }

    return;
}

void SpiceInterface::addKernelPath(const std::string& kernelPath)
{
    if (kernelPath.empty()) {
        bskLogger.bskLog(BSK_WARNING, "spiceInterface: ignoring empty kernel path");
        return;
    }
    this->kernelPaths.push_back(kernelPath);
}

void SpiceInterface::addKernelPaths(const std::vector<std::string>& kernelPaths)
{
    for (const auto& k : kernelPaths) {
        addKernelPath(k);
    }
}

void SpiceInterface::clearKernelPaths()
{
    this->kernelPaths.clear();
    this->configuredLoadedKernelKeys.clear();
}

/*! This method gets the state of each spice item that has been added to the module
 and saves the information off into the array.

 */
void SpiceInterface::pullSpiceData(std::vector<SpicePlanetStateMsgPayload>* spiceData,
                                   uint64_t CurrentSimNanos,
                                   bool allowReconstruction)
{
    std::vector<SpicePlanetStateMsgPayload>::iterator planit;

    /*! - Loop over the vector of Spice objects and compute values.

     -# Call the Ephemeris file (spkezr)
     -# Copy out the position and velocity values (default in km)
     -# Convert the pos/vel over to meters.
     -# Time stamp the message appropriately
     */
    //! Reconstruction is opt-in and the caller says whether it is allowed for this pass: the
    //! planet pass allows it, the spacecraft pass never does (so a configured planet engine can
    //! never overwrite a spacecraft's state). The raw sim time drives the knot grid.
    const uint64_t tNanos = CurrentSimNanos;

    // A satellite SPK can run out of coverage partway through a simulation.
    // Guard exact queries once per pass, leaving cached reconstruction alone.
    std::optional<SpiceErrorModeGuard> guard;
    size_t c = 0; // celestial body counter
    for (planit = spiceData->begin(); planit != spiceData->end(); planit++) {
        //! Look up this planet's reconstruction config (when allowed). A null entry, or a
        //! channel left in Exact mode, runs the original SPICE path verbatim -> bit-for-bit
        //! identical to the exact SPICE path when nothing is configured.
        SpiceReconstruction::PlanetInterp* pi = nullptr;
        if (allowReconstruction && this->recon) {
            pi = this->recon->find(planit->PlanetName);
        }

        /* use default IAU planet frame name */
        std::string planetFrame = "IAU_";
        planetFrame += planit->PlanetName;

        /* use specific planet frame if specified */
        if (this->planetFrames.size() > 0) {
            if (c < this->planetFrames.size()) {
                if (this->planetFrames[c].length() > 0) {
                    /* use custom planet frame name */
                    planetFrame = this->planetFrames[c];
                }
            }
        }

        //! --- POSITION channel ---
        if (pi &&
            this->recon->position(*pi, planit->PlanetName, tNanos, planit->PositionVector, planit->VelocityVector)) {
            // handled by reconstruction or disabled (values already written)
        } else {
            if (!guard) {
                guard.emplace();
            }
            double lighttime;
            double localState[6];
            spkezr_c(planit->PlanetName,
                     this->J2000Current,
                     this->referenceBase.c_str(),
                     "NONE",
                     this->zeroBase.c_str(),
                     localState,
                     &lighttime);
            if (failed_c()) {
                SpiceChar cause[SPICE_ERROR_SMSGLN];
                getmsg_c("SHORT", sizeof(cause), cause);
                reset_c();
                bskLogger.bskError("SPICE state of '%s' relative to '%s' at ET %.17g failed: %s. Check SPK coverage.",
                                   planit->PlanetName,
                                   this->zeroBase.c_str(),
                                   this->J2000Current,
                                   cause);
            }
            v3Copy(&localState[0], planit->PositionVector);
            v3Copy(&localState[3], planit->VelocityVector);
            v3Scale(1000., planit->PositionVector, planit->PositionVector);
            v3Scale(1000., planit->VelocityVector, planit->VelocityVector);
            this->countSpiceQuery(planit->PlanetName, true);
        }

        //! J2000Current (message validity time) is always the current sim time, regardless of
        //! reconstruction -- unchanged from the original behavior.
        planit->J2000Current = this->J2000Current;

        //! --- ORIENTATION channel --- (still gated on computeOrient, so a body with no frame
        //! keeps identity J20002Pfix / zero rate exactly as before)
        if (planit->computeOrient) {
            if (pi && this->recon->orientation(
                          *pi, planit->PlanetName, planetFrame, tNanos, planit->J20002Pfix, planit->J20002Pfix_dot)) {
                // handled by reconstruction or disabled (values already written)
            } else {
                if (!guard) {
                    guard.emplace();
                }
                double aux[6][6];

                sxform_c(this->referenceBase.c_str(),
                         planetFrame.c_str(),
                         this->J2000Current,
                         aux); // returns attitude of planet (i.e. IAU_EARTH) wrt "j2000". note j2000 is actually ICRF
                               // in Spice.

                this->countSpiceQuery(planit->PlanetName, false);
                if (failed_c()) {
                    SpiceChar cause[SPICE_ERROR_SMSGLN];
                    getmsg_c("SHORT", sizeof(cause), cause);
                    reset_c();
                    bskLogger.bskError("SPICE orientation from '%s' to '%s' at ET %.17g failed: %s",
                                       this->referenceBase.c_str(),
                                       planetFrame.c_str(),
                                       this->J2000Current,
                                       cause);
                }

                m66Get33Matrix(0, 0, aux, planit->J20002Pfix);
                m66Get33Matrix(1, 0, aux, planit->J20002Pfix_dot);
            }
        }
        c++;
    }
}

// ---------------------------------------------------------------------------
//  SPICE query reconstruction (opt-in, per planet, per channel)
// ---------------------------------------------------------------------------

void SpiceInterface::setPlanetPositionReconstruction(const std::string& planetName,
                                                     uint64_t knotStep,
                                                     int nKnots,
                                                     bool useVelocity,
                                                     bool interpolate)
{
    this->reconState().configure(
        planetName, &SpiceReconstruction::PlanetInterp::posCfg, knotStep, nKnots, useVelocity, interpolate);
}

void SpiceInterface::setPlanetOrientationReconstruction(const std::string& planetName,
                                                        uint64_t knotStep,
                                                        int nKnots,
                                                        bool useVelocity,
                                                        bool interpolate)
{
    this->reconState().configure(
        planetName, &SpiceReconstruction::PlanetInterp::orientCfg, knotStep, nKnots, useVelocity, interpolate);
}

void SpiceInterface::setPlanetPositionDisabled(const std::string& planetName)
{
    this->reconState().entry(planetName).posCfg.mode = SpiceReconstruction::ChannelMode::Disabled;
}

void SpiceInterface::setPlanetOrientationDisabled(const std::string& planetName)
{
    this->reconState().entry(planetName).orientCfg.mode = SpiceReconstruction::ChannelMode::Disabled;
}

void SpiceInterface::setPlanetExactSpice(const std::string& planetName)
{
    auto& pi = this->reconState().entry(planetName);
    pi.posCfg.mode = SpiceReconstruction::ChannelMode::Exact;
    pi.orientCfg.mode = SpiceReconstruction::ChannelMode::Exact;
}

void SpiceInterface::countSpiceQuery(const std::string& planetName, bool isPosition)
{
    auto& counts = this->spiceQueryCounts[normalizeBodyName(planetName)];
    if (isPosition) {
        counts.first++;
    } else {
        counts.second++;
    }
}

std::pair<long, long> SpiceInterface::getPlanetSpiceQueryCount(const std::string& planetName)
{
    auto it = this->spiceQueryCounts.find(normalizeBodyName(planetName));
    if (it == this->spiceQueryCounts.end()) {
        return { -1, -1 }; // this planet has never been queried
    }
    return it->second;
}

/**
 * Load a SPICE kernel for use by this interface.
 *
 * This function takes a kernel file name and a base directory and
 * ensures that the corresponding SPICE kernel is available to the
 * simulation. Internally the module keeps track of which kernels it
 * has already loaded so that the same file is not loaded multiple
 * times.
 *
 * @param kernelName File name of the kernel inside dataPath.
 * @param dataPath   Directory where the kernel is located.
 * @return 0 on success, 1 if loading the kernel failed.
 */
int SpiceInterface::loadSpiceKernel(char* kernelName, const char* dataPath)
{
    std::filesystem::path base(dataPath);
    std::filesystem::path fullPath = base / kernelName;
    auto kernel = SpiceKernel::request(fullPath, this->loadedKernels);
    if (!kernel->wasLoadSuccesful())
        return 1;
    this->loadedKernels[kernel->getPath()] = kernel;
    return 0;
}

/**
 * Tell this interface that a SPICE kernel is no longer needed.
 *
 * This function removes the kernel from the set of kernels managed
 * by this interface. Once no users remain, the underlying kernel is
 * also removed from SPICE so it no longer affects future queries.
 *
 * @param kernelName File name of the kernel inside dataPath.
 * @param dataPath   Directory where the kernel is located.
 * @return always 0.
 */
int SpiceInterface::unloadSpiceKernel(char* kernelName, const char* dataPath)
{
    std::filesystem::path base(dataPath);
    std::filesystem::path fullPath = base / kernelName;
    auto key = absolutize(fullPath);
    this->loadedKernels.erase(key);
    return 0;
}

std::string SpiceInterface::getCurrentTimeString()
{
    // Preserve the existing output capacity, with room for a character and its terminator.
    if (this->timeOutPicture.size() < 7) {
        bskLogger.bskError("The output format string is not long enough. It must contain at least 7 characters. "
                           "It is currently: %s",
                           this->timeOutPicture.c_str());
    }
    const size_t allowedOutputLength = this->timeOutPicture.size() - 5;
    if (allowedOutputLength > static_cast<size_t>(std::numeric_limits<SpiceInt>::max())) {
        bskLogger.bskError("The output format string is too long for SPICE.");
    }

    std::vector<SpiceChar> spiceOutputBuffer(allowedOutputLength);
    timout_c(this->J2000Current,
             this->timeOutPicture.c_str(),
             static_cast<SpiceInt>(allowedOutputLength),
             spiceOutputBuffer.data());
    return std::string(spiceOutputBuffer.data());
}

std::mutex SpiceKernel::mutex;
std::unordered_map<std::string, std::weak_ptr<SpiceKernel>> SpiceKernel::cache;

std::shared_ptr<SpiceKernel> SpiceKernel::request(const std::filesystem::path& path, const Handles& owned)
{
    const std::string key = absolutize(path);
    if (auto it = owned.find(key); it != owned.end()) {
        return it->second;
    }

    // Keep strong references outside the lock's lifetime. On rejection the new
    // handle unloads its files before the exception reaches the caller.
    std::shared_ptr<SpiceKernel> kernel;
    std::vector<std::shared_ptr<SpiceKernel>> active;
    std::lock_guard<std::mutex> lock(mutex);
    if (auto it = cache.find(key); it != cache.end()) {
        kernel = it->second.lock();
    }
    if (!kernel) {
        kernel.reset(new SpiceKernel(key));
        if (!kernel->loadSucceeded) {
            return kernel;
        }
    }

    // Check cached requests too. A later SPK on the first interface may
    // already have overridden the requested file.
    if (kernel->coverage.empty()) {
        cache[key] = kernel;
        return kernel;
    }
    const auto filename = normalizeBodyName(path.filename().string());
    for (const auto& [name, weak] : cache) {
        if (name == key || weak.expired()) {
            continue;
        }
        if (owned.count(name)) {
            const auto current = normalizeBodyName(std::filesystem::path(name).filename().string());
            const bool mixedDE = (filename == "DE430.BSP" && current == "DE442.BSP") ||
                                 (filename == "DE442.BSP" && current == "DE430.BSP");
            if (mixedDE) {
                throw BasiliskError("Choose one planetary ephemeris per kernel list, either de430.bsp or de442.bsp.");
            }
            // Only the sole owner may layer mission SPKs over its own files.
            if (weak.use_count() == 1) {
                continue;
            }
        }
        active.push_back(weak.lock());
        if (active.back()) {
            if (auto target = kernel->overlappingTarget(*active.back())) {
                throw BasiliskError("Overlapping SPK coverage for target " + std::to_string(*target) + " in " + key +
                                    " and " + name +
                                    ". Unload the first interface or run the "
                                    "simulations in separate processes.");
            }
        }
    }
    cache[key] = kernel;
    return kernel;
}

std::optional<int> SpiceKernel::overlappingTarget(const SpiceKernel& other) const
{
    for (const auto& [target, intervals] : coverage) {
        auto it = other.coverage.find(target);
        if (it == other.coverage.end()) {
            continue;
        }
        // Both lists are sorted by start time. SPK coverage includes both endpoints.
        auto a = intervals.begin();
        auto b = it->second.begin();
        while (a != intervals.end() && b != it->second.end()) {
            if (a->second < b->first) {
                ++a;
            } else if (b->second < a->first) {
                ++b;
            } else {
                return target;
            }
        }
    }
    return std::nullopt;
}

SpiceKernel::~SpiceKernel() noexcept
{
    if (!loadSucceeded)
        return;

    std::lock_guard<std::mutex> lock(mutex);

    SpiceErrorModeGuard guard;
    unload_c(path.c_str());
    if (failed_c()) {
        reset_c(); // SPICE printed its own messages already
    }
}

SpiceKernel::SpiceKernel(std::string path_)
    : path(std::move(path_))
{
    SpiceErrorModeGuard guard;
    SpiceInt before = 0;
    ktotal_c("ALL", &before);
    SpiceInt firstSpk = 0;
    ktotal_c("SPK", &firstSpk);
    furnsh_c(path.c_str());

    // SPICE expands meta-kernels here. Read only the new SPK descriptors,
    // including embedded Earth/Sun segments in some spacecraft kernels.
    SpiceInt endSpk = 0;
    ktotal_c("SPK", &endSpk);
    for (SpiceInt i = firstSpk; i < endSpk && !failed_c(); ++i) {
        SpiceChar file[512]{}, type[32]{}, source[512]{};
        SpiceInt handle = 0;
        SpiceBoolean found = SPICEFALSE;
        kdata_c(i, "SPK", sizeof(file), sizeof(type), sizeof(source), file, type, source, &handle, &found);
        if (!found) {
            continue;
        }
        dafbfs_c(handle);
        daffna_c(&found);
        while (found && !failed_c()) {
            // Reserve the full DAF summary capacity. Only the two times and
            // six packed integers in an SPK descriptor are needed.
            SpiceDouble descriptor[125]{};
            SpiceDouble times[2]{};
            SpiceInt ids[6]{};
            dafgs_c(descriptor);
            dafus_c(descriptor, 2, 6, times, ids);
            this->coverage[ids[0]].emplace_back(times[0], times[1]);
            daffna_c(&found);
        }
    }
    for (auto& entry : this->coverage) {
        std::sort(entry.second.begin(), entry.second.end());
    }

    if (failed_c()) {
        reset_c();
        // A failed meta-kernel can leave itself and some of its files loaded.
        SpiceInt after = 0;
        ktotal_c("ALL", &after);
        if (after > before) {
            unload_c(path.c_str());
            if (failed_c()) {
                reset_c();
            }
        }
        loadSucceeded = false;
    } else {
        loadSucceeded = true;
    }
}
