#include "registrations.h"

#include "detail/format_double.h"
#include "detail/analytical_python_helpers.h"

#include "cartan/analytical/solver_2r.h"
#include "cartan/analytical/solver_3r.h"
#include "cartan/analytical/solver_6r.h"
#include "cartan/analytical/solver_opw.h"
#include "cartan/analytical/paden_kahan.h"
#include "cartan/analytical/range_status.h"

#include "cartan/analytical/detail/angle_unwrap.h"

#include "cartan/lie/se3.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/kinematic_chain.h"

#include "cartan/serial/fk/forward_kinematics.h"

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/ik_validation.h"

#include "cartan/serial/ik/detail/limit_enforcement.h"

#include <nanobind/eigen/dense.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/optional.h>
#include <nanobind/nanobind.h>

#include <array>
#include <limits>
#include <string>
#include <cstddef>
#include <utility>
#include <optional>
#include <algorithm>

namespace nb = nanobind;

namespace {

using KC             = cartan::kinematic_chain<double, cartan::dynamic>;
using SE3d           = cartan::se3<double>;
using Vec3d          = Eigen::Matrix<double, 3, 1>;
using VectorXd       = Eigen::Matrix<double, Eigen::Dynamic, 1>;
using OPWParametersd = cartan::opw_parameters<double>;
using cartan::python::AnalyticalResult;
using cartan::python::UnwrappedResult;
using cartan::python::py_analytical_status;
using cartan::python::to_analytical_error_result;
using cartan::python::to_analytical_result;

using cartan::python::format_double;

/// __repr__ text for an optional magnitude: Python's own spelling of absence,
/// so a reader cannot mistake it for a number.
inline std::string format_error_metric(const std::optional<double> &metric)
{
    return metric.has_value() ? format_double(*metric) : std::string("None");
}

/// Guard each solver lambda against NaN / non-finite target components.
/// Hard fails raise Python ValueError per the input contract;
/// joint-count / geometry mismatches are soft fails that flow through the
/// solver and surface as AnalyticalResult.status.
inline void validate_target_finite(const char *fn_name, const SE3d &target)
{
    if(!target.translation().array().isFinite().all())
    {
        throw nb::value_error((std::string(fn_name) + ": target contains NaN or non-finite translation").c_str());
    }
    if(!target.rotation().matrix().array().isFinite().all())
    {
        throw nb::value_error((std::string(fn_name) + ": target contains NaN or non-finite rotation").c_str());
    }
}

/// Both rejections below precede l2_distance, whose +inf fallback would
/// otherwise rank every candidate equal and hand the caller an arbitrary
/// branch in answer to "which branch is nearest my seed".
inline void validate_seed_finite(const char *fn_name, const Eigen::Ref<const VectorXd> &q_seed)
{
    if(!q_seed.allFinite())
    {
        throw nb::value_error((std::string(fn_name) + ": q_seed contains a NaN or non-finite component").c_str());
    }
}

inline void validate_seed_size(const char *fn_name, int expected, const Eigen::Ref<const VectorXd> &q_seed)
{
    if(q_seed.size() != expected)
    {
        throw nb::value_error(
                (std::string(fn_name) + ": q_seed.size() (" + std::to_string(q_seed.size()) + ") does not match the joint count (" + std::to_string(expected) + ")").c_str());
    }
}

/// L2 distance between two joint vectors after size check. Returns +inf
/// on size mismatch so ranking falls back to a usable order rather than
/// throwing inside std::sort or std::min_element comparators.
inline double l2_distance(const Eigen::VectorXd &a, const Eigen::VectorXd &b)
{
    if(a.size() != b.size())
    {
        return std::numeric_limits<double>::infinity();
    }
    return (a - b).norm();
}

inline std::array<double, 6> to_offset_array(const std::vector<double> &values)
{
    if(values.size() != 6)
    {
        throw nb::value_error("OPWParameters: offsets must have length 6");
    }
    std::array<double, 6> out{};
    std::copy(values.begin(), values.end(), out.begin());
    return out;
}

inline std::array<signed char, 6> to_sign_array(const std::vector<int> &values)
{
    if(values.size() != 6)
    {
        throw nb::value_error("OPWParameters: sign_corrections must have length 6");
    }
    std::array<signed char, 6> out{};
    for(std::size_t i = 0; i < values.size(); ++i)
    {
        if(values[i] != -1 && values[i] != 1)
        {
            throw nb::value_error("OPWParameters: sign_corrections entries must be -1 or +1");
        }
        out[i] = static_cast<signed char>(values[i]);
    }
    return out;
}

inline OPWParametersd make_opw_parameters(double a1, double a2, double b, double c1, double c2, double c3, double c4, const std::vector<double> &offsets,
                                          const std::vector<int> &sign_corrections)
{
    OPWParametersd params{};
    params.a1               = a1;
    params.a2               = a2;
    params.b                = b;
    params.c1               = c1;
    params.c2               = c2;
    params.c3               = c3;
    params.c4               = c4;
    params.offsets          = to_offset_array(offsets);
    params.sign_corrections = to_sign_array(sign_corrections);
    return params;
}

inline std::vector<double> opw_offsets(const OPWParametersd &params)
{
    return {params.offsets.begin(), params.offsets.end()};
}

inline void set_opw_offsets(OPWParametersd &params, const std::vector<double> &offsets)
{
    params.offsets = to_offset_array(offsets);
}

inline std::vector<int> opw_sign_corrections(const OPWParametersd &params)
{
    std::vector<int> out;
    out.reserve(params.sign_corrections.size());
    for(signed char value : params.sign_corrections)
    {
        out.push_back(static_cast<int>(value));
    }
    return out;
}

inline void set_opw_sign_corrections(OPWParametersd &params, const std::vector<int> &sign_corrections)
{
    params.sign_corrections = to_sign_array(sign_corrections);
}

inline VectorXd validated_reference(const char *fn_name, const KC &chain, const std::optional<nb::DRef<const VectorXd>> &q_seed)
{
    const int n        = chain.num_joints();
    VectorXd reference = VectorXd::Zero(n);
    if(!q_seed.has_value())
    {
        return reference;
    }
    validate_seed_size(fn_name, n, *q_seed);
    validate_seed_finite(fn_name, *q_seed);
    reference = q_seed.value();
    return reference;
}

inline VectorXd unwrap_solution(const KC &chain, const VectorXd &q, const VectorXd &reference)
{
    VectorXd out        = q;
    const auto &limits  = chain.limits();
    const double tol    = cartan::detail::default_feasibility_tol<double>();
    const double length = chain.home().translation().norm();
    for(int i = 0; i < chain.num_joints(); ++i)
    {
        if(!cartan::detail::is_zero_pitch_revolute(chain.axis(i), length))
        {
            continue;
        }
        const auto idx = static_cast<std::size_t>(i);
        out(i)         = cartan::detail::unwrap_to_range_nearest(q(i), limits[idx].position_min(), limits[idx].position_max(), reference(i), tol);
    }
    return out;
}

inline UnwrappedResult unwrap_analytical_result(const char *fn_name, const KC &chain, const AnalyticalResult &raw, const VectorXd &reference)
{
    UnwrappedResult out;
    out.status       = raw.status;
    out.error_metric = raw.error_metric;
    if(raw.status != py_analytical_status::ok)
    {
        return out;
    }

    const int n      = chain.num_joints();
    const double tol = cartan::detail::default_feasibility_tol<double>();
    out.solutions.reserve(raw.solutions.size());
    out.tags.reserve(raw.solutions.size());
    for(const auto &q : raw.solutions)
    {
        if(q.size() != n)
        {
            throw nb::value_error((std::string(fn_name) + ": solver returned solution size " + std::to_string(q.size()) + " for chain.num_joints() " + std::to_string(n)).c_str());
        }
        VectorXd unwrapped = unwrap_solution(chain, q, reference);
        out.tags.push_back(cartan::detail::within_limits(unwrapped, chain, tol) ? cartan::range_status::in_range : cartan::range_status::joint_limits_violated);
        out.solutions.push_back(std::move(unwrapped));
    }
    return out;
}

inline AnalyticalResult solve_opw_result(const KC &chain, const OPWParametersd &params, const SE3d &target, double position_tolerance, double singularity_tolerance,
                                         double orientation_tolerance)
{
    auto tolerances = cartan::opw_6r_solver<KC>::default_tolerances();
    tolerances.verification = cartan::verification_tolerance<double>(position_tolerance, orientation_tolerance);
    tolerances.wrist_singularity = cartan::direction_tolerance<double>(singularity_tolerance);
    auto solver = cartan::opw_6r_solver<KC>::make(chain, params, tolerances);
    if(!solver)
    {
        return to_analytical_error_result(solver.error());
    }
    return to_analytical_result(solver->solve(target));
}

inline AnalyticalResult solve_pieper_result(const KC &chain, const SE3d &target)
{
    auto solver = cartan::pieper_6r_solver<KC>::make(chain);
    if(!solver)
    {
        return to_analytical_error_result(solver.error());
    }
    return to_analytical_result(solver->solve(target));
}

inline AnalyticalResult solve_planar_result(const KC &chain, const SE3d &target)
{
    auto solver = cartan::planar_2r_solver<KC>::make(chain);
    if(!solver)
    {
        return to_analytical_error_result(solver.error());
    }
    return to_analytical_result(solver->solve(target));
}

inline AnalyticalResult solve_spatial_3r_result(const KC &chain, const SE3d &target)
{
    auto solver = cartan::spatial_3r_solver<KC>::make(chain);
    if(!solver)
    {
        return to_analytical_error_result(solver.error());
    }
    return to_analytical_result(solver->solve(target));
}

}

namespace cartan::python {

void register_analytical(nb::module_ &m)
{
    nb::module_ analytical = m.def_submodule("analytical", "Closed-form analytical IK solvers and Paden-Kahan subproblems.");

    // ------------------------------------------------------------------
    // AnalyticalStatus enum (6 variants mirroring C++ analytical_failure
    // plus a Python success sentinel "ok", 7 in all). The set is fixed to mirror
    // cartan::analytical_failure; the Python surface intentionally does
    // not expose any legacy "singular" / "near_singular" names.
    // ------------------------------------------------------------------
    nb::enum_<py_analytical_status>(analytical, "AnalyticalStatus",
                                    "Outcome of an analytical IK solve. ok signals success; the six "
                                    "failure variants mirror cartan::analytical_failure.")
            .value("ok", py_analytical_status::ok)
            .value("unreachable", py_analytical_status::unreachable)
            .value("degenerate_geometry", py_analytical_status::degenerate_geometry)
            .value("singular_configuration", py_analytical_status::singular_configuration)
            .value("verification_failed", py_analytical_status::verification_failed)
            .value("non_finite_input", py_analytical_status::non_finite_input)
            .value("invalid_tolerance", py_analytical_status::invalid_tolerance);

    // ------------------------------------------------------------------
    // AnalyticalResult value class (def_ro on the three fields). The
    // solutions list is populated on the success path; status carries
    // the coarse outcome; error_metric is the optional workspace_distance
    // from the C++ analytical_error, and is None wherever that diagnostic
    // carries no magnitude -- including on the success path.
    // ------------------------------------------------------------------
    nb::class_<AnalyticalResult>(analytical, "AnalyticalResult",
                                 "Closed-form solve outcome with always-present fields. "
                                 "solutions is the list of joint vectors that survived FK back-check; "
                                 "status names the coarse outcome; error_metric is the workspace "
                                 "distance magnitude where a geometric inequality failed, and None "
                                 "wherever no such magnitude was computed.")
            .def_ro("solutions", &AnalyticalResult::solutions)
            .def_ro("status", &AnalyticalResult::status)
            .def_ro("error_metric", &AnalyticalResult::error_metric,
                    "Workspace-distance magnitude where a geometric inequality failed, "
                    "else None. Absence is not zero: a target exactly on the workspace "
                    "boundary has a deficit of zero.")
            .def("__repr__",
                 [](const AnalyticalResult &r)
                 {
                     return "AnalyticalResult(num_solutions=" + std::to_string(r.solutions.size()) + ", status=" + std::to_string(static_cast<int>(r.status))
                          + ", error_metric=" + format_error_metric(r.error_metric) + ")";
                 });

    nb::class_<OPWParametersd>(analytical, "OPWParameters", "Geometric OPW parameters for an ortho-parallel spherical-wrist 6R arm.")
            .def(
                    "__init__",
                    [](OPWParametersd *self, double a1, double a2, double b, double c1, double c2, double c3, double c4, const std::vector<double> &offsets,
                       const std::vector<int> &sign_corrections) { new(self) OPWParametersd(make_opw_parameters(a1, a2, b, c1, c2, c3, c4, offsets, sign_corrections)); },
                    "Construct OPW parameters from seven lengths, six offsets, and "
                    "six sign corrections. sign_corrections entries must be -1 or +1.",
                    nb::arg("a1"), nb::arg("a2"), nb::arg("b"), nb::arg("c1"), nb::arg("c2"), nb::arg("c3"), nb::arg("c4"), nb::arg("offsets"), nb::arg("sign_corrections"))
            .def_rw("a1", &OPWParametersd::a1)
            .def_rw("a2", &OPWParametersd::a2)
            .def_rw("b", &OPWParametersd::b)
            .def_rw("c1", &OPWParametersd::c1)
            .def_rw("c2", &OPWParametersd::c2)
            .def_rw("c3", &OPWParametersd::c3)
            .def_rw("c4", &OPWParametersd::c4)
            .def_prop_rw("offsets", &opw_offsets, &set_opw_offsets)
            .def_prop_rw("sign_corrections", &opw_sign_corrections, &set_opw_sign_corrections)
            .def("__repr__",
                 [](const OPWParametersd &p)
                 {
                     return "OPWParameters(a1=" + format_double(p.a1) + ", a2=" + format_double(p.a2) + ", b=" + format_double(p.b) + ", c1=" + format_double(p.c1)
                          + ", c2=" + format_double(p.c2) + ", c3=" + format_double(p.c3) + ", c4=" + format_double(p.c4) + ")";
                 });

    nb::enum_<cartan::opw_branch>(analytical, "OPWBranch", "Stable OPW branch key in ascending shoulder/elbow/wrist order.")
            .value("front_up_no_flip", cartan::opw_branch::front_up_no_flip)
            .value("front_up_flip", cartan::opw_branch::front_up_flip)
            .value("front_down_no_flip", cartan::opw_branch::front_down_no_flip)
            .value("front_down_flip", cartan::opw_branch::front_down_flip)
            .value("back_up_no_flip", cartan::opw_branch::back_up_no_flip)
            .value("back_up_flip", cartan::opw_branch::back_up_flip)
            .value("back_down_no_flip", cartan::opw_branch::back_down_no_flip)
            .value("back_down_flip", cartan::opw_branch::back_down_flip);

    nb::enum_<cartan::range_status>(analytical, "RangeStatus", "Per-solution range verdict for an unwrapped analytical solution.")
            .value("in_range", cartan::range_status::in_range)
            .value("joint_limits_violated", cartan::range_status::joint_limits_violated);

    nb::class_<UnwrappedResult>(analytical, "UnwrappedResult", "Closed-form solve outcome with per-solution range tags.")
            .def_ro("solutions", &UnwrappedResult::solutions)
            .def_ro("tags", &UnwrappedResult::tags)
            .def_ro("status", &UnwrappedResult::status)
            .def_ro("error_metric", &UnwrappedResult::error_metric,
                    "Workspace-distance magnitude where a geometric inequality failed, "
                    "else None. Absence is not zero: a target exactly on the workspace "
                    "boundary has a deficit of zero.")
            .def("__repr__",
                 [](const UnwrappedResult &r)
                 {
                     return "UnwrappedResult(num_solutions=" + std::to_string(r.solutions.size()) + ", status=" + std::to_string(static_cast<int>(r.status))
                          + ", error_metric=" + format_error_metric(r.error_metric) + ")";
                 });

    // Hard-fail target validation happens before the GIL is released so the
    // ValueError is raised on the calling thread.
    analytical.def(
            "solve_pieper_6r",
            [](const KC &chain, const SE3d &target) -> AnalyticalResult
            {
                validate_target_finite("solve_pieper_6r", target);
                return solve_pieper_result(chain, target);
            },
            "Closed-form 6R inverse kinematics for Pieper-type wrists. "
            "Returns up to 8 FK-verified branches; a non-Pieper chain is "
            "rejected when the solver is constructed, so status is "
            "degenerate_geometry and solutions is empty.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "solve_planar_2r",
            [](const KC &chain, const SE3d &target) -> AnalyticalResult
            {
                validate_target_finite("solve_planar_2r", target);
                return solve_planar_result(chain, target);
            },
            "Closed-form planar 2R inverse kinematics. Returns up to two "
            "FK-verified branches (elbow-up and elbow-down). A chain that is "
            "not two revolute joints on parallel axes, whose home end-effector "
            "leaves the mechanism plane, or that has a zero-length link is "
            "rejected at construction: status is degenerate_geometry and "
            "solutions is empty.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "solve_3r",
            [](const KC &chain, const SE3d &target) -> AnalyticalResult
            {
                validate_target_finite("solve_3r", target);
                return solve_spatial_3r_result(chain, target);
            },
            "Closed-form spatial 3R position-only inverse kinematics. "
            "Returns up to four FK-verified branches. A chain that is not "
            "three revolute joints whose first two axes meet at a point, or "
            "whose home end-effector lies on the third axis, is rejected at "
            "construction: status is degenerate_geometry and solutions is "
            "empty.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "solve_opw_6r",
            [](const KC &chain, const OPWParametersd &params, const SE3d &target, double position_tolerance, double singularity_tolerance,
               double orientation_tolerance) -> AnalyticalResult
            {
                validate_target_finite("solve_opw_6r", target);
                nb::gil_scoped_release release;
                return solve_opw_result(chain, params, target, position_tolerance, singularity_tolerance, orientation_tolerance);
            },
            "Closed-form OPW inverse kinematics for offset-shoulder, "
            "ortho-parallel, spherical-wrist 6R arms. Returns up to 8 "
            "FK-verified branches through the same AnalyticalResult contract as "
            "the other analytical solvers. position_tolerance bounds the FK "
            "back-check's position residual, a distance in the chain's linear "
            "unit; orientation_tolerance bounds its orientation residual, the "
            "norm of the residual rotation vector in radians; "
            "singularity_tolerance is the dimensionless |sin(theta5)| below "
            "which the wrist fold path is taken. A NaN or infinite tolerance is "
            "reported as non_finite_input and a zero or negative one as "
            "invalid_tolerance, rather than used.",
            nb::arg("chain"), nb::arg("params"), nb::arg("target").noconvert(),
            nb::arg("position_tolerance") = cartan::opw_6r_solver<KC>::default_position_tolerance,
            nb::arg("singularity_tolerance") = cartan::opw_6r_solver<KC>::default_singularity_tolerance,
            nb::arg("orientation_tolerance") = cartan::opw_6r_solver<KC>::default_orientation_tolerance);

    analytical.def(
            "solve_unwrapped_opw_6r",
            [](const KC &chain, const OPWParametersd &params, const SE3d &target, std::optional<nb::DRef<const VectorXd>> q_seed, double position_tolerance,
               double singularity_tolerance, double orientation_tolerance) -> UnwrappedResult
            {
                validate_target_finite("solve_unwrapped_opw_6r", target);
                VectorXd reference = validated_reference("solve_unwrapped_opw_6r", chain, q_seed);
                nb::gil_scoped_release release;
                AnalyticalResult raw = solve_opw_result(chain, params, target, position_tolerance, singularity_tolerance, orientation_tolerance);
                return unwrap_analytical_result("solve_unwrapped_opw_6r", chain, raw, reference);
            },
            "Solve OPW IK and return every branch with a per-solution range tag. "
            "q_seed selects the nearest 2*pi representative when a joint range "
            "spans multiple turns. position_tolerance bounds the FK back-check's "
            "position residual, a distance in the chain's linear unit; "
            "orientation_tolerance bounds its orientation residual, the norm of "
            "the residual rotation vector in radians; singularity_tolerance is "
            "the dimensionless |sin(theta5)| below which the wrist fold path is "
            "taken. A NaN or infinite tolerance is reported as non_finite_input "
            "and a zero or negative one as invalid_tolerance, rather than used.",
            nb::arg("chain"), nb::arg("params"), nb::arg("target").noconvert(), nb::kw_only(), nb::arg("q_seed") = nb::none(),
            nb::arg("position_tolerance") = cartan::opw_6r_solver<KC>::default_position_tolerance,
            nb::arg("singularity_tolerance") = cartan::opw_6r_solver<KC>::default_singularity_tolerance,
            nb::arg("orientation_tolerance") = cartan::opw_6r_solver<KC>::default_orientation_tolerance);

    analytical.def(
            "solve_unwrapped_pieper_6r",
            [](const KC &chain, const SE3d &target, std::optional<nb::DRef<const VectorXd>> q_seed) -> UnwrappedResult
            {
                validate_target_finite("solve_unwrapped_pieper_6r", target);
                VectorXd reference = validated_reference("solve_unwrapped_pieper_6r", chain, q_seed);
                nb::gil_scoped_release release;
                AnalyticalResult raw = solve_pieper_result(chain, target);
                return unwrap_analytical_result("solve_unwrapped_pieper_6r", chain, raw, reference);
            },
            "Solve Pieper 6R IK and return every branch with a per-solution "
            "range tag.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::kw_only(), nb::arg("q_seed") = nb::none());

    analytical.def(
            "solve_unwrapped_3r",
            [](const KC &chain, const SE3d &target, std::optional<nb::DRef<const VectorXd>> q_seed) -> UnwrappedResult
            {
                validate_target_finite("solve_unwrapped_3r", target);
                VectorXd reference = validated_reference("solve_unwrapped_3r", chain, q_seed);
                nb::gil_scoped_release release;
                AnalyticalResult raw = solve_spatial_3r_result(chain, target);
                return unwrap_analytical_result("solve_unwrapped_3r", chain, raw, reference);
            },
            "Solve spatial 3R IK and return every branch with a per-solution "
            "range tag.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::kw_only(), nb::arg("q_seed") = nb::none());

    analytical.def(
            "solve_unwrapped_planar_2r",
            [](const KC &chain, const SE3d &target, std::optional<nb::DRef<const VectorXd>> q_seed) -> UnwrappedResult
            {
                validate_target_finite("solve_unwrapped_planar_2r", target);
                VectorXd reference = validated_reference("solve_unwrapped_planar_2r", chain, q_seed);
                nb::gil_scoped_release release;
                AnalyticalResult raw = solve_planar_result(chain, target);
                return unwrap_analytical_result("solve_unwrapped_planar_2r", chain, raw, reference);
            },
            "Solve planar 2R IK and return every branch with a per-solution "
            "range tag.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::kw_only(), nb::arg("q_seed") = nb::none());

    // ------------------------------------------------------------------
    // Paden-Kahan subproblems as free functions. Subproblem 1 returns a
    // single angle; subproblem 2 returns up to two (theta1, theta2)
    // pairs; subproblem 3 returns up to two angles. Each surfaces the
    // C++ expected<...> as either the value or std::nullopt (subproblems
    // 2 and 3) / NaN (subproblem 1) — exposing the failure variants
    // through the existing analytical_failure-to-string convention
    // would require a side-channel; the optional / NaN shape is the
    // canonical Pinocchio / KDL convention for teaching-grade subproblem
    // access.
    // ------------------------------------------------------------------
    analytical.def(
            "paden_kahan_1",
            [](const Vec3d &omega, const Vec3d &q, const Vec3d &p, const Vec3d &p_prime) -> std::optional<double>
            {
                auto r = cartan::paden_kahan_1<double>(omega, q, p, p_prime);
                if(!r)
                    return std::nullopt;
                return *r;
            },
            "Paden-Kahan subproblem 1: find theta such that exp([omega]*theta) "
            "applied at q maps p to p'. Returns None whenever no angle is "
            "returned, which covers all of: the two points differ in their "
            "component along omega; they are not equidistant from the axis; the "
            "computed angle does not reconstruct p'; both points coincide on the "
            "axis, so every angle is a solution; an argument is NaN or infinite; "
            "or omega is not a unit vector.",
            nb::arg("omega").noconvert(), nb::arg("q").noconvert(), nb::arg("p").noconvert(), nb::arg("p_prime").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "paden_kahan_1_direction",
            [](const Vec3d &omega, const Vec3d &u, const Vec3d &u_prime) -> std::optional<double>
            {
                auto r = cartan::paden_kahan_1_direction<double>(omega, u, u_prime);
                if(!r)
                    return std::nullopt;
                return *r;
            },
            "Paden-Kahan subproblem 1 for unit direction vectors about an axis "
            "through the origin: find theta such that exp([omega]*theta) maps u "
            "to u'. The residuals it judges are dimensionless, so it takes no "
            "axis point and requires u and u' to be unit vectors; a position "
            "pair returns None rather than being judged against a threshold that "
            "does not apply to it. Returns None on the same conditions as "
            "paden_kahan_1.",
            nb::arg("omega").noconvert(), nb::arg("u").noconvert(), nb::arg("u_prime").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "paden_kahan_2",
            [](const Vec3d &omega1, const Vec3d &omega2, const Vec3d &q, const Vec3d &p, const Vec3d &p_prime) -> std::vector<std::pair<double, double>>
            {
                auto r = cartan::paden_kahan_2<double>(omega1, omega2, q, p, p_prime);
                std::vector<std::pair<double, double>> out;
                if(!r)
                    return out;
                out.reserve(static_cast<std::size_t>(r->count));
                for(int i = 0; i < r->count; ++i)
                {
                    out.emplace_back(r->solutions[static_cast<std::size_t>(i)]);
                }
                return out;
            },
            "Paden-Kahan subproblem 2: find up to two (theta1, theta2) pairs "
            "such that exp([omega1]*theta1) * exp([omega2]*theta2) applied at q "
            "maps p to p'. Axes omega1 and omega2 must intersect at q. Returns "
            "an empty list whenever no pair is returned, which covers a target "
            "no pair of rotations reaches, a pair whose angles do not "
            "reconstruct it, parallel axes, a NaN or infinite argument, and a "
            "non-unit axis.",
            nb::arg("omega1").noconvert(), nb::arg("omega2").noconvert(), nb::arg("q").noconvert(), nb::arg("p").noconvert(), nb::arg("p_prime").noconvert(),
            nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "paden_kahan_3",
            [](const Vec3d &omega, const Vec3d &q, const Vec3d &p, const Vec3d &p_prime, double delta) -> std::vector<double>
            {
                auto r = cartan::paden_kahan_3<double>(omega, q, p, p_prime, delta);
                std::vector<double> out;
                if(!r)
                    return out;
                out.reserve(static_cast<std::size_t>(r->count));
                for(int i = 0; i < r->count; ++i)
                {
                    out.push_back(r->solutions[static_cast<std::size_t>(i)]);
                }
                return out;
            },
            "Paden-Kahan subproblem 3: find up to two theta values such that "
            "||exp([omega]*theta)*p - p'|| == delta, with the rotation taken "
            "about the axis omega through q. Returns an empty list whenever no "
            "angle is returned, which covers an unachievable distance, a point "
            "on the axis for which the achieved distance is constant and equal "
            "to delta so every angle is a solution, a NaN or infinite argument "
            "including delta, and a non-unit axis.",
            nb::arg("omega").noconvert(), nb::arg("q").noconvert(), nb::arg("p").noconvert(), nb::arg("p_prime").noconvert(), nb::arg("delta"),
            nb::call_guard<nb::gil_scoped_release>());

    // ------------------------------------------------------------------
    // Multi-solution helpers.
    //   closest_to_seed: minimizer of the L2 distance over result.solutions;
    //   verify_solution: FK back-check at a single tolerance mapped to
    //     both position and orientation tolerances of the C++ verifier;
    //   filter_valid_solutions: new AnalyticalResult keeping only the
    //     branches that survive verify_solution at the given tolerance;
    //   solve_all: dispatches by chain.num_joints() (6 -> pieper, 2 ->
    //     planar, 3 -> spatial-3r; else degenerate_geometry) and ranks
    //     the surviving branches by distance_to_seed when q_seed is
    //     supplied, otherwise leaves the solver's native order intact.
    // ------------------------------------------------------------------
    analytical.def(
            "closest_to_seed",
            [](const AnalyticalResult &result, const nb::DRef<const VectorXd> &q_seed) -> std::optional<VectorXd>
            {
                validate_seed_finite("closest_to_seed", q_seed);
                if(result.solutions.empty())
                    return std::nullopt;
                validate_seed_size("closest_to_seed", static_cast<int>(result.solutions.front().size()), q_seed);
                const VectorXd seed = q_seed;
                auto it             = std::min_element(result.solutions.begin(), result.solutions.end(),
                                                       [&seed](const VectorXd &a, const VectorXd &b) { return l2_distance(a, seed) < l2_distance(b, seed); });
                return *it;
            },
            "Return the solution closest to q_seed by L2 distance. "
            "Returns None when result.solutions is empty.",
            nb::arg("result"), nb::arg("q_seed").noconvert(), nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "verify_solution",
            [](const KC &chain, const nb::DRef<const VectorXd> &q, const SE3d &target, double tolerance) -> bool
            {
                validate_target_finite("verify_solution", target);
                if(q.size() != chain.num_joints())
                {
                    throw nb::value_error(("verify_solution: q.size() (" + std::to_string(q.size()) + ") does not match chain.num_joints() ("
                                           + std::to_string(chain.num_joints()) + ")")
                                                  .c_str());
                }
                if(!q.allFinite())
                {
                    throw nb::value_error("verify_solution: q contains a NaN or non-finite component");
                }
                cartan::convergence_criteria<double> criteria{tolerance, tolerance, 0, 0};
                return cartan::verify_solution(chain, target, VectorXd(q), criteria);
            },
            "FK back-check: forward_kinematics(chain, q) must agree with target "
            "to within tolerance in both translation and rotation components of "
            "the body twist. The single tolerance argument is applied to both "
            "the position and orientation tolerances of the C++ verifier.",
            nb::arg("chain"), nb::arg("q").noconvert(), nb::arg("target").noconvert(), nb::arg("tolerance") = 1e-6, nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "filter_valid_solutions",
            [](const KC &chain, const AnalyticalResult &result, const SE3d &target, double tolerance) -> AnalyticalResult
            {
                validate_target_finite("filter_valid_solutions", target);
                cartan::convergence_criteria<double> criteria{tolerance, tolerance, 0, 0};
                AnalyticalResult filtered;
                filtered.status       = result.status;
                filtered.error_metric = result.error_metric;
                filtered.solutions.reserve(result.solutions.size());
                for(const auto &q : result.solutions)
                {
                    if(q.size() != chain.num_joints())
                        continue;
                    if(cartan::verify_solution(chain, target, q, criteria))
                    {
                        filtered.solutions.push_back(q);
                    }
                }
                return filtered;
            },
            "Return a new AnalyticalResult keeping only the solutions that "
            "FK-verify against target within tolerance. The status and "
            "error_metric of the input are preserved.",
            nb::arg("chain"), nb::arg("result"), nb::arg("target").noconvert(), nb::arg("tolerance") = 1e-6, nb::call_guard<nb::gil_scoped_release>());

    analytical.def(
            "solve_all",
            [](const KC &chain, const SE3d &target, std::optional<nb::DRef<const VectorXd>> q_seed, int /*rank*/) -> AnalyticalResult
            {
                validate_target_finite("solve_all", target);
                const int n = chain.num_joints();
                if(q_seed.has_value())
                {
                    validate_seed_size("solve_all", n, *q_seed);
                    validate_seed_finite("solve_all", *q_seed);
                }
                AnalyticalResult result;
                switch(n)
                {
                    case 6:
                        result = solve_pieper_result(chain, target);
                        break;
                    case 2:
                        result = solve_planar_result(chain, target);
                        break;
                    case 3:
                        result = solve_spatial_3r_result(chain, target);
                        break;
                    default:
                        result.status       = py_analytical_status::degenerate_geometry;
                        result.error_metric = std::nullopt;
                        return result;
                }

                if(q_seed.has_value() && !result.solutions.empty())
                {
                    const VectorXd seed = q_seed.value();
                    std::sort(result.solutions.begin(), result.solutions.end(), [&seed](const VectorXd &a, const VectorXd &b) { return l2_distance(a, seed) < l2_distance(b, seed); });
                }
                return result;
            },
            "Dispatch by chain.num_joints() to the matching closed-form solver "
            "(6 -> Pieper, 2 -> planar-2R, 3 -> spatial-3R; else status is "
            "degenerate_geometry). When q_seed is supplied the surviving "
            "branches are sorted by ascending L2 distance to q_seed so that "
            "result.solutions[0] is the seed-nearest branch. The rank kwarg "
            "is reserved for future ranking strategies; only rank=0 "
            "(distance_to_seed) is implemented today.",
            nb::arg("chain"), nb::arg("target").noconvert(), nb::kw_only(), nb::arg("q_seed") = nb::none(), nb::arg("rank") = 0, nb::call_guard<nb::gil_scoped_release>());
}

}
