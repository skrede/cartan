"""Closed-form analytical IK: solve_pieper_6r / solve_planar_2r / solve_3r + helpers.

Pieper happy path is anchored on the ABB IRB 120 vendored URDF — its wrist axes
do intersect at a common point, so it satisfies the strict Pieper precondition
and the Pieper-6R solver returns up to 8 FK-verified branches per random
reachable target. The KUKA KR 6 R900 SIXX and UR5e vendored URDFs carry small
offsets that violate the strict-intersection precondition, so they return
either degenerate_geometry (UR5e — the wrist-axis intersection finder fails
during ctor) or unreachable (KR6 — the wrist construction succeeds but the
downstream workspace check rejects FK-walked targets). Those non-IRB
arms are exercised as soft-fail-path coverage rather than as happy-path
parity cases.
"""

from __future__ import annotations

import numpy as np
import pytest

import cartan


POS_TOL = 1e-6
STRICT_TOL = 1e-9


def _se3_from_rotation_translation(
    rotation: cartan.SO3, translation: np.ndarray,
) -> cartan.SE3:
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation.matrix()
    matrix[:3, 3] = translation
    return cartan.SE3.from_matrix(matrix)


def _make_kr6_opw_chain() -> cartan.KinematicChain:
    a1, a2, c1, c2, c3, c4 = 0.025, -0.035, 0.400, 0.455, 0.420, 0.080
    shoulder = np.array([a1, 0.0, c1], dtype=np.float64)
    elbow = np.array([a1 + c2, 0.0, c1], dtype=np.float64)
    wrist = np.array([a1 + c2 + c3, 0.0, c1 - a2], dtype=np.float64)
    axes = [
        cartan.ScrewAxis.revolute(
            np.array([0.0, 0.0, -1.0], dtype=np.float64),
            np.zeros(3, dtype=np.float64),
        ),
        cartan.ScrewAxis.revolute(
            np.array([0.0, 1.0, 0.0], dtype=np.float64), shoulder),
        cartan.ScrewAxis.revolute(
            np.array([0.0, 1.0, 0.0], dtype=np.float64), elbow),
        cartan.ScrewAxis.revolute(
            np.array([-1.0, 0.0, 0.0], dtype=np.float64), wrist),
        cartan.ScrewAxis.revolute(
            np.array([0.0, 1.0, 0.0], dtype=np.float64), wrist),
        cartan.ScrewAxis.revolute(
            np.array([-1.0, 0.0, 0.0], dtype=np.float64), wrist),
    ]
    home = _se3_from_rotation_translation(
        cartan.SO3.exp(np.array([0.0, np.pi / 2.0, 0.0], dtype=np.float64)),
        np.array([a1 + c2 + c3 + c4, 0.0, c1 - a2], dtype=np.float64),
    )
    limits = [cartan.JointLimits(-np.pi, np.pi)] * 6
    return cartan.KinematicChain(home, axes, limits)


def _kr6_opw_params() -> cartan.OPWParameters:
    return cartan.OPWParameters(
        0.025,
        -0.035,
        0.0,
        0.400,
        0.455,
        0.420,
        0.080,
        offsets=[0.0, -np.pi / 2.0, 0.0, 0.0, 0.0, 0.0],
        sign_corrections=[-1, 1, 1, -1, 1, -1],
    )


def _make_3r_zyz_chain(
    lo: float, hi: float, reach: float = 0.8,
) -> cartan.KinematicChain:
    axes = [
        cartan.ScrewAxis.revolute(
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
            np.zeros(3, dtype=np.float64),
        ),
        cartan.ScrewAxis.revolute(
            np.array([0.0, 1.0, 0.0], dtype=np.float64),
            np.zeros(3, dtype=np.float64),
        ),
        cartan.ScrewAxis.revolute(
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
            np.array([0.5, 0.0, 0.0], dtype=np.float64),
        ),
    ]
    home = _se3_from_rotation_translation(
        cartan.SO3.identity(), np.array([reach, 0.0, 0.0], dtype=np.float64))
    limits = [cartan.JointLimits(lo, hi)] * 3
    return cartan.KinematicChain(home, axes, limits)


def _fk_pose_error(
    chain: cartan.KinematicChain, q: np.ndarray, target: cartan.SE3,
) -> float:
    fk = cartan.forward_kinematics(chain, q)
    pos_err = float(np.linalg.norm(fk.translation - target.translation))
    rot_err = float((fk.rotation.inverse() * target.rotation).log().dot(
        (fk.rotation.inverse() * target.rotation).log()
    ) ** 0.5)
    return max(pos_err, rot_err)


def _draw_q(chain: cartan.KinematicChain, rng: np.random.Generator) -> np.ndarray:
    """Draw a random joint vector clamped to a sane (mid +/- 0.4 * span) range.

    Joints with quasi-infinite URDF defaults (e.g. continuous-revolute fallback
    bounds) are sampled in +/- pi to keep the rng.uniform call well-conditioned.
    """
    n = chain.num_joints()
    lims = chain.limits()
    out = np.empty(n, dtype=np.float64)
    for j in range(n):
        lo = lims[j].position_min
        hi = lims[j].position_max
        if not (np.isfinite(lo) and np.isfinite(hi)) or (hi - lo) > 1e6:
            lo, hi = -np.pi, np.pi
        mid = 0.5 * (lo + hi)
        half = 0.4 * (hi - lo)
        out[j] = rng.uniform(mid - half, mid + half)
    return out


# ---------------------------------------------------------------------------
# AnalyticalStatus enum: spot-check the 7 variants and assert no legacy names.
# ---------------------------------------------------------------------------


def test_analytical_status_enum_values() -> None:
    for name in (
        "ok",
        "unreachable",
        "degenerate_geometry",
        "singular_configuration",
        "verification_failed",
        "non_finite_input",
        "invalid_tolerance",
    ):
        assert hasattr(cartan.AnalyticalStatus, name), (
            f"AnalyticalStatus missing variant {name}"
        )
    # No stray legacy names from the pre-correction wording:
    assert not hasattr(cartan.AnalyticalStatus, "singular")
    assert not hasattr(cartan.AnalyticalStatus, "near_singular")


def test_analytical_submodule_surface() -> None:
    for name in (
        "AnalyticalResult",
        "AnalyticalStatus",
        "OPWBranch",
        "OPWParameters",
        "RangeStatus",
        "UnwrappedResult",
        "solve_opw_6r",
        "solve_pieper_6r",
        "solve_planar_2r",
        "solve_3r",
        "solve_unwrapped_opw_6r",
        "solve_unwrapped_pieper_6r",
        "solve_unwrapped_3r",
        "solve_unwrapped_planar_2r",
        "paden_kahan_1",
        "paden_kahan_2",
        "paden_kahan_3",
        "closest_to_seed",
        "verify_solution",
        "filter_valid_solutions",
        "solve_all",
    ):
        assert hasattr(cartan.analytical, name), (
            f"cartan.analytical missing {name}"
        )


# ---------------------------------------------------------------------------
# OPW + unwrapped analytical parity.
# ---------------------------------------------------------------------------


def test_opw_parameters_accept_kr6_values() -> None:
    params = _kr6_opw_params()
    assert params.a1 == pytest.approx(0.025)
    assert params.a2 == pytest.approx(-0.035)
    assert params.b == pytest.approx(0.0)
    assert params.c1 == pytest.approx(0.400)
    assert params.c2 == pytest.approx(0.455)
    assert params.c3 == pytest.approx(0.420)
    assert params.c4 == pytest.approx(0.080)
    assert params.offsets == pytest.approx(
        [0.0, -np.pi / 2.0, 0.0, 0.0, 0.0, 0.0])
    assert params.sign_corrections == [-1, 1, 1, -1, 1, -1]


def test_opw_parameters_reject_bad_sign_correction() -> None:
    with pytest.raises(ValueError):
        cartan.OPWParameters(
            0.025,
            -0.035,
            0.0,
            0.400,
            0.455,
            0.420,
            0.080,
            offsets=[0.0, -np.pi / 2.0, 0.0, 0.0, 0.0, 0.0],
            sign_corrections=[-1, 1, 1, 0, 1, -1],
        )


def test_solve_opw_6r_kr6_round_trip() -> None:
    chain = _make_kr6_opw_chain()
    params = _kr6_opw_params()
    q_known = np.array([0.3, -0.4, 0.5, 0.2, -0.3, 0.1], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)

    result = cartan.analytical.solve_opw_6r(
        chain,
        params,
        target,
        position_tolerance=STRICT_TOL,
        singularity_tolerance=STRICT_TOL,
        orientation_tolerance=STRICT_TOL,
    )

    assert result.status == cartan.AnalyticalStatus.ok
    assert len(result.solutions) >= 1
    for q in result.solutions:
        assert q.shape == (6,)
        # The assertion below is on the worse of the position and orientation
        # errors, so both tolerances have to be passed for the gate to enforce
        # what is asserted: position_tolerance no longer binds orientation.
        assert _fk_pose_error(chain, q, target) < STRICT_TOL


def test_unwrapped_opw_tags_in_range_branch() -> None:
    chain = _make_kr6_opw_chain()
    params = _kr6_opw_params()
    q_known = np.array([0.3, -0.4, 0.5, 0.2, -0.3, 0.1], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)

    raw = cartan.analytical.solve_opw_6r(
        chain, params, target, position_tolerance=STRICT_TOL)
    unwrapped = cartan.analytical.solve_unwrapped_opw_6r(
        chain, params, target, position_tolerance=STRICT_TOL)

    assert raw.status == cartan.AnalyticalStatus.ok
    assert unwrapped.status == cartan.AnalyticalStatus.ok
    assert len(unwrapped.solutions) == len(raw.solutions)
    assert len(unwrapped.tags) == len(unwrapped.solutions)
    assert cartan.RangeStatus.in_range in unwrapped.tags
    for q, tag in zip(unwrapped.solutions, unwrapped.tags):
        if tag == cartan.RangeStatus.in_range:
            assert np.all(q >= -np.pi - STRICT_TOL)
            assert np.all(q <= np.pi + STRICT_TOL)
            assert _fk_pose_error(chain, q, target) < STRICT_TOL


def test_unwrapped_3r_honors_q_seed_reference() -> None:
    chain = _make_3r_zyz_chain(-3.0 * np.pi, 3.0 * np.pi)
    q_known = np.array([0.3, 0.5, -0.2], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)
    seed = np.array([0.3 + 2.0 * np.pi, 0.5, -0.2], dtype=np.float64)

    toward_zero = cartan.analytical.solve_unwrapped_3r(chain, target)
    toward_seed = cartan.analytical.solve_unwrapped_3r(
        chain, target, q_seed=seed)

    assert toward_zero.status == cartan.AnalyticalStatus.ok
    assert toward_seed.status == cartan.AnalyticalStatus.ok
    assert len(toward_zero.solutions) == len(toward_seed.solutions)
    assert len(toward_zero.tags) == len(toward_seed.tags)
    assert any(
        abs(qs[0] - qz[0] - 2.0 * np.pi) < 1e-6
        for qz, qs in zip(toward_zero.solutions, toward_seed.solutions)
    )


def test_unwrapped_tight_range_tags_violations_without_dropping() -> None:
    chain = _make_3r_zyz_chain(0.1, 0.2)
    q_known = np.array([0.3, 0.5, -0.2], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)

    raw = cartan.analytical.solve_3r(chain, target)
    unwrapped = cartan.analytical.solve_unwrapped_3r(chain, target)

    assert raw.status == cartan.AnalyticalStatus.ok
    assert unwrapped.status == cartan.AnalyticalStatus.ok
    assert len(unwrapped.solutions) == len(raw.solutions)
    assert len(unwrapped.tags) == len(unwrapped.solutions)
    assert unwrapped.tags
    assert all(tag == cartan.RangeStatus.joint_limits_violated
               for tag in unwrapped.tags)


def _tilted_millimeter_chain(
    chain: cartan.KinematicChain, tilt: cartan.SO3, lo: float, hi: float,
) -> cartan.KinematicChain:
    """The chain in millimeters on a tilted base, each axis given by a point
    half a meter along it, where the cross product leaves a rounding error that
    the distance of the axis from the origin does not show."""
    rotation = tilt.matrix()
    axes = []
    for axis in chain.axes():
        omega = axis.omega()
        point = 1000.0 * np.cross(omega, axis.v()) + 500.0 * omega
        axes.append(cartan.ScrewAxis.revolute(
            rotation @ omega, rotation @ point))
    home = chain.home()
    placed = _se3_from_rotation_translation(
        tilt * home.rotation, 1000.0 * rotation @ home.translation)
    return cartan.KinematicChain(
        placed, axes, [cartan.JointLimits(lo, hi)] * len(axes))


@pytest.mark.parametrize(
    "reach", [0.8, 0.0], ids=["tool_away_from_frame", "tool_at_frame"])
def test_unwrapped_3r_turns_every_joint_of_a_tilted_millimeter_chain(
    reach: float,
) -> None:
    q_known = np.array([0.3, 0.5, -0.2], dtype=np.float64) + 2.0 * np.pi
    rng = np.random.default_rng(seed=7)
    for _ in range(50):
        chain = _tilted_millimeter_chain(
            _make_3r_zyz_chain(-np.pi, np.pi, reach),
            cartan.SO3.exp(rng.uniform(-np.pi, np.pi, size=3)),
            np.pi, 3.0 * np.pi)
        target = cartan.forward_kinematics(chain, q_known)

        unwrapped = cartan.analytical.solve_unwrapped_3r(chain, target)

        assert unwrapped.status == cartan.AnalyticalStatus.ok
        assert all(tag == cartan.RangeStatus.in_range
                   for tag in unwrapped.tags)


def test_unwrapped_planar_2r_and_pieper_preserve_counts(
    planar_2r_chain: cartan.KinematicChain,
    irb120_chain: cartan.KinematicChain,
) -> None:
    q_2r = np.array([0.3, -0.4], dtype=np.float64)
    target_2r = cartan.forward_kinematics(planar_2r_chain, q_2r)
    raw_2r = cartan.analytical.solve_planar_2r(planar_2r_chain, target_2r)
    unwrapped_2r = cartan.analytical.solve_unwrapped_planar_2r(
        planar_2r_chain, target_2r, q_seed=q_2r)
    assert unwrapped_2r.status == raw_2r.status
    assert len(unwrapped_2r.solutions) == len(raw_2r.solutions)
    assert len(unwrapped_2r.tags) == len(unwrapped_2r.solutions)

    rng = np.random.default_rng(seed=123)
    q_6r = _draw_q(irb120_chain, rng)
    target_6r = cartan.forward_kinematics(irb120_chain, q_6r)
    raw_6r = cartan.analytical.solve_pieper_6r(irb120_chain, target_6r)
    unwrapped_6r = cartan.analytical.solve_unwrapped_pieper_6r(
        irb120_chain, target_6r, q_seed=q_6r)
    assert unwrapped_6r.status == raw_6r.status
    assert len(unwrapped_6r.solutions) == len(raw_6r.solutions)
    assert len(unwrapped_6r.tags) == len(unwrapped_6r.solutions)


# ---------------------------------------------------------------------------
# Pieper happy path: IRB 120 satisfies the strict wrist-intersection
# precondition and returns FK-verified branches on every random reachable
# target. This is the canonical Pieper parity case.
# ---------------------------------------------------------------------------


def test_solve_pieper_6r_irb120_returns_fk_verified_solutions(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=42)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)

    result = cartan.analytical.solve_pieper_6r(chain, target)

    assert result.status == cartan.AnalyticalStatus.ok, (
        f"IRB120 returned {result.status!r} on FK-walked target"
    )
    assert len(result.solutions) >= 1
    for i, q in enumerate(result.solutions):
        assert q.shape == (chain.num_joints(),)
        T = cartan.forward_kinematics(chain, q)
        pos_err = float(np.linalg.norm(T.translation - target.translation))
        assert pos_err < POS_TOL, (
            f"IRB120 FK verification failed on branch {i}: pos_err={pos_err}"
        )


def test_solve_pieper_6r_irb120_returns_multiple_branches(
    irb120_chain: cartan.KinematicChain,
) -> None:
    # A reachable target from a non-singular q usually yields the full set
    # of 8 Pieper branches; spot-check that the solver doesn't collapse to
    # a single branch (which would suggest the FK back-check is overly
    # aggressive).
    chain = irb120_chain
    rng = np.random.default_rng(seed=11)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.ok
    # Non-singular targets typically yield >= 4 branches; assert weakly.
    assert len(result.solutions) >= 2, (
        f"expected >= 2 branches, got {len(result.solutions)}"
    )


# ---------------------------------------------------------------------------
# Pieper soft-fail path: UR5e + KR6 vendored URDFs carry wrist offsets that
# violate the strict Pieper-intersection precondition. Documented behavior is
# a non-ok status with empty solutions. The test asserts the surface contract.
# ---------------------------------------------------------------------------


def test_solve_pieper_6r_ur5e_soft_fails_on_wrist_offset(
    ur5e_chain: cartan.KinematicChain,
) -> None:
    chain = ur5e_chain
    rng = np.random.default_rng(seed=42)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_pieper_6r(chain, target)
    # UR5e vendored URDF has an offset wrist; the strict Pieper solver
    # rejects it when the factory validates the chain (degenerate_geometry) or
    # during decomposition (unreachable / verification_failed).
    assert result.status in (
        cartan.AnalyticalStatus.degenerate_geometry,
        cartan.AnalyticalStatus.unreachable,
        cartan.AnalyticalStatus.verification_failed,
    ), f"UR5e returned unexpected status {result.status!r}"
    assert result.solutions == []


def test_solve_pieper_6r_kr6_soft_fails_on_wrist_offset(
    kr6_chain: cartan.KinematicChain,
) -> None:
    chain = kr6_chain
    rng = np.random.default_rng(seed=42)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_pieper_6r(chain, target)
    # KR6 vendored URDF has an offset wrist; the Pieper ctor accepts it
    # (the wrist construction succeeds) but the downstream workspace /
    # FK-verification step rejects FK-walked random targets.
    assert result.status in (
        cartan.AnalyticalStatus.degenerate_geometry,
        cartan.AnalyticalStatus.unreachable,
        cartan.AnalyticalStatus.verification_failed,
    ), f"KR6 returned unexpected status {result.status!r}"
    assert result.solutions == []


# ---------------------------------------------------------------------------
# Pieper rejected-by-design: 7R iiwa14 + non-6R-revolute cartanbot.
# ---------------------------------------------------------------------------


def test_solve_pieper_6r_iiwa14_returns_degenerate_geometry(
    iiwa14_chain: cartan.KinematicChain,
) -> None:
    chain = iiwa14_chain
    n = chain.num_joints()
    target = cartan.forward_kinematics(chain, np.zeros(n))
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.degenerate_geometry
    assert result.solutions == []


def test_solve_pieper_6r_cartanbot_returns_degenerate_geometry(
    cartanbot_chain: cartan.KinematicChain,
) -> None:
    # cartanbot has prismatic + continuous joints — the Pieper solver's
    # all-revolute precondition rejects it at ctor.
    chain = cartanbot_chain
    n = chain.num_joints()
    target = cartan.forward_kinematics(chain, np.zeros(n))
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.degenerate_geometry
    assert result.solutions == []


# ---------------------------------------------------------------------------
# planar 2R + spatial 3R: synthetic chains exercise both solvers end-to-end.
# ---------------------------------------------------------------------------


def test_solve_planar_2r_returns_fk_verified_branches(
    planar_2r_chain: cartan.KinematicChain,
) -> None:
    chain = planar_2r_chain
    rng = np.random.default_rng(seed=7)
    # Stay inside the reachable annulus by sampling within +/- pi/2.
    q_truth = rng.uniform(-np.pi / 2, np.pi / 2, size=2)
    target = cartan.forward_kinematics(chain, q_truth)

    result = cartan.analytical.solve_planar_2r(chain, target)
    assert result.status == cartan.AnalyticalStatus.ok
    assert len(result.solutions) >= 1
    for q in result.solutions:
        T = cartan.forward_kinematics(chain, q)
        assert np.linalg.norm(T.translation - target.translation) < POS_TOL


def test_solve_3r_returns_fk_verified_branches() -> None:
    # Build a small spatial 3R chain inline (no conftest fixture exists for it).
    s1 = cartan.ScrewAxis.revolute(
        np.array([0.0, 0.0, 1.0]), np.zeros(3))
    s2 = cartan.ScrewAxis.revolute(
        np.array([0.0, 1.0, 0.0]), np.zeros(3))
    s3 = cartan.ScrewAxis.revolute(
        np.array([0.0, 1.0, 0.0]), np.array([1.0, 0.0, 0.0]))
    home = cartan.SE3.exp(np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0]))
    limits = [cartan.JointLimits(-np.pi, np.pi)] * 3
    chain = cartan.KinematicChain(home, [s1, s2, s3], limits)

    q_truth = np.array([0.3, -0.4, 0.5])
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_3r(chain, target)

    assert result.status == cartan.AnalyticalStatus.ok
    assert len(result.solutions) >= 1
    for q in result.solutions:
        T = cartan.forward_kinematics(chain, q)
        assert np.linalg.norm(T.translation - target.translation) < POS_TOL


# ---------------------------------------------------------------------------
# Paden-Kahan subproblems.
# ---------------------------------------------------------------------------


def test_paden_kahan_1_recovers_known_angle() -> None:
    # Rotate p = [1, 0, 0] about z through the origin by pi/4 and recover
    # the angle. paden_kahan_1 signature is (omega, q, p, p').
    omega = np.array([0.0, 0.0, 1.0])
    r = np.zeros(3)
    p = np.array([1.0, 0.0, 0.0])
    theta_truth = np.pi / 4
    c, s = np.cos(theta_truth), np.sin(theta_truth)
    p_prime = np.array([c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]])
    theta = cartan.analytical.paden_kahan_1(omega, r, p, p_prime)
    assert theta is not None
    assert abs(theta - theta_truth) < 1e-10


def test_paden_kahan_2_returns_list_of_pairs() -> None:
    # Two rotations about z and y through the origin; pick a generic target
    # and check the solver returns valid (theta1, theta2) pairs.
    omega1 = np.array([0.0, 0.0, 1.0])
    omega2 = np.array([0.0, 1.0, 0.0])
    q = np.zeros(3)
    p = np.array([1.0, 0.0, 0.0])
    # Apply rot_z(0.3) * rot_y(0.4) to p analytically.
    Ry = np.array([
        [np.cos(0.4), 0.0, np.sin(0.4)],
        [0.0, 1.0, 0.0],
        [-np.sin(0.4), 0.0, np.cos(0.4)],
    ])
    Rz = np.array([
        [np.cos(0.3), -np.sin(0.3), 0.0],
        [np.sin(0.3), np.cos(0.3), 0.0],
        [0.0, 0.0, 1.0],
    ])
    p_prime = Rz @ Ry @ p
    pairs = cartan.analytical.paden_kahan_2(omega1, omega2, q, p, p_prime)
    assert isinstance(pairs, list)
    assert len(pairs) >= 1
    for t1, t2 in pairs:
        assert isinstance(t1, float)
        assert isinstance(t2, float)


def test_paden_kahan_3_returns_distance_solutions() -> None:
    # paden_kahan_3 finds theta such that ||rot(omega,theta)*p - p'|| = delta.
    omega = np.array([0.0, 0.0, 1.0])
    q = np.zeros(3)
    p = np.array([1.0, 0.0, 0.0])
    p_prime = np.array([0.0, 1.0, 0.0])
    delta = float(np.linalg.norm(p - p_prime))  # exactly satisfied at theta=0
    thetas = cartan.analytical.paden_kahan_3(omega, q, p, p_prime, delta)
    assert isinstance(thetas, list)
    assert len(thetas) >= 1


# ---------------------------------------------------------------------------
# Multi-solution helpers.
# ---------------------------------------------------------------------------


def test_closest_to_seed_picks_the_nearest_branch(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=0)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.ok

    # Seed slightly perturbed from q_truth; closest_to_seed should pick the
    # branch nearest q_truth (which exists since FK is a round-trip).
    seed = q_truth + rng.uniform(-0.01, 0.01, size=q_truth.size)
    closest = cartan.analytical.closest_to_seed(result, seed)
    assert closest is not None
    assert closest.shape == (chain.num_joints(),)
    # Verify it is in fact the nearest:
    dists = [float(np.linalg.norm(q - seed)) for q in result.solutions]
    chosen_dist = float(np.linalg.norm(closest - seed))
    assert chosen_dist == pytest.approx(min(dists))


def test_closest_to_seed_returns_none_on_empty(
    cartanbot_chain: cartan.KinematicChain,
) -> None:
    chain = cartanbot_chain
    target = cartan.forward_kinematics(chain, np.zeros(chain.num_joints()))
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.solutions == []
    seed = np.zeros(chain.num_joints())
    assert cartan.analytical.closest_to_seed(result, seed) is None


def test_verify_solution_accepts_fk_inverse(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=11)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    assert cartan.analytical.verify_solution(chain, q_truth, target, 1e-6)


def test_verify_solution_rejects_off_target(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=99)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    # Bias q far away from any valid solution; verify_solution returns False.
    q_wrong = q_truth + 1.5  # large enough offset to fail the back-check
    assert not cartan.analytical.verify_solution(chain, q_wrong, target, 1e-6)


def test_filter_valid_solutions_keeps_only_passing(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=22)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.ok
    filtered = cartan.analytical.filter_valid_solutions(
        chain, result, target, 1e-6)
    assert filtered.status == result.status
    assert len(filtered.solutions) >= 1
    # Every kept solution must FK-verify at 1e-6:
    for q in filtered.solutions:
        assert cartan.analytical.verify_solution(chain, q, target, 1e-6)


def test_filter_valid_solutions_preserves_status_on_empty(
    cartanbot_chain: cartan.KinematicChain,
) -> None:
    # Filter a degenerate_geometry result (empty solutions); status survives.
    chain = cartanbot_chain
    target = cartan.forward_kinematics(chain, np.zeros(chain.num_joints()))
    result = cartan.analytical.solve_pieper_6r(chain, target)
    assert result.status == cartan.AnalyticalStatus.degenerate_geometry
    filtered = cartan.analytical.filter_valid_solutions(
        chain, result, target, 1e-6)
    assert filtered.status == cartan.AnalyticalStatus.degenerate_geometry
    assert filtered.solutions == []


# ---------------------------------------------------------------------------
# solve_all dispatch + ranking.
# ---------------------------------------------------------------------------


def test_solve_all_dispatches_by_joint_count(
    irb120_chain: cartan.KinematicChain,
    cartanbot_chain: cartan.KinematicChain,
    planar_2r_chain: cartan.KinematicChain,
) -> None:
    # 6R Pieper chain (IRB120) -> Pieper solutions.
    rng = np.random.default_rng(seed=33)
    q_truth = _draw_q(irb120_chain, rng)
    target_6r = cartan.forward_kinematics(irb120_chain, q_truth)
    result_6r = cartan.analytical.solve_all(irb120_chain, target_6r)
    assert result_6r.status == cartan.AnalyticalStatus.ok
    assert len(result_6r.solutions) >= 1

    # 2R chain -> planar_2r solutions.
    q_truth = rng.uniform(-np.pi / 2, np.pi / 2, size=2)
    target_2r = cartan.forward_kinematics(planar_2r_chain, q_truth)
    result_2r = cartan.analytical.solve_all(planar_2r_chain, target_2r)
    assert result_2r.status == cartan.AnalyticalStatus.ok
    assert len(result_2r.solutions) >= 1

    # cartanbot has prismatic / 6 joints with non-revolute -> Pieper rejects;
    # solve_all dispatches to pieper_6r_solver for n=6, whose factory rejects it.
    target_bot = cartan.forward_kinematics(
        cartanbot_chain, np.zeros(cartanbot_chain.num_joints()))
    result_bot = cartan.analytical.solve_all(cartanbot_chain, target_bot)
    assert result_bot.status == cartan.AnalyticalStatus.degenerate_geometry


def test_solve_all_returns_degenerate_for_unsupported_joint_count() -> None:
    # Build a synthetic 4R chain (joint count not in {2, 3, 6}).
    z = np.array([0.0, 0.0, 1.0])
    y = np.array([0.0, 1.0, 0.0])
    axes = [
        cartan.ScrewAxis.revolute(z, np.zeros(3)),
        cartan.ScrewAxis.revolute(y, np.zeros(3)),
        cartan.ScrewAxis.revolute(y, np.array([0.5, 0.0, 0.0])),
        cartan.ScrewAxis.revolute(y, np.array([1.0, 0.0, 0.0])),
    ]
    home = cartan.SE3.exp(np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0]))
    limits = [cartan.JointLimits(-np.pi, np.pi)] * 4
    chain = cartan.KinematicChain(home, axes, limits)
    target = cartan.forward_kinematics(chain, np.zeros(4))
    result = cartan.analytical.solve_all(chain, target)
    assert result.status == cartan.AnalyticalStatus.degenerate_geometry
    assert result.solutions == []


def test_solve_all_ranks_by_distance_to_seed(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    rng = np.random.default_rng(seed=44)
    q_truth = _draw_q(chain, rng)
    target = cartan.forward_kinematics(chain, q_truth)
    seed = q_truth + rng.uniform(-0.05, 0.05, size=q_truth.size)
    ranked = cartan.analytical.solve_all(chain, target, q_seed=seed)
    assert ranked.status == cartan.AnalyticalStatus.ok
    assert len(ranked.solutions) >= 1
    # First element must match closest_to_seed output computed against the
    # unranked Pieper solve (both should pick the same nearest branch).
    plain = cartan.analytical.solve_pieper_6r(chain, target)
    expected_first = cartan.analytical.closest_to_seed(plain, seed)
    assert expected_first is not None
    np.testing.assert_allclose(
        ranked.solutions[0], expected_first, atol=1e-12)


# ---------------------------------------------------------------------------
# Hard-fail input contract: NaN target raises ValueError on every solver.
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "fn_name",
    ["solve_pieper_6r", "solve_planar_2r", "solve_3r", "solve_all"],
)
def test_solver_raises_value_error_on_nan_target(
    irb120_chain: cartan.KinematicChain,
    fn_name: str,
) -> None:
    fn = getattr(cartan.analytical, fn_name)
    nan_target = cartan.SE3.exp(np.array([0.0, 0.0, 0.0, np.nan, 0.0, 0.0]))
    with pytest.raises(ValueError):
        fn(irb120_chain, nan_target)


# ---------------------------------------------------------------------------
# AnalyticalResult shape: read-only fields.
# ---------------------------------------------------------------------------


def test_analytical_result_repr_populated(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    target = cartan.forward_kinematics(chain, np.zeros(6))
    r = cartan.analytical.solve_pieper_6r(chain, target)
    rep = repr(r)
    assert "AnalyticalResult" in rep
    assert "num_solutions=" in rep
    assert "status=" in rep
    assert "error_metric=" in rep


def test_analytical_result_fields_are_read_only(
    irb120_chain: cartan.KinematicChain,
) -> None:
    chain = irb120_chain
    target = cartan.forward_kinematics(chain, np.zeros(6))
    r = cartan.analytical.solve_pieper_6r(chain, target)
    with pytest.raises((AttributeError, TypeError)):
        r.status = cartan.AnalyticalStatus.unreachable  # type: ignore[misc]


def test_opw_orientation_tolerance_gates_independently() -> None:
    """The orientation keyword reaches the FK back-check's orientation field.

    The smallest positive threshold needs no residual band: no residual of a
    posed target is below it, so every branch must be refused. Before this
    keyword existed, position_tolerance bound both halves of the check, and a
    caller had no way to tighten one alone.
    """
    smallest = np.nextafter(0.0, 1.0)
    chain = _make_kr6_opw_chain()
    params = _kr6_opw_params()
    q_known = np.array([0.3, -0.4, 0.5, 0.2, -0.3, 0.1], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)

    admitted = cartan.analytical.solve_opw_6r(
        chain, params, target, position_tolerance=1e-6, orientation_tolerance=1e-6)
    assert admitted.status == cartan.AnalyticalStatus.ok
    assert len(admitted.solutions) >= 1

    refused = cartan.analytical.solve_opw_6r(
        chain, params, target, position_tolerance=1e-6, orientation_tolerance=smallest)
    assert refused.status != cartan.AnalyticalStatus.ok
    assert len(refused.solutions) == 0

    unwrapped = cartan.analytical.solve_unwrapped_opw_6r(
        chain, params, target, position_tolerance=1e-6, orientation_tolerance=smallest)
    assert unwrapped.status != cartan.AnalyticalStatus.ok
    assert len(unwrapped.solutions) == 0


@pytest.mark.parametrize(
    "solve",
    [cartan.analytical.solve_opw_6r, cartan.analytical.solve_unwrapped_opw_6r])
@pytest.mark.parametrize(
    ("keyword", "value", "status"),
    [
        ("position_tolerance", float("nan"), cartan.AnalyticalStatus.non_finite_input),
        ("singularity_tolerance", -1.0, cartan.AnalyticalStatus.invalid_tolerance),
    ])
def test_opw_tolerance_keywords_are_validated(solve, keyword, value, status) -> None:
    """A tolerance keyword is checked before it gates anything, so a reachable
    target is refused with the status naming what is wrong with the keyword."""
    chain = _make_kr6_opw_chain()
    q_known = np.array([0.3, -0.4, 0.5, 0.2, -0.3, 0.1], dtype=np.float64)
    target = cartan.forward_kinematics(chain, q_known)

    result = solve(chain, _kr6_opw_params(), target, **{keyword: value})

    assert result.status == status
    assert len(result.solutions) == 0
