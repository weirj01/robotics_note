"""Path lifting with explicit target, state and actual-edge contracts (chapter 1)."""

import numpy as np
from dataclasses import dataclass
from scipy.spatial.transform import Rotation


@dataclass
class LocalEdge:
    """Samples plus the actual model-defined curve; validity is not inferred."""

    samples: np.ndarray
    at: object  # callable s in [0,1] -> q(s), retained for execution/revalidation
    validation: str = "sampled_pass"


def interpolate_pose(A, B, s):
    """Linear translation and shortest SO(3) interpolation; A,B: (4,4)."""
    T = np.eye(4)
    T[:3, 3] = (1 - s) * A[:3, 3] + s * B[:3, 3]
    rotvec = Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).as_rotvec()
    T[:3, :3] = A[:3, :3] @ Rotation.from_rotvec(s * rotvec).as_matrix()
    return T


def num_segments(distance, angle, radius, h, angle_step=np.inf):
    """SI units; angle_step is an independent angular bound, in rad."""
    if distance < 0 or radius < 0 or h <= 0 or angle_step <= 0:
        raise ValueError("nonnegative geometry and positive step bounds required")
    values = [distance, angle, radius, h]
    if not np.all(np.isfinite(values)) or np.isnan(angle_step):
        raise ValueError("nonfinite input")
    return max(
        1, int(np.ceil((distance + radius * abs(angle)) / h)), int(np.ceil(abs(angle) / angle_step))
    )


def lift_object_path(
    poses,
    ik,
    check,
    seed,
    *,
    local_connector,
    target_valid,
    interpolate,
    max_jump=0.2,
    max_refinements=6
):
    """Lift a prescribed path, refining failed intervals within a finite budget.

    Preconditions: seed matches poses[0]; unwrapped Euclidean joint coordinates.
    ik(target, seed) -> q or None; target_valid(q,target) checks FK target tolerance.
    check(q) checks closure, limits and collision at a state.
    local_connector(a,b) -> LocalEdge with validated samples (k,n), including endpoints,
    or None. Its interpolation is the one retained for subsequent execution.
    interpolate(a,b,s) defines the *target* curve used during refinement.
    Success returns concatenated actual-edge samples, not merely IK waypoints.
    Failure returns None plus the last validated prefix and diagnostic attempt log.
    The callback's edge guarantee must be stated separately: this API does not
    upgrade finite sampling to a continuous collision certificate.
    """
    if max_jump <= 0 or max_refinements < 0:
        raise ValueError("invalid jump/refinement budget")
    poses = list(poses)
    prefix, events, edges = [], [], []
    info = dict(
        reason="INVALID_START",
        index=0,
        attempts=0,
        refinements=0,
        validation_level="sampled_pass",
        events=events,
        edges=edges,
    )

    def finish(reason, index):
        info.update(reason=reason, index=index, validated_prefix=np.asarray(prefix))
        return (np.asarray(prefix) if reason == "SUCCESS" else None), info

    if not poses or seed is None or not np.all(np.isfinite(seed)) or not check(seed):
        return finish("INVALID_START", 0)
    seed = np.asarray(seed, dtype=float).copy()
    if not target_valid(seed, poses[0]):
        return finish("START_TARGET_MISMATCH", 0)
    prefix.append(seed)

    def advance(start_target, target, index, depth):
        previous = prefix[-1]
        info["attempts"] += 1
        q = ik(target, previous.copy())
        reason = None
        if q is None:
            reason = "IK_FAILED"
        else:
            q = np.asarray(q, dtype=float)
            if q.shape != previous.shape or not np.all(np.isfinite(q)):
                reason = "INVALID_IK_OUTPUT"
            elif not target_valid(q, target):
                reason = "TARGET_MISMATCH"
            elif not check(q):
                reason = "STATE_INVALID"
            elif np.linalg.norm(q - previous) > max_jump:
                reason = "JOINT_JUMP"
            else:
                edge = local_connector(previous.copy(), q.copy())
                if edge is None:
                    reason = "EDGE_INVALID"
                else:
                    if not isinstance(edge, LocalEdge) or not callable(edge.at):
                        raise TypeError("connector must return LocalEdge or None")
                    samples = np.asarray(edge.samples, dtype=float)
                    if (
                        edge.validation not in ("sampled_pass", "certified")
                        or samples.ndim != 2
                        or samples.shape[1:] != previous.shape
                        or len(samples) < 2
                        or not np.all(np.isfinite(samples))
                        or np.linalg.norm(samples[0] - previous) > 1e-8
                        or np.linalg.norm(samples[-1] - q) > 1e-8
                        or np.linalg.norm(edge.at(0) - previous) > 1e-8
                        or np.linalg.norm(edge.at(1) - q) > 1e-8
                        or not all(check(v) for v in samples)
                    ):
                        reason = "EDGE_INVALID"
                    else:
                        prefix.extend(samples[1:].copy())
                        edges.append(edge)
                        return None
        events.append(dict(index=index, depth=depth, reason=reason))
        # An incorrect FK target is a contract error, not a reason for blind retry.
        if reason in ("TARGET_MISMATCH", "INVALID_IK_OUTPUT") or depth >= max_refinements:
            return reason
        info["refinements"] += 1
        midpoint = interpolate(start_target, target, 0.5)
        failure = advance(start_target, midpoint, index, depth + 1)
        if failure is not None:
            return failure
        return advance(midpoint, target, index, depth + 1)

    for index in range(1, len(poses)):
        failure = advance(poses[index - 1], poses[index], index, 0)
        if failure is not None:
            return finish(failure, index)
    return finish("SUCCESS", len(poses) - 1)


def lift_leader_path(
    master_path,
    follower_ik,
    master_fk,
    relative,
    check,
    seed,
    *,
    local_connector,
    follower_target_valid,
    **kwargs
):
    """Reuse lifting, retaining the master path rather than solving its IK again.

    master_path: unwrapped master joint vectors; relative: fixed (4,4) transform.
    follower_target_valid(q_R,T_R) supplies the follower FK target check.
    Target refinement uses Euclidean master-joint interpolation; use a different
    adapter for periodic or floating-base coordinates.
    """
    master_path = [np.asarray(v) for v in master_path]
    n = len(master_path[0])

    def solve(master, previous):
        follower = follower_ik(master_fk(master) @ relative, previous[n:])
        return None if follower is None else np.r_[master, follower]

    def at_target(q, master):
        return np.linalg.norm(q[:n] - master) < 1e-9 and follower_target_valid(
            q[n:], master_fk(master) @ relative
        )

    return lift_object_path(
        master_path,
        solve,
        check,
        seed,
        local_connector=local_connector,
        target_valid=at_target,
        interpolate=lambda a, b, s: (1 - s) * a + s * b,
        **kwargs
    )


if __name__ == "__main__":
    from closed_chain_planning import lift, valid, chain, pose, connect
    from closed_chain_pipeline import PlanarSegment

    def make_edge(a, b):
        samples = connect(a, b)
        return None if samples is None else LocalEdge(samples, PlanarSegment(a, b).at)

    a = np.array([0.06283879, 0.44643266, 0.89104289])
    b = a + np.array([0.02, -0.02, 0.1])
    path, info = lift_object_path(
        np.linspace(a, b, 31),
        lambda target, seed: lift(target),
        valid,
        lift(a),
        local_connector=make_edge,
        target_valid=lambda q, target: np.linalg.norm(pose(q) - target) < 1e-8,
        interpolate=lambda a, b, s: (1 - s) * a + s * b,
    )
    assert path is not None, info
    print(
        "object lift:",
        info["reason"],
        "actual-edge nodes",
        len(path),
        "max closure",
        max(abs(chain(q)[0]) for q in path),
    )
