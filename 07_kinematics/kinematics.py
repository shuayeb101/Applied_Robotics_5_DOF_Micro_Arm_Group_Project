#!/usr/bin/env python3
"""CT6056 Applied Robotics — P3 offline planar FK/IK reference.

Lengths and Cartesian coordinates are in mm; public joint angles in degrees.
theta1 is from +X; theta2 is relative to link 1; CCW positive.
Channels 2 and 3 are the proposed shoulder/elbow mapping. Base, swing and
tool configuration must be held fixed, as described in link_measurements.md.

This program never opens a serial port or commands a motor. It checks a
simplified static two-link model only; no physical safety certification or
swept-path/collision guarantee is implied. AI-assisted draft for team review.

Try: python kinematics.py 100 70 --demo
     python kinematics.py --help
"""

import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional

DOMAIN_TOL = 1e-12
# Proposed numerical verification threshold (not physical positioning error).
FK_TOL_MM = 0.01


def finite(*values):
    if not all(math.isfinite(v) for v in values):
        raise ValueError("All inputs must be finite numbers")


@dataclass(frozen=True)
class Geometry:
    l1: float
    l2: float

    def __post_init__(self):
        finite(self.l1, self.l2)
        if self.l1 <= 0 or self.l2 <= 0:
            raise ValueError("Both link lengths must be positive")


@dataclass(frozen=True)
class JointLimit:
    """Convert model degrees to calibrated degrees, then test bounds.

    calibrated = direction * model_angle + offset_deg
    The mapping must be confirmed with P4, not guessed from pulse values.
    """
    minimum: float
    maximum: float
    direction: int
    offset_deg: float

    def __post_init__(self):
        finite(self.minimum, self.maximum, self.offset_deg)
        if self.minimum >= self.maximum:
            raise ValueError("Invalid joint range")
        if self.direction not in (-1, 1):
            raise ValueError("Mapping direction must be +1 or -1")

    def mapped(self, angle):
        return self.direction * angle + self.offset_deg

    def accepts(self, angle):
        return self.minimum <= self.mapped(angle) <= self.maximum


@dataclass(frozen=True)
class Rectangle:
    xmin: float
    xmax: float
    ymin: float
    ymax: float

    def __post_init__(self):
        finite(self.xmin, self.xmax, self.ymin, self.ymax)
        if self.xmin >= self.xmax or self.ymin >= self.ymax:
            raise ValueError("Rectangle min values must be less than max")

    def contains(self, x, y):
        return self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax

    def intersects_segment(self, a, b):
        """Slab intersection for a closed axis-aligned rectangle."""
        lo, hi = 0.0, 1.0
        for p, q, lower, upper in (
            (a[0], b[0], self.xmin, self.xmax),
            (a[1], b[1], self.ymin, self.ymax),
        ):
            delta = q - p
            if delta == 0:
                if not lower <= p <= upper:
                    return False
            else:
                u, v = sorted(((lower - p) / delta, (upper - p) / delta))
                lo, hi = max(lo, u), min(hi, v)
                if lo > hi:
                    return False
        return True


@dataclass(frozen=True)
class Workspace:
    endpoint_bounds: Rectangle
    no_go: tuple = ()
    # Minimum allowed Y for link centres/centre-lines; relative to shoulder.
    minimum_link_y: Optional[float] = None

    def __post_init__(self):
        if self.minimum_link_y is not None:
            finite(self.minimum_link_y)


@dataclass(frozen=True)
class Candidate:
    branch: str
    theta1_deg: float
    theta2_deg: float
    x_fk_mm: float
    y_fk_mm: float
    residual_mm: float
    calibrated_deg: tuple
    singular: bool
    accepted: bool
    reasons: tuple


@dataclass(frozen=True)
class Result:
    status: str
    target_mm: tuple
    candidates: tuple
    selected: Optional[Candidate]
    reason: str


def points(geometry, theta1_deg, theta2_deg):
    """Return shoulder, elbow and tool reference points."""
    finite(theta1_deg, theta2_deg)
    a, b = math.radians(theta1_deg), math.radians(theta2_deg)
    e = (geometry.l1 * math.cos(a), geometry.l1 * math.sin(a))
    t = (
        e[0] + geometry.l2 * math.cos(a + b),
        e[1] + geometry.l2 * math.sin(a + b),
    )
    finite(*e, *t)
    return (0.0, 0.0), e, t


def forward_kinematics(geometry, theta1_deg, theta2_deg):
    """Convert two angles in degrees to Cartesian position in mm."""
    return points(geometry, theta1_deg, theta2_deg)[2]


def wrap_deg(angle):
    """Canonical mathematical angle in [-180, 180)."""
    return (angle + 180.0) % 360.0 - 180.0


def _candidate(g, branch, a, b, x, y, limits, workspace, tolerance):
    # The elbow sign is preserved (including the +/-180 boundary).
    a_deg, b_deg = wrap_deg(math.degrees(a)), math.degrees(b)
    origin, elbow, tool = points(g, a_deg, b_deg)
    residual = math.hypot(tool[0] - x, tool[1] - y)
    reasons = []
    if residual > tolerance:
        reasons.append("FK_RESIDUAL")
    mapped = (limits[0].mapped(a_deg), limits[1].mapped(b_deg))
    if not limits[0].accepts(a_deg):
        reasons.append("SHOULDER_LIMIT")
    if not limits[1].accepts(b_deg):
        reasons.append("ELBOW_LIMIT")
    if not workspace.endpoint_bounds.contains(x, y):
        reasons.append("TARGET_OUTSIDE_WORKSPACE")
    if workspace.minimum_link_y is not None and any(
        p[1] < workspace.minimum_link_y for p in (origin, elbow, tool)
    ):
        reasons.append("LINK_BELOW_CLEARANCE")
    for i, zone in enumerate(workspace.no_go, 1):
        if (zone.intersects_segment(origin, elbow)
                or zone.intersects_segment(elbow, tool)):
            reasons.append(f"STATIC_NO_GO_{i}")
    return Candidate(
        branch, a_deg, b_deg, tool[0], tool[1], residual, mapped,
        abs(math.sin(b)) <= 1e-8, not reasons, tuple(reasons),
    )


def inverse_kinematics(geometry, x, y, limits, workspace,
                       current=None, tolerance=FK_TOL_MM):
    """Solve and filter both elbow branches; never send a motion command.

    Choose nearest candidate in calibrated-angle space if current model
    angles are supplied. Otherwise prefer the positive-elbow branch if valid.
    This policy is deterministic, not a proof of path clearance.
    """
    finite(x, y, tolerance)
    if tolerance <= 0 or len(limits) != 2:
        raise ValueError("Positive residual tolerance and two joint limits required")
    if current is not None:
        finite(*current)
        if len(current) != 2:
            raise ValueError("Current pose must have two model angles")

    target = (x, y)
    # Scale before squaring to reduce unnecessary floating-point overflow.
    scale = max(geometry.l1, geometry.l2)
    l1, l2 = geometry.l1 / scale, geometry.l2 / scale
    rx, ry = x / scale, y / scale
    r = math.hypot(rx, ry)
    if r > l1 + l2 + DOMAIN_TOL or r < abs(l1 - l2) - DOMAIN_TOL:
        return Result("REJECTED", target, (), None, "GEOMETRIC_UNREACHABLE")
    if l1 == l2 and x == 0 and y == 0:
        # Folded equal-length arm has infinitely many shoulder solutions.
        return Result("REJECTED", target, (), None, "DEGENERATE_ORIGIN")
    c2 = (r*r - l1*l1 - l2*l2) / (2*l1*l2)
    if c2 < -1 - DOMAIN_TOL or c2 > 1 + DOMAIN_TOL:
        return Result("REJECTED", target, (), None, "GEOMETRIC_UNREACHABLE")
    # Only clip rounding-scale errors, never a genuine unreachable target.
    b = math.acos(max(-1.0, min(1.0, c2)))
    candidates = []
    for name, angle2 in (("A_POSITIVE", b), ("B_NEGATIVE", -b)):
        angle1 = math.atan2(y, x) - math.atan2(
            l2 * math.sin(angle2), l1 + l2 * math.cos(angle2)
        )
        candidates.append(_candidate(
            geometry, name, angle1, angle2, x, y, limits, workspace, tolerance
        ))
    candidates = tuple(candidates)
    valid = [c for c in candidates if c.accepted]
    if not valid:
        return Result("REJECTED", target, candidates, None, "NO_VALID_BRANCH")
    if current is None:
        chosen = valid[0]
        reason = "FIRST_VALID_BRANCH_POSITIVE_PREFERRED"
    else:
        now = tuple(limit.mapped(angle) for limit, angle in zip(limits, current))
        chosen = min(valid, key=lambda c: sum(
            (value - present)**2 for value, present in zip(c.calibrated_deg, now)
        ))
        reason = "NEAREST_CURRENT_CALIBRATED_POSE"
    if chosen.singular:
        reason += "; SINGULAR_CONFIGURATION_REVIEW_REQUIRED"
    return Result("MODEL_ACCEPTED", target, candidates, chosen, reason)


def load_calibration(path, shoulder_mapping, elbow_mapping):
    """Read physical min/max for channels 2/3 from P4's table.

    Mapping arguments are (direction, offset_deg) confirmed by P2/P4.
    The table's direction/offset convention must be reviewed separately;
    no assumption is made here that its offsets are model-frame offsets.
    Missing data is an error, never a fallback to generic servo bounds.
    """
    with Path(path).open(newline="", encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file))
    result = []
    for ch, expected, mapping in (
        ("2", "Arm One", shoulder_mapping), ("3", "Arm Two", elbow_mapping)
    ):
        matches = [row for row in rows if row.get("Channel", "").strip() == ch]
        if len(matches) != 1 or matches[0].get("Joint", "").strip() != expected:
            raise ValueError(f"Calibration row for channel {ch} ({expected}) missing/ambiguous")
        try:
            low = float(matches[0]["Physical min (deg)"])
            high = float(matches[0]["Physical max (deg)"])
            direction, offset = mapping
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"Physical limits for channel {ch} are not populated") from exc
        result.append(JointLimit(low, high, direction, offset))
    return tuple(result)


def demo_configuration():
    """SYNTHETIC dimensions and bounds; NOT values measured on the arm."""
    return (
        Geometry(100.0, 80.0),
        (JointLimit(-120, 120, 1, 0), JointLimit(-150, 150, 1, 0)),
        Workspace(Rectangle(0, 180, 0, 180), (), -80.0),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("x", type=float, help="target x in mm")
    parser.add_argument("y", type=float, help="target y in mm")
    parser.add_argument("--demo", action="store_true",
                        help="use explicitly synthetic dimensions and limits")
    parser.add_argument("--links", nargs=2, type=float, metavar=("L1", "L2"))
    parser.add_argument("--calibration", type=Path,
                        help="P4 calibration_table.csv with physical joint limits")
    parser.add_argument("--shoulder-map", nargs=2, type=float, metavar=("SIGN", "OFFSET"))
    parser.add_argument("--elbow-map", nargs=2, type=float, metavar=("SIGN", "OFFSET"))
    parser.add_argument("--workspace", nargs=4, type=float,
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX"))
    parser.add_argument("--no-go", nargs=4, type=float, action="append", default=[],
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX"))
    parser.add_argument("--min-link-y", type=float,
                        help="confirmed minimum allowed link centre-line Y in mm")
    parser.add_argument("--current", nargs=2, type=float, metavar=("THETA1", "THETA2"))
    args = parser.parse_args()
    try:
        custom = (args.links, args.calibration, args.shoulder_map,
                  args.elbow_map, args.workspace, args.min_link_y)
        if args.demo:
            if any(value is not None for value in custom) or args.no_go:
                raise ValueError("Do not mix demo mode with custom physical configuration")
            geometry, limits, workspace = demo_configuration()
            label = "SIMULATION_ONLY_SYNTHETIC_PARAMETERS"
        else:
            if any(value is None for value in custom):
                raise ValueError("Supply measured links, calibration, both mappings, workspace "
                                 "and minimum link Y, or use --demo")
            geometry = Geometry(*args.links)
            limits = load_calibration(args.calibration, args.shoulder_map, args.elbow_map)
            workspace = Workspace(Rectangle(*args.workspace),
                                  tuple(Rectangle(*z) for z in args.no_go),
                                  args.min_link_y)
            label = "OFFLINE_USER_SUPPLIED_CONFIGURATION_NOT_PHYSICALLY_VALIDATED"
        result = inverse_kinematics(geometry, args.x, args.y, limits, workspace,
                                    current=args.current)
        print(json.dumps({
            "mode": label, "geometry_mm": asdict(geometry),
            "joint_limits": [asdict(v) for v in limits],
            "workspace": asdict(workspace),
            "fk_tolerance_mm": FK_TOL_MM,
            "result": asdict(result),
            "warning": "Static model only; no motor command, swept-path or hardware validation.",
        }, indent=2, allow_nan=False))
        return 0 if result.selected else 1
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
