#!/usr/bin/env python3
"""Single-source generator for the Cluttered Stone Pillar Forest Demo v2: pillar_forest_demo.

Generates synchronized, 100% opaque, visually sculpted assets:
  1. MuJoCo scene XML:
       - mujoco/scenes/pillar_forest_demo.xml
  2. LiDAR ray-casting & ROS scenario YAMLs:
       - scenarios/pillar_forest_demo/scene.yaml
       - scenarios/pillar_forest_demo/difficulties.yaml

Layout (13.0 m x 6.5 m, x in [0, 13.0], y in [-3.25, +3.25]):
  - Start (West): (1.05, 0.00, 0.438), yaw = 0.0
  - Goal  (East): (11.95, 0.00, 0.0)
  - Dense S-corridor converging pillars toward the Start -> Goal route (no big idle voids):
      * 15 tall stone pillars (1.80..2.22 m) forming 2-3 staggered narrow gates (0.98..1.12 m
        edge-to-edge clear width: chassis passes cleanly, < 1.50 m rod triggers vertical/tilt)
      * 7 short stone stumps (0.58..0.72 m) tucked at inner bends & transitions for over-stump
        wooden rod sweeping
      * Alternating vertical headroom rhythm:
          - Open-sky narrow tall gate #1 ->
          - Sloped overhead diagonal strut + 1.00 m Low Stone Arch ->
          - 1.54 m Mid-Height Stone Canopy + dual short stump over-sweep bay ->
          - Open-sky narrow tall gate #2 + final short stump sprint
      * 4 firmly anchored 3D diagonal connecting struts between adjacent pillars/stumps
      * 3 firmly anchored lateral/sloped cantilevered stone-timber branches on tall pillars
        (generous floor clearance preserved below/beside for deadlock-free navigation).
"""
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Tuple
import numpy as np
import yaml

START_POSE = [1.05, 0.0, 0.0]
GOAL_POSE = [11.95, 0.0, 0.0]
START_ARM = [0.04643402, 1.47736019, -0.85645732, -0.60127442, 0.15154103, 0.61906439]

ARENA_X0, ARENA_X1 = 0.0, 13.0
ARENA_Y0, ARENA_Y1 = -3.25, 3.25


@dataclass
class PillarSpec:
    name: str
    x: float
    y: float
    radius: float      # cylinder radius OR square half-width (0.15..0.22 m)
    height: float      # full Z height
    shape: str         # "cylinder" or "box"
    material: str
    kind: str          # "tall" or "stump"
    yaw: float = 0.0


@dataclass
class BoxSpec:
    name: str
    center: Tuple[float, float, float]
    size: Tuple[float, float, float]
    material: str
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    visual_only: bool = False
    friction: str = "0.95 0.005 0.0001"


def _camera_xyaxes(pos, target):
    px, py, pz = pos
    tx, ty, tz = target
    fx, fy, fz = tx - px, ty - py, tz - pz
    fn = math.sqrt(fx * fx + fy * fy + fz * fz)
    fx, fy, fz = fx / fn, fy / fn, fz / fn
    rx, ry, rz = fy, -fx, 0.0
    rn = math.sqrt(rx * rx + ry * ry + rz * rz)
    rx, ry, rz = rx / rn, ry / rn, rz / rn
    ux = ry * fz - rz * fy
    uy = rz * fx - rx * fz
    uz = rx * fy - ry * fx
    return f"{rx:.5f} {ry:.5f} {rz:.5f} {ux:.5f} {uy:.5f} {uz:.5f}"


def _quat_from_rpy(roll: float, pitch: float, yaw: float):
    """Exact quaternion (w, x, y, z) matching SciPy Rotation.from_euler('xyz', rpy) = Rz(y)*Ry(p)*Rx(r)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _fmt(v) -> str:
    return " ".join(f"{float(x):.5f}" for x in v)


def _edge_radius(p: PillarSpec) -> float:
    return p.radius if p.shape == "cylinder" else p.radius * math.sqrt(2.0)


def _edge_gap(a: PillarSpec, b: PillarSpec) -> float:
    return math.hypot(a.x - b.x, a.y - b.y) - (_edge_radius(a) + _edge_radius(b))


def _box_from_bounds(name: str, x0: float, x1: float, y0: float, y1: float,
                     z0: float, z1: float, material: str,
                     visual_only: bool = False) -> BoxSpec:
    assert x1 > x0 and y1 > y0 and z1 > z0
    return BoxSpec(
        name=name,
        center=((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5),
        size=(x1 - x0, y1 - y0, z1 - z0),
        material=material,
        visual_only=visual_only,
    )


def _anchored_strut(name: str,
                    p0: Tuple[float, float, float],
                    p1: Tuple[float, float, float],
                    thickness: float = 0.12,
                    material: str = "mat_strut_timber") -> BoxSpec:
    """Create an oriented 3D diagonal beam whose ends embed cleanly at exact anchor points p0 -> p1."""
    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    horiz = math.hypot(dx, dy)
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    assert length > 0.20, f"Strut {name} too short: {length}"
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, horiz)
    center = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]))
    return BoxSpec(
        name=name,
        center=center,
        size=(length, thickness, thickness),
        material=material,
        rpy=(0.0, pitch, yaw),
    )


def _cantilever_branch(name: str,
                       host: PillarSpec,
                       z_root: float,
                       dir_yaw: float,
                       proj_len: float,
                       dz: float,
                       thickness: float = 0.12,
                       material: str = "mat_ochre_deep") -> BoxSpec:
    """Create a cantilevered lateral/sloped branch firmly rooted inside host pillar center."""
    assert 0.25 <= z_root <= host.height - 0.10, f"{name} root z={z_root} outside host {host.name}"
    p0 = (host.x, host.y, z_root)
    p1 = (
        host.x + (host.radius * 0.5 + proj_len) * math.cos(dir_yaw),
        host.y + (host.radius * 0.5 + proj_len) * math.sin(dir_yaw),
        z_root + dz,
    )
    return _anchored_strut(name, p0, p1, thickness=thickness, material=material)


def build_pillar_forest_geometry(seed: int = 20261215):
    """Build dense, sculpted S-corridor stone pillar forest with struts & cantilevered branches."""
    rng = np.random.default_rng(seed)

    tall_mats = ["mat_sandstone_gray", "mat_ochre_stone", "mat_limestone", "mat_sandstone_warm"]
    stump_mats = ["mat_ochre_deep", "mat_sandstone_warm", "mat_ochre_stone"]

    pillars: List[PillarSpec] = []
    extra_boxes: List[BoxSpec] = []

    # =========================================================================
    # 1. PERIMETER STONE ENCLOSURE (13.0 m x 6.5 m)
    #    Low south curb (0.42 m) keeps the oblique recording camera 100% unobstructed.
    # =========================================================================
    wt = 0.20
    extra_boxes.append(_box_from_bounds("wall_forest_west", ARENA_X0 - wt, ARENA_X0, ARENA_Y0 - wt, ARENA_Y1 + wt, 0.0, 1.55, "mat_wall_stone"))
    extra_boxes.append(_box_from_bounds("wall_forest_east", ARENA_X1, ARENA_X1 + wt, ARENA_Y0 - wt, ARENA_Y1 + wt, 0.0, 1.55, "mat_wall_stone"))
    extra_boxes.append(_box_from_bounds("wall_forest_north", ARENA_X0, ARENA_X1, ARENA_Y1, ARENA_Y1 + wt, 0.0, 1.55, "mat_wall_stone"))
    extra_boxes.append(_box_from_bounds("wall_forest_south_curb", ARENA_X0, ARENA_X1, ARENA_Y0 - wt, ARENA_Y0, 0.0, 0.42, "mat_wall_stone"))

    extra_boxes.append(_box_from_bounds("pad_start_visual", 0.50, 1.60, -0.55, 0.55, 0.0, 0.008, "mat_start_pad", visual_only=True))
    extra_boxes.append(_box_from_bounds("pad_goal_visual", 11.40, 12.50, -0.55, 0.55, 0.0, 0.008, "mat_goal_pad", visual_only=True))

    # =========================================================================
    # 2. TALL STONE PILLARS (15 tall pillars converging along Start -> Goal S-corridor)
    #    - Narrow Gate #1 (x ~ 2.85): pillar_tall_00 & pillar_tall_01 (clear gap ~1.04 m)
    #    - Low 1.00 m Stone Arch (x = 6.15): pillar_tall_arch_s & pillar_tall_arch_n
    #    - Mid 1.54 m Stone Canopy (x = 8.15): pillar_tall_mid_s & pillar_tall_mid_n
    #    - Narrow Gate #2 (x ~ 10.05): pillar_tall_06 & pillar_tall_07 (clear gap ~1.05 m)
    #    - Flanking forest pillars eliminate idle empty voids & frame the S-path.
    # =========================================================================
    # 2a. Hero structural pairs (exact anchored coordinates, zero jitter on beam piers)
    arch_x = 6.15
    arch_y = 0.88
    arch_r = 0.20
    pillars.append(PillarSpec("pillar_tall_arch_s", arch_x, -arch_y, arch_r, 2.12, "box", "mat_ochre_stone", "tall", 0.0))
    pillars.append(PillarSpec("pillar_tall_arch_n", arch_x, +arch_y, arch_r, 2.15, "box", "mat_ochre_stone", "tall", 0.0))
    extra_boxes.append(_box_from_bounds(
        "arch_stone_crossbeam",
        arch_x - 0.20, arch_x + 0.20,
        -arch_y + arch_r, +arch_y - arch_r,
        1.00, 1.24,
        "mat_ochre_deep",
    ))

    mid_x = 8.20
    mid_y = 1.12
    mid_r = 0.19
    pillars.append(PillarSpec("pillar_tall_mid_s", mid_x, -mid_y, mid_r, 2.06, "cylinder", "mat_sandstone_gray", "tall", 0.0))
    pillars.append(PillarSpec("pillar_tall_mid_n", mid_x, +mid_y, mid_r, 2.08, "cylinder", "mat_sandstone_gray", "tall", 0.0))
    extra_boxes.append(_box_from_bounds(
        "mid_stone_canopy_beam",
        mid_x - 0.18, mid_x + 0.18,
        -mid_y, +mid_y,
        1.54, 1.74,
        "mat_sandstone_warm",
    ))

    # 2b. Curated S-corridor narrow gates + dense forest framing pillars (11 pillars -> 15 tall total)
    tall_specs = [
        # Narrow Gate #1 (x ~ 2.85, staggered pair, edge gap ~1.04 m -> forces vertical/steep lift!)
        ("pillar_tall_00", 2.78, +0.76, 0.19, 2.14, "cylinder", 0, False),
        ("pillar_tall_01", 2.96, -0.78, 0.19, 1.98, "box",      1, False),
        # S-bend #1 framing columns (converged along y in [-1.85, +1.85])
        ("pillar_tall_02", 4.35, -1.72, 0.20, 2.10, "cylinder", 2, True),
        ("pillar_tall_03", 4.22, +1.55, 0.19, 2.04, "box",      3, True),
        ("pillar_tall_04", 4.88, -0.18, 0.18, 1.88, "cylinder", 0, False),  # Mid-stream S-deflector before arch!
        # Arch flanking dense columns (keep central 1.00 m arch as prime route)
        ("pillar_tall_05", 6.08, -2.38, 0.19, 1.92, "cylinder", 2, True),
        ("pillar_tall_06", 6.26, +2.38, 0.19, 1.90, "cylinder", 3, True),
        # Narrow Gate #2 (x ~ 10.0, staggered pair, edge gap ~1.06 m -> forces vertical re-lift!)
        ("pillar_tall_07", 9.95, +0.76, 0.19, 2.18, "cylinder", 0, False),
        ("pillar_tall_08", 10.12, -0.76, 0.19, 2.02, "box",     1, False),
        # East flanking dense columns (frame the mid-canopy & exit sprint)
        ("pillar_tall_09", 9.38, +2.32, 0.18, 1.86, "cylinder", 3, True),
        ("pillar_tall_10", 10.58, -2.28, 0.19, 1.95, "box",     2, True),
    ]
    for name, ax, ay, rad, h, shape, mi, jitter in tall_specs:
        jx = float(rng.uniform(-0.05, 0.05)) if jitter else 0.0
        jy = float(rng.uniform(-0.05, 0.05)) if jitter else 0.0
        yaw = float(rng.uniform(-0.18, 0.18)) if (shape == "box" and jitter) else 0.0
        pillars.append(PillarSpec(
            name=name,
            x=round(ax + jx, 3),
            y=round(ay + jy, 3),
            radius=rad,
            height=h,
            shape=shape,
            material=tall_mats[mi % len(tall_mats)],
            kind="tall",
            yaw=round(yaw, 3),
        ))

    # =========================================================================
    # 3. SHORT STONE STUMPS / BROKEN PEDESTALS (7 stumps, height 0.58..0.72 m)
    #    Placed at inner bends & inter-pillar transitions so the wooden rod
    #    visibly sweeps OVER their tops while Go2W weaves smoothly around them!
    # =========================================================================
    stump_specs = [
        ("stump_short_00", 2.38, +2.05, 0.16, 0.62, "cylinder", 0),
        ("stump_short_01", 3.92, +0.48, 0.16, 0.66, "cylinder", 1),  # Inner bend after Gate #1!
        ("stump_short_02", 5.26, +1.98, 0.16, 0.60, "cylinder", 2),  # North flank into arch!
        ("stump_short_03", 7.38, -0.42, 0.16, 0.64, "box",      0),  # Right past 1.00 m arch -> over-stump sweep!
        ("stump_short_04", 8.95, +0.46, 0.16, 0.70, "cylinder", 1),  # Right past 1.54 m canopy -> over-stump sweep!
        ("stump_short_05", 7.45, +2.15, 0.17, 0.68, "cylinder", 2),  # North dense ruin accent
        ("stump_short_06", 11.05, +1.02, 0.16, 0.65, "box",     0),  # Final stump right before east arrival!
    ]
    for name, ax, ay, rad, h, shape, mi in stump_specs:
        yaw = float(rng.uniform(-0.25, 0.25)) if shape == "box" else 0.0
        pillars.append(PillarSpec(
            name=name,
            x=round(ax, 3),
            y=round(ay, 3),
            radius=rad,
            height=h,
            shape=shape,
            material=stump_mats[mi % len(stump_mats)],
            kind="stump",
            yaw=round(yaw, 3),
        ))

    by_name: Dict[str, PillarSpec] = {p.name: p for p in pillars}

    # =========================================================================
    # 4. 4 ANCHORED 3D DIAGONAL CONNECTING STRUTS (firmly rooted in host pillars!)
    #    Creates sloped spatial corridors & continuously varying headroom/side bounds.
    # =========================================================================
    # Strut 1: Rises diagonally from short stump_01 (z=0.58) up to north tall pillar_03 (z=1.78)
    p_s1a, p_s1b = by_name["stump_short_01"], by_name["pillar_tall_03"]
    extra_boxes.append(_anchored_strut(
        "strut_diag_01",
        (p_s1a.x, p_s1a.y, p_s1a.height - 0.08),
        (p_s1b.x, p_s1b.y, 1.78),
        thickness=0.11, material="mat_strut_timber",
    ))

    # Strut 2: Sloped overhead brace descending from tall pillar_03 (z=1.84) to arch north pier (z=1.32)
    #   Creates a sculpted angled canopy along the north approach into the 1.00 m arch!
    p_s2a, p_s2b = by_name["pillar_tall_03"], by_name["pillar_tall_arch_n"]
    extra_boxes.append(_anchored_strut(
        "strut_diag_02",
        (p_s2a.x, p_s2a.y, 1.84),
        (p_s2b.x, p_s2b.y, 1.32),
        thickness=0.12, material="mat_strut_stone",
    ))

    # Strut 3: Rises diagonally from short stump_04 (z=0.62) up to mid-canopy north pier (z=1.72)
    #   Frames the north flank of the mid-height over-stump bay with a crisp sloped line!
    p_s3a, p_s3b = by_name["stump_short_04"], by_name["pillar_tall_mid_n"]
    extra_boxes.append(_anchored_strut(
        "strut_diag_03",
        (p_s3a.x, p_s3a.y, p_s3a.height - 0.08),
        (p_s3b.x, p_s3b.y, 1.72),
        thickness=0.11, material="mat_strut_timber",
    ))

    # Strut 4: Sloped diagonal arch brace from Narrow Gate #2 north pillar_07 (z=1.85) to outer pillar_09 (z=1.12)
    p_s4a, p_s4b = by_name["pillar_tall_07"], by_name["pillar_tall_09"]
    extra_boxes.append(_anchored_strut(
        "strut_diag_04",
        (p_s4a.x, p_s4a.y, 1.85),
        (p_s4b.x, p_s4b.y, 1.12),
        thickness=0.12, material="mat_strut_stone",
    ))

    # =========================================================================
    # 5. 3 ANCHORED LATERAL / SLOPED CANTILEVERED BRANCHES (rooted inside tall shafts)
    #    Protrude moderately at turns/exits (z = 1.15..1.65 m) so ground chassis lane
    #    remains 100% open while triggering local 3D rod dodging & posture flair!
    # =========================================================================
    # Branch 1: From Gate #1 north pillar_00 angling east-south at z=1.42 -> 1.24 (0.46 m projection)
    extra_boxes.append(_cantilever_branch(
        "branch_cant_01", by_name["pillar_tall_00"],
        z_root=1.45, dir_yaw=-0.55, proj_len=0.46, dz=-0.18,
        thickness=0.11, material="mat_ochre_deep",
    ))
    # Branch 3: From mid-canopy south pillar_mid_s angling north-east at z=1.22 -> 1.44 (0.48 m projection)
    extra_boxes.append(_cantilever_branch(
        "branch_cant_03", by_name["pillar_tall_mid_s"],
        z_root=1.24, dir_yaw=+1.15, proj_len=0.48, dz=+0.20,
        thickness=0.11, material="mat_ochre_deep",
    ))
    # Branch 4: From Gate #2 south pillar_08 angling east-north at z=1.30 -> 1.50 (0.45 m projection)
    extra_boxes.append(_cantilever_branch(
        "branch_cant_04", by_name["pillar_tall_08"],
        z_root=1.30, dir_yaw=+0.45, proj_len=0.45, dz=+0.18,
        thickness=0.11, material="mat_strut_timber",
    ))

    # =========================================================================
    # 6. STRICT GEOMETRIC INVARIANT VERIFICATION
    # =========================================================================
    tall_list = [p for p in pillars if p.kind == "tall"]
    stump_list = [p for p in pillars if p.kind == "stump"]
    assert 14 <= len(tall_list) <= 16, f"Unexpected tall count: {len(tall_list)}"
    assert len(stump_list) == 7, f"Unexpected stump count: {len(stump_list)}"

    narrow_pairs = []
    min_tall_gap = 999.0
    min_any_gap = 999.0
    for i in range(len(pillars)):
        a = pillars[i]
        assert math.hypot(a.x - START_POSE[0], a.y - START_POSE[1]) - _edge_radius(a) >= 1.15, f"{a.name} too close to start"
        assert math.hypot(a.x - GOAL_POSE[0], a.y - GOAL_POSE[1]) - _edge_radius(a) >= 1.00, f"{a.name} too close to goal"
        assert a.x - _edge_radius(a) >= ARENA_X0 + 0.35 and a.x + _edge_radius(a) <= ARENA_X1 - 0.35, f"{a.name} near X wall"
        assert a.y - _edge_radius(a) >= ARENA_Y0 + 0.35 and a.y + _edge_radius(a) <= ARENA_Y1 - 0.35, f"{a.name} near Y wall"
        for j in range(i + 1, len(pillars)):
            b = pillars[j]
            gap = _edge_gap(a, b)
            min_any_gap = min(min_any_gap, gap)
            if a.kind == "tall" and b.kind == "tall":
                min_tall_gap = min(min_tall_gap, gap)
                assert gap >= 0.98, f"Tall pillar gap {a.name} <-> {b.name} = {gap:.3f} m < 0.98 m!"
                if gap <= 1.15:
                    narrow_pairs.append((a.name, b.name, round(gap, 3)))
            else:
                assert gap >= 0.62, f"Pillar/stump gap {a.name} <-> {b.name} = {gap:.3f} m < 0.62 m!"

    return {
        "pillars": pillars,
        "extra_boxes": extra_boxes,
        "bounds": [[ARENA_X0, ARENA_X1], [ARENA_Y0, ARENA_Y1]],
        "meta": {
            "seed": seed,
            "tall_count": len(tall_list),
            "stump_count": len(stump_list),
            "diagonal_struts": 4,
            "cantilever_branches": 3,
            "arch_beam_bottom_z": 1.00,
            "mid_canopy_bottom_z": 1.54,
            "narrow_tall_pairs": narrow_pairs,
            "min_tall_edge_gap_m": round(min_tall_gap, 3),
            "min_any_edge_gap_m": round(min_any_gap, 3),
            "arena_size_xy": [ARENA_X1 - ARENA_X0, ARENA_Y1 - ARENA_Y0],
        },
    }


def _mujoco_box_xml(b: BoxSpec) -> str:
    half = (b.size[0] * 0.5, b.size[1] * 0.5, b.size[2] * 0.5)
    quat_attr = f' quat="{_fmt(_quat_from_rpy(*b.rpy))}"' if any(abs(a) > 1e-7 for a in b.rpy) else ""
    if b.visual_only:
        col = ' contype="0" conaffinity="0" group="2"'
    else:
        col = f' contype="1" conaffinity="1" group="1" friction="{b.friction}"'
    return (
        f'    <geom name="{b.name}" type="box" pos="{_fmt(b.center)}" '
        f'size="{_fmt(half)}"{quat_attr} material="{b.material}"{col} />'
    )


def _mujoco_pillar_xml(p: PillarSpec) -> List[str]:
    out = []
    if p.shape == "cylinder":
        out.append(
            f'    <geom name="{p.name}" type="cylinder" pos="{p.x:.5f} {p.y:.5f} {0.5*p.height:.5f}" '
            f'size="{p.radius:.5f} {0.5*p.height:.5f}" material="{p.material}" '
            f'contype="1" conaffinity="1" group="1" friction="0.95 0.005 0.0001" />'
        )
        out.append(
            f'    <geom name="{p.name}_plinth" type="cylinder" pos="{p.x:.5f} {p.y:.5f} 0.03000" '
            f'size="{p.radius + 0.025:.5f} 0.03000" material="mat_stone_plinth" '
            f'contype="0" conaffinity="0" group="2" />'
        )
    else:
        quat_attr = f' quat="{_fmt(_quat_from_rpy(0.0, 0.0, p.yaw))}"' if abs(p.yaw) > 1e-6 else ""
        out.append(
            f'    <geom name="{p.name}" type="box" pos="{p.x:.5f} {p.y:.5f} {0.5*p.height:.5f}" '
            f'size="{p.radius:.5f} {p.radius:.5f} {0.5*p.height:.5f}"{quat_attr} material="{p.material}" '
            f'contype="1" conaffinity="1" group="1" friction="0.95 0.005 0.0001" />'
        )
        out.append(
            f'    <geom name="{p.name}_plinth" type="box" pos="{p.x:.5f} {p.y:.5f} 0.03000" '
            f'size="{p.radius + 0.025:.5f} {p.radius + 0.025:.5f} 0.03000"{quat_attr} material="mat_stone_plinth" '
            f'contype="0" conaffinity="0" group="2" />'
        )
    return out


def _yaml_boxes_for_pillar(p: PillarSpec) -> List[dict]:
    """Emit exact 1:1 LiDAR/RViz oriented boxes (4-slab octagonal prism for cylinders, +/-7 mm accuracy)."""
    if p.shape == "box":
        entry = {
            "name": p.name,
            "center": [round(p.x, 5), round(p.y, 5), round(0.5 * p.height, 5)],
            "size": [round(2.0 * p.radius, 5), round(2.0 * p.radius, 5), round(p.height, 5)],
        }
        if abs(p.yaw) > 1e-6:
            entry["rpy"] = [0.0, 0.0, round(p.yaw, 6)]
        return [entry]

    r_eff = 0.962 * p.radius
    slab_len = round(2.0 * r_eff, 5)
    slab_w = round(2.0 * r_eff * math.tan(math.pi / 8.0), 5)
    entries = []
    for k in range(4):
        ang = k * (math.pi / 4.0)
        e = {
            "name": f"{p.name}_oct{k}",
            "center": [round(p.x, 5), round(p.y, 5), round(0.5 * p.height, 5)],
            "size": [slab_len, slab_w, round(p.height, 5)],
        }
        if abs(ang) > 1e-6:
            e["rpy"] = [0.0, 0.0, round(ang, 6)]
        entries.append(e)
    return entries


def generate_mujoco_xml(geom: dict, output_xml: Path):
    all_geoms: List[str] = []
    for b in geom["extra_boxes"]:
        all_geoms.append(_mujoco_box_xml(b))
    for p in geom["pillars"]:
        all_geoms.extend(_mujoco_pillar_xml(p))

    arm_str = " ".join(f"{q:.8f}" for q in START_ARM)
    qpos_start = (
        f"{START_POSE[0]:.2f} {START_POSE[1]:.2f} 0.438 1 0 0 0  "
        f"0 0.67 -1.3 0  0 0.67 -1.3 0  0 0.67 -1.3 0  0 0.67 -1.3 0  "
        f"{arm_str}"
    )
    ctrl_start = f"0 0 0 0  0 0 0 0  0 0 0 0  0 0 0 0  {arm_str}"

    cam_oblique_pos = (6.5, -9.2, 7.6)
    cam_oblique_axes = _camera_xyaxes(cam_oblique_pos, (6.5, 0.1, 0.9))
    cam_hero_pos = (3.0, -7.6, 5.2)
    cam_hero_axes = _camera_xyaxes(cam_hero_pos, (6.4, 0.1, 0.9))
    cam_top_pos = (6.5, -2.0, 14.5)
    cam_top_axes = _camera_xyaxes(cam_top_pos, (6.5, 0.0, 0.5))

    xml = f"""<mujoco model="pillar_forest_demo">
  <compiler angle="radian" meshdir="../robots" autolimits="true" />
  <include file="../robots/go2w_piper_rod.xml" />

  <statistic center="6.5 0.0 1.2" extent="11.0" />

  <visual>
    <quality shadowsize="4096" offsamples="4" />
    <headlight diffuse="0.28 0.27 0.25" ambient="0.24 0.23 0.22" specular="0.10 0.10 0.10" />
    <rgba haze="0.86 0.89 0.93 1" />
    <global azimuth="90" elevation="-34" offwidth="1920" offheight="1080" />
    <map znear="0.05" zfar="70.0" fogstart="35.0" fogend="70.0" />
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.88 0.92 0.96" rgb2="0.52 0.60 0.70"
             width="512" height="3072" />

    <texture name="tex_courtyard" type="2d" builtin="checker" mark="edge"
             rgb1="0.84 0.83 0.80" rgb2="0.79 0.78 0.75" markrgb="0.68 0.67 0.64"
             width="256" height="256" />
    <material name="mat_courtyard" texture="tex_courtyard" texuniform="true" texrepeat="1.25 1.25"
              specular="0.12" shininess="0.20" reflectance="0.04" />

    <texture name="tex_sandstone_gray" type="2d" builtin="flat" mark="random"
             rgb1="0.50 0.51 0.53" markrgb="0.39 0.40 0.42" random="0.14" width="256" height="256" />
    <material name="mat_sandstone_gray" texture="tex_sandstone_gray" texuniform="true" texrepeat="1 2"
              specular="0.08" shininess="0.12" />

    <texture name="tex_ochre_stone" type="2d" builtin="flat" mark="random"
             rgb1="0.74 0.53 0.31" markrgb="0.58 0.39 0.21" random="0.14" width="256" height="256" />
    <material name="mat_ochre_stone" texture="tex_ochre_stone" texuniform="true" texrepeat="1 2"
              specular="0.10" shininess="0.15" />

    <texture name="tex_ochre_deep" type="2d" builtin="flat" mark="random"
             rgb1="0.65 0.40 0.22" markrgb="0.49 0.29 0.15" random="0.16" width="256" height="256" />
    <material name="mat_ochre_deep" texture="tex_ochre_deep" texuniform="true" texrepeat="1 1"
              specular="0.10" shininess="0.15" />

    <texture name="tex_limestone" type="2d" builtin="flat" mark="random"
             rgb1="0.64 0.62 0.57" markrgb="0.52 0.50 0.45" random="0.12" width="256" height="256" />
    <material name="mat_limestone" texture="tex_limestone" texuniform="true" texrepeat="1 2"
              specular="0.08" shininess="0.12" />

    <texture name="tex_sandstone_warm" type="2d" builtin="flat" mark="random"
             rgb1="0.70 0.60 0.47" markrgb="0.56 0.47 0.36" random="0.14" width="256" height="256" />
    <material name="mat_sandstone_warm" texture="tex_sandstone_warm" texuniform="true" texrepeat="1 2"
              specular="0.08" shininess="0.12" />

    <!-- High-contrast weathered timber/stone materials for diagonal struts & cantilevered branches -->
    <material name="mat_strut_timber" rgba="0.46 0.31 0.19 1" specular="0.12" shininess="0.18" />
    <material name="mat_strut_stone"  rgba="0.58 0.45 0.33 1" specular="0.10" shininess="0.15" />
    <material name="mat_stone_plinth" rgba="0.38 0.37 0.36 1" specular="0.06" shininess="0.10" />
    <material name="mat_wall_stone"   rgba="0.72 0.71 0.68 1" specular="0.05" shininess="0.08" />
    <material name="mat_start_pad"    rgba="0.22 0.56 0.78 1" specular="0.10" shininess="0.15" />
    <material name="mat_goal_pad"     rgba="0.22 0.68 0.40 1" specular="0.10" shininess="0.15" />
  </asset>

  <worldbody>
    <light name="sun_key"   pos="5.5 -6.0 16.0" dir="0.10 0.30 -1.0" directional="true"
           diffuse="0.54 0.52 0.48" specular="0.14 0.14 0.14" castshadow="true" />
    <light name="fill_west" pos="3.0 1.0 6.5" dir="0 0 -1" directional="false"
           diffuse="0.22 0.22 0.21" specular="0.05 0.05 0.05" attenuation="0.02 0.02 0.004" castshadow="false" />
    <light name="fill_east" pos="10.0 -1.0 6.5" dir="0 0 -1" directional="false"
           diffuse="0.22 0.22 0.21" specular="0.05 0.05 0.05" attenuation="0.02 0.02 0.004" castshadow="false" />

    <camera name="cam_oblique" pos="{_fmt(cam_oblique_pos)}" xyaxes="{cam_oblique_axes}" fovy="46" />
    <camera name="cam_hero"    pos="{_fmt(cam_hero_pos)}"    xyaxes="{cam_hero_axes}"    fovy="48" />
    <camera name="cam_top"     pos="{_fmt(cam_top_pos)}"     xyaxes="{cam_top_axes}"     fovy="48" />

    <geom name="floor_courtyard" type="plane" pos="6.5 0.0 0.0" size="25.0 25.0 0.05"
          material="mat_courtyard" friction="0.95 0.005 0.0001" condim="3" group="1" />

{chr(10).join(all_geoms)}
  </worldbody>

  <keyframe>
    <key name="forest_start" qpos="{qpos_start}" ctrl="{ctrl_start}" />
  </keyframe>
</mujoco>
"""
    output_xml.parent.mkdir(parents=True, exist_ok=True)
    output_xml.write_text(xml, encoding="utf-8")


def generate_scenario_yamls(geom: dict, scenario_dir: Path):
    scenario_dir.mkdir(parents=True, exist_ok=True)
    yaml_boxes: List[dict] = []
    for b in geom["extra_boxes"]:
        if b.visual_only:
            continue
        entry = {
            "name": b.name,
            "center": [round(float(v), 5) for v in b.center],
            "size": [round(float(v), 5) for v in b.size],
        }
        if any(abs(a) > 1e-7 for a in b.rpy):
            entry["rpy"] = [round(float(a), 6) for a in b.rpy]
        yaml_boxes.append(entry)
    for p in geom["pillars"]:
        yaml_boxes.extend(_yaml_boxes_for_pillar(p))

    checkpoints = [
        [2.85, 0.0],
        [4.05, +0.45],
        [6.15, 0.0],
        [7.65, +0.25],
        [8.55, -0.35],
        [10.02, 0.0],
        [GOAL_POSE[0], GOAL_POSE[1]],
    ]

    scene_doc = {
        "schema_version": 4,
        "task_id": "pillar_forest_demo",
        "scene": {
            "name": "cluttered_stone_pillar_forest",
            "bounds": geom["bounds"],
            "start": START_POSE,
            "goal": GOAL_POSE,
            "payload": "long_rod_1500",
            "start_arm": START_ARM,
            "goal_arm": START_ARM,
            "checkpoints": checkpoints,
            "note": (
                "Dense sculpted 13m x 6.5m Cluttered Stone Pillar Forest v2 (15 tall pillars, "
                "7 short stumps, 1.00 m low arch, 1.54 m mid canopy, 4 anchored diagonal struts, "
                "3 cantilevered branches), 1:1 synced with mujoco/scenes/pillar_forest_demo.xml."
            ),
        },
    }
    variant_body = {
        "bounds": geom["bounds"],
        "checkpoints": checkpoints,
        "boxes": yaml_boxes,
        "terrain": {"type": "flat", "base_z": 0.0, "platforms": [], "stairs": []},
        "pillar_forest_meta": geom["meta"],
    }
    diff_doc = {
        "schema_version": 4,
        "task_id": "pillar_forest_demo",
        "variants": {
            "easy": variant_body,
            "normal": variant_body,
            "hard": variant_body,
        },
    }
    (scenario_dir / "scene.yaml").write_text(yaml.safe_dump(scene_doc, sort_keys=False), encoding="utf-8")
    (scenario_dir / "difficulties.yaml").write_text(yaml.safe_dump(diff_doc, sort_keys=False), encoding="utf-8")


def main():
    script_dir = Path(__file__).resolve().parent
    sim_assets_root = script_dir.parents[1]
    scenario_dir = sim_assets_root / "scenarios" / "pillar_forest_demo"
    geom = build_pillar_forest_geometry()
    generate_mujoco_xml(geom, script_dir / "pillar_forest_demo.xml")
    generate_scenario_yamls(geom, scenario_dir)
    print(f"[build_pillar_forest_scene] Generated pillar_forest_demo v2: {geom['meta']}")


if __name__ == "__main__":
    main()
