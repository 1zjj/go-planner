#!/usr/bin/env python3
"""Single-source generator for the true two-story U-turn scenario: task1_two_story_uturn.

Generates synchronized, 100% opaque (zero-glass), box-primitive-only assets:
  1. MuJoCo scene XMLs:
       - mujoco/scenes/task1_two_story_uturn.xml       (normal: rise=0.12 m, 10 steps/flight)
       - mujoco/scenes/task1_two_story_uturn_easy.xml  (easy:   rise=0.08 m, 15 steps/flight)
  2. LiDAR ray-casting & ROS scenario YAMLs:
       - scenarios/task1_two_story_uturn/scene.yaml
       - scenarios/task1_two_story_uturn/difficulties.yaml

Every physical collision obstacle is emitted from the exact same BoxSpec list so
MuJoCo physics, EGL/viewer rendering, and mid360_sim.py LiDAR ray-casting match 1:1.
"""
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import List, Tuple
import yaml


@dataclass
class BoxSpec:
    name: str
    center: Tuple[float, float, float]
    size: Tuple[float, float, float]  # full (sx, sy, sz) in meters
    material: str
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    visual_only: bool = False  # True only for decorative floor flush mats / 6 mm tread strips
    friction: str = "0.95 0.005 0.0001"
    category: str = "static"


@dataclass
class PlatformSpec:
    name: str
    x0: float
    x1: float
    y0: float
    y1: float
    height: float
    material: str


@dataclass
class StairFlightSpec:
    name: str
    start_xy: Tuple[float, float]
    axis_xy: Tuple[float, float]  # unit direction along ascent
    width: float
    steps: int
    tread: float
    rise: float
    base_z: float  # 0.0 for flight 1, 1.2 for flight 2


START_POSE = [1.20, 0.0, 0.0]
GOAL_POSE = [2.10, 10.03, 3.14159]
START_ARM = [0.04643402, 1.47736019, -0.85645732, -0.60127442, 0.15154103, 0.61906439]


def _camera_xyaxes(pos, target):
    """Compute exact MuJoCo camera xyaxes='rx ry rz ux uy uz' looking from pos to target."""
    px, py, pz = pos
    tx, ty, tz = target
    fx, fy, fz = tx - px, ty - py, tz - pz
    fn = math.sqrt(fx * fx + fy * fy + fz * fz)
    fx, fy, fz = fx / fn, fy / fn, fz / fn
    # right = normalize(forward x world_up)
    rx, ry, rz = fy * 1.0 - fz * 0.0, fz * 0.0 - fx * 1.0, 0.0
    rn = math.sqrt(rx * rx + ry * ry + rz * rz)
    rx, ry, rz = rx / rn, ry / rn, rz / rn
    # up = right x forward
    ux = ry * fz - rz * fy
    uy = rz * fx - rx * fz
    uz = rx * fy - ry * fx
    return f"{rx:.5f} {ry:.5f} {rz:.5f} {ux:.5f} {uy:.5f} {uz:.5f}"


def _box_from_bounds(name: str, x0: float, x1: float, y0: float, y1: float,
                     z0: float, z1: float, material: str,
                     visual_only: bool = False, category: str = "static") -> BoxSpec:
    assert x1 > x0 and y1 > y0 and z1 > z0, f"Invalid box bounds for {name}: {(x0,x1,y0,y1,z0,z1)}"
    return BoxSpec(
        name=name,
        center=((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5),
        size=(x1 - x0, y1 - y0, z1 - z0),
        material=material,
        visual_only=visual_only,
        category=category,
    )


def _add_balustrade_segment(boxes: List[BoxSpec], prefix: str,
                            p0: Tuple[float, float, float],
                            p1: Tuple[float, float, float],
                            height: float = 0.95,
                            post_spacing: float = 0.45,
                            baluster_spacing: float = 0.16):
    """Build an opaque stainless-steel handrail + posts + dense vertical rods using pure boxes."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]
    horiz = math.hypot(dx, dy)
    if horiz < 1e-4:
        return
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, horiz)
    length_3d = math.sqrt(dx * dx + dy * dy + dz * dz)

    # Top handrail & mid-rail (5 cm x 5 cm top rail, 3 cm x 3 cm mid-rail)
    mx = 0.5 * (p0[0] + p1[0])
    my = 0.5 * (p0[1] + p1[1])
    mz = 0.5 * (p0[2] + p1[2])
    boxes.append(BoxSpec(
        name=f"{prefix}_toprail",
        center=(mx, my, mz + height),
        size=(length_3d + 0.04, 0.05, 0.05),
        material="mat_stainless",
        rpy=(0.0, pitch, yaw),
        category="railing",
    ))
    boxes.append(BoxSpec(
        name=f"{prefix}_midrail",
        center=(mx, my, mz + height * 0.50),
        size=(length_3d, 0.032, 0.032),
        material="mat_stainless",
        rpy=(0.0, pitch, yaw),
        category="railing",
    ))
    # Bottom kick-curb along railing edge so LiDAR/wheels never miss the drop-off
    boxes.append(BoxSpec(
        name=f"{prefix}_curb",
        center=(mx, my, mz + 0.06),
        size=(length_3d, 0.05, 0.12),
        material="mat_stainless_dark",
        rpy=(0.0, pitch, yaw),
        category="railing",
    ))

    # Main 5 cm x 5 cm structural posts
    n_posts = max(2, int(round(horiz / post_spacing)) + 1)
    for i in range(n_posts):
        u = i / float(n_posts - 1)
        px = p0[0] + u * dx
        py = p0[1] + u * dy
        pz = p0[2] + u * dz
        boxes.append(BoxSpec(
            name=f"{prefix}_post_{i}",
            center=(px, py, pz + height * 0.5),
            size=(0.05, 0.05, height),
            material="mat_stainless",
            rpy=(0.0, 0.0, yaw),
            category="railing",
        ))

    # Dense vertical balusters (3 cm x 3 cm) between posts for unambiguous LiDAR returns
    n_bal = max(1, int(math.floor(horiz / baluster_spacing)))
    for i in range(1, n_bal):
        u = i / float(n_bal)
        px = p0[0] + u * dx
        py = p0[1] + u * dy
        pz = p0[2] + u * dz
        boxes.append(BoxSpec(
            name=f"{prefix}_rod_{i}",
            center=(px, py, pz + height * 0.5),
            size=(0.03, 0.03, height - 0.05),
            material="mat_stainless",
            rpy=(0.0, 0.0, yaw),
            category="railing",
        ))


def build_variant_geometry(difficulty: str = "normal"):
    """Build exact single-source geometry for easy / normal / hard variants.

    Horizontal X/Y layout is 1.18x-scaled with generous 1.50-1.80 m open staging/transition
    buffers between all 5 1F stages (narrow passages 1.06-1.32 m remain strictly < 1.50 m
    wooden rod length), while ALL Z-axis vertical heights remain 1.0x unchanged.
    """
    if difficulty == "easy":
        rise = 0.08
        steps = 15
        tread = 0.28
        s1_bend_w = 1.36
        s2_beam_bottom = 0.98
        s3_pass_w = 1.09
        s3_ceil_bottom = 1.57
        s4_sbend_w = 1.32
        s5_lintel_bottom = 1.08
        door_2f_w = 1.39
        l_turn_w = 1.36
        gantry_w = 1.39
        gantry_h = 1.25
    elif difficulty == "normal":
        rise = 0.12
        steps = 10
        tread = 0.30
        s1_bend_w = 1.32
        s2_beam_bottom = 0.95
        s3_pass_w = 1.06
        s3_ceil_bottom = 1.55
        s4_sbend_w = 1.27
        s5_lintel_bottom = 1.05
        door_2f_w = 1.36
        l_turn_w = 1.27
        gantry_w = 1.36
        gantry_h = 1.22
    elif difficulty == "hard":
        rise = 0.12
        steps = 10
        tread = 0.29
        s1_bend_w = 1.27
        s2_beam_bottom = 0.93
        s3_pass_w = 1.04
        s3_ceil_bottom = 1.53
        s4_sbend_w = 1.25
        s5_lintel_bottom = 1.02
        door_2f_w = 1.30
        l_turn_w = 1.27
        gantry_w = 1.30
        gantry_h = 1.18
    else:
        raise ValueError(f"Unknown difficulty: {difficulty}")

    mid_z = round(steps * rise, 4)        # 1.20 m (Z 1.0x unchanged)
    top_z = round(2.0 * steps * rise, 4)  # 2.40 m (Z 1.0x unchanged)
    assert abs(mid_z - 1.20) < 1e-6 and abs(top_z - 2.40) < 1e-6

    run_len = round(steps * tread, 4)     # 3.00 m (normal), 4.20 m (easy)
    x_stair_start = 22.70
    x_land_start = round(x_stair_start + run_len, 4)
    land_depth = 3.30                     # 1.18x of 2.80 m
    x_land_end = round(x_land_start + land_depth, 4)
    # 1.18x horizontal Y-layout:
    #   1F floor Y in [-4.72, +4.72], 2F floor Y in [4.72, 14.75]
    #   Flight 1 centered at y = 2.71 (y in [1.77, 3.65], width 1.88 m)
    #   Open stair well: y in [3.65, 4.83] (1.18 m clear well)
    #   Flight 2 centered at y = 5.77 (y in [4.83, 6.71], width 1.88 m)
    y_1f_s = -4.72
    y_1f_n = 4.72
    y_div_s, y_div_n = 4.62, 4.82
    y_2f_n = 14.75
    f1_y0, f1_y1 = 1.77, 3.65
    f2_y0, f2_y1 = 4.83, 6.71
    f1_yc = round(0.5 * (f1_y0 + f1_y1), 4)  # 2.71
    f2_yc = round(0.5 * (f2_y0 + f2_y1), 4)  # 5.77
    stair_w = round(f1_y1 - f1_y0, 4)        # 1.88

    boxes: List[BoxSpec] = []
    platforms: List[PlatformSpec] = []
    flights: List[StairFlightSpec] = []

    wall_t = 0.20
    h1 = 2.80
    h2_top = top_z + 2.80  # 5.20 m

    # =========================================================================
    # A. STRUCTURAL FLOORS / PLATFORMS & PERIMETER WALLS (XY ZERO-OVERLAP)
    # =========================================================================
    # 1F floor: x in [0, 22.40], y in [-4.72, 4.72], z = 0.0
    platforms.append(PlatformSpec(
        name="stair_mid_landing",
        x0=x_land_start, x1=x_land_end,
        y0=f1_y0, y1=f2_y1,
        height=mid_z,
        material="mat_terrazzo",
    ))
    # 2F floor deck: x in [0, 22.40], y in [4.72, 14.75], z = 2.40
    platforms.append(PlatformSpec(
        name="floor_2f_deck",
        x0=0.0, x1=x_stair_start,
        y0=y_1f_n, y1=y_2f_n,
        height=top_z,
        material="mat_wood_floor_2f",
    ))

    # 1F outer walls (z in [0, 2.80])
    boxes.append(_box_from_bounds("wall_1f_west", -wall_t, 0.0, y_1f_s - wall_t, y_1f_n + wall_t, 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds("wall_1f_south", 0.0, x_stair_start + wall_t, y_1f_s - wall_t, y_1f_s, 0.0, h1, "mat_wall_white"))
    # Central structural shear wall dividing 1F (y<=4.72) and 2F (y>=4.72)
    boxes.append(_box_from_bounds("wall_divider_1f_2f", 0.0, x_stair_start, y_div_s, y_div_n, 0.0, h2_top, "mat_wall_white"))
    # 1F east wall with 1.88 m stairwell mouth at y in [1.77, 3.65]
    boxes.append(_box_from_bounds("wall_1f_east_south", x_stair_start, x_stair_start + wall_t, y_1f_s, f1_y0, 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds("wall_1f_east_north", x_stair_start, x_stair_start + wall_t, f1_y1, y_1f_n, 0.0, h1, "mat_wall_white"))

    # 2F outer walls (z in [2.40, 5.20])
    boxes.append(_box_from_bounds("wall_2f_west", -wall_t, 0.0, y_1f_n, y_2f_n + wall_t, top_z, h2_top, "mat_wall_white"))
    boxes.append(_box_from_bounds("wall_2f_north", 0.0, x_stair_start + wall_t, y_2f_n, y_2f_n + wall_t, top_z, h2_top, "mat_wall_white"))
    # 2F east wall with 1.88 m Flight 2 exit at y in [4.83, 6.71]
    boxes.append(_box_from_bounds("wall_2f_east_north", x_stair_start, x_stair_start + wall_t, f2_y1, y_2f_n, top_z, h2_top, "mat_wall_white"))

    # Stairwell outer solid enclosure walls
    boxes.append(_box_from_bounds("stair_wall_south", x_stair_start, x_land_end + wall_t, f1_y0 - wall_t, f1_y0, 0.0, 3.20, "mat_wall_white"))
    boxes.append(_box_from_bounds("stair_wall_east", x_land_end, x_land_end + wall_t, f1_y0 - wall_t, f2_y1 + wall_t, 0.0, h2_top, "mat_wall_white"))
    boxes.append(_box_from_bounds("stair_wall_north", x_stair_start, x_land_end + wall_t, f2_y1, f2_y1 + wall_t, 0.0, h2_top, "mat_wall_white"))

    # =========================================================================
    # B. 1F OBSTACLES (5 ALTERNATING 3D STAGES + 1.50-1.80 m OPEN STAGING BUFFERS)
    #    Start (1.20, 0.0) -> 1F Exit (21.40, 2.71), wall-to-wall sealed (no bypass).
    #    All Z vertical clearances strictly 1.0x unchanged!
    # =========================================================================

    # -------------------------------------------------------------------------
    # START FOYER: x in [0.00, 2.80] (1.60 m open staging ahead of start x=1.20)
    # STAGE 1 (x in [2.80, 5.40]): OPEN-OVERHEAD Z-SHAPED NARROW BEND (W = 1.32 m)
    #   Blocks 1.50 m flat horizontal rod -> forces immediate switch to VERTICAL rod.
    #   Entry (+X): y in [-s1_half, +s1_half] (y_c = 0.0)
    #   Jog  (+Y):  x in [3.45, 3.45 + s1_bend_w] (1.32 m)
    #   Exit (+X):  y in [0.87, 0.87 + s1_bend_w] (y_c = +1.53, width 1.32 m)
    # -------------------------------------------------------------------------
    s1_h = 2.20
    s1_half = round(0.5 * s1_bend_w, 4)              # 0.66 m (normal)
    s1_x_inner = 3.45
    s1_x_outer = round(s1_x_inner + s1_bend_w, 4)    # 4.77 m (normal)
    s1_wall_t = 0.16
    s1_y_exit_s = 0.87
    s1_y_exit_n = round(s1_y_exit_s + s1_bend_w, 4)  # 2.19 m (normal)
    boxes.append(_box_from_bounds(
        "f1_s1_zbend_south_entry", 2.80, round(s1_x_outer + s1_wall_t, 4),
        y_1f_s, -s1_half, 0.0, s1_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s1_zbend_north_entry", 2.80, s1_x_inner,
        s1_half, y_div_s, 0.0, s1_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s1_zbend_east_turn1", s1_x_outer, round(s1_x_outer + s1_wall_t, 4),
        -s1_half, s1_y_exit_s, 0.0, s1_h, "mat_hazard_stripe"))
    boxes.append(_box_from_bounds(
        "f1_s1_zbend_north_cap", s1_x_inner, 5.40,
        s1_y_exit_n, y_div_s, 0.0, s1_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s1_zbend_south_exit", round(s1_x_outer + s1_wall_t, 4), 5.40,
        s1_half, s1_y_exit_s, 0.0, s1_h, "mat_hazard_stripe"))

    # -------------------------------------------------------------------------
    # BUFFER 1 -> 2: x in [5.40, 6.85] (1.45 m open posture-transition bay)
    # STAGE 2 (x in [6.85, 9.60]): 0.95 m OVERHEAD CROSSBEAM + 0.70 m LOW PEDESTALS
    #   Generous 0.70 m / 0.77 m longitudinal gaps between pedestals and crossbeam
    #   so chassis weaves cleanly after clearing the 0.95 m beam (Z heights 1.0x unchanged).
    # -------------------------------------------------------------------------
    boxes.append(_box_from_bounds(
        "f1_s2_flank_south", 8.05, 8.35, y_1f_s, 0.12, 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s2_flank_north", 8.05, 8.35, 2.70, y_div_s, 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s2_crossbeam_pier_s", 8.00, 8.38, 0.12, 0.30, 0.0, 1.25, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s2_crossbeam_pier_n", 8.00, 8.38, 2.52, 2.70, 0.0, 1.25, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s2_crossbeam_bar", 8.00, 8.38, 0.30, 2.52,
        s2_beam_bottom, round(s2_beam_bottom + 0.23, 4), "mat_galvanized"))
    boxes.append(_box_from_bounds(
        "f1_s2_crossbeam_hanger_s", 8.15, 8.23, 0.65, 0.72,
        round(s2_beam_bottom + 0.23, 4), h1, "mat_stainless_dark"))
    boxes.append(_box_from_bounds(
        "f1_s2_crossbeam_hanger_n", 8.15, 8.23, 2.10, 2.17,
        round(s2_beam_bottom + 0.23, 4), h1, "mat_stainless_dark"))
    # Two staggered 0.70 m low pedestals (0.70 m before beam, 0.77 m after beam; Z = 0.70 m unchanged)
    boxes.append(_box_from_bounds(
        "f1_s2_pedestal_w", 6.85, 7.30, 0.32, 0.80, 0.0, 0.70, "mat_terracotta"))
    boxes.append(_box_from_bounds(
        "f1_s2_pedestal_e", 9.15, 9.60, 1.88, 2.36, 0.0, 0.70, "mat_terracotta"))

    # -------------------------------------------------------------------------
    # BUFFER 2 -> 3: x in [9.60, 11.10] (1.50 m open staging & alignment bay)
    # STAGE 3 (x in [11.10, 13.70]): WORKBENCH 3D OVER-TABLE SPACE-BORROWING
    #   Oak tabletop strictly at z = 0.75 m, overhead canopy strictly at z = 1.55 m.
    #   L-shaped floor passage width = s3_pass_w = 1.06 m (1.18x of 0.90 m, < 1.50 m rod).
    # -------------------------------------------------------------------------
    s3_h = 2.40
    s3_tbl_x0, s3_tbl_x1 = 11.20, round(13.70 - s3_pass_w, 4)  # [11.20, 12.64] (normal)
    s3_tbl_y0, s3_tbl_y1 = -0.59, 0.83
    s3_north_wall_y0 = round(s3_tbl_y1 + s3_pass_w, 4)         # +1.89 (normal -> 1.06 m clear)
    # Full-width perimeter enclosure walls for Stage 3
    boxes.append(_box_from_bounds(
        "f1_s3_wall_south", 11.10, 13.70, y_1f_s, s3_tbl_y0, 0.0, s3_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s3_wall_north", 11.10, 13.70, s3_north_wall_y0, y_div_s, 0.0, s3_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s3_wall_east_n", 13.70, 13.88, 0.64, y_div_s, 0.0, s3_h, "mat_wall_white"))
    # BUFFER 3 -> 4: x in [13.70, 15.30] (1.60 m open-overhead staging bay, 1.90 m clear width)
    boxes.append(_box_from_bounds(
        "f1_s3_connector_s", 13.70, 15.30, y_1f_s, -0.95, 0.0, 2.20, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s3_connector_n", 13.88, 15.30, 0.95, y_div_s, 0.0, 2.20, "mat_wall_white"))

    # Entity workbench: tabletop top strictly at z = 0.75 m, 4 legs resting on z = 0.0
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_top", s3_tbl_x0, s3_tbl_x1, s3_tbl_y0, s3_tbl_y1,
        0.69, 0.75, "mat_wood_oak"))
    # Under-top structural steel apron (z in [0.56, 0.69], inset 0.04 m)
    ax0, ax1 = round(s3_tbl_x0 + 0.04, 4), round(s3_tbl_x1 - 0.04, 4)
    ay0, ay1 = round(s3_tbl_y0 + 0.04, 4), round(s3_tbl_y1 - 0.04, 4)
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_apron_w", ax0, round(ax0 + 0.06, 4), ay0, ay1, 0.56, 0.69, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_apron_e", round(ax1 - 0.06, 4), ax1, ay0, ay1, 0.56, 0.69, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_apron_s", round(ax0 + 0.06, 4), round(ax1 - 0.06, 4),
        ay0, round(ay0 + 0.06, 4), 0.56, 0.69, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_apron_n", round(ax0 + 0.06, 4), round(ax1 - 0.06, 4),
        round(ay1 - 0.06, 4), ay1, 0.56, 0.69, "mat_metal_dark"))
    # 4 floor-standing steel legs (0.08 x 0.08 m, z in [0.0, 0.56])
    leg_w = 0.08
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_leg_sw", ax0, round(ax0 + leg_w, 4), ay0, round(ay0 + leg_w, 4),
        0.0, 0.56, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_leg_se", round(ax1 - leg_w, 4), ax1, ay0, round(ay0 + leg_w, 4),
        0.0, 0.56, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_leg_nw", ax0, round(ax0 + leg_w, 4), round(ay1 - leg_w, 4), ay1,
        0.0, 0.56, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_leg_ne", round(ax1 - leg_w, 4), ax1, round(ay1 - leg_w, 4), ay1,
        0.0, 0.56, "mat_metal_dark"))
    # Lower horizontal steel leg stretchers (z in [0.14, 0.20])
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_brace_s", round(ax0 + leg_w, 4), round(ax1 - leg_w, 4),
        round(ay0 + 0.01, 4), round(ay0 + leg_w - 0.01, 4), 0.14, 0.20, "mat_metal_gray"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_brace_n", round(ax0 + leg_w, 4), round(ax1 - leg_w, 4),
        round(ay1 - leg_w + 0.01, 4), round(ay1 - 0.01, 4), 0.14, 0.20, "mat_metal_gray"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_brace_w", round(ax0 + 0.01, 4), round(ax0 + leg_w - 0.01, 4),
        round(ay0 + leg_w, 4), round(ay1 - leg_w, 4), 0.14, 0.20, "mat_metal_gray"))
    boxes.append(_box_from_bounds(
        "f1_s3_workbench_brace_e", round(ax1 - leg_w + 0.01, 4), round(ax1 - 0.01, 4),
        round(ay0 + leg_w, 4), round(ay1 - leg_w, 4), 0.14, 0.20, "mat_metal_gray"))

    # Overhead z = 1.55 m suspended ceiling / beam grid across the entire Stage 3 bay (Z unchanged)
    ceil_top = round(s3_ceil_bottom + 0.18, 4)
    for bi, bx0 in enumerate((11.12, 11.71, 12.30, 12.89, 13.48)):
        boxes.append(_box_from_bounds(
            f"f1_s3_ceil_beam_{bi}", bx0, round(bx0 + 0.22, 4),
            s3_tbl_y0, s3_north_wall_y0, s3_ceil_bottom, ceil_top, "mat_galvanized"))
    boxes.append(_box_from_bounds(
        "f1_s3_ceil_tie_s", 11.12, 13.70, s3_tbl_y0, round(s3_tbl_y0 + 0.16, 4),
        ceil_top, round(ceil_top + 0.12, 4), "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s3_ceil_tie_n", 11.12, 13.70, round(s3_north_wall_y0 - 0.16, 4), s3_north_wall_y0,
        ceil_top, round(ceil_top + 0.12, 4), "mat_metal_dark"))

    # -------------------------------------------------------------------------
    # STAGE 4 (x in [15.30, 19.10]): 1.27 m CONTINUOUS S-BEND (OPEN OVERHEAD)
    #   Forces switch BACK to vertical rod after leaving Stage 3's 1.55 m ceiling.
    #   Entry (+X): y in [-sb_half, +sb_half] -> Turn 1 (+Y): x in [16.02, 16.02 + sb_w]
    #   Exit (+X):  y centered on f1_yc = 2.71 (aligned with 1F stairwell mouth).
    # -------------------------------------------------------------------------
    sb_w = s4_sbend_w
    sb_half = round(0.5 * sb_w, 4)
    sb_h = 2.20
    sb_x_inner = 16.02
    sb_x_outer = round(sb_x_inner + sb_w, 4)              # 17.29 (normal)
    sb_y_exit_s = round(f1_yc - 0.5 * sb_w, 4)            # 2.075 (normal)
    sb_y_exit_n = round(f1_yc + 0.5 * sb_w, 4)            # 3.345 (normal)
    boxes.append(_box_from_bounds(
        "f1_sbend_south_entry", 15.30, round(sb_x_outer + 0.16, 4), y_1f_s, -sb_half, 0.0, sb_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_sbend_north_entry", 15.30, sb_x_inner, sb_half, y_div_s, 0.0, sb_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_sbend_east_turn1", sb_x_outer, round(sb_x_outer + 0.16, 4), -sb_half, sb_y_exit_s, 0.0, sb_h, "mat_hazard_stripe"))
    boxes.append(_box_from_bounds(
        "f1_sbend_north_cap", sb_x_inner, 19.10, sb_y_exit_n, y_div_s, 0.0, sb_h, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_sbend_south_exit", round(sb_x_outer + 0.16, 4), 19.10,
        round(sb_y_exit_s - 0.16, 4), sb_y_exit_s, 0.0, sb_h, "mat_hazard_stripe"))
    # Staging bay cargo south of exit leg (visual realism, out of travel corridor)
    boxes.append(_box_from_bounds("f1_flatbed_cart_deck", 17.80, 18.85, -1.95, -1.20, 0.0, 0.28, "mat_metal_blue"))
    boxes.append(_box_from_bounds("f1_flatbed_cart_cargo", 17.90, 18.60, -1.88, -1.28, 0.28, 0.62, "mat_cardboard"))
    boxes.append(_box_from_bounds("f1_flatbed_cart_handle", 18.77, 18.85, -1.95, -1.20, 0.28, 0.85, "mat_stainless"))
    boxes.append(_box_from_bounds("f1_pallet_base", 17.85, 19.05, 0.05, 1.15, 0.0, 0.14, "mat_wood_pallet"))
    boxes.append(_box_from_bounds("f1_pallet_crate_a", 17.91, 18.55, 0.10, 1.05, 0.14, 0.70, "mat_cardboard"))
    boxes.append(_box_from_bounds("f1_pallet_crate_b", 18.57, 19.01, 0.15, 0.95, 0.14, 0.56, "mat_wood_pallet"))

    # -------------------------------------------------------------------------
    # BUFFER 4 -> 5: x in [19.10, 20.60] (1.50 m open posture-lowering bay)
    # STAGE 5 (x in [20.60, 20.90]): 1.05 m SUSPENDED LOW LINTEL PORTAL
    #   Clear opening y in [1.88, 3.54] (1.66 m wide), lintel bottom z = 1.05 m (Z unchanged).
    # BUFFER 5 -> STAIR: x in [20.90, 22.70] (1.80 m open goal bay; 1F goal at (21.70, 2.71))
    # -------------------------------------------------------------------------
    s5_y0, s5_y1 = 1.88, 3.54
    boxes.append(_box_from_bounds(
        "f1_s5_wall_south", 20.64, 20.86, y_1f_s, round(s5_y0 - 0.08, 4), 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s5_wall_north", 20.64, 20.86, round(s5_y1 + 0.08, 4), y_div_s, 0.0, h1, "mat_wall_white"))
    boxes.append(_box_from_bounds(
        "f1_s5_jamb_south", 20.60, 20.90, round(s5_y0 - 0.08, 4), s5_y0, 0.0, h1, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s5_jamb_north", 20.60, 20.90, s5_y1, round(s5_y1 + 0.08, 4), 0.0, h1, "mat_metal_dark"))
    boxes.append(_box_from_bounds(
        "f1_s5_lintel_trim", 20.60, 20.90, s5_y0, s5_y1,
        s5_lintel_bottom, round(s5_lintel_bottom + 0.10, 4), "mat_hazard_stripe"))
    boxes.append(_box_from_bounds(
        "f1_s5_lintel_header", 20.60, 20.90, s5_y0, s5_y1,
        round(s5_lintel_bottom + 0.10, 4), h1, "mat_red_door"))

    # Tilted solid whiteboard leaning near stairwell mouth (clear of y in [1.77, 3.65])
    boxes.append(BoxSpec("f1_whiteboard_panel", (22.05, 0.95, 0.82), (0.06, 1.12, 1.66), "mat_whiteboard", rpy=(0.0, -0.18, 0.15)))

    # =========================================================================
    # C. U-TURN DOUBLE-FLIGHT STAIRWELL (REAL-PHOTO STYLE, 0 -> 1.2 -> 2.4 m)
    # =========================================================================
    # Flight 1: Ascending +X from x=16.0 to x_land_start, y in [1.50, 3.10], z = 0 -> 1.20
    flights.append(StairFlightSpec(
        name="stair_flight1",
        start_xy=(x_stair_start, f1_yc),
        axis_xy=(1.0, 0.0),
        width=stair_w,
        steps=steps,
        tread=tread,
        rise=rise,
        base_z=0.0,
    ))
    # Flight 2: Ascending -X from x_land_start back to x=16.0, y in [4.10, 5.70], z = 1.20 -> 2.40
    flights.append(StairFlightSpec(
        name="stair_flight2",
        start_xy=(x_land_start, f2_yc),
        axis_xy=(-1.0, 0.0),
        width=stair_w,
        steps=steps,
        tread=tread,
        rise=rise,
        base_z=mid_z,
    ))

    # Full left-side stainless-steel handrail balustrade along open stair well (height 0.95 m)
    _add_balustrade_segment(
        boxes, "stair_f1_rail",
        (x_stair_start + 0.05, f1_y1 - 0.03, 0.0),
        (x_land_start, f1_y1 - 0.03, mid_z),
        height=0.95, post_spacing=0.45, baluster_spacing=0.16,
    )
    _add_balustrade_segment(
        boxes, "stair_well_turn_rail",
        (x_land_start, f1_y1 - 0.03, mid_z),
        (x_land_start, f2_y0 + 0.03, mid_z),
        height=0.95, post_spacing=0.45, baluster_spacing=0.16,
    )
    _add_balustrade_segment(
        boxes, "stair_f2_rail",
        (x_land_start, f2_y0 + 0.03, mid_z),
        (x_stair_start + 0.05, f2_y0 + 0.03, top_z),
        height=0.95, post_spacing=0.45, baluster_spacing=0.16,
    )

    # Flight 1 obstacles:
    #   - Wall-side stacked cardboard boxes on step 2..3 (right/south wall side, leaves >=1.28 m width)
    s2_z = 2 * rise
    boxes.append(_box_from_bounds("stair_f1_cardboard_1", x_stair_start + 1.0 * tread, x_stair_start + 2.5 * tread,
                                  f1_y0 + 0.02, f1_y0 + 0.30, s2_z, s2_z + 0.44, "mat_cardboard"))
    #   - Overhead red fire-suppression horizontal pipe at 1.25 m above local tread (midpoint of Flight 1)
    f1_mid_x = x_stair_start + 0.50 * run_len
    f1_mid_z = 0.50 * mid_z
    boxes.append(_box_from_bounds("stair_f1_fire_pipe", f1_mid_x - 0.06, f1_mid_x + 0.06,
                                  f1_y0, f1_y1, f1_mid_z + 1.25, f1_mid_z + 1.36, "mat_red_pipe"))
    #   - Outer-wall protruding electrical meter box
    f1_mb_x = x_stair_start + 0.72 * run_len
    f1_mb_z = 0.72 * mid_z
    boxes.append(_box_from_bounds("stair_f1_meter_box", f1_mb_x - 0.22, f1_mb_x + 0.22,
                                  f1_y0, f1_y0 + 0.18, f1_mb_z + 0.85, f1_mb_z + 1.48, "mat_metal_gray"))

    # Mid-landing obstacles (z = 1.20 m, keeping generous 180-deg turn diameter):
    #   - Red fire hydrant cabinet on outer east wall
    boxes.append(_box_from_bounds("stair_land_fire_hydrant", x_land_end - 0.24, x_land_end,
                                  3.84, 4.66, mid_z, mid_z + 0.95, "mat_red_door"))
    #   - Terracotta potted green plant in SE corner
    boxes.append(_box_from_bounds("stair_land_plant_pot", x_land_end - 0.40, x_land_end - 0.06,
                                  f1_y0 + 0.08, f1_y0 + 0.42, mid_z, mid_z + 0.36, "mat_terracotta"))
    boxes.append(_box_from_bounds("stair_land_plant_foliage", x_land_end - 0.44, x_land_end - 0.04,
                                  f1_y0 + 0.05, f1_y0 + 0.45, mid_z + 0.36, mid_z + 0.88, "mat_foliage"))
    #   - Brushed metal trash bin near east wall south-center
    boxes.append(_box_from_bounds("stair_land_trash_bin", x_land_end - 0.34, x_land_end - 0.04,
                                  2.89, 3.24, mid_z, mid_z + 0.56, "mat_stainless_dark"))
    #   - Folded aluminum stepladder leaning against NE outer wall
    boxes.append(BoxSpec("stair_land_stepladder", (x_land_end - 0.20, f2_y1 - 0.26, mid_z + 0.72),
                         (0.16, 0.44, 1.44), "mat_stainless", rpy=(0.0, 0.14, 0.0)))

    # Flight 2 obstacles:
    #   - Handrail-side maintenance toolbox on step 2 of Flight 2
    f2_tb_x = x_land_start - 1.8 * tread
    f2_tb_z = mid_z + 2.0 * rise
    boxes.append(_box_from_bounds("stair_f2_toolbox", f2_tb_x - 0.22, f2_tb_x + 0.22,
                                  f2_y0 + 0.06, f2_y0 + 0.28, f2_tb_z, f2_tb_z + 0.26, "mat_red_pipe"))
    #   - Outer-wall mounted solid lightbox sign (bottom 1.28 m above local tread)
    f2_lb_x = x_land_start - 0.55 * run_len
    f2_lb_z = mid_z + 0.55 * (top_z - mid_z)
    boxes.append(_box_from_bounds("stair_f2_lightbox_frame", f2_lb_x - 0.45, f2_lb_x + 0.45,
                                  f2_y1 - 0.16, f2_y1, f2_lb_z + 1.28, f2_lb_z + 1.72, "mat_metal_dark"))
    boxes.append(_box_from_bounds("stair_f2_lightbox_face", f2_lb_x - 0.40, f2_lb_x + 0.40,
                                  f2_y1 - 0.175, f2_y1 - 0.16, f2_lb_z + 1.32, f2_lb_z + 1.68, "mat_lightbox"))

    # =========================================================================
    # D. 2F OBSTACLES (1.18x-SCALED HORIZONTAL LAYOUT, Z 1.0x UNCHANGED)
    # =========================================================================
    sx2 = x_stair_start / 16.0  # 1.40
    sy2 = 1.18
    def fx2(v: float) -> float: return round(v * sx2, 4)
    def fy2(v: float) -> float: return round(v * sy2, 4)

    # 1. Exit half-open double red door at x = fx2(15.10), y = f2_yc (net clear width = door_2f_w)
    d2_x = fx2(15.10)
    boxes.append(_box_from_bounds("f2_door_wall_south", d2_x - 0.08, d2_x + 0.08, y_div_n, f2_y0 + 0.06, top_z, h2_top, "mat_wall_white"))
    boxes.append(_box_from_bounds("f2_door_wall_north", d2_x - 0.08, d2_x + 0.08, f2_y1 + 0.06, fy2(6.45), top_z, h2_top, "mat_wall_white"))
    boxes.append(_box_from_bounds("f2_door_header", d2_x - 0.10, d2_x + 0.10, f2_y0 + 0.06, f2_y1 + 0.06, top_z + 2.45, h2_top, "mat_red_door"))
    f2_leaf_len = 0.84
    f2_inward = max(0.10, (0.5 * (f2_y1 - f2_y0) - 0.5 * door_2f_w - 0.03))
    f2_cos = min(0.92, f2_inward / f2_leaf_len)
    f2_sin = math.sqrt(max(1e-6, 1.0 - f2_cos * f2_cos))
    boxes.append(BoxSpec(
        "f2_red_door_leaf_south",
        (d2_x - 0.5 * f2_leaf_len * f2_sin, f2_y0 + 0.09 + 0.5 * f2_leaf_len * f2_cos, top_z + 1.22),
        (f2_leaf_len, 0.06, 2.44), "mat_red_door",
        rpy=(0.0, 0.0, math.atan2(f2_cos, -f2_sin)),
    ))
    boxes.append(BoxSpec(
        "f2_red_door_leaf_north",
        (d2_x - 0.5 * f2_leaf_len * f2_sin, f2_y1 + 0.03 - 0.5 * f2_leaf_len * f2_cos, top_z + 1.22),
        (f2_leaf_len, 0.06, 2.44), "mat_red_door",
        rpy=(0.0, 0.0, math.atan2(-f2_cos, -f2_sin)),
    ))

    # 2. Atrium solid low wall (0.55 m) + guardrail (total height 1.05 m)
    boxes.append(_box_from_bounds("f2_atrium_low_wall", fx2(11.80), fx2(15.00), fy2(6.25), fy2(6.45), top_z, top_z + 0.55, "mat_wall_white"))
    for idx, rx in enumerate((11.85, 12.65, 13.45, 14.25, 14.95)):
        boxes.append(_box_from_bounds(f"f2_atrium_post_{idx}", fx2(rx) - 0.025, fx2(rx) + 0.025, fy2(6.325), fy2(6.375), top_z + 0.55, top_z + 1.05, "mat_stainless"))
    boxes.append(_box_from_bounds("f2_atrium_rail_top", fx2(11.82), fx2(14.98), fy2(6.32), fy2(6.38), top_z + 1.01, top_z + 1.05, "mat_stainless"))
    boxes.append(_box_from_bounds("f2_atrium_rail_mid", fx2(11.82), fx2(14.98), fy2(6.33), fy2(6.37), top_z + 0.78, top_z + 0.82, "mat_stainless"))

    # 3. Wooden conference long table (height 0.75 m unchanged) + chairs + printer
    boxes.append(_box_from_bounds("f2_conf_table_top", fx2(11.50), fx2(14.10), fy2(9.00), fy2(10.00), top_z + 0.70, top_z + 0.75, "mat_wood_oak"))
    for li, (lx, ly) in enumerate(((11.62, 9.10), (13.98, 9.10), (11.62, 9.90), (13.98, 9.90))):
        boxes.append(_box_from_bounds(f"f2_conf_table_leg_{li}", fx2(lx) - 0.04, fx2(lx) + 0.04, fy2(ly) - 0.04, fy2(ly) + 0.04, top_z, top_z + 0.70, "mat_wood_dark"))
    for ci, (cx, cy, back_dy) in enumerate(((12.10, 8.55, -0.20), (13.45, 8.45, -0.20), (12.75, 10.45, +0.20))):
        boxes.append(_box_from_bounds(f"f2_chair_base_{ci}", fx2(cx) - 0.22, fx2(cx) + 0.22, fy2(cy) - 0.22, fy2(cy) + 0.22, top_z, top_z + 0.45, "mat_felt_dark"))
        boxes.append(_box_from_bounds(f"f2_chair_back_{ci}", fx2(cx) - 0.22, fx2(cx) + 0.22,
                                      fy2(cy) + back_dy - 0.04, fy2(cy) + back_dy + 0.04, top_z + 0.45, top_z + 0.92, "mat_felt_dark"))
    boxes.append(_box_from_bounds("f2_floor_printer", fx2(14.30), fx2(15.00), fy2(11.75), fy2(12.42), top_z, top_z + 1.12, "mat_printer_gray"))

    # 4. Zigzag dark-gray acoustic felt partition sharp bend (width = l_turn_w = 1.27 m)
    x_l_west = fx2(9.35)
    x_l_east = round(x_l_west + l_turn_w, 4)
    y_l_south = fy2(8.40)
    y_l_north = round(y_l_south + l_turn_w, 4)
    boxes.append(_box_from_bounds("f2_felt_wall_east", x_l_east, x_l_east + 0.14, fy2(6.35), y_l_north + 0.14, top_z, top_z + 2.15, "mat_felt_dark"))
    boxes.append(_box_from_bounds("f2_felt_wall_north", fx2(8.15), x_l_east + 0.14, y_l_north, y_l_north + 0.14, top_z, top_z + 2.15, "mat_felt_dark"))
    boxes.append(_box_from_bounds("f2_felt_zigzag_west", fx2(8.15) - 0.14, fx2(8.15), fy2(7.60), y_l_north + 0.14, top_z, top_z + 2.15, "mat_felt_dark"))
    boxes.append(_box_from_bounds("f2_felt_zigzag_north_ext", fx2(6.20), fx2(8.15), fy2(9.95), fy2(9.95) + 0.14, top_z, top_z + 2.15, "mat_felt_dark"))
    boxes.append(_box_from_bounds("f2_slat_frame_v_top", x_l_west - 0.10, x_l_west, fy2(5.60), y_l_south, top_z + 2.12, top_z + 2.20, "mat_wood_dark"))
    boxes.append(_box_from_bounds("f2_slat_frame_v_bot", x_l_west - 0.10, x_l_west, fy2(5.60), y_l_south, top_z, top_z + 0.08, "mat_wood_dark"))
    n_slats_v = int((y_l_south - fy2(5.60)) / 0.16)
    for si in range(n_slats_v + 1):
        sy = fy2(5.60) + 0.04 + si * ((y_l_south - fy2(5.60) - 0.08) / max(1, n_slats_v))
        boxes.append(_box_from_bounds(f"f2_wood_slat_v_{si}", x_l_west - 0.09, x_l_west - 0.01, sy - 0.025, sy + 0.025, top_z + 0.08, top_z + 2.12, "mat_wood_oak"))
    boxes.append(_box_from_bounds("f2_slat_frame_h_top", fx2(8.20), x_l_west, y_l_south - 0.10, y_l_south, top_z + 2.12, top_z + 2.20, "mat_wood_dark"))
    boxes.append(_box_from_bounds("f2_slat_frame_h_bot", fx2(8.20), x_l_west, y_l_south - 0.10, y_l_south, top_z, top_z + 0.08, "mat_wood_dark"))
    n_slats_h = int((x_l_west - fx2(8.20)) / 0.16)
    for si in range(n_slats_h + 1):
        sx = fx2(8.20) + 0.04 + si * ((x_l_west - fx2(8.20) - 0.08) / max(1, n_slats_h))
        boxes.append(_box_from_bounds(f"f2_wood_slat_h_{si}", sx - 0.025, sx + 0.025, y_l_south - 0.09, y_l_south - 0.01, top_z + 0.08, top_z + 2.12, "mat_wood_oak"))

    # 5. Asymmetric staggered passage (Z heights 1.10 / 0.72 m unchanged)
    boxes.append(_box_from_bounds("f2_asym_south_wall", fx2(6.20), fx2(7.90), fy2(7.45), fy2(7.60), top_z, top_z + 2.20, "mat_wall_white"))
    boxes.append(_box_from_bounds("f2_cantilever_bookshelf", fx2(6.35), fx2(7.75), fy2(7.60), fy2(8.15), top_z + 1.10, top_z + 1.88, "mat_wood_oak"))
    boxes.append(_box_from_bounds("f2_metal_file_cabinet", fx2(6.45), fx2(7.65), fy2(9.25), fy2(9.90), top_z, top_z + 0.72, "mat_metal_gray"))
    boxes.append(_box_from_bounds("f2_water_dispenser", fx2(6.80), fx2(7.18), fy2(4.20), fy2(4.58), top_z, top_z + 1.05, "mat_printer_gray"))
    boxes.append(_box_from_bounds("f2_coffee_table_top", fx2(5.80), fx2(6.48), fy2(5.20), fy2(5.88), top_z + 0.46, top_z + 0.52, "mat_wood_oak"))
    boxes.append(_box_from_bounds("f2_coffee_table_base", fx2(6.02), fx2(6.26), fy2(5.42), fy2(5.66), top_z, top_z + 0.46, "mat_metal_dark"))

    # 6. Stepped heavy-duty metal shelving rack along north bay
    for ui, (ux, uy, uh) in enumerate((
        (4.75, 11.45, 0.78), (5.20, 11.45, 1.42), (5.65, 11.45, 2.15), (6.05, 11.45, 2.15),
        (4.75, 12.30, 0.78), (5.20, 12.30, 1.42), (5.65, 12.30, 2.15), (6.05, 12.30, 2.15),
    )):
        boxes.append(_box_from_bounds(f"f2_rack_post_{ui}", fx2(ux) - 0.03, fx2(ux) + 0.03, fy2(uy) - 0.03, fy2(uy) + 0.03, top_z, top_z + uh, "mat_metal_dark"))
    boxes.append(_box_from_bounds("f2_rack_step_low", fx2(4.75), fx2(5.20), fy2(11.45), fy2(12.30), top_z + 0.70, top_z + 0.75, "mat_metal_blue"))
    boxes.append(_box_from_bounds("f2_rack_step_mid", fx2(5.20), fx2(5.65), fy2(11.45), fy2(12.30), top_z + 1.35, top_z + 1.40, "mat_metal_blue"))
    boxes.append(_box_from_bounds("f2_rack_step_high", fx2(5.65), fx2(6.05), fy2(11.45), fy2(12.30), top_z + 2.08, top_z + 2.13, "mat_metal_blue"))
    boxes.append(_box_from_bounds("f2_rack_box_1", fx2(4.82), fx2(5.16), fy2(11.55), fy2(12.15), top_z + 0.16, top_z + 0.66, "mat_cardboard"))
    boxes.append(_box_from_bounds("f2_rack_box_2", fx2(5.26), fx2(5.60), fy2(11.55), fy2(12.15), top_z + 0.75, top_z + 1.30, "mat_wood_pallet"))
    boxes.append(_box_from_bounds("f2_rack_box_3", fx2(5.70), fx2(6.00), fy2(11.55), fy2(12.15), top_z + 1.42, top_z + 1.96, "mat_cardboard"))

    # 7. Wooden gantry frame (clear width = 1.36 m, clear height = 1.22 m unchanged)
    g_yc = fy2(8.50)
    g_y0 = round(g_yc - 0.5 * gantry_w, 4)
    g_y1 = round(g_yc + 0.5 * gantry_w, 4)
    g_x = fx2(4.20)
    boxes.append(_box_from_bounds("f2_gantry_pier_south", g_x - 0.20, g_x + 0.20, g_y0 - 0.24, g_y0, top_z, top_z + gantry_h + 0.30, "mat_wood_dark"))
    boxes.append(_box_from_bounds("f2_gantry_pier_north", g_x - 0.20, g_x + 0.20, g_y1, g_y1 + 0.24, top_z, top_z + gantry_h + 0.30, "mat_wood_dark"))
    boxes.append(_box_from_bounds("f2_gantry_beam", g_x - 0.24, g_x + 0.24, g_y0 - 0.26, g_y1 + 0.26, top_z + gantry_h, top_z + gantry_h + 0.30, "mat_wood_oak"))
    boxes.append(_box_from_bounds("f2_gantry_flank_south", g_x - 0.10, g_x + 0.10, y_div_n, g_y0 - 0.24, top_z, top_z + 2.20, "mat_wall_white"))
    boxes.append(_box_from_bounds("f2_gantry_flank_north", g_x - 0.10, g_x + 0.10, g_y1 + 0.24, y_2f_n, top_z, top_z + 2.20, "mat_wall_white"))

    # 8. Angled solid exhibition display board
    boxes.append(BoxSpec("f2_exhibition_board", (fx2(2.85), fy2(7.25), top_z + 0.98), (1.30, 0.14, 1.96), "mat_felt_dark", rpy=(0.0, 0.0, 0.48)))

    # 9. Wooden unloading zone at GOAL (2.10, 10.03, 2.40)
    gx2, gy2 = GOAL_POSE[0], GOAL_POSE[1]
    boxes.append(_box_from_bounds("f2_goal_unload_pad", gx2 - 0.95, gx2 + 0.95, gy2 - 0.95, gy2 + 0.95, top_z, top_z + 0.012, "mat_wood_unload", visual_only=True))
    for bi, (bx, by) in enumerate(((gx2 - 1.05, gy2 - 1.05), (gx2 + 1.05, gy2 - 1.05), (gx2 - 1.05, gy2 + 1.05), (gx2 + 1.05, gy2 + 1.05))):
        boxes.append(_box_from_bounds(f"f2_goal_bollard_{bi}", bx - 0.06, bx + 0.06, by - 0.06, by + 0.06, top_z, top_z + 0.32, "mat_wood_dark"))

    # =========================================================================
    # E. EXPLICIT STAIR TREAD BOXES (Flight 1 + Flight 2)
    # =========================================================================
    stair_boxes_f2: List[BoxSpec] = []
    visual_strips: List[BoxSpec] = []
    for fl in flights:
        ax, ay = fl.axis_xy
        yaw = math.atan2(ay, ax)
        for k in range(fl.steps):
            step_top = round(fl.base_z + (k + 1) * fl.rise, 5)
            cx = fl.start_xy[0] + (k + 0.5) * fl.tread * ax
            cy = fl.start_xy[1] + (k + 0.5) * fl.tread * ay
            # Anti-slip dark nosing strip along front edge (visual only in MuJoCo, 6 mm thin)
            edge_x = fl.start_xy[0] + (k * fl.tread + 0.03) * ax
            edge_y = fl.start_xy[1] + (k * fl.tread + 0.03) * ay
            visual_strips.append(BoxSpec(
                name=f"{fl.name}_nos_{k}",
                center=(edge_x, edge_y, step_top + 0.002),
                size=(0.04, fl.width - 0.04, 0.004),
                material="mat_antislip",
                rpy=(0.0, 0.0, yaw),
                visual_only=True,
                category="stair_strip",
            ))
            # Flight 2 steps are emitted as explicit solid boxes in YAML so lidar_sim.py handles base_z=1.20 accurately
            if fl.base_z > 0.0:
                stair_boxes_f2.append(BoxSpec(
                    name=f"{fl.name}_step_{k}",
                    center=(cx, cy, 0.5 * step_top),
                    size=(fl.tread, fl.width, step_top),
                    material="mat_terrazzo",
                    rpy=(0.0, 0.0, yaw),
                    category="stair",
                ))

    bounds = [[-0.5, round(x_land_end + 0.8, 2)], [round(y_1f_s - 0.5, 2), round(y_2f_n + 0.5, 2)]]
    checkpoints = [
        [2.9, 0.0],
        [4.1, 0.0],
        [4.1, 1.53],
        [5.4, 1.53],
        [8.20, 1.41],
        [11.9, 1.36],
        [13.17, 1.36],
        [13.17, 0.0],
        [16.65, 0.0],
        [16.65, 2.71],
        [20.75, 2.71],
        [21.70, 2.71],
        [x_land_start + 1.3, 2.71],
        [x_land_start + 1.3, 5.77],
        [fx2(15.1), 5.77],
        [fx2(10.0), fy2(5.2)],
        [fx2(10.0), fy2(9.0)],
        [fx2(7.0), fy2(8.6)],
        [fx2(4.2), fy2(8.5)],
        [GOAL_POSE[0], GOAL_POSE[1]],
    ]

    return {
        "difficulty": difficulty,
        "bounds": bounds,
        "boxes": boxes,
        "platforms": platforms,
        "flights": flights,
        "stair_boxes_f2": stair_boxes_f2,
        "visual_strips": visual_strips,
        "checkpoints": checkpoints,
        "meta": {
            "rise": rise,
            "steps": steps,
            "tread": tread,
            "mid_z": mid_z,
            "top_z": top_z,
            "x_land_start": x_land_start,
            "x_land_end": x_land_end,
            "s1_bend_w": s1_bend_w,
            "s2_beam_bottom": s2_beam_bottom,
            "s3_pass_w": s3_pass_w,
            "s3_ceil_bottom": s3_ceil_bottom,
            "s4_sbend_w": s4_sbend_w,
            "s5_lintel_bottom": s5_lintel_bottom,
            "door_2f_w": door_2f_w,
            "l_turn_w": l_turn_w,
            "gantry_w": gantry_w,
            "gantry_h": gantry_h,
        },
    }


def _fmt_vec(v) -> str:
    return " ".join(f"{float(x):.5f}" for x in v)


def _quat_from_rpy(roll: float, pitch: float, yaw: float):
    """Exact quaternion (w, x, y, z) matching URDF / go_local_core Rz(yaw)*Ry(pitch)*Rx(roll)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y, z)


def _geom_xml(b: BoxSpec) -> str:
    half = (b.size[0] * 0.5, b.size[1] * 0.5, b.size[2] * 0.5)
    quat_attr = f' quat="{_fmt_vec(_quat_from_rpy(*b.rpy))}"' if any(abs(a) > 1e-7 for a in b.rpy) else ""
    if b.visual_only:
        col_attr = ' contype="0" conaffinity="0" group="2"'
    else:
        col_attr = f' contype="1" conaffinity="1" group="1" friction="{b.friction}"'
    return (
        f'    <geom name="{b.name}" type="box" pos="{_fmt_vec(b.center)}" '
        f'size="{_fmt_vec(half)}"{quat_attr} material="{b.material}"{col_attr} />'
    )


def generate_mujoco_xml(geom: dict, output_xml: Path):
    meta = geom["meta"]
    x_land_mid = 0.5 * (meta["x_land_start"] + meta["x_land_end"])
    all_geoms: List[str] = []

    # 1. Platforms (mid-landing & 2F floor deck)
    for p in geom["platforms"]:
        b = _box_from_bounds(p.name, p.x0, p.x1, p.y0, p.y1, 0.0, p.height, p.material)
        all_geoms.append(_geom_xml(b))

    # 2. Flight 1 stair treads
    for fl in geom["flights"]:
        if fl.base_z > 0.0:
            continue
        ax, ay = fl.axis_xy
        yaw = math.atan2(ay, ax)
        for k in range(fl.steps):
            step_top = round(fl.base_z + (k + 1) * fl.rise, 5)
            cx = fl.start_xy[0] + (k + 0.5) * fl.tread * ax
            cy = fl.start_xy[1] + (k + 0.5) * fl.tread * ay
            all_geoms.append(_geom_xml(BoxSpec(
                name=f"{fl.name}_step_{k}",
                center=(cx, cy, 0.5 * step_top),
                size=(fl.tread, fl.width, step_top),
                material="mat_terrazzo",
                rpy=(0.0, 0.0, yaw),
                friction="1.05 0.005 0.0001",
            )))

    # 3. Flight 2 stair treads
    for b in geom["stair_boxes_f2"]:
        b_copy = BoxSpec(**{**b.__dict__, "friction": "1.05 0.005 0.0001"})
        all_geoms.append(_geom_xml(b_copy))

    # 4. Anti-slip tread visual strips
    for b in geom["visual_strips"]:
        all_geoms.append(_geom_xml(b))

    # 5. All building walls, railings, 1F/Stair/2F obstacles
    for b in geom["boxes"]:
        all_geoms.append(_geom_xml(b))

    # Keyframe aligned with robot start (1.20, 0.0, 0.438) + safe carry arm
    arm_str = " ".join(f"{q:.8f}" for q in START_ARM)
    qpos_start = (
        f"{START_POSE[0]:.2f} {START_POSE[1]:.2f} 0.438 1 0 0 0  "
        f"0 0.67 -1.3 0  0 0.67 -1.3 0  0 0.67 -1.3 0  0 0.67 -1.3 0  "
        f"{arm_str}"
    )
    ctrl_start = f"0 0 0 0  0 0 0 0  0 0 0 0  0 0 0 0  {arm_str}"

    cam_overview_pos = (14.0, -17.5, 26.0)
    cam_overview_axes = _camera_xyaxes(cam_overview_pos, (14.0, 5.0, 1.2))
    cam_stair_pos = (20.5, -3.5, 9.5)
    cam_stair_axes = _camera_xyaxes(cam_stair_pos, (x_land_mid - 0.6, 4.2, 1.4))
    cam_2f_pos = (23.5, 21.0, 13.0)
    cam_2f_axes = _camera_xyaxes(cam_2f_pos, (11.0, 9.8, 2.8))

    xml = f"""<mujoco model="task1_two_story_uturn_{geom['difficulty']}">
  <compiler angle="radian" meshdir="../robots" autolimits="true" />
  <include file="../robots/go2w_piper_rod.xml" />

  <statistic center="10.0 4.2 1.8" extent="18.0" />

  <visual>
    <quality shadowsize="4096" offsamples="4" />
    <headlight diffuse="0.24 0.24 0.25" ambient="0.22 0.22 0.24" specular="0.08 0.08 0.08" />
    <rgba haze="0.82 0.87 0.92 1" />
    <global azimuth="-125" elevation="-35" offwidth="1600" offheight="1000" />
    <map znear="0.05" zfar="90.0" fogstart="45.0" fogend="90.0" />
  </visual>

  <asset>
    <!-- Soft bright architectural daylight skybox (100% opaque scene, zero glass) -->
    <texture type="skybox" builtin="gradient" rgb1="0.84 0.90 0.96" rgb2="0.45 0.54 0.64"
             width="512" height="3072" />

    <!-- 1F light gray ceramic tile -->
    <texture name="tex_tile_1f" type="2d" builtin="checker" mark="edge"
             rgb1="0.82 0.83 0.84" rgb2="0.77 0.78 0.80" markrgb="0.65 0.66 0.68"
             width="256" height="256" />
    <material name="mat_tile_1f" texture="tex_tile_1f" texuniform="true" texrepeat="1.25 1.25"
              specular="0.18" shininess="0.25" reflectance="0.06" />

    <!-- Stairwell gray-white terrazzo -->
    <texture name="tex_terrazzo" type="2d" builtin="flat" mark="random"
             rgb1="0.78 0.79 0.78" markrgb="0.55 0.56 0.58" random="0.08"
             width="256" height="256" />
    <material name="mat_terrazzo" texture="tex_terrazzo" texuniform="true" texrepeat="2 2"
              specular="0.12" shininess="0.18" reflectance="0.03" />

    <!-- 2F light oak wood flooring -->
    <texture name="tex_wood_floor_2f" type="2d" builtin="gradient" mark="edge"
             rgb1="0.82 0.69 0.51" rgb2="0.76 0.62 0.44" markrgb="0.62 0.49 0.33"
             width="256" height="256" />
    <material name="mat_wood_floor_2f" texture="tex_wood_floor_2f" texuniform="true" texrepeat="1.5 4.0"
              specular="0.15" shininess="0.22" reflectance="0.05" />

    <!-- Yellow-black construction hazard barrier -->
    <texture name="tex_hazard" type="2d" builtin="checker"
             rgb1="0.93 0.74 0.08" rgb2="0.14 0.14 0.15"
             width="128" height="128" />
    <material name="mat_hazard_stripe" texture="tex_hazard" texuniform="true" texrepeat="3 1"
              specular="0.15" shininess="0.20" />

    <!-- Architectural solid opaque materials (alpha = 1.0 everywhere) -->
    <material name="mat_wall_white"     rgba="0.93 0.93 0.91 1" specular="0.06" shininess="0.10" />
    <material name="mat_concrete"       rgba="0.66 0.67 0.68 1" specular="0.08" shininess="0.12" />
    <material name="mat_red_door"       rgba="0.72 0.14 0.12 1" specular="0.28" shininess="0.40" />
    <material name="mat_red_pipe"       rgba="0.80 0.12 0.10 1" specular="0.35" shininess="0.50" />
    <material name="mat_stainless"      rgba="0.78 0.81 0.84 1" specular="0.65" shininess="0.80" reflectance="0.10" />
    <material name="mat_stainless_dark" rgba="0.38 0.40 0.44 1" specular="0.50" shininess="0.65" />
    <material name="mat_galvanized"     rgba="0.68 0.71 0.74 1" specular="0.45" shininess="0.55" />
    <material name="mat_metal_dark"     rgba="0.24 0.26 0.29 1" specular="0.40" shininess="0.55" />
    <material name="mat_metal_gray"     rgba="0.46 0.50 0.54 1" specular="0.35" shininess="0.45" />
    <material name="mat_metal_blue"     rgba="0.18 0.36 0.58 1" specular="0.35" shininess="0.45" />
    <material name="mat_wood_oak"       rgba="0.68 0.49 0.30 1" specular="0.12" shininess="0.18" />
    <material name="mat_wood_dark"      rgba="0.44 0.29 0.17 1" specular="0.12" shininess="0.18" />
    <material name="mat_wood_pallet"    rgba="0.75 0.60 0.39 1" specular="0.08" shininess="0.12" />
    <material name="mat_wood_unload"    rgba="0.58 0.41 0.22 1" specular="0.10" shininess="0.15" />
    <material name="mat_cardboard"      rgba="0.70 0.56 0.38 1" specular="0.05" shininess="0.08" />
    <material name="mat_felt_dark"      rgba="0.28 0.30 0.33 1" specular="0.04" shininess="0.06" />
    <material name="mat_antislip"       rgba="0.20 0.21 0.23 1" specular="0.05" shininess="0.08" />
    <material name="mat_rubber_ramp"    rgba="0.18 0.18 0.19 1" specular="0.06" shininess="0.10" />
    <material name="mat_safety_yellow"  rgba="0.94 0.76 0.10 1" specular="0.20" shininess="0.25" />
    <material name="mat_tv_body"        rgba="0.12 0.13 0.15 1" specular="0.30" shininess="0.45" />
    <material name="mat_tv_screen"      rgba="0.22 0.38 0.56 1" specular="0.40" shininess="0.60" />
    <material name="mat_whiteboard"     rgba="0.96 0.97 0.98 1" specular="0.25" shininess="0.40" />
    <material name="mat_terracotta"     rgba="0.68 0.34 0.21 1" specular="0.10" shininess="0.15" />
    <material name="mat_foliage"        rgba="0.20 0.46 0.22 1" specular="0.06" shininess="0.10" />
    <material name="mat_lightbox"       rgba="0.97 0.94 0.82 1" emission="0.35" specular="0.15" shininess="0.20" />
    <material name="mat_printer_gray"   rgba="0.82 0.83 0.85 1" specular="0.20" shininess="0.30" />
  </asset>

  <worldbody>
    <!-- Soft overhead directional key light + balanced indoor ceiling fill lights -->
    <light name="sun_key"   pos="8.0 3.0 24.0" dir="0.14 0.10 -1.0" directional="true"
           diffuse="0.46 0.45 0.43" specular="0.12 0.12 0.12" castshadow="true" />
    <light name="light_1f_w" pos="4.0 0.0 5.5"  dir="0 0 -1" directional="false"
           diffuse="0.20 0.20 0.19" specular="0.04 0.04 0.04" attenuation="0.02 0.02 0.004" castshadow="false" />
    <light name="light_1f_e" pos="12.5 0.5 5.5" dir="0 0 -1" directional="false"
           diffuse="0.20 0.20 0.19" specular="0.04 0.04 0.04" attenuation="0.02 0.02 0.004" castshadow="false" />
    <light name="light_stair" pos="{x_land_mid:.2f} 3.6 8.0" dir="0 0 -1" directional="false"
           diffuse="0.24 0.23 0.22" specular="0.05 0.05 0.05" attenuation="0.02 0.02 0.004" castshadow="false" />
    <light name="light_2f_e" pos="12.0 8.5 8.0" dir="0 0 -1" directional="false"
           diffuse="0.22 0.21 0.20" specular="0.04 0.04 0.04" attenuation="0.02 0.02 0.004" castshadow="false" />
    <light name="light_2f_w" pos="4.0 8.5 8.0"  dir="0 0 -1" directional="false"
           diffuse="0.22 0.21 0.20" specular="0.04 0.04 0.04" attenuation="0.02 0.02 0.004" castshadow="false" />

    <!-- Named preview cameras for automated EGL verification -->
    <camera name="cam_overview"  pos="{_fmt_vec(cam_overview_pos)}" xyaxes="{cam_overview_axes}" fovy="52" />
    <camera name="cam_stairwell" pos="{_fmt_vec(cam_stair_pos)}"    xyaxes="{cam_stair_axes}"    fovy="48" />
    <camera name="cam_2f_office" pos="{_fmt_vec(cam_2f_pos)}"       xyaxes="{cam_2f_axes}"       fovy="52" />

    <!-- 1F ground plane (z = 0.0 m) -->
    <geom name="floor_1f_plane" type="plane" pos="14.0 5.0 0.0" size="40.0 40.0 0.05"
          material="mat_tile_1f" friction="0.95 0.005 0.0001" condim="3" group="1" />

{chr(10).join(all_geoms)}
  </worldbody>

  <keyframe>
    <key name="task1_start" qpos="{qpos_start}" ctrl="{ctrl_start}" />
  </keyframe>
</mujoco>
"""
    output_xml.parent.mkdir(parents=True, exist_ok=True)
    output_xml.write_text(xml, encoding="utf-8")


def _yaml_box_entry(b: BoxSpec) -> dict:
    entry = {
        "name": b.name,
        "center": [round(float(x), 5) for x in b.center],
        "size": [round(float(x), 5) for x in b.size],
    }
    if any(abs(a) > 1e-7 for a in b.rpy):
        entry["rpy"] = [round(float(a), 6) for a in b.rpy]
    return entry


def generate_scenario_yamls(scenario_dir: Path):
    scenario_dir.mkdir(parents=True, exist_ok=True)
    variants_geom = {d: build_variant_geometry(d) for d in ("easy", "normal", "hard")}
    normal = variants_geom["normal"]

    scene_doc = {
        "schema_version": 4,
        "task_id": "task1_two_story_uturn",
        "scene": {
            "name": "two_story_uturn",
            "bounds": normal["bounds"],
            "start": START_POSE,
            "goal": GOAL_POSE,
            "payload": "long_rod_1500",
            "start_arm": START_ARM,
            "goal_arm": START_ARM,
            "checkpoints": normal["checkpoints"],
            "note": (
                "Large-area, 100% opaque, XY zero-overlap true two-story U-turn transport "
                "benchmark (1F 16x8m -> U-turn stairs 0/1.2/2.4m -> 2F 16x8.5m), single-source "
                "synced with MuJoCo task1_two_story_uturn.xml."
            ),
        },
    }

    diff_variants = {}
    for diff, g in variants_geom.items():
        # Include all non-visual boxes + Flight 2 solid stair boxes directly in boxes list
        # (Flight 1 uses terrain.stairs, platforms use terrain.platforms -> 100% mid360_sim.py parity)
        yaml_boxes = [_yaml_box_entry(b) for b in g["boxes"] if not b.visual_only]
        yaml_boxes.extend(_yaml_box_entry(b) for b in g["stair_boxes_f2"])

        platforms_yaml = [
            {
                "region": [[round(p.x0, 5), round(p.x1, 5)], [round(p.y0, 5), round(p.y1, 5)]],
                "height": round(p.height, 5),
            }
            for p in g["platforms"]
        ]
        stairs_yaml = []
        for fl in g["flights"]:
            if fl.base_z > 0.0:
                continue  # Flight 2 already emitted as exact solid boxes from z=0..step_top
            stairs_yaml.append({
                "name": fl.name,
                "start": [round(fl.start_xy[0], 5), round(fl.start_xy[1], 5)],
                "axis": [round(fl.axis_xy[0], 5), round(fl.axis_xy[1], 5)],
                "width": round(fl.width, 5),
                "steps": int(fl.steps),
                "tread": round(fl.tread, 5),
                "rise": round(fl.rise, 5),
                "direction": "up",
                "top_z": round(fl.steps * fl.rise, 5),
            })

        diff_variants[diff] = {
            "bounds": g["bounds"],
            "checkpoints": g["checkpoints"],
            "boxes": yaml_boxes,
            "terrain": {
                "type": "multi_level",
                "base_z": 0.0,
                "platforms": platforms_yaml,
                "stairs": stairs_yaml,
            },
            "task1_limits": g["meta"],
        }

    diff_doc = {
        "schema_version": 4,
        "task_id": "task1_two_story_uturn",
        "variants": diff_variants,
    }

    (scenario_dir / "scene.yaml").write_text(
        yaml.safe_dump(scene_doc, sort_keys=False), encoding="utf-8"
    )
    (scenario_dir / "difficulties.yaml").write_text(
        yaml.safe_dump(diff_doc, sort_keys=False), encoding="utf-8"
    )
    return variants_geom


def main():
    script_dir = Path(__file__).resolve().parent
    sim_assets_root = script_dir.parents[1]
    scenario_dir = sim_assets_root / "scenarios" / "task1_two_story_uturn"

    variants = generate_scenario_yamls(scenario_dir)
    generate_mujoco_xml(variants["normal"], script_dir / "task1_two_story_uturn.xml")
    generate_mujoco_xml(variants["easy"], script_dir / "task1_two_story_uturn_easy.xml")

    for diff in ("normal", "easy"):
        g = variants[diff]
        n_solid = sum(1 for b in g["boxes"] if not b.visual_only) + len(g["stair_boxes_f2"]) + g["meta"]["steps"] + len(g["platforms"])
        print(f"[build_task1_scene] Generated {diff}: {n_solid} solid box primitives, "
              f"rise={g['meta']['rise']}m, steps/flight={g['meta']['steps']}, "
              f"mid_z={g['meta']['mid_z']}m, top_z={g['meta']['top_z']}m")


if __name__ == "__main__":
    main()
