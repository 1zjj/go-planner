#!/usr/bin/env python3
"""Read recorded Stage 3 evidence and copied models; never connect to ROS.

Produces a NEW compact JSON with independent OBB intersection/distance
witnesses. Truth is evaluation-only. No source artifact or model is modified.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import linprog, lsq_linear
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/go_planner_sim_assets/src"),
               str(ROOT / "src/third_party/go_local_description/src")]
from go_local_core.robot import Robot
from go_local_core.geometry import box, moved, pose, rot, sat_gap, box_sdf
from go_local_core.payloads import payload_load
from go_local_description.paths import PLANNING_URDF, PAYLOADS
from go_local_sim.scenes import build_scene


def digest(path):
    path = Path(path).resolve()
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def make_payload(robot, payload, sample):
    if sample.get("joints_stamp") is None or abs(sample["stamp"]-sample["joints_stamp"]) > .10:
        raise ValueError("Recorded pose/joint pair is not synchronized within 100 ms")
    body = pose(sample["xyz"], Rotation.from_quat(sample["quaternion"]).as_euler("xyz"))
    frames = {robot.root_link: body @ np.linalg.inv(robot.root_to_body)}
    stack = [robot.root_link]
    while stack:
        parent = stack.pop()
        for joint in robot.children.get(parent, []):
            frames[joint.child] = frames[parent] @ joint.T
            if joint.kind != "fixed":
                frames[joint.child] = frames[joint.child] @ rot(joint.axis, sample["joints"][joint.name])
            stack.append(joint.child)
    transform = frames["piper_link6"] @ payload.mount
    return moved(payload.parts[0], transform), transform


def box_record(value):
    return {"name": value.name, "center": value.center.tolist(), "rotation": value.R.tolist(),
            "size": (2*value.half).tolist()}


def independent_witness(first, second):
    # Full separating-axis test; unlike a mesh's enclosing box, these two
    # objects ARE the canonical payload and injected box geometry themselves.
    axes = np.concatenate((first.R.T, second.R.T,
        np.cross(first.R.T[:,None,:],second.R.T[None,:,:]).reshape(-1,3)))
    norms = np.linalg.norm(axes,axis=1)
    axes = axes[norms>1e-9]/norms[norms>1e-9,None]
    gaps = (np.abs(axes@(second.center-first.center))-
            np.abs(axes@first.R)@first.half-np.abs(axes@second.R)@second.half)
    # Independent half-space feasibility: maximize an interior margin r with
    # n*x+r <= b for all twelve faces. Positive r proves a common interior.
    matrix = np.concatenate((first.R.T,-first.R.T,second.R.T,-second.R.T))
    bounds = np.concatenate((first.half+first.R.T@first.center,
        first.half-first.R.T@first.center,second.half+second.R.T@second.center,
        second.half-second.R.T@second.center))
    lp = linprog([0.,0.,0.,-1.], A_ub=np.column_stack((matrix,np.ones(12))),
        b_ub=bounds,bounds=[(None,None)]*4,method="interior-point",options={"tol":1e-10})
    # Convex bounded least-squares for Euclidean separation, independent of
    # the projected SAT gap (which generally is only a distance lower bound).
    half = np.r_[first.half,second.half]
    distance = lsq_linear(np.column_stack((first.R,-second.R)),second.center-first.center,
        bounds=(-half,half),tol=1e-13,max_iter=1000)
    point_a = first.center+first.R@distance.x[:3]
    point_b = second.center+second.R@distance.x[3:]
    return {"sat": {"tested_axes": len(axes), "axis_gap_m": gaps.tolist(),
            "axes": axes.tolist(), "maximum_projected_gap_m": float(max(gaps)),
            "canonical_sat_gap_m": sat_gap(first,second),
            "boxes_intersect": bool(max(gaps)<=0),
            "negative_gap_is_not_euclidean_penetration_depth": True},
        "halfspace_intersection_lp": {"success": bool(lp.success),"status": int(lp.status),
            "message": str(lp.message),"common_point": lp.x[:3].tolist() if lp.success else None,
            "maximum_common_inner_margin_m": float(lp.x[3]) if lp.success else None,
            "point_payload_signed_distance_m": box_sdf(lp.x[:3],first) if lp.success else None,
            "point_obstacle_signed_distance_m": box_sdf(lp.x[:3],second) if lp.success else None},
        "convex_box_distance": {"success": bool(distance.success),"status": int(distance.status),
            "optimality": float(distance.optimality),"distance_m": float(np.linalg.norm(point_a-point_b)),
            "payload_point": point_a.tolist(),"obstacle_point": point_b.tolist(),
            "method": "bounded convex least-squares in the two boxes' local coordinates"}}


def review(path):
    data = json.loads(Path(path).read_text())
    arguments = data["arguments"]
    robot = Robot()
    scene = build_scene("15",arguments.get("difficulty","easy"),arguments.get("seed",0))
    payload = payload_load(scene.payload)
    if len(payload.parts)!=1:
        raise ValueError("This review intentionally requires the canonical single-box payload")
    collision = data["collision_evaluation"]
    overlaps = collision.get("conservative_overlap_samples",[])
    target_times = {"minimum_recorded_separation": collision["nearest_pair"]["t"]}
    summary = data["summary"]
    first_response = summary.get("first_obstacle_force_replan_t")
    low_delay = summary.get("first_brake_to_low_speed_s")
    stop_t = first_response+low_delay if first_response is not None and low_delay is not None else None
    if stop_t is not None:target_times["first_measured_sustained_stop"] = stop_t
    if overlaps:target_times["first_recorded_overlap"] = overlaps[0]["t"]
    witnesses = {}
    for label,timestamp in target_times.items():
        sample = min(data["truth_evaluation_only"],key=lambda item:abs(item["t"]-timestamp))
        applicable = [item for item in data["sensor_only_injections"] if item["t"]<=sample["t"]]
        if not applicable or applicable[-1]["action"]!=0:
            raise ValueError("No recorded active injected obstacle at target sample")
        injected = applicable[-1]
        body,transform = make_payload(robot,payload,sample)
        obstacle = box("sensor_test_obstacle",injected["center"],injected["size"])
        witnesses[label] = {"sample_t":sample["t"],"sample_ros_stamp":sample["stamp"],
            "joint_sync_difference_s":sample["stamp"]-sample["joints_stamp"],
            "sample_base_xyz":sample["xyz"],"sample_base_quaternion":sample["quaternion"],
            "sample_joints":sample["joints"],"payload_transform":transform.tolist(),
            "payload":box_record(body),"injected_box":box_record(obstacle),
            "injection_record_t":injected["t"],
            "injection_record_age_s":sample["t"]-injected["t"],
            **independent_witness(body,obstacle)}
    result = {"source":digest(path),"canonical_payload_name":scene.payload,
        "payload_part_count":len(payload.parts),"payload_local_size":(2*payload.parts[0].half).tolist(),
        "payload_mount_to_piper_link6":payload.mount.tolist(),"witnesses":witnesses,
        "first_raw_response_t":first_response,"first_measured_sustained_stop_t":stop_t,
        "recorded_overlap_samples":len(overlaps),"first_overlap_t":overlaps[0]["t"] if overlaps else None,
        "last_overlap_t":overlaps[-1]["t"] if overlaps else None,
        "original_run_passed":data["stage3_run_passed"],"arrival":data["arrived"]}
    if overlaps and stop_t is not None:
        points = [item for item in data["truth_evaluation_only"] if stop_t<=item["t"]<=overlaps[-1]["t"]]
        commands = [item for item in data["commands"] if stop_t<=item["t"]<=overlaps[-1]["t"]]
        result["after_stop_until_last_overlap"] = {
            "first_overlap_delay_s":overlaps[0]["t"]-stop_t,
            "base_axis_position_ranges_m":np.ptp([p["xyz"] for p in points],axis=0).tolist(),
            "arm_joint_ranges_rad":[max(p["joints"]["piper_joint%d"%i] for p in points)-
                min(p["joints"]["piper_joint%d"%i] for p in points) for i in range(1,7)],
            "maximum_command_planar_speed_m_s":max(math.hypot(p["vx"],p["vy"]) for p in commands),
            "maximum_command_yaw_speed_rad_s":max(abs(p["wz"]) for p in commands)}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts",nargs="+")
    parser.add_argument("--output",required=True)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    if output.exists():parser.error("Output must be new; refusing to overwrite existing evidence")
    # Model code and data must be from the copied workspace, not the original.
    for path in (PLANNING_URDF,PAYLOADS):Path(path).resolve().relative_to(ROOT)
    result = {"schema":"stage3_independent_box_geometry_review_v1",
        "policy":"Offline recorded evaluation only; no ROS connection or planner inputs.",
        "model_sources":[digest(PLANNING_URDF),digest(PAYLOADS),
            digest(ROOT/"src/go_planner_sim_assets/src/go_local_core/geometry.py")],
        "reviews":[review(path) for path in args.artifacts],
        "limitations":["Recorded sample instants, not a continuous-time collision proof.",
            "No physics contact sensor. Intersections refer to canonical simulated geometry.",
            "Injected pose uses the last recorded marker; its age is retained per witness.",
            "SAT negative values are not Euclidean penetration depths."]}
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps({"output":str(output),"reviews":len(result["reviews"])}))


if __name__=="__main__":main()
