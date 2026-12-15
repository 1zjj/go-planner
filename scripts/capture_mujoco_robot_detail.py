#!/home/roy/anaconda3/envs/loco/bin/python
"""Render close-up reference views of the Go2W + Piper + long-rod model."""

import argparse
from pathlib import Path

import mujoco
from PIL import Image


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--xml", required=True)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    model = mujoco.MjModel.from_xml_path(args.xml)
    data = mujoco.MjData(model)
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "task1_start")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)

    model.vis.global_.offwidth = 1800
    model.vis.global_.offheight = 1400
    renderer = mujoco.Renderer(model, height=1400, width=1800)

    option = mujoco.MjvOption()
    option.geomgroup[:] = 0
    option.geomgroup[1] = 1  # environment and floor
    option.geomgroup[2] = 1  # robot visual meshes and rod

    views = {
        "front_three_quarter": (145.0, -16.0, 2.65, (1.0, 0.0, 0.72)),
        "side_arm_detail": (92.0, -12.0, 2.45, (1.0, 0.0, 0.78)),
        "rear_three_quarter": (35.0, -17.0, 2.70, (1.0, 0.0, 0.72)),
    }
    for name, (azimuth, elevation, distance, lookat) in views.items():
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        camera.azimuth = azimuth
        camera.elevation = elevation
        camera.distance = distance
        camera.lookat[:] = lookat
        renderer.update_scene(data, camera=camera, scene_option=option)
        image = renderer.render()
        Image.fromarray(image).save(output_dir / f"{name}.png")

    isolated_option = mujoco.MjvOption()
    isolated_option.geomgroup[:] = 0
    isolated_option.geomgroup[2] = 1
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.azimuth = 142.0
    camera.elevation = -13.0
    camera.distance = 2.65
    camera.lookat[:] = (1.0, 0.0, 0.66)
    renderer.update_scene(data, camera=camera, scene_option=isolated_option)
    Image.fromarray(renderer.render()).save(output_dir / "isolated_robot_detail.png")

    renderer.close()


if __name__ == "__main__":
    main()
