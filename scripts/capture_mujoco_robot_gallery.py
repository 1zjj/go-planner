"""Render the project robot in a temporary studio using MuJoCo's native renderer."""

import argparse
import itertools
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
from OpenGL import GL
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "src/go_planner_sim_assets/mujoco"
POSES = ["start", "MidHeightCentered", "HomotopicLowLong", "MidHeightSideLeft",
         "MidHeightSideRight", "HomotopicVert", "VertPos"]


def get_poses():
    scene = ET.parse(ASSETS / "scenes/task1_two_story_uturn.xml")
    start = np.fromstring(scene.find(".//key[@name='task1_start']").get("qpos"), sep=" ")
    start[:2] = 0
    source = (ROOT / "src/go_planner_common/include/go_planner_common/robot_kinematics.cuh").read_text()
    source += (ROOT / "src/go_planner_runtime/src/unverified_candidate_node.cpp").read_text()
    result = [start]
    for label in POSES[1:]:
        values = re.search(r"k" + label + r"Arm(?:\[6\]\s*=\s*)?\{+([^}]+)", source)[1]
        pose = start.copy()
        pose[-6:] = np.fromstring(values, sep=",")
        result.append(pose)
    return result


def studio(w, h):
    xml = ET.parse(ASSETS / "robots/go2w_piper_rod.xml").getroot()
    xml.find("compiler").set("meshdir", str(ASSETS / "robots"))
    xml.append(ET.fromstring(f"""
        <visual>
          <global offwidth="{w}" offheight="{h}" fovy="13"/>
          <quality shadowsize="2048" offsamples="4" numslices="72"/>
          <headlight ambient=".36 .375 .40" diffuse=".27 .27 .27" specular=".08 .08 .08"/>
          <map znear=".045" zfar="60" shadowclip="1.1" shadowscale="1"/>
        </visual>"""))
    world = xml.find("worldbody")
    world.extend(ET.fromstring("""
      <items>
        <geom name="ground" type="plane" size="0 0 .1" group="1" rgba=".83 .84 .86 1"/>
        <light directional="true" pos="0 0 2" dir="-.45 .4 -1"
           diffuse=".58 .56 .525" specular=".33 .32 .30"/>
        <light directional="true" pos="0 0 2" dir=".6 -.7 -.28" castshadow="false"
           diffuse=".34 .37 .44" specular=".47 .50 .55"/>
      </items>"""))
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))


def vertices(m, d):
    corners = np.array(list(itertools.product((-1, 1), repeat=3)))
    for i in np.flatnonzero(m.geom_group == 2):
        mid = m.geom_dataid[i]
        if mid >= 0:
            a = m.mesh_vertadr[mid]
            v = m.mesh_vert[a:a+m.mesh_vertnum[mid]]
        else:
            s = m.geom_size[i]
            v = corners * (s if s[2] else s[[0, 0, 1]])
        yield v @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]


def camera(m, points, az, el, aspect, target=None, span=None):
    cam = mj.MjvCamera()
    cam.azimuth, cam.elevation = az, el
    a, e = np.deg2rad([az, el])
    fwd = np.array([np.cos(a)*np.cos(e), np.sin(a)*np.cos(e), np.sin(e)])
    right = np.array([np.sin(a), -np.cos(a), 0])
    axes = np.array([right, np.cross(right, fwd), fwd])
    factor = np.tan(np.deg2rad(m.vis.global_.fovy / 2))
    if target is not None:
        cam.lookat[:] = target
        cam.distance = span / (2*factor)
        return cam
    p = points @ axes.T
    center = .5*(p.min(0)+p.max(0))
    for _ in range(4):
        offset = p-center
        distance = (np.max(np.abs(offset[:, :2]) / [aspect, 1], axis=1)
                    * 1.145 / factor - offset[:, 2]).max()
        xy = offset[:, :2] / (offset[:, 2:]+distance)
        center[:2] += .5*(xy.max(0)+xy.min(0))*distance
    cam.lookat[:] = center @ axes
    cam.distance = distance
    return cam


def render(renderer, m, d, opt, poses, spec, w, h, samples=12, transparent=False):
    name, pose, az, el, dark, detail = spec
    d.qpos[:] = poses[pose]
    mj.mj_forward(m, d)
    points = np.concatenate(list(vertices(m, d)))
    z = points[:, 2].min()
    d.qpos[2] -= z
    points[:, 2] -= z
    mj.mj_forward(m, d)
    m.geom("ground").rgba[:3] = [.135, .185, .255] if dark else [.926, .933, .944]
    cam = camera(m, points, az, el, w / h, *detail)
    # Integrate directional lights over a disk to get soft contact shadows.
    opt.geomgroup[1] = int(not transparent)
    summed = np.zeros((h, w, 3), dtype=np.uint16)
    for j in range(samples):
        r = .85 * np.sqrt((j+.5) / samples)
        angle = j * 2.39996323
        ray = np.array([-.33+r*np.cos(angle), .30+r*np.sin(angle), -1.])
        d.light_xdir[0] = ray/np.linalg.norm(ray)
        renderer.update_scene(d, camera=cam, scene_option=opt)
        summed += renderer.render()
    rgb = ((summed+samples//2)//samples).astype(np.uint8)
    if not transparent:
        return Image.fromarray(rgb)
    # Read native multisample coverage from MuJoCo's resolved framebuffer.
    previous = GL.glGetIntegerv(GL.GL_READ_FRAMEBUFFER_BINDING)
    GL.glBindFramebuffer(GL.GL_READ_FRAMEBUFFER, renderer._mjr_context.offFBO_r)
    raw = GL.glReadPixels(0, 0, w, h, GL.GL_RGBA, GL.GL_UNSIGNED_BYTE)
    GL.glBindFramebuffer(GL.GL_READ_FRAMEBUFFER, int(previous))
    alpha = np.frombuffer(raw, np.uint8).reshape(h, w, 4)[::-1,:,3]
    edge = (alpha != 0) & (alpha != 255)
    rgb[edge] = np.minimum(255, rgb[edge].astype(float)*255/alpha[edge,None])
    return Image.fromarray(np.dstack((rgb, alpha)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", action="store_true")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/mujoco_robot_gallery")
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    poses = get_poses()
    views = [
        ("front", 0, 107, -14, False, ()),
        ("low", 2, 239, -27, False, ()),
        ("mid", 1, 116, -19, False, ()),
        ("vertical", 6, 107, -18, False, ()),
        ("overhead", 0, 72, -51, False, ()),
        ("offset", 4, 235, -22, True, ()),
        ("tilt", 5, 254, -25, False, ()),
        ("compact", 2, 256, -12, True, ()),
        ("chassis", 1, 123, -21, False, ((0,0,.285), .80)),
        ("arm", 0, 105, -10, True, ((.36,0,.735), .555)),
        ("clamp", 2, 125, -32, False, ((.21,-.13,.78), .235)),
        ("lidar", 1, 142, -23, False, ((.202,0,.442), .372)),
    ]
    w, h, cols = 384, 320, 4
    scale = 1 if args.test else 5
    m = studio(w*scale, h*scale)
    d, opt = mj.MjData(m), mj.MjvOption()
    opt.geomgroup[:] = [0, 1, 1, 0, 0, 0]
    opt.sitegroup[:] = 0
    sheet = Image.new("RGB", ((w+6)*cols, (h+6)*((len(views)+cols-1)//cols)), "white")
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.truetype("DejaVuSans-Bold.ttf", 17)
    with mj.Renderer(m, height=h*scale, width=w*scale) as renderer:
        for i, spec in enumerate(views):
            params = (renderer, m, d, opt, poses, spec, w*scale, h*scale)
            frame = render(*params, samples=8 if args.test else 128)
            x, y = (i % cols)*(w+6), (i // cols)*(h+6)
            sheet.paste(frame.resize((w,h), Image.Resampling.LANCZOS), (x,y))
            draw.text((x+10,y+8), f"{i+1:02d}", font=font, fill="#34495E", stroke_width=2, stroke_fill="white")
            if not args.test:
                stem = f"{i+1:02d}_{spec[0]}"
                frame.save(out / (stem + ".png"))
                clear = render(*params, samples=24, transparent=True)
                clear.save(out / (stem + "_alpha.png"))
                print(stem, flush=True)
    sheet.save(out / "overview.png")


if __name__ == "__main__":
    main()
