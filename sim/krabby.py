"""Krabby: a crab-inspired hexapod walking a subsea pipeline in MuJoCo.

An illustrative model built from the CAD views in the pitch deck, not the original CAD.
The walk is physics-simulated (contacts, friction, position servos); the water look
is added after rendering. Gravity is reduced to stand in for buoyancy.

    pip install mujoco numpy pillow
    python sim/krabby.py            # writes media/krabby.png and media/krabby.gif
"""
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageFilter

OUT = Path(__file__).resolve().parent.parent / "media"
TMP = Path(tempfile.mkdtemp())
RNG = np.random.default_rng(7)

PIPE_R = 0.46
FOOT_R = 0.024
HIP_X, HIP_Y = (0.19, 0.0, -0.19), 0.15
FOOT_Y = 0.28
L0, L1, L2 = 0.055, 0.17, 0.30
FOOT_Z = np.sqrt((PIPE_R + FOOT_R) ** 2 - FOOT_Y ** 2)
HIP_Z = FOOT_Z + 0.33
STRIDE, LIFT, PERIOD, DUTY = 0.13, 0.075, 1.1, 0.6
LEGS = [(f"{'L' if s > 0 else 'R'}{i}", x, s, (i + (s < 0)) % 2)
        for s in (1, -1) for i, x in enumerate(HIP_X)]


# ---------------------------------------------------------------- assets
def noise(n, octaves=6):
    out = np.zeros((n, n))
    for o in range(octaves):
        k = 4 * 2 ** o
        layer = Image.fromarray((RNG.random((k, k)) * 255).astype(np.uint8))
        out += np.asarray(layer.resize((n, n), Image.BICUBIC), float) / 255 / 2 ** o
    return (out - out.min()) / np.ptp(out)


def save_texture(name, base, other, mask, grain=0.25):
    n = mask.shape[0]
    rgb = np.array(base) * (1 - mask[..., None]) + np.array(other) * mask[..., None]
    rgb *= (1 - grain / 2 + grain * noise(n, 8))[..., None]
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(TMP / f"{name}.png")


def pipe_mesh(length=14.0, seg=96, rings=2):
    """Cylinder along x with texture coordinates."""
    lines = []
    for i in range(rings):
        x = -length / 2 + length * i / (rings - 1)
        for j in range(seg + 1):
            a = 2 * np.pi * j / seg
            lines.append(f"v {x} {PIPE_R * np.sin(a)} {PIPE_R * np.cos(a)}")
    for i in range(rings):
        for j in range(seg + 1):
            lines.append(f"vt {i * length / 2.0} {j / seg}")
    for j in range(seg + 1):
        a = 2 * np.pi * j / seg
        lines.append(f"vn 0 {np.sin(a)} {np.cos(a)}")
    for j in range(seg):
        a, b = j + 1, j + 2
        c, d = a + seg + 1, b + seg + 1
        lines.append(f"f {a}/{a}/{a} {d}/{d}/{b} {b}/{b}/{b}")
        lines.append(f"f {a}/{a}/{a} {c}/{c}/{a} {d}/{d}/{b}")
    (TMP / "pipe.obj").write_text("\n".join(lines))


def prism(name, outline, z0, z1, bevel=0.012):
    """Convex bevelled slab from a 2D outline."""
    pts = np.array(outline, float)
    c = pts.mean(0)
    verts = []
    for z, inset in ((z0, bevel), (z0 + bevel, 0), (z1 - bevel, 0), (z1, bevel)):
        for p in pts:
            d = p - c
            q = p - d / np.linalg.norm(d) * inset
            verts += [q[0], q[1], z]
    return f'<mesh name="{name}" vertex="{" ".join(f"{v:.4f}" for v in verts)}"/>'


# ---------------------------------------------------------------- model
def leg_xml(name, x, side):
    yaw = 0 if side > 0 else 180
    return f"""
    <body name="{name}_coxa" pos="{x} {side * HIP_Y} 0" euler="0 0 {yaw}">
      <joint name="{name}_yaw" axis="0 0 1" range="-60 60"/>
      <geom class="metal" type="box" pos="0 {L0 / 2} 0" size="0.03 {L0 / 2} 0.028" mass="0.25"/>
      <geom class="vis" material="steel" type="cylinder" size="0.022 0.045"/>
      <body pos="0 {L0} 0">
        <joint name="{name}_hip" axis="1 0 0" range="-100 120"/>
        <geom class="metal" type="capsule" fromto="0 0 0.022 0 {L1} 0.022" size="0.011" mass="0.2"/>
        <geom class="metal" type="capsule" fromto="0 0 -0.022 0 {L1} -0.022" size="0.011" mass="0.2"/>
        <geom class="vis" material="steel" type="cylinder" zaxis="1 0 0" size="0.028 0.034"/>
        <body pos="0 {L1} 0">
          <joint name="{name}_knee" axis="1 0 0" range="-160 10"/>
          <geom class="vis" material="steel" type="cylinder" zaxis="1 0 0" size="0.027 0.038"/>
          <geom class="vis" material="shell" type="mesh" mesh="shin" mass="0"/>
          <geom class="vis" material="shell_dark" type="ellipsoid" pos="0 0.07 0" size="0.02 0.075 0.03"/>
          <geom class="hit" type="capsule" fromto="0 0 0 0 {L2 - 0.03} 0" size="0.016" mass="0.45"/>
          <geom class="vis" material="rubber" type="capsule" fromto="0 {L2 - 0.07} 0 0 {L2} 0" size="0.017"/>
          <geom name="{name}_foot" class="foot" pos="0 {L2} 0" size="{FOOT_R}"/>
        </body>
      </body>
    </body>"""


def claw_xml(side):
    y = side * 0.105
    return f"""
    <body pos="0.29 {y} -0.015" euler="0 8 {side * 17}">
      <geom class="vis" material="steel" type="capsule" fromto="-0.02 0 0 0.09 0 0" size="0.022"/>
      <geom class="vis" material="shell" type="mesh" mesh="claw" pos="0.09 0 0"/>
      <geom class="vis" material="ivory" type="capsule" fromto="0.285 {0.022} 0 0.35 {0.018} 0" size="0.011"/>
      <geom class="vis" material="ivory" type="capsule" fromto="0.35 {0.018} 0 0.372 0.004 0" size="0.009"/>
      <geom class="vis" material="ivory" type="capsule" fromto="0.285 {-0.022} 0 0.35 {-0.018} 0" size="0.011"/>
      <geom class="vis" material="ivory" type="capsule" fromto="0.35 {-0.018} 0 0.372 -0.004 0" size="0.009"/>
    </body>"""


def thruster_xml(y):
    ring = "".join(
        f'<geom class="vis" material="steel" type="capsule" size="0.011" fromto="0 {0.062 * np.cos(a):.4f} '
        f'{0.062 * np.sin(a):.4f} 0 {0.062 * np.cos(a + np.pi / 9):.4f} {0.062 * np.sin(a + np.pi / 9):.4f}"/>'
        for a in np.arange(18) * np.pi / 9)
    spokes = "".join(
        f'<geom class="vis" material="rubber" type="box" size="0.004 0.027 0.012" '
        f'pos="0 {0.03 * np.cos(a):.4f} {0.03 * np.sin(a):.4f}" euler="{np.degrees(a):.1f} 25 0"/>'
        for a in np.arange(5) * 2 * np.pi / 5)
    return f"""
    <body pos="-0.345 {y} 0.075">
      {ring}{spokes}
      <geom class="vis" material="steel" type="ellipsoid" size="0.035 0.017 0.017"/>
      <geom class="vis" material="steel" type="box" pos="0.03 0 -0.072" size="0.035 0.018 0.014"/>
    </body>"""


def scene_xml():
    save_texture("rust", (66, 76, 80), (156, 78, 34), np.clip((0.55 * noise(1024) + 0.45 * noise(1024, 9) - 0.56) * 9, 0, 1), 0.55)
    save_texture("sand", (92, 96, 84), (54, 60, 58), noise(1024), 0.4)
    pipe_mesh()
    body = [(0.27, 0.09), (0.21, 0.165), (0.08, 0.15), (-0.02, 0.175), (-0.17, 0.155), (-0.27, 0.10),
            (-0.27, -0.10), (-0.17, -0.155), (-0.02, -0.175), (0.08, -0.15), (0.21, -0.165), (0.27, -0.09)]
    scale = lambda s: [(x * s, y * s) for x, y in body]
    shin = [(-0.040, 0.01), (-0.044, 0.13), (-0.022, 0.235), (0.020, 0.235), (0.040, 0.12), (0.036, 0.01)]
    claw = [(0.0, -0.03), (0.0, 0.03), (0.07, 0.058), (0.16, 0.05), (0.2, 0.032), (0.2, -0.032),
            (0.16, -0.05), (0.07, -0.058)]
    meshes = "".join([
        prism("lower", scale(0.96), -0.06, -0.025), prism("mid", scale(0.80), -0.03, 0.03),
        prism("top", scale(1.0), 0.028, 0.066),
        prism("deck", [(0.17, 0.095), (-0.17, 0.095), (-0.17, -0.095), (0.17, -0.095)], 0.064, 0.09),
        prism("glass", [(0.145, 0.072), (-0.145, 0.072), (-0.145, -0.072), (0.145, -0.072)], 0.088, 0.128, 0.022),
        prism("claw", claw, -0.038, 0.038, 0.014),
        # shin outline lies in the y-z plane: swap axes
        prism("shin", [(y, z) for z, y in shin], -0.013, 0.013, 0.006).replace('name="shin"', 'name="shin_flat"')])
    v = np.array(meshes.split('name="shin_flat" vertex="')[1].split('"')[0].split(), float).reshape(-1, 3)
    meshes = meshes.split('<mesh name="shin_flat"')[0] + \
        f'<mesh name="shin" vertex="{" ".join(f"{a:.4f}" for p in v[:, [1, 0, 2]] for a in p)}"/>'

    screws = "".join(f'<geom class="vis" material="steel" type="cylinder" size="0.008 0.004" pos="{x} {y} 0.068"/>'
                     for x in (-0.21, -0.07, 0.07, 0.21) for y in (-0.128, 0.128))
    boards = "".join(f'<geom class="vis" material="board" type="box" pos="{x} {y} 0.129" size="{a} {b} 0.002"/>'
                     for x, y, a, b in ((0.06, 0.02, 0.05, 0.03), (-0.06, -0.02, 0.065, 0.02), (-0.08, 0.035, 0.025, 0.015)))
    flanges = ""
    for x in (-2.9, 4.4):
        flanges += "".join(f'<geom class="vis" material="flange" type="cylinder" zaxis="1 0 0" '
                           f'pos="{x + d} 0 0" size="{PIPE_R + 0.055} 0.035"/>' for d in (-0.045, 0.045))
        flanges += "".join(f'<geom class="vis" material="steel" type="cylinder" zaxis="1 0 0" size="0.017 0.11" '
                           f'pos="{x} {(PIPE_R + 0.03) * np.sin(a):.3f} {(PIPE_R + 0.03) * np.cos(a):.3f}"/>'
                           for a in np.arange(16) * np.pi / 8)
    flanges += "".join(f'<geom class="vis" material="weld" type="cylinder" zaxis="1 0 0" pos="{x} 0 0" '
                       f'size="{PIPE_R + 0.004} 0.012"/>' for x in (-1.45, 0.72))
    rocks = ""
    for _ in range(170):
        x, y = RNG.uniform(-6, 6), RNG.uniform(-5, 5)
        if abs(y) < PIPE_R + 0.15:
            continue
        s = RNG.uniform(0.025, 0.11) * np.array([1, RNG.uniform(0.6, 1), RNG.uniform(0.35, 0.7)])
        rocks += (f'<geom class="vis" material="rock" type="ellipsoid" pos="{x:.2f} {y:.2f} -0.66" '
                  f'size="{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}" euler="0 0 {RNG.uniform(0, 180):.0f}"/>')
    supports = "".join(f'<geom class="vis" material="concrete" type="box" pos="{x} 0 -0.55" size="0.14 0.56 0.13"/>'
                       for x in (-2.3, 1.65))

    return f"""<mujoco model="krabby">
  <option timestep="0.002" gravity="0 0 -3.2" integrator="implicitfast" cone="elliptic" impratio="5"/>
  <compiler angle="degree"/>
  <visual>
    <global offwidth="3840" offheight="2160" fovy="34"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.42 0.47 0.52" diffuse="0.30 0.33 0.36" specular="0 0 0"/>
    <map znear="0.02" zfar="60"/>
  </visual>
  <statistic extent="4" center="0 0 0"/>
  <default>
    <joint damping="1.5" armature="0.02"/>
    <position kp="220" kv="9" forcerange="-60 60"/>
    <default class="vis"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="metal"><geom contype="0" conaffinity="0" material="steel"/></default>
    <default class="hit"><geom contype="0" conaffinity="1" group="3"/></default>
    <default class="foot"><geom type="sphere" condim="4" friction="2.2 0.05 0.001" material="rubber" mass="0.08" contype="0" conaffinity="1"/></default>
  </default>
  <asset>
    <texture name="rust" type="2d" file="{TMP}/rust.png"/>
    <texture name="sand" type="2d" file="{TMP}/sand.png"/>
    <material name="pipe" texture="rust" specular="0.35" shininess="0.3"/>
    <material name="sand" texture="sand" texrepeat="9 9" specular="0.02"/>
    <material name="shell" rgba="0.70 0.13 0.09 1" specular="0.55" shininess="0.55"/>
    <material name="shell_dark" rgba="0.46 0.07 0.06 1" specular="0.5" shininess="0.5"/>
    <material name="steel" rgba="0.42 0.44 0.46 1" specular="0.9" shininess="0.7"/>
    <material name="rubber" rgba="0.05 0.05 0.06 1" specular="0.2"/>
    <material name="ivory" rgba="0.86 0.84 0.76 1" specular="0.4"/>
    <material name="glass" rgba="0.10 0.36 0.48 1" specular="1" shininess="0.95" emission="0.35"/>
    <material name="board" rgba="0.08 0.42 0.34 1" emission="0.25"/>
    <material name="lamp" rgba="0.82 0.97 1 1" emission="1"/>
    <material name="flange" rgba="0.30 0.33 0.34 1" specular="0.5"/>
    <material name="weld" rgba="0.24 0.25 0.26 1"/>
    <material name="rock" rgba="0.24 0.27 0.26 1" specular="0.02"/>
    <material name="concrete" rgba="0.34 0.36 0.35 1" specular="0.02"/>
    <mesh name="pipe" file="{TMP}/pipe.obj" inertia="shell"/>
    {meshes}
  </asset>
  <worldbody>
    <light directional="true" pos="1 -1 4" dir="-0.25 0.45 -1" diffuse="0.95 1.0 1.0" specular="0.5 0.6 0.65" castshadow="true"/>
    <light directional="true" pos="-3 2 2" dir="0.7 -0.5 -0.4" diffuse="0.10 0.24 0.36" specular="0.1 0.2 0.3" castshadow="false"/>
    <geom name="seabed" type="plane" size="14 14 0.1" pos="0 0 -0.68" material="sand" contype="0" conaffinity="0"/>
    <geom type="cylinder" zaxis="1 0 0" size="{PIPE_R} 7" contype="1" conaffinity="0" group="3" friction="1.6 0.05 0.001"/>
    <geom class="vis" type="mesh" mesh="pipe" material="pipe"/>
    {flanges}{supports}{rocks}
    <body name="torso" pos="0 0 {HIP_Z}">
      <freejoint/>
      <inertial pos="0 0 0" mass="14" diaginertia="0.22 0.38 0.52"/>
      <geom class="vis" material="shell" type="mesh" mesh="lower"/>
      <geom class="vis" material="shell_dark" type="mesh" mesh="mid"/>
      <geom class="vis" material="shell" type="mesh" mesh="top"/>
      <geom class="vis" material="shell_dark" type="mesh" mesh="deck"/>
      {screws}{boards}
      <geom class="vis" material="glass" type="mesh" mesh="glass"/>
      <geom class="vis" material="ivory" type="box" pos="0.262 0 -0.004" size="0.022 0.082 0.027"/>
      <geom class="vis" material="rubber" type="box" pos="0.286 0 -0.004" size="0.003 0.074 0.020"/>
      <geom class="vis" material="lamp" type="sphere" pos="0.29 0.052 -0.004" size="0.009"/>
      <geom class="vis" material="lamp" type="sphere" pos="0.29 -0.052 -0.004" size="0.009"/>
      <light pos="0.32 0 0.02" dir="1 0 -0.55" diffuse="0.6 0.75 0.8" cutoff="38" exponent="12" castshadow="false"/>
      {claw_xml(1)}{claw_xml(-1)}{thruster_xml(0.078)}{thruster_xml(-0.078)}
      {"".join(leg_xml(n, x, s) for n, x, s, _ in LEGS)}
    </body>
  </worldbody>
  <actuator>
    {"".join(f'<position joint="{n}_{j}"/>' for n, *_ in LEGS for j in ("yaw", "hip", "knee"))}
  </actuator>
</mujoco>"""


# ---------------------------------------------------------------- gait
def leg_ik(dx, dy, dz):
    """Foot offset from the hip in the leg frame (dy points outward)."""
    yaw = np.arctan2(-dx, dy)
    r = np.hypot(dx, dy) - L0
    d = np.clip(np.hypot(r, dz), abs(L2 - L1) + 1e-3, L1 + L2 - 1e-3)
    hip = np.arctan2(dz, r) + np.arccos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
    knee = -(np.pi - np.arccos((L1**2 + L2**2 - d**2) / (2 * L1 * L2)))
    return yaw, hip, knee


def targets(t):
    """Alternating tripod gait, eased in over the first second."""
    ramp = np.clip(t - 1.0, 0, 1)
    q = []
    for _, _, side, tripod in LEGS:
        p = (max(t - 1.0, 0) / PERIOD + 0.5 * tripod) % 1
        if p < DUTY:
            x, lift = STRIDE * (0.5 - p / DUTY), 0
        else:
            s = (p - DUTY) / (1 - DUTY)
            x, lift = STRIDE * (-0.5 + s * s * (3 - 2 * s)), LIFT * np.sin(np.pi * s)
        q += leg_ik(side * x * ramp, FOOT_Y - HIP_Y, FOOT_Z - HIP_Z + lift * ramp)
    return np.array(q)


# ---------------------------------------------------------------- render
def underwater(rgb, depth, cam_pos, cam_mat, fovy, t):
    """Depth fog, caustics, marine snow, bloom and vignette."""
    h, w = depth.shape
    f = h / 2 / np.tan(np.radians(fovy) / 2)
    u, v = np.meshgrid(np.arange(w) - w / 2, np.arange(h) - h / 2)
    ray = np.stack([u / f, -v / f, -np.ones_like(u)], -1) @ cam_mat.T
    world = cam_pos + ray * depth[..., None]
    dist = depth * np.linalg.norm(ray, axis=-1)
    img = rgb.astype(float) / 255

    x, y = world[..., 0], world[..., 1]
    web = (np.sin(9 * x + 1.7 * np.sin(5 * y + t)) + np.sin(8 * y + 1.5 * np.sin(6 * x - 0.8 * t))
           + np.sin(6 * (x + y) + 1.2 * t))
    caustic = np.clip(1 - np.abs(web) / 0.75, 0, 1) ** 2
    img *= 1 + (caustic * 0.34 * np.exp(-dist / 6))[..., None] * np.array([0.7, 1.0, 1.0])

    img = img ** 0.86 * np.array([0.93, 1.0, 1.04])
    up = np.clip((ray[..., 2] / np.linalg.norm(ray, axis=-1) + 0.35) / 0.7, 0, 1)[..., None]
    water = np.array([0.010, 0.075, 0.125]) * (1 - up) + np.array([0.055, 0.27, 0.38]) * up
    fog = (1 - np.exp(-np.clip(dist - 1.9, 0, None) / 4.2))[..., None]
    img = img * (1 - fog) + water * fog

    shafts = np.sin(u / w * 23 + v / h * 6 + 0.5 * t) * np.sin(u / w * 9 - v / h * 2.2 - 0.3 * t)
    img += (np.clip(shafts, 0, 1) * np.clip(0.55 - (v / h + 0.5), 0, 1) * 0.16)[..., None] * np.array([0.4, 0.85, 1.0])

    snow = np.random.default_rng(3)
    n = 420
    px, py = snow.random(n) * w, snow.random(n) * h
    for i in range(n):
        r = max(1, int(snow.random() ** 3 * h / 240))
        cx = int(px[i] + 5 * np.sin(t + i)) % w
        cy = int(py[i] + t * h * 0.006) % h
        if r <= cx < w - r and r <= cy < h - r:
            yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
            a = np.clip(1 - np.hypot(xx, yy) / (r + 0.3), 0, 1)[..., None] * 0.4
            patch = img[cy - r:cy + r + 1, cx - r:cx + r + 1]
            patch += (np.array([0.75, 0.92, 1.0]) - patch) * a

    img = np.clip(img, 0, 1)
    out = Image.fromarray((img * 255).astype(np.uint8))
    glow = np.asarray(out.filter(ImageFilter.GaussianBlur(h / 90)), float) / 255
    img = 1 - (1 - img) * (1 - np.clip(glow - 0.35, 0, 1) * 0.55)
    img = np.clip((img - 0.5) * 1.07 + 0.505, 0, 1)
    img *= (1 - 0.42 * ((u / w) ** 2 + (v / h) ** 2) * 1.6)[..., None]
    return Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))


class Shot:
    def __init__(self, model, w, h, ss=2):
        self.model, self.size = model, (w, h)
        self.r = mujoco.Renderer(model, h * ss, w * ss)
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = [1, 1, 0, 0, 0, 0]

    def __call__(self, data, lookat, dist, az, el, t):
        cam = mujoco.MjvCamera()
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = lookat, dist, az, el
        self.r.update_scene(data, cam, self.opt)
        rgb = self.r.render().copy()
        eyes = self.r.scene.camera
        pos = (np.array(eyes[0].pos) + np.array(eyes[1].pos)) / 2
        fwd, up = np.array(eyes[0].forward), np.array(eyes[0].up)
        mat = np.stack([np.cross(fwd, up), up, -fwd], 1)
        self.r.enable_depth_rendering()
        depth = self.r.render().copy()
        self.r.disable_depth_rendering()
        img = underwater(rgb, depth, pos, mat, self.model.vis.global_.fovy, t)
        return img.resize(self.size, Image.LANCZOS)


def station_keep(data, torso):
    """Gentle thruster correction, as in the design: hold the pipe's centreline and stay level."""
    up = data.xmat[torso].reshape(3, 3)[:, 2]
    head = data.xmat[torso].reshape(3, 3)[:, 0]
    y, vy = data.xpos[torso][1], data.qvel[1]
    wx, wy, wz = data.xmat[torso].reshape(3, 3) @ data.qvel[3:6]
    data.xfrc_applied[torso, 1] = -90 * y - 30 * vy
    data.xfrc_applied[torso, 3:] = (25 * up[1] - 4 * wx, -25 * up[0] - 4 * wy, -18 * head[1] - 4 * wz)


def main():
    OUT.mkdir(exist_ok=True)
    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    for (name, *_), q in zip(LEGS, targets(0).reshape(6, 3)):
        for joint, value in zip(("yaw", "hip", "knee"), q):
            data.qpos[model.joint(f"{name}_{joint}").qposadr[0]] = value
    data.ctrl[:] = targets(0)
    torso = model.body("torso").id

    gif_shot = Shot(model, 720, 405)
    frames, start, fps = [], 2.1, 12
    n_frames = int(round(3 * PERIOD * fps))
    times = start + np.arange(n_frames) / fps
    log, i = [], 0
    while i < n_frames:
        data.ctrl[:] = targets(data.time)
        station_keep(data, torso)
        mujoco.mj_step(model, data)
        if data.time >= times[i]:
            p = data.xpos[torso].copy()
            log.append((p, data.xmat[torso][8]))
            look = np.array([p[0] + 0.02, 0, 0.45])
            frames.append(gif_shot(data, look, 2.55, 128, -23, data.time))
            if i == n_frames // 2:
                still = Shot(model, 1920, 1080)
                still(data, [p[0] + 0.02, 0, 0.52], 2.3, 134, -23, data.time).save(OUT / "krabby.png", optimize=True)
            i += 1

    palette = frames[len(frames) // 2].quantize(colors=255, method=Image.MEDIANCUT)
    q = [f.quantize(palette=palette, dither=Image.FLOYDSTEINBERG) for f in frames]
    q[0].save(OUT / "krabby.gif", save_all=True, append_images=q[1:], duration=int(1000 / fps), loop=0)

    pos = np.array([p for p, _ in log])
    print(f"walked {pos[-1, 0] - pos[0, 0]:.2f} m, side drift {np.abs(pos[:, 1]).max():.3f} m, "
          f"height {pos[:, 2].min():.3f}-{pos[:, 2].max():.3f} m, min upright {min(u for _, u in log):.3f}")


if __name__ == "__main__":
    main()
