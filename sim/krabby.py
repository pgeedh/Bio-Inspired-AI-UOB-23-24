"""Krabby on a subsea pipeline: MuJoCo simulation and renders built from the CAD parts.

Physics: real gravity, buoyancy at each body's centre of buoyancy, approximate water
drag (MuJoCo inertia-box model), a cross-current, wet-rubber foot friction and limited
thruster station-keeping. It is not CFD; added mass, waves and soft seabed are ignored.

    pip install cadquery "mujoco==3.3.7" numpy pillow
    python sim/krabby.py          # writes media/ and docs/results.json
"""
import json
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
import krabby_cad as cad  # noqa: E402

OUT, DOCS = ROOT / "media", ROOT / "docs"
TMP = Path(tempfile.mkdtemp())
RNG = np.random.default_rng(7)

RHO, G = 1025.0, 9.81
PIPE_R = 0.60                 # large concrete-coated trunkline
FRICTION = 0.6                # wet rubber on coating
CURRENT = 0.25                # m/s across the pipe
THRUST_MAX = 80.0             # N, two small thrusters vectored by their pan-tilt mounts
FOOT_R = 0.022
HIP_X = tuple(x / 1000 for x in cad.HIP_X)
HIP_Y = cad.HIP_Y / 1000
L0, L1, L2 = cad.COXA / 1000, cad.FEMUR / 1000, cad.TIBIA / 1000
FOOT_Y = 0.32
FOOT_Z = np.sqrt((PIPE_R + FOOT_R) ** 2 - FOOT_Y ** 2)
HIP_Z = FOOT_Z + 0.33
STRIDE, LIFT, PERIOD, DUTY = 0.12, 0.07, 1.4, 0.62
LEGS = [(f"{'L' if s > 0 else 'R'}{i}", x, s, (i + (s < 0)) % 2)
        for s in (1, -1) for i, x in enumerate(HIP_X)]
PARTS = cad.parts()

MATERIALS = {
    "shell": ("0.80 0.17 0.07 1", 0.55, 0.55, 0), "shell_dark": ("0.48 0.07 0.04 1", 0.5, 0.5, 0),
    "anodised": ("0.20 0.22 0.25 1", 0.8, 0.6, 0), "steel": ("0.52 0.54 0.57 1", 0.9, 0.7, 0),
    "black": ("0.055 0.055 0.065 1", 0.35, 0.3, 0), "rubber": ("0.04 0.04 0.045 1", 0.15, 0.1, 0),
    "ivory": ("0.86 0.82 0.70 1", 0.45, 0.4, 0), "glass": ("0.10 0.45 0.62 1", 1.0, 0.95, 0.4),
    "lamp": ("0.82 0.97 1 1", 0.3, 0.3, 1.0), "board": ("0.08 0.42 0.34 1", 0.3, 0.3, 0.2),
}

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


# ---------------------------------------------------------------- model from CAD
def export_meshes():
    for p in PARTS:
        shapes = p.shape.vals()
        shape = shapes[0] if len(shapes) == 1 else cad.cq.Compound.makeCompound(shapes)
        shape.exportStl(str(TMP / f"{p.name}.stl"), tolerance=0.25, angularTolerance=0.12, relative=False)


def centroid(p):
    solids = p.shape.solids().vals()
    c = sum((np.array(s.Center().toTuple()) * s.Volume() for s in solids), np.zeros(3))
    return c / sum(s.Volume() for s in solids) / 1000


def buoyancy_table():
    """Displaced volume (m^3) and centre of buoyancy, per body type, in body coordinates."""
    out = {}
    for body in ("torso", "coxa", "femur", "tibia"):
        ps = [p for p in PARTS if p.body == body]
        v = sum(p.litres for p in ps) / 1000
        out[body] = (v, sum(centroid(p) * p.litres / 1000 for p in ps) / v)
    return out


def geoms(body):
    return "".join(f'<geom class="vis" type="mesh" mesh="{p.name}" material="{p.finish}" mass="{p.kg:.4f}"/>'
                   for p in PARTS if p.body == body)


def assets():
    mats = "".join(f'<material name="{n}" rgba="{c}" specular="{s}" shininess="{h}" emission="{e}"/>'
                   for n, (c, s, h, e) in MATERIALS.items())
    meshes = "".join(f'<mesh name="{p.name}" file="{TMP}/{p.name}.stl" scale="0.001 0.001 0.001"/>' for p in PARTS)
    return mats + meshes


def leg_xml(name, x, side):
    return f"""
    <body name="{name}_coxa" pos="{x} {side * HIP_Y} 0" euler="0 0 {0 if side > 0 else 180}">
      <joint name="{name}_yaw" axis="0 0 1" range="-60 60"/>{geoms("coxa")}
      <body name="{name}_femur" pos="0 {L0} 0">
        <joint name="{name}_hip" axis="1 0 0" range="-100 120"/>{geoms("femur")}
        <body name="{name}_tibia" pos="0 {L1} 0">
          <joint name="{name}_knee" axis="1 0 0" range="-160 10"/>{geoms("tibia")}
          <geom name="{name}_foot" class="foot" pos="0 {L2} 0" size="{FOOT_R}"/>
        </body>
      </body>
    </body>"""


def scene_xml(current=CURRENT):
    save_texture("concrete", (96, 104, 104), (150, 88, 42),
                 np.clip((0.55 * noise(1024) + 0.45 * noise(1024, 9) - 0.57) * 8, 0, 1), 0.55)
    save_texture("sand", (92, 96, 84), (54, 60, 58), noise(1024), 0.4)
    pipe_mesh()
    collars = "".join(f'<geom class="vis" material="weld" type="cylinder" zaxis="1 0 0" pos="{x} 0 0" '
                      f'size="{PIPE_R + 0.006} 0.05"/>' for x in (-4.4, -1.75, 0.95, 3.7))
    rocks = ""
    for _ in range(220):
        x, y = RNG.uniform(-7, 7), RNG.uniform(-6, 6)
        if abs(y) < PIPE_R + 0.15:
            continue
        s = RNG.uniform(0.025, 0.12) * np.array([1, RNG.uniform(0.6, 1), RNG.uniform(0.35, 0.7)])
        rocks += (f'<geom class="vis" material="rock" type="ellipsoid" pos="{x:.2f} {y:.2f} -0.78" '
                  f'size="{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}" euler="0 0 {RNG.uniform(0, 180):.0f}"/>')
    return f"""<mujoco model="krabby">
  <option timestep="0.002" gravity="0 0 -{G}" integrator="implicitfast" cone="elliptic" impratio="10"
          density="{RHO}" viscosity="0.00109" wind="0 {current} 0"/>
  <compiler angle="degree"/>
  <visual>
    <global offwidth="3840" offheight="2160" fovy="34"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.42 0.47 0.52" diffuse="0.30 0.33 0.36" specular="0 0 0"/>
    <map znear="0.02" zfar="60"/>
  </visual>
  <statistic extent="4" center="0 0 0"/>
  <default>
    <joint damping="2.0" armature="0.03"/>
    <position kp="260" kv="12" forcerange="-60 60"/>
    <default class="vis"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="foot"><geom type="sphere" condim="4" friction="{FRICTION} 0.02 0.001" material="rubber" mass="0.02" contype="0" conaffinity="1" group="1"/></default>
  </default>
  <asset>
    <texture name="concrete" type="2d" file="{TMP}/concrete.png"/>
    <texture name="sand" type="2d" file="{TMP}/sand.png"/>
    <material name="pipe" texture="concrete" specular="0.2" shininess="0.2"/>
    <material name="sand" texture="sand" texrepeat="9 9" specular="0.02"/>
    <material name="weld" rgba="0.24 0.26 0.27 1"/>
    <material name="rock" rgba="0.24 0.27 0.26 1" specular="0.02"/>
    <mesh name="pipe" file="{TMP}/pipe.obj" inertia="shell"/>
    {assets()}
  </asset>
  <worldbody>
    <light directional="true" pos="1 -1 4" dir="-0.25 0.45 -1" diffuse="0.95 1.0 1.0" specular="0.5 0.6 0.65"/>
    <light directional="true" pos="-3 2 2" dir="0.7 -0.5 -0.4" diffuse="0.12 0.26 0.38" castshadow="false"/>
    <geom type="plane" size="14 14 0.1" pos="0 0 -0.80" material="sand" contype="0" conaffinity="0"/>
    <geom type="cylinder" zaxis="1 0 0" size="{PIPE_R} 7" contype="1" conaffinity="0" group="3" friction="{FRICTION} 0.02 0.001"/>
    <geom class="vis" type="mesh" mesh="pipe" material="pipe"/>
    {collars}{rocks}
    <body name="torso" pos="0 0 {HIP_Z}">
      <freejoint/>{geoms("torso")}
      <light pos="0.36 0 0.05" dir="1 0 -0.6" diffuse="0.6 0.75 0.8" cutoff="38" exponent="12" castshadow="false"/>
      {"".join(leg_xml(n, x, s) for n, x, s, _ in LEGS)}
    </body>
  </worldbody>
  <actuator>
    {"".join(f'<position name="{n}_{j}" joint="{n}_{j}"/>' for n, *_ in LEGS for j in ("yaw", "hip", "knee"))}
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


# ---------------------------------------------------------------- hydrostatics and runs
class Robot:
    def __init__(self, current=CURRENT, thrusters=True):
        self.model = mujoco.MjModel.from_xml_string(scene_xml(current))
        self.data = mujoco.MjData(self.model)
        self.thrusters = thrusters
        self.torso = self.model.body("torso").id
        table = buoyancy_table()
        self.floats = [(self.torso, *table["torso"])]
        for name, *_ in LEGS:
            self.floats += [(self.model.body(f"{name}_{k}").id, *table[k]) for k in ("coxa", "femur", "tibia")]
        q0 = targets(0)
        for (name, *_), q in zip(LEGS, q0.reshape(6, 3)):
            for joint, value in zip(("yaw", "hip", "knee"), q):
                self.data.qpos[self.model.joint(f"{name}_{joint}").qposadr[0]] = value
        self.data.ctrl[:] = q0
        mujoco.mj_forward(self.model, self.data)

    def step(self):
        m, d = self.model, self.data
        d.ctrl[:] = targets(d.time)
        d.xfrc_applied[:] = 0
        for body, volume, cob in self.floats:
            lift = np.array([0, 0, RHO * G * volume])
            arm = d.xpos[body] + d.xmat[body].reshape(3, 3) @ cob - d.xipos[body]
            d.xfrc_applied[body, :3] += lift
            d.xfrc_applied[body, 3:] += np.cross(arm, lift)
        if self.thrusters:
            station_keep(d, self.torso)
        mujoco.mj_step(m, d)

    def ok(self):
        d = self.data
        return abs(d.xpos[self.torso][1]) < 0.12 and d.xmat[self.torso][8] > 0.85 \
            and d.xpos[self.torso][2] > HIP_Z - 0.12


def station_keep(data, torso):
    """Thrusters hold the pipe centreline and damp roll and yaw, within their limit."""
    R = data.xmat[torso].reshape(3, 3)
    wx, wy, wz = R @ data.qvel[3:6]
    fy = np.clip(-1200 * data.xpos[torso][1] - 250 * data.qvel[1], -THRUST_MAX, THRUST_MAX)
    data.xfrc_applied[torso, 1] += fy
    data.xfrc_applied[torso, 3:] += np.clip([30 * R[1, 2] - 6 * wx, -30 * R[0, 2] - 6 * wy,
                                             -25 * R[1, 0] - 8 * wz], -15, 15)


def trial(current, thrusters, seconds=8.0):
    """Walk in a cross-current; report distance, stability and peak joint torques."""
    r = Robot(current, thrusters)
    peak = np.zeros(3)
    x0, drift, held = r.data.xpos[r.torso][0], 0.0, True
    while r.data.time < seconds and held:
        r.step()
        if r.data.time > 1.0:
            peak = np.maximum(peak, np.abs(r.data.actuator_force).reshape(6, 3).max(0))
        drift = max(drift, abs(r.data.xpos[r.torso][1]))
        held = r.ok()
    return dict(current=current, thrusters=thrusters, held=bool(held), seconds=round(r.data.time, 2),
                distance=round(float(r.data.xpos[r.torso][0] - x0), 2), drift_mm=round(1000 * float(drift)),
                peak_torque=dict(zip(("yaw", "hip", "knee"), peak.round(1).tolist())))


def properties():
    r = Robot()
    m, d = r.model, r.data
    ids = [b for b, *_ in r.floats]
    mass = float(sum(m.body_mass[b] for b in ids))
    com = sum(m.body_mass[b] * d.xipos[b] for b in ids) / mass
    volume = sum(v for _, v, _ in r.floats)
    cob = sum(v * (d.xpos[b] + d.xmat[b].reshape(3, 3) @ c) for b, v, c in r.floats) / volume
    return dict(mass_kg=round(mass, 1), displaced_l=round(1000 * volume, 1),
                submerged_kg=round(mass - RHO * volume, 1), submerged_n=round((mass - RHO * volume) * G),
                bg_mm=round(1000 * float(cob[2] - com[2])), cob_minus_com_x_mm=round(1000 * float(cob[0] - com[0])))


def film():
    r = Robot()
    shot = Shot(r.model, 720, 405)
    fps, start = 12, 2.4
    times = start + np.arange(int(round(3 * PERIOD * fps))) / fps
    frames, i = [], 0
    while i < len(times):
        r.step()
        if r.data.time >= times[i]:
            p = r.data.xpos[r.torso].copy()
            frames.append(shot(r.data, [p[0], 0, p[2] - 0.22], 3.0, 130, -22, r.data.time))
            if i == len(times) // 2:
                Shot(r.model, 1920, 1080)(r.data, [p[0], 0, p[2] - 0.17], 2.55, 146, -17, r.data.time).save(
                    OUT / "krabby.png", optimize=True)
            i += 1
    palette = frames[len(frames) // 2].quantize(colors=255, method=Image.MEDIANCUT)
    q = [f.quantize(palette=palette, dither=Image.FLOYDSTEINBERG) for f in frames]
    q[0].save(OUT / "krabby.gif", save_all=True, append_images=q[1:], duration=int(1000 / fps), loop=0)


# ---------------------------------------------------------------- studio views
LABELS = {
    "carapace": "Free-flooding carapace (GRP/HDPE)", "buoyancy_foam": "Syntactic buoyancy foam",
    "top_plate": "HDPE frame plate", "battery_hull": "Battery pressure hull",
    "electronics_hull": "Electronics pressure hull", "battery_cap_front": "End cap, 2 radial O-rings",
    "oil_compensator": "Oil compensator", "yaw_actuator_L2": "Sealed joint actuator x18",
    "femur_cover_L2": "Thigh shell", "shin_L2": "HDPE shin blade", "foot_pad_L2": "Ridged rubber foot",
    "eye_right": "Stereo eye camera", "claw_right_body": "Pincer", "thruster_1_duct": "Pan-tilt thruster",
    "acoustic_modem": "Acoustic modem", "lifting_eye": "Recovery eye", "ut_probe_array": "Ultrasonic thickness array",
    "cp_probe": "Cathodic protection probe", "pipe_camera": "Pipe camera", "anode_1": "Zinc anode",
}


def studio(explode):
    """Render the posed robot on white; returns image and label anchor pixels."""
    r = Robot(0.0)
    d = r.data
    geom, anchors = "", {}
    frames = [("torso", "", r.torso)] + [(k, f"_{n}", r.model.body(f"{n}_{k}").id)
                                         for n, *_ in LEGS for k in ("coxa", "femur", "tibia")]
    for kind, suffix, b in frames:
        pos, R = d.xpos[b] - np.array([0, 0, HIP_Z]), d.xmat[b].reshape(3, 3)
        quat = " ".join(f"{v:.6f}" for v in d.xquat[b])
        for p in PARTS:
            if p.body != kind:
                continue
            off = R @ (np.array(p.explode) / 1000) * explode
            at = pos + off
            geom += (f'<geom type="mesh" mesh="{p.name}" material="{p.finish}" quat="{quat}" '
                     f'pos="{at[0]:.4f} {at[1]:.4f} {at[2]:.4f}"/>')
            end = np.array([0.11, 0, 0]) if p.name.endswith("_hull") else 0   # clear of the saddle
            anchors[p.name + suffix] = pos + off + R @ (centroid(p) + end)
    w, h = (2600, 2100) if explode else (1800, 1200)
    xml = f"""<mujoco><compiler angle="degree"/><visual><global offwidth="3840" offheight="3600" fovy="24"/>
      <quality shadowsize="4096" offsamples="8"/><headlight ambient="0.45 0.45 0.47" diffuse="0.25 0.25 0.25" specular="0 0 0"/>
      </visual><statistic extent="3" center="0 0 0"/><asset>{assets()}</asset><worldbody>
      <light directional="true" dir="-0.5 0.3 -1" diffuse="0.65 0.65 0.65" specular="0.4 0.4 0.4" castshadow="false"/>
      <light directional="true" dir="0.6 -0.6 -0.3" diffuse="0.25 0.25 0.28" castshadow="false"/>{geom}</worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ren = mujoco.Renderer(model, h, w)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.02, 0, 0.03 if explode else -0.07)
    cam.distance, cam.azimuth, cam.elevation = (4.9, 140, -16) if explode else (3.1, 148, -24)
    ren.update_scene(data, cam)
    rgb = ren.render().copy()
    eyes = ren.scene.camera
    eye_pos = (np.array(eyes[0].pos) + np.array(eyes[1].pos)) / 2
    fwd, up = np.array(eyes[0].forward), np.array(eyes[0].up)
    right = np.cross(fwd, up)
    ren.enable_segmentation_rendering()
    seg = ren.render()[..., 0].copy()
    img = np.where((seg < 0)[..., None], 255, rgb).astype(np.uint8)
    f = h / 2 / np.tan(np.radians(24) / 2)

    def project(point):
        v = point - eye_pos
        return np.array([w / 2 + f * (v @ right) / (v @ fwd), h / 2 - f * (v @ up) / (v @ fwd)])

    return Image.fromarray(img), {k: project(v) for k, v in anchors.items()}


def exploded_view():
    img, px = studio(1.0)
    w, h = img.size
    canvas = Image.new("RGB", (w + 1100, h), "white")
    canvas.paste(img, (550, 0))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 34)
    except OSError:
        font = ImageFont.load_default()
    def anchor(k):
        if k.endswith("_L2"):      # leg parts: point at whichever leg sits furthest left in view
            return min((px[f"{k[:-3]}_{n}"] for n, *_ in LEGS), key=lambda p: p[0])
        return px[k]

    items = sorted(((anchor(k) + (550, 0), text) for k, text in LABELS.items()), key=lambda a: a[0][0])
    half = len(items) // 2
    for side, group in (("left", items[:half]), ("right", items[half:])):
        group.sort(key=lambda a: a[0][1])
        ys = np.linspace(110, h - 110, len(group))
        for (point, text), y in zip(group, ys):
            x = 40 if side == "left" else canvas.width - 40
            tw = draw.textlength(text, font=font)
            elbow = x + tw + 16 if side == "left" else x - tw - 16
            draw.line([(x if side == "left" else x - tw, y + 24), (elbow, y + 24), tuple(point)], fill=(150, 150, 155), width=3)
            draw.ellipse([point[0] - 7, point[1] - 7, point[0] + 7, point[1] + 7], fill=(176, 28, 46))
            draw.text((x if side == "left" else x - tw, y - 18), text, fill=(20, 20, 24), font=font)
    canvas.resize((canvas.width // 2 + 200, int(canvas.height * (canvas.width // 2 + 200) / canvas.width)),
                  Image.LANCZOS).save(OUT / "exploded.png", optimize=True)


def main():
    OUT.mkdir(exist_ok=True)
    DOCS.mkdir(exist_ok=True)
    export_meshes()
    results = dict(properties=properties(), trials=[trial(c, t) for t in (True, False)
                                                    for c in (0.0, 0.25, 0.5, 0.75, 1.0)])
    (DOCS / "results.json").write_text(json.dumps(results, indent=1))
    print(json.dumps(results["properties"]))
    for t in results["trials"]:
        print(t)
    film()
    studio(0.0)[0].resize((1200, 800), Image.LANCZOS).save(OUT / "krabby_studio.png", optimize=True)
    exploded_view()


if __name__ == "__main__":
    main()
