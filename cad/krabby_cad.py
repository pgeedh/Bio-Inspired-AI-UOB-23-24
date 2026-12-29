"""Parametric CAD for Krabby (CadQuery, millimetres).

One source of truth: these solids are exported as STEP for CAD work, and the same
solids give the meshes, masses and displaced volume used by the simulation.

    python cad/krabby_cad.py        # writes cad/step/*.step
"""
import math
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq

# ------------------------------------------------------------------ key dimensions
HIP_X, HIP_Y = (190.0, 0.0, -190.0), 150.0      # yaw axes on the frame
COXA, FEMUR, TIBIA = 70.0, 170.0, 300.0         # joint-to-joint lengths
ACT_D, ACT_L = 60.0, 60.0                       # sealed joint actuator envelope
HULL_OD, HULL_WALL, HULL_L, HULL_Y = 120.0, 5.0, 300.0, 66.0
CAP_T = 14.0
FOAM_L, FOAM_W, FOAM_H = 440.0, 390.0, 118.0
PLATE_Z, PLATE_T = 62.0, 8.0                    # inner face and thickness of frame plates
SHELL_TOP = PLATE_Z + PLATE_T + 122          # top of the carapace

DENSITY = {  # kg/m^3
    "al_5083": 2660, "al_6061": 2700, "ss_316": 8000, "hdpe": 950, "pom": 1410,
    "rubber": 1150, "foam": 420, "acrylic": 1190, "zinc": 7130,
}


@dataclass
class Part:
    name: str
    body: str               # torso | coxa | femur | tibia
    shape: cq.Workplane     # in that body's frame
    material: str
    finish: str             # render material
    mass: float = None      # kg, overrides volume x density (bought-in modules)
    displaced: float = None  # m^3, overrides solid volume (sealed hollow items)
    explode: tuple = (0, 0, 0)

    @property
    def volume(self):
        return self.shape.val().Volume() * 1e-9 if len(self.shape.vals()) == 1 else \
            sum(v.Volume() for v in self.shape.vals()) * 1e-9

    @property
    def kg(self):
        return self.mass if self.mass is not None else self.volume * DENSITY[self.material]

    @property
    def litres(self):
        return 1000 * (self.displaced if self.displaced is not None else self.volume)


def cyl(d, length, at, axis="z"):
    """Cylinder centred on `at`."""
    v = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[axis]
    start = cq.Vector(*[a - b * length / 2 for a, b in zip(at, v)])
    return cq.Workplane().add(cq.Solid.makeCylinder(d / 2, length, start, cq.Vector(*v)))


def box(dx, dy, dz, at, fillet=0.0, edges="|Z"):
    s = cq.Workplane().box(dx, dy, dz)
    if fillet:
        s = s.edges(edges).fillet(fillet)
    return s.translate(at)


def actuator(at, axis):
    """Sealed rotary actuator: finned can, two bearing caps and an output boss."""
    a = cyl(ACT_D, ACT_L - 12, at, axis)
    off = lambda d: tuple(c + d * (axis == k) for c, k in zip(at, "xyz"))
    for s in (-1, 1):
        a = a.union(cyl(ACT_D - 8, 6, off(s * (ACT_L / 2 - 3)), axis))
        a = a.union(cyl(22, 4, off(s * (ACT_L / 2 + 1)), axis))
    for k in (-14, 0, 14):
        a = a.cut(cyl(ACT_D + 2, 3, off(k), axis).cut(cyl(ACT_D - 5, 3, off(k), axis)))
    return a


# ------------------------------------------------------------------ frame and hulls
OUTLINE = [(285, 75), (235, 172), (90, 160), (-20, 185), (-170, 165), (-280, 105),
           (-280, -105), (-170, -165), (-20, -185), (90, -160), (235, -172), (285, -75)]


def frame_plate(z0, window=False):
    p = cq.Workplane("XY").polyline(OUTLINE).close().extrude(PLATE_T).edges("|Z").fillet(18)
    pockets = [(95, 66), (-95, 66), (95, -66), (-95, -66)]
    cut = cq.Workplane().pushPoints(pockets).slot2D(120, 62).extrude(PLATE_T * 3).translate((0, 0, -PLATE_T))
    p = p.cut(cut)
    if window:
        p = p.cut(box(70, 90, 20, (0, 0, 0), 14))
    holes = [(x + dx, s * HIP_Y + dy) for x in HIP_X for s in (1, -1) for dx in (-19, 19) for dy in (-19, 19)]
    p = p.cut(cq.Workplane().pushPoints(holes).circle(3.3).extrude(PLATE_T * 3).translate((0, 0, -PLATE_T)))
    return p.translate((0, 0, z0))


def hull_tube(y):
    return cyl(HULL_OD, HULL_L, (0, y, 0), "x").cut(cyl(HULL_OD - 2 * HULL_WALL, HULL_L + 2, (0, y, 0), "x"))


def end_cap(y, s):
    """Flat end cap with a spigot carrying two radial O-ring grooves."""
    bore = HULL_OD - 2 * HULL_WALL
    x = s * (HULL_L / 2 + CAP_T / 2)
    c = cyl(HULL_OD + 4, CAP_T, (x, y, 0), "x").faces(">X" if s > 0 else "<X").chamfer(3)
    spigot = cyl(bore - 0.4, 24, (s * (HULL_L / 2 - 12), y, 0), "x")
    for d in (7, 16):
        at = (s * (HULL_L / 2 - d), y, 0)
        spigot = spigot.cut(cyl(bore + 2, 3.6, at, "x").cut(cyl(bore - 6, 3.6, at, "x")))
    c = c.union(spigot)
    for dy, dz in ((0, 24), (-22, -14), (22, -14)):  # cable penetrators
        c = c.union(cyl(16, 14, (x + s * (CAP_T / 2 + 6), y + dy, dz), "x"))
    return c


def saddle(x):
    s = box(22, 290, 2 * PLATE_Z, (x, 0, 0), 4)
    for y in (-HULL_Y, HULL_Y):
        s = s.cut(cyl(HULL_OD + 0.5, 40, (x, y, 0), "x"))
    return s.cut(box(40, 16, 80, (x, 0, 0)))


def shell_outline(k=1.0):
    """Crab carapace seen from above: wider at the shoulders, toothed front-side edges."""
    front = [(292, 0), (282, 45), (296, 72), (262, 92), (268, 122), (232, 132), (232, 165), (190, 168),
             (182, 200), (136, 198), (118, 222), (40, 226), (-60, 214), (-160, 176), (-235, 118), (-268, 60),
             (-274, 0)]
    pts = front + [(x, -y) for x, y in reversed(front[1:-1])]
    return [(x * k, y * k * 1.17) for x, y in pts]


def dome(levels):
    """Loft through scaled outlines: [(z, scale), ...]."""
    wires = [cq.Wire.makePolygon([cq.Vector(x, y, z) for x, y in shell_outline(k)], close=True) for z, k in levels]
    return cq.Workplane().add(cq.Solid.makeLoft(wires, True))


OUTER = [(PLATE_Z + PLATE_T, 1.0), (96, 1.0), (128, 0.90), (158, 0.71), (SHELL_TOP, 0.40)]
INNER = [(PLATE_Z + PLATE_T, 0.975), (96, 0.975), (126, 0.875), (155, 0.685), (SHELL_TOP - 4, 0.38)]


def carapace():
    """Free-flooding composite shell with drain and vent holes; it is not a pressure hull."""
    c = dome(OUTER).cut(dome(INNER))
    vents = cq.Workplane().pushPoints([(x, y) for x in (-150, -60, 90) for y in (-42, 42)]).slot2D(46, 9, 90)
    return c.cut(vents.extrude(120).translate((0, 0, 130)))


def carapace_ridges():
    """Raised median and side ridges, as on a real carapace."""
    r = None
    for x, y, a, b in ((-20, 0, 120, 16), (60, 62, 74, 13), (60, -62, 74, 13), (-90, 58, 62, 11), (-90, -58, 62, 11)):
        e = cq.Workplane().add(cq.Solid.makeSphere(1, cq.Vector(0, 0, 0), angleDegrees1=0, angleDegrees2=90,
                                                   angleDegrees3=360))
        m = cq.Matrix([[a, 0, 0, x], [0, b, 0, y], [0, 0, 13, SHELL_TOP - 2 - (abs(y) > 0) * 3]])
        e = cq.Workplane().add(e.val().transformGeometry(m))
        r = e if r is None else r.union(e)
    return r


def foam_block():
    """Syntactic foam cast to the inside of the carapace."""
    f = dome(INNER).intersect(box(FOAM_L, FOAM_W, FOAM_H, (-10, 0, PLATE_Z + PLATE_T + FOAM_H / 2)))
    return f.cut(box(90, 80, 60, (165, 0, PLATE_Z + PLATE_T + 20)))


def apron(front):
    """Skirt below the carapace that closes the gap around the hull ends."""
    x = 236 if front else -236
    a = box(6, 300 if front else 250, 2 * PLATE_Z, (x, 0, 0), 2)
    for y in (-HULL_Y, HULL_Y):
        a = a.cut(cyl(HULL_OD + 8, 30, (x, y, 0), "x"))
    return a


def eye(s):
    """Camera on an eye stalk."""
    base, tip = cq.Vector(262, s * 50, 92), cq.Vector(300, s * 70, 160)
    d = tip - base
    stalk = cq.Workplane().add(cq.Solid.makeCylinder(11, d.Length, base, d.normalized()))
    stalk = stalk.union(cq.Workplane().add(cq.Solid.makeCylinder(17, 10, base, d.normalized())))
    ball = cq.Workplane().add(cq.Solid.makeSphere(20, tip, angleDegrees1=-90, angleDegrees2=90, angleDegrees3=360))
    lens_ = cq.Workplane().add(cq.Solid.makeSphere(10, tip + cq.Vector(15, s * 4, 3), angleDegrees1=-90,
                                                   angleDegrees2=90, angleDegrees3=360))
    return stalk, ball, lens_


def camera_bar():
    c = box(40, 170, 46, (302, 0, 0), 14, "|X")
    for y in (-60, -20, 20, 60):
        c = c.cut(cyl(26, 16, (322, y, 0), "x"))
    return c


def lens(y, d=22):
    return cyl(d, 8, (318, y, 0), "x").faces(">X").fillet(3)


# ------------------------------------------------------------------ thrusters
def thruster(y):
    cx, cz = -335.0, 62.0
    duct = cyl(108, 52, (cx, y, cz), "x").cut(cyl(94, 54, (cx, y, cz), "x")).faces("<X or >X").chamfer(2)
    for a in (90, 210, 330):
        spoke = box(8, 48, 6, (0, 24, 0)).rotate((0, 0, 0), (1, 0, 0), a)
        duct = duct.union(spoke.translate((cx + 16, y, cz)))
    duct = duct.union(cyl(34, 40, (cx + 8, y, cz), "x"))
    prop = cyl(24, 20, (cx - 20, y, cz), "x").faces("<X").fillet(9)
    for i in range(3):
        blade = (cq.Workplane("YZ").center(0, 27).ellipse(15, 19).extrude(3)
                 .rotate((0, 0, 0), (0, 0, 1), 32).rotate((0, 0, 0), (1, 0, 0), 120 * i))
        prop = prop.union(blade.translate((cx - 22, y, cz)))
    bracket = box(20, 40, 8, (cx + 8, y, cz - 58), 3).union(box(12, 12, 14, (cx + 8, y, cz - 50)))
    bracket = bracket.union(box(62, 26, 10, (cx + 38, y, cz - 66), 3))
    bracket = bracket.union(box(14, 26, 62, (cx + 68, y, cz - 40), 3))
    return duct, prop, bracket


# ------------------------------------------------------------------ claws
def claw(s):
    """Arm, palm with a fixed finger, and a moving finger. s = +1 left, -1 right."""
    place = lambda w: cq.Workplane().add([v.scale(1.3) for v in w.vals()]).rotate((0, 0, 0), (0, 0, 1), s * 8).translate((262, s * 178, -38))
    flip = lambda pts: [(x, s * y) for x, y in pts]       # +y is outboard on both sides
    slab = lambda pts, h: cq.Workplane("XY").polyline(flip(pts)).close().extrude(h).translate((0, 0, -h / 2))
    arm = cyl(40, 70, (38, -s * 8, 0), "x").union(cyl(54, 52, (0, -s * 14, 0), "z")).union(cyl(48, 44, (76, 0, 0), "z"))
    palm = slab([(78, -20), (108, -44), (158, -48), (186, -30), (188, 2), (176, 30), (140, 46), (100, 38), (78, 18)], 62)
    palm = palm.faces(">Z or <Z").chamfer(17)
    fixed = [(178, -36), (214, -34), (248, -24), (272, -4), (256, -6), (246, -12), (240, -4), (230, -15),
             (222, -8), (212, -18), (202, -11), (192, -18), (180, -12)]
    moving = [(172, 26), (208, 38), (244, 34), (268, 14), (276, -8), (260, 6), (248, 10), (240, 2),
              (230, 14), (220, 8), (210, 16), (198, 10), (186, 16), (174, 6)]
    fingers = slab(fixed, 26).faces(">Z or <Z").chamfer(4).union(slab(moving, 24).faces(">Z or <Z").chamfer(4))
    return place(arm), place(palm), place(fingers)


# ------------------------------------------------------------------ leg (local +y points outward)
def boot(at, axis):
    """Rubber bellows over a joint's shaft seal."""
    b = None
    for k, d in ((-5, 36), (0, 42), (5, 36)):
        off = tuple(c + k * (axis == a) for c, a in zip(at, "xyz"))
        ring = cyl(d, 5.4, off, axis)
        b = ring if b is None else b.union(ring)
    return b


def femur_cover():
    """Crab-like upper shell on the thigh."""
    w = 2 * (ACT_L / 2 + 8) + 2
    c = cq.Workplane("YZ").polyline([(14, 20), (52, 41), (112, 43), (156, 22), (140, 22), (108, 33), (56, 31),
                                     (30, 20)]).close().extrude(w).translate((-w / 2, 0, 0))
    return c.edges("|X").fillet(3)


def coxa_bracket():
    b = None
    for z in (ACT_L / 2 + 5, -ACT_L / 2 - 5):
        tab = cyl(46, 6, (0, 0, z)).union(box(34, 46, 6, (0, 23, z)))
        b = tab if b is None else b.union(tab)
    b = b.union(box(34, 8, ACT_L + 16, (0, 39, 0), 3, "|X"))
    return b.union(cyl(46, 8, (0, 44, 0), "y"))


def femur_plate(x):
    p = (cq.Workplane("YZ").center(FEMUR / 2, 0).slot2D(FEMUR + 44, 44).extrude(5))
    p = p.cut(cq.Workplane("YZ").center(FEMUR / 2, 0).slot2D(78, 18).extrude(5))
    for y in (0, FEMUR):
        p = p.cut(cq.Workplane("YZ").center(y, 0).circle(11.5).extrude(5))
        ring = [(y + 17 * math.cos(a), 17 * math.sin(a)) for a in (math.pi / 4 + i * math.pi / 2 for i in range(4))]
        p = p.cut(cq.Workplane("YZ").pushPoints(ring).circle(2.2).extrude(5))
    return p.translate((x - 2.5, 0, 0))


def shin():
    """Yoke around the knee actuator that blends into one stiff blade."""
    outline = [(-12, -26), (20, -30), (90, -36), (170, -30), (268, -15), (268, 15), (150, 22), (60, 28), (-12, 26)]
    blade = cq.Workplane("YZ").polyline(outline).close().extrude(2 * (ACT_L / 2 + 9), both=False)
    blade = blade.translate((-(ACT_L / 2 + 9), 0, 0))
    blade = blade.cut(box(ACT_L + 6, 92, 90, (0, 6, 0)))                 # actuator pocket
    for s in (1, -1):                                                    # thin the lower blade
        blade = blade.cut(box(60, 230, 90, (s * 37, 52 + 115 + 8, 0)))
    blade = blade.cut(cyl(22, 100, (0, 0, 0), "x"))
    slot = cq.Workplane("YZ").center(150, -3).slot2D(120, 20, angle=2).extrude(60, both=True)
    return blade.cut(slot)


def foot():
    stem = cyl(22, 26, (0, TIBIA - 34, 0), "y")
    pad = cyl(44, 16, (0, TIBIA - 8, 0), "y").union(
        cq.Workplane().add(cq.Solid.makeSphere(22, cq.Vector(0, TIBIA, 0), angleDegrees1=-90, angleDegrees2=90)))
    for k in (-10, -3, 4):                                               # concentric tread
        ring = cyl(52, 2.6, (0, TIBIA + k, 0), "y").cut(cyl(38, 2.6, (0, TIBIA + k, 0), "y"))
        pad = pad.cut(ring)
    return stem.union(pad)


# ------------------------------------------------------------------ underwater equipment
def sensor_head():
    """Belly-mounted inspection head that looks down at the pipe."""
    z = -PLATE_Z - PLATE_T
    frame = box(26, 16, 105, (70, 0, z - 52), 4).union(box(26, 16, 105, (-70, 0, z - 52), 4))
    frame = frame.union(box(200, 120, 16, (0, 0, z - 110), 14))
    probes = None
    for y in (-42, -14, 14, 42):                      # ultrasonic wall-thickness array
        t = cyl(22, 44, (30, y, z - 138)).faces("<Z").chamfer(3)
        probes = t if probes is None else probes.union(t)
    cam = box(56, 70, 34, (-52, 0, z - 134), 8).cut(cyl(28, 8, (-52, 0, z - 150)))
    lights = cyl(30, 22, (-52, 56, z - 128)).union(cyl(30, 22, (-52, -56, z - 128)))
    probe = cyl(8, 90, (88, 0, z - 145)).union(cq.Workplane().add(
        cq.Solid.makeCone(1, 7, 22, cq.Vector(88, 0, z - 195), cq.Vector(0, 0, 1))))
    probe = probe.union(box(30, 14, 10, (86, 0, z - 110)))
    return frame, probes, cam, lights, probe


def top_gear():
    """Acoustic modem (radio does not work underwater) and a recovery lifting eye."""
    top = SHELL_TOP
    modem = cyl(30, 70, (-165, 0, top)).union(cyl(52, 46, (-165, 0, top + 46)).faces(">Z").fillet(18))
    eye = cq.Workplane("XZ").center(105, top + 24).circle(30).circle(18).extrude(7, both=True)
    eye = eye.union(box(70, 30, 12, (105, 0, top - 2), 4))
    return modem, eye


def compensator():
    """Spring-loaded oil bladder that keeps the joint actuators at ambient pressure."""
    c = cyl(62, 120, (-232, 0, 0), "y")
    for y in range(-45, 46, 15):
        c = c.cut(cyl(64, 5, (-232, y, 0), "y").cut(cyl(52, 5, (-232, y, 0), "y")))
    return c.union(cyl(70, 8, (-232, 64, 0), "y")).union(cyl(70, 8, (-232, -64, 0), "y"))


def anode(x, y):
    """Sacrificial zinc anode, bonded to the aluminium parts."""
    return box(70, 26, 14, (x, y, -PLATE_Z - PLATE_T - 7), 7)


def cable(x, s):
    """Oil-filled cable from a hull penetrator to a yaw actuator."""
    start = cq.Vector(155 if x >= 0 else -155, s * 66, 24)
    mid = cq.Vector(x * 0.75 + (40 if x == 0 else 0), s * 128, 50)
    end = cq.Vector(x, s * (HIP_Y - 6), 34)
    path = cq.Workplane().add(cq.Edge.makeSpline([start, mid, end]))
    profile = cq.Workplane().add(cq.Wire.makeCircle(5, start, cq.Edge.makeSpline([start, mid, end]).tangentAt(0)))
    return profile.toPending().sweep(path, isFrenet=True)


# ------------------------------------------------------------------ assembly
def parts():
    out = []
    add = lambda *a, **k: out.append(Part(*a, **k))
    add("bottom_plate", "torso", frame_plate(-PLATE_Z - PLATE_T), "hdpe", "black", explode=(0, 0, -170))
    add("top_plate", "torso", frame_plate(PLATE_Z, window=True), "hdpe", "shell", explode=(0, 0, 170))
    for name, y, what, inside in (("battery", HULL_Y, "battery pack 1 kWh", 5.4),
                                  ("electronics", -HULL_Y, "computer and drivers", 1.4)):
        envelope = math.pi * (HULL_OD / 2000) ** 2 * HULL_L / 1000
        add(f"{name}_hull", "torso", hull_tube(y), "al_6061", "anodised",
            displaced=envelope, explode=(0, y * 2.2, 0))
        add(f"{name}_contents", "torso", cyl(HULL_OD - 16, HULL_L - 60, (0, y, 0), "x"), "pom", "board",
            mass=inside, displaced=0, explode=(0, y * 4.2, 0))
        for s, end in ((1, "front"), (-1, "rear")):
            add(f"{name}_cap_{end}", "torso", end_cap(y, s), "al_6061", "steel",
                explode=(s * 190, y * 2.2, 0))
    for i, x in enumerate((95, -95)):
        add(f"hull_saddle_{i}", "torso", saddle(x), "pom", "black", explode=(0, 0, 0))
    add("buoyancy_foam", "torso", foam_block(), "foam", "shell", explode=(0, 0, 330))
    add("carapace", "torso", carapace(), "hdpe", "shell", mass=1.8, explode=(0, 0, 500))
    add("carapace_ridges", "torso", carapace_ridges(), "foam", "shell", explode=(0, 0, 500))
    for name, front in (("front_apron", True), ("rear_apron", False)):
        add(name, "torso", apron(front), "hdpe", "shell", explode=(150 if front else -150, 0, 0))
    for side, s in (("left", 1), ("right", -1)):
        stalk, ball, lens_ = eye(s)
        add(f"eye_stalk_{side}", "torso", stalk, "pom", "shell_dark", explode=(280, s * 90, 260))
        add(f"eye_{side}", "torso", ball, "acrylic", "black", mass=0.15, explode=(280, s * 90, 260))
        add(f"eye_lens_{side}", "torso", lens_, "acrylic", "glass", explode=(300, s * 90, 260))
    add("camera_housing", "torso", camera_bar(), "al_6061", "ivory", mass=0.75, explode=(260, 0, 0))
    for i, y in enumerate((-60, 60)):
        add(f"lamp_{i}", "torso", lens(y), "acrylic", "lamp", explode=(310, 0, 0))
    for i, y in enumerate((-20, 20)):
        add(f"camera_lens_{i}", "torso", lens(y), "acrylic", "black", explode=(310, 0, 0))
    for i, y in enumerate((74, -74)):
        duct, prop, bracket = thruster(y)
        add(f"thruster_{i}_duct", "torso", duct, "pom", "black", mass=0.36, explode=(-190, y, 0))
        add(f"thruster_{i}_prop", "torso", prop, "pom", "steel", explode=(-290, y, 0))
        add(f"thruster_{i}_bracket", "torso", bracket, "al_6061", "anodised", explode=(-110, y, 0))
    for side, s in (("left", 1), ("right", -1)):
        arm, body, jaws = claw(s)
        add(f"claw_{side}_arm", "torso", arm, "al_6061", "steel", mass=0.6, explode=(150, s * 120, -60))
        add(f"claw_{side}_body", "torso", body, "hdpe", "shell", explode=(250, s * 150, -60))
        add(f"claw_{side}_fingers", "torso", jaws, "pom", "ivory", explode=(360, s * 170, -60))
    frame, probes, cam, lights, probe = sensor_head()
    add("sensor_frame", "torso", frame, "al_6061", "steel", explode=(0, 0, -290))
    add("ut_probe_array", "torso", probes, "pom", "ivory", mass=0.5, explode=(60, 0, -390))
    add("pipe_camera", "torso", cam, "al_6061", "anodised", mass=0.35, explode=(-90, 0, -390))
    add("pipe_lights", "torso", lights, "al_6061", "lamp", mass=0.2, explode=(-90, 0, -440))
    add("cp_probe", "torso", probe, "ss_316", "anodised", explode=(150, 0, -340))
    modem, eyelet = top_gear()
    add("acoustic_modem", "torso", modem, "pom", "black", mass=0.6, explode=(-90, 0, 500))
    add("lifting_eye", "torso", eyelet, "ss_316", "steel", explode=(90, 0, 500))
    add("oil_compensator", "torso", compensator(), "pom", "black", mass=0.5, explode=(-300, 0, -40))
    for i, (x, y) in enumerate(((165, 100), (165, -100), (-165, 100), (-165, -100))):
        add(f"anode_{i}", "torso", anode(x, y), "zinc", "ivory", explode=(x * 0.6, y, -260))
    for x_i, x in enumerate(HIP_X):
        for s, side in ((1, "L"), (-1, "R")):
            add(f"cable_{side}{x_i}", "torso", cable(x, s), "rubber", "black", explode=(x * 0.15, s * 75, 60))
            add(f"yaw_actuator_{side}{x_i}", "torso", actuator((x, s * HIP_Y, 0), "z"), "al_6061", "anodised",
                mass=0.42, displaced=math.pi * 0.03 ** 2 * 0.06, explode=(x * 0.25, s * 130, 0))

    can = math.pi * (ACT_D / 2000) ** 2 * ACT_L / 1000
    add("coxa_bracket", "coxa", coxa_bracket(), "al_6061", "steel", explode=(0, 40, 0))
    add("hip_actuator", "coxa", actuator((0, COXA, 0), "x"), "al_6061", "anodised",
        mass=0.42, displaced=can, explode=(0, 90, 0))
    for s, tag in ((1, "outer"), (-1, "inner")):
        add(f"femur_plate_{tag}", "femur", femur_plate(s * (ACT_L / 2 + 5.5)), "al_5083", "steel",
            explode=(s * 45, 0, 0))
    spacers = cyl(12, ACT_L + 6, (0, 55, -14), "x").union(cyl(12, ACT_L + 6, (0, 115, 14), "x"))
    add("femur_spacers", "femur", spacers, "ss_316", "anodised")
    add("knee_actuator", "femur", actuator((0, FEMUR, 0), "x"), "al_6061", "anodised",
        mass=0.42, displaced=can, explode=(0, 0, 80))
    add("hip_boots", "coxa", boot((ACT_L / 2 + 7, COXA, 0), "x").union(boot((-ACT_L / 2 - 7, COXA, 0), "x")),
        "rubber", "black")
    add("femur_cover", "femur", femur_cover(), "hdpe", "shell", explode=(0, 0, 112))
    add("knee_boots", "femur", boot((ACT_L / 2 + 14, FEMUR, 0), "x").union(boot((-ACT_L / 2 - 14, FEMUR, 0), "x")),
        "rubber", "black")
    add("shin", "tibia", shin(), "hdpe", "shell", explode=(0, 40, 0))
    add("foot_pad", "tibia", foot(), "rubber", "rubber", explode=(0, 110, 0))
    return out


def main():
    out = Path(__file__).resolve().parent / "step"
    out.mkdir(exist_ok=True)
    ps = parts()
    colours = {"shell": (0.7, 0.12, 0.08), "anodised": (0.2, 0.22, 0.25), "steel": (0.6, 0.62, 0.65),
               "black": (0.06, 0.06, 0.07), "rubber": (0.05, 0.05, 0.05), "ivory": (0.85, 0.83, 0.75),
               "glass": (0.2, 0.6, 0.8), "shell_dark": (0.45, 0.06, 0.05), "lamp": (0.9, 0.95, 1), "board": (0.1, 0.45, 0.35)}
    body = cq.Assembly(name="krabby_body")
    leg = cq.Assembly(name="krabby_leg")
    offset = {"coxa": (0, 0, 0), "femur": (0, COXA, 0), "tibia": (0, COXA + FEMUR, 0)}
    for p in ps:
        target, at = (body, (0, 0, 0)) if p.body == "torso" else (leg, offset[p.body])
        target.add(p.shape, name=p.name, loc=cq.Location(cq.Vector(*at)), color=cq.Color(*colours[p.finish]))
    full = cq.Assembly(name="krabby")
    full.add(body, name="body")
    for i, x in enumerate(HIP_X):
        for s, side in ((1, "L"), (-1, "R")):
            full.add(leg, name=f"leg_{side}{i}",
                     loc=cq.Location(cq.Vector(x, s * HIP_Y, 0), cq.Vector(0, 0, 1), 0 if s > 0 else 180))
    body.save(str(out / "body.step"))
    leg.save(str(out / "leg.step"))
    full.save(str(out / "krabby.step"))
    for f in sorted(out.iterdir()):
        print(f.name, f"{f.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
