"""Forearm to elbow for the robot hand. Run after hand.py.
CAD frame as hand.py: Z up toward fingers, -Y palm side, thumb on +X.
Hand wrist flange underside sits at z = -20.
"""
import cadquery as cq
import math, os, json, base64

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

WALL = 3.0
# (z, X diameter, Y diameter) — tapered wrist, muscle belly, elbow
SECTIONS = [(-26, 66, 32), (-60, 78, 48), (-130, 94, 66), (-200, 92, 64), (-250, 82, 58), (-274, 78, 54)]
Z_TOP, Z_BOT = SECTIONS[0][0], SECTIONS[-1][0]
ELBOW_Z = -302
BOLTS = [(30, 0), (-30, 0), (0, 13), (0, -13)]


def loft(sections, inset=0.0):
    wp = cq.Workplane("XY").workplane(offset=sections[0][0])
    wp = wp.ellipse(sections[0][1] / 2 - inset, sections[0][2] / 2 - inset)
    prev = sections[0][0]
    for z, a, b in sections[1:]:
        wp = wp.workplane(offset=z - prev).ellipse(a / 2 - inset, b / 2 - inset)
        prev = z
    return wp.loft(ruled=False)


outer = loft(SECTIONS)
inner = loft([(z, a, b) for z, a, b in SECTIONS], inset=WALL).translate((0, 0, 0))
# keep 4 mm end caps
cap_cut = cq.Workplane("XY").workplane(offset=Z_BOT + 4).rect(200, 200).extrude((Z_TOP - 4) - (Z_BOT + 4))
shell = outer.cut(inner.intersect(cap_cut))

# wrist cap: tendon passage + bolt holes to the hand flange
shell = shell.cut(cq.Workplane("XY").workplane(offset=Z_TOP - 6).ellipse(22, 8).extrude(8))
for x, y in BOLTS:
    shell = shell.cut(cq.Workplane("XY").workplane(offset=Z_TOP - 6).center(x, y).circle(1.7).extrude(8))
# elbow cap: cable pass-through
shell = shell.cut(cq.Workplane("XY").workplane(offset=Z_BOT - 1).ellipse(14, 8).extrude(6))

# servo spine plate (back side), trimmed to the inner surface
spine = (cq.Workplane("XY").workplane(offset=-262).center(0, 13.5).rect(100, 3).extrude(196)).intersect(inner)
shell = shell.union(spine)

# back vents (+Y side), five slots
for i in range(5):
    z = -95 - i * 26
    v = cq.Workplane("XZ", origin=(0, 60, 0)).center(0, z).slot2D(46, 5).extrude(30)
    shell = shell.cut(v)

# palm-side service window -> separate cover
win = cq.Workplane("XZ", origin=(0, 0, 0)).center(0, -160).sketch().rect(62, 176).vertices().fillet(14).finalize().extrude(60)
cover = shell.intersect(win)
forearm = shell.cut(win)
# cover screw bosses (visual heads)
for x, z in [(-24, -84), (24, -84), (-24, -236), (24, -236)]:
    pass

# elbow lugs (forearm side)
for s in (-1, 1):
    x0, x1 = sorted((s * 29.5, s * 36))
    lug = (cq.Workplane("YZ", origin=(x0, 0, 0)).center(0, (Z_BOT + 6 + ELBOW_Z) / 2)
           .rect(34, (Z_BOT + 6) - ELBOW_Z).extrude(x1 - x0))
    lug = lug.union(cq.Workplane("YZ", origin=(x0, 0, 0)).center(0, ELBOW_Z).circle(17).extrude(x1 - x0))
    lug = lug.cut(cq.Workplane("YZ", origin=(x0 - 1, 0, 0)).center(0, ELBOW_Z).circle(5.2).extrude(x1 - x0 + 2))
    forearm = forearm.union(lug)

# wrist rotator ring (between hand flange and forearm)
ring = (cq.Workplane("XY").workplane(offset=-26).ellipse(36, 17).extrude(6)
        .cut(cq.Workplane("XY").workplane(offset=-27).ellipse(22, 8).extrude(8)))
for x, y in BOLTS:
    ring = ring.cut(cq.Workplane("XY").workplane(offset=-27).center(x, y).circle(1.7).extrude(8))

# elbow hub (upper-arm connector) + axle
hub = cq.Workplane("YZ", origin=(-29, 0, 0)).center(0, ELBOW_Z).circle(15).extrude(58)
hub = hub.union(cq.Workplane("XY").workplane(offset=ELBOW_Z - 55).ellipse(27, 24).extrude(55))
hub = hub.cut(cq.Workplane("YZ", origin=(-40, 0, 0)).center(0, ELBOW_Z).circle(5.1).extrude(80))
hub = hub.cut(cq.Workplane("XY").workplane(offset=ELBOW_Z - 56).ellipse(20, 17).extrude(40))
axle = cq.Workplane("YZ", origin=(-40, 0, 0)).center(0, ELBOW_Z).circle(5).extrude(80)


# ---------- servos (standard 40 x 20 x 38 size), stacked, horns alternate sides ----------
def servo(side):
    body = cq.Workplane("XY").box(38, 20, 40)
    ears = cq.Workplane("XY").box(2.5, 18, 54).translate((side * 7, 0, 0))
    for zz in (-24, 24):
        ears = ears.cut(cq.Workplane("YZ", origin=(-30, 0, 0)).center(-5, zz).circle(1.6).extrude(60))
        ears = ears.cut(cq.Workplane("YZ", origin=(-30, 0, 0)).center(5, zz).circle(1.6).extrude(60))
    s = body.union(ears)
    boss = cq.Workplane("YZ", origin=(side * 19 if side > 0 else -21, 0, 0)).center(0, 10).circle(6).extrude(2)
    return s.union(boss)


def pulley(side):
    x0 = 21 if side > 0 else -27
    p = cq.Workplane("YZ", origin=(x0, 0, 0)).center(0, 10).circle(10).extrude(6)
    p = p.cut(cq.Workplane("YZ", origin=(x0 + 1.8, 0, 0)).center(0, 10).circle(10.5).circle(8.2).extrude(2.4))
    p = p.cut(cq.Workplane("YZ", origin=(x0 - 1, 0, 0)).center(0, 10).circle(1.5).extrude(8))
    for k in range(4):
        a = k * math.pi / 2 + math.pi / 4
        p = p.cut(cq.Workplane("YZ", origin=(x0 - 1, 0, 0)).center(4.6 * math.cos(a), 10 + 4.6 * math.sin(a)).circle(1.6).extrude(8))
    return p


SERVO_Z = [-76, -117, -158, -199, -240]
SERVO_Y = 1.5
servos, pulleys, tendons = [], [], []
FINGER_X = {"thumb": 40, "index": 33, "middle": 11, "ring": -11, "pinky": -33}
for i, (fname, zc) in enumerate(zip(FINGER_X, SERVO_Z)):
    side = 1 if i % 2 == 0 else -1
    servos.append(servo(side).translate((0, SERVO_Y, zc)))
    pulleys.append(pulley(side).translate((0, SERVO_Y, zc)))
    # tendon: from pulley groove top to wrist passage
    start = cq.Vector(side * 24, SERVO_Y - 9, zc + 10)
    end = cq.Vector(FINGER_X[fname] * 0.45, -5, Z_TOP - 2)
    d = end - start
    t = (cq.Workplane(cq.Plane(origin=start, xDir=d.cross(cq.Vector(1, 0, 0)).normalized()
                                if abs(d.normalized().x) < 0.9 else cq.Vector(0, 1, 0), normal=d.normalized()))
         .circle(0.6).extrude(d.Length))
    tendons.append(t)

servo_all = servos[0]
for s in servos[1:]:
    servo_all = servo_all.union(s)
pulley_all = pulleys[0]
for p in pulleys[1:]:
    pulley_all = pulley_all.union(p)
tendon_all = tendons[0]
for t in tendons[1:]:
    tendon_all = tendon_all.union(t)

arm_parts = {"forearm": forearm, "forearm_cover": cover, "wrist_ring": ring, "elbow_hub": hub,
             "elbow_axle": axle, "servo_single": servo(1), "pulley_single": pulley(1)}
for n, p in arm_parts.items():
    v = p.val()
    bb = v.BoundingBox()
    print(f"{n:14s} valid={v.isValid()} vol={v.Volume():9.0f}  {bb.xlen:5.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}")
    cq.exporters.export(p, f"{OUT}/{n}.step")
    cq.exporters.export(p, f"{OUT}/{n}.stl", tolerance=0.08, angularTolerance=0.25)
for n, p in {"servos_placed": servo_all, "pulleys_placed": pulley_all, "tendons_placed": tendon_all}.items():
    cq.exporters.export(p, f"{OUT}/{n}.stl", tolerance=0.08, angularTolerance=0.3)
    cq.exporters.export(p, f"{OUT}/{n}.step")

# ---------- full-arm assembly STEP (hand assembly + forearm) ----------
asm = cq.Assembly(name="RobotArm_to_elbow")
hand = cq.importers.importStep(f"{OUT}/RobotHand_assembly.step")
asm.add(hand, name="hand", color=cq.Color(0.42, 0.44, 0.49))
white, dark, orange = cq.Color(0.92, 0.92, 0.9), cq.Color(0.2, 0.21, 0.23), cq.Color(1, 0.31, 0)
asm.add(forearm, name="forearm", color=white)
asm.add(cover, name="forearm_cover", color=white)
asm.add(ring, name="wrist_ring", color=dark)
asm.add(hub, name="elbow_hub", color=dark)
asm.add(axle, name="elbow_axle", color=orange)
asm.add(servo_all, name="servos", color=cq.Color(0.1, 0.1, 0.12))
asm.add(pulley_all, name="pulleys", color=orange)
asm.add(tendon_all, name="tendons", color=cq.Color(0.95, 0.95, 0.95))
asm.save(f"{OUT}/RobotArm_to_elbow_assembly.step")

# ---------- viewer data ----------
from stl import mesh
d = json.load(open(f"{HERE}/hand.json"))
for n in ["forearm", "forearm_cover", "wrist_ring", "elbow_hub", "elbow_axle"]:
    m = mesh.Mesh.from_file(f"{OUT}/{n}.stl")
    d["geo"][n] = base64.b64encode(m.vectors.astype("<f4").tobytes()).decode()
for n in ["servos_placed", "pulleys_placed", "tendons_placed"]:
    m = mesh.Mesh.from_file(f"{OUT}/{n}.stl")
    d["geo"][n] = base64.b64encode(m.vectors.astype("<f4").tobytes()).decode()
d["meta"]["elbowZ"] = ELBOW_Z
json.dump(d, open(f"{HERE}/arm.json", "w"))
print("done")
