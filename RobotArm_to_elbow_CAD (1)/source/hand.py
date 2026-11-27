"""Full robot hand built from the finger design in the 'Automation Engineer' SolidWorks tutorial.
Units mm. CAD frame: Z = up (wrist -> fingertips), X = across palm (thumb on +X), -Y = palm side.
Right hand seen from the back.
"""
import cadquery as cq
import math, os, json, base64
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

KN_R, HOLE_D, PIN_D = 3.0, 2.8, 2.7
TONGUE_W, GAP = 5.0, 5.4
CLR_R = KN_R + 0.4
GROOVE_W, GROOVE_D = 2.5, 0.5
JY, JZ = -1.5, 1.5


def ellipse_loft(a0, b0, a1, b1, h, z0=0):
    return (cq.Workplane("XY").workplane(offset=z0).ellipse(a0 / 2, b0 / 2)
            .workplane(offset=h).ellipse(a1 / 2, b1 / 2).loft(ruled=True))


def x_cyl(r, x0, x1, y, z):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).center(y, z).circle(r).extrude(x1 - x0)


def yz_prism(pts, w, xc=0):
    return cq.Workplane("YZ", origin=(xc - w / 2, 0, 0)).polyline(pts).close().extrude(w)


def clevis_x(a_bot):
    return a_bot / 2 * 0.62


def segment(a_bot, b_bot, a_top, b_top, h, top_joint=True, bottom_joint=True):
    body = ellipse_loft(a_bot, b_bot, a_top, b_top, h)
    if bottom_joint:
        body = body.cut(yz_prism([(JY, -0.01), (JY - 20, 19.99), (-40, 20), (-40, -1), (JY, -1)], 60))
        xo = clevis_x(a_bot)
        body = body.cut(x_cyl(CLR_R, -GAP / 2, GAP / 2, JY, -JZ))
        for s in (-1, 1):
            x0, x1 = sorted((s * GAP / 2, s * xo))
            body = body.union(x_cyl(KN_R, x0, x1, JY, -JZ))
        body = body.cut(x_cyl(HOLE_D / 2, -30, 30, JY, -JZ))
    if top_joint:
        body = body.cut(yz_prism([(JY, h + 0.01), (JY - 20, h - 19.99), (-40, h - 20), (-40, h + 1), (JY, h + 1)], 60))
        zt = h + JZ
        for s in (-1, 1):
            x0, x1 = sorted((s * (TONGUE_W / 2 + 0.2), s * 30))
            body = body.cut(x_cyl(CLR_R, x0, x1, JY, zt))
        body = body.union(x_cyl(KN_R, -TONGUE_W / 2, TONGUE_W / 2, JY, zt))
        body = body.cut(x_cyl(HOLE_D / 2, -30, 30, JY, zt))
    # tendon channel on palm face
    yb, yt = -b_bot / 2, -b_top / 2
    f = lambda z, off: yb + (yt - yb) * z / h + off
    z0 = 7.5 if bottom_joint else 2
    z1 = h - 7.5 if top_joint else h - 1
    body = body.cut(yz_prism([(f(z0, -2), z0), (f(z1, -2), z1), (f(z1, GROOVE_D), z1), (f(z0, GROOVE_D), z0)], GROOVE_W))
    return body


def tip(a_bot, b_bot, a_top, b_top, h, hd):
    body = segment(a_bot, b_bot, a_top, b_top, h, top_joint=False)
    a, b = a_top / 2, b_top / 2
    loft = cq.Workplane("XY").workplane(offset=h).ellipse(a, b)
    prev = 0
    for t in [0.35, 0.6, 0.8, 0.93, 0.99]:
        k = math.sqrt(max(1 - t * t, 0.02))
        loft = loft.workplane(offset=hd * (t - prev)).ellipse(a * k, b * k)
        prev = t
    return body.union(loft.loft(ruled=False))


# ---------------- finger table ----------------
# s = cross-section scale; L = (proximal, middle, tip) body heights
FINGERS = {
    "index":  dict(x=11,  s=0.95, L=(30, 21, 17)),
    "middle": dict(x=-11, s=1.00, L=(33, 23, 18)),
    "ring":   dict(x=-33, s=0.95, L=(31, 22, 17)),
    "pinky":  dict(x=-55, s=0.82, L=(24, 17, 15)),
}
# shift so the four fingers sit centred on the palm
for f in FINGERS.values():
    f["x"] += 22
THUMB = dict(s=1.05, L=(26, 19))


def finger_parts(s, L):
    segs = [
        ("prox", (22 * s, 17 * s, 20.5 * s, 15.8 * s, L[0])),
        ("mid", (20.5 * s, 15.8 * s, 18.5 * s, 14.2 * s, L[1])),
    ]
    out = [(n, segment(*p), p) for n, p in segs]
    tp = (17 * s, 13.5 * s, 15.2 * s, 12 * s, L[2])
    out.append(("tip", tip(*tp, 6 * s), tp))
    return out


def thumb_parts(s, L):
    p = (22 * s, 17 * s, 19.5 * s, 15 * s, L[0])
    tp = (18.5 * s, 14.5 * s, 16 * s, 12.5 * s, L[1])
    return [("prox", segment(*p), p), ("tip", tip(*tp, 6.5 * s), tp)]


# ---------------- palm ----------------
HP = 78                    # palm height
PW_TOP, PW_BOT, PD = 92, 70, 26


def rrect(w, d, r, z):
    return cq.Sketch().rect(w, d).vertices().fillet(r).moved(cq.Location(cq.Vector(0, 0, z)))


palm = cq.Workplane("XY").placeSketch(rrect(PW_BOT, PD - 2, 10, 0), rrect(PW_TOP, PD, 11, HP)).loft()
# knuckle-line bevel on palm side
palm = palm.cut(yz_prism([(JY, HP + 0.01), (JY - 30, HP - 29.99), (-60, HP - 30), (-60, HP + 1), (JY, HP + 1)], 200))

# thumb mount stub (CMC base), tilted out to +X and turned toward the palm
STUB_H = 14
stub = segment(22, 17, 20, 15.5, STUB_H, top_joint=True, bottom_joint=False)
stub = stub.union(ellipse_loft(22, 17, 22, 17, 14, z0=-14))
THUMB_T = (34, -5, 24)
THUMB_RY, THUMB_RZ = 48, -40
thumb_loc = (cq.Location(cq.Vector(*THUMB_T)) * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), THUMB_RZ)
             * cq.Location(cq.Vector(), cq.Vector(0, 1, 0), THUMB_RY))
palm = palm.union(stub.val().moved(thumb_loc))
# fill the thumb pin clearance where it bites into the palm side again
for name, f in FINGERS.items():
    xc, s = f["x"], f["s"]
    xo = clevis_x(22 * s)
    for sg in (-1, 1):
        x0, x1 = sorted((xc + sg * (TONGUE_W / 2 + 0.2), xc + sg * (xo + 0.6)))
        palm = palm.cut(x_cyl(CLR_R, x0, x1, JY, HP + JZ))
    palm = palm.union(x_cyl(KN_R, xc - TONGUE_W / 2, xc + TONGUE_W / 2, JY, HP + JZ))
    palm = palm.cut(x_cyl(HOLE_D / 2, xc - 15, xc + 15, JY, HP + JZ))
    # tendon tube from wrist cavity to knuckle
    palm = palm.cut(cq.Workplane("XY").workplane(offset=20).center(xc, -7).circle(1.6).extrude(HP))

# wrist: hollow elliptical stub + bolt flange; cavity collects tendons
wrist = ellipse_loft(54, 24, 60, 25, 16, z0=-16)
flange = cq.Workplane("XY").workplane(offset=-20).ellipse(36, 17).extrude(4)
palm = palm.union(wrist).union(flange)
palm = palm.cut(cq.Workplane("XY").workplane(offset=-21).ellipse(22, 8).extrude(45))
# tendon manifold: lets the four finger tubes drain into the wrist cavity
palm = palm.cut(cq.Workplane("XY").workplane(offset=12).center(0, -4).sketch()
                .rect(68, 14).vertices().fillet(5).finalize().extrude(11))
for ang in (0, 90, 180, 270):
    x, y = 30 * math.cos(math.radians(ang)), 13 * math.sin(math.radians(ang))
    palm = palm.cut(cq.Workplane("XY").workplane(offset=-21).center(x, y).circle(1.7).extrude(8))
# palm-side shallow pocket (grip pad recess)
palm = palm.cut(cq.Workplane("XZ", origin=(0, -PD / 2 + 1.2, 0)).center(0, 45).sketch()
                .rect(56, 34).vertices().fillet(8).finalize().extrude(-5))

# ---------------- build all parts ----------------
parts = {"palm": palm}
chains = {}
for name, f in FINGERS.items():
    ps = finger_parts(f["s"], f["L"])
    chains[name] = []
    for seg, shape, p in ps:
        key = f"{name}_{seg}"
        parts[key] = shape
        chains[name].append(dict(key=key, h=p[4], pin=2 * clevis_x(p[0]) + 0.0))
ps = thumb_parts(THUMB["s"], THUMB["L"])
chains["thumb"] = []
for seg, shape, p in ps:
    key = f"thumb_{seg}"
    parts[key] = shape
    chains["thumb"].append(dict(key=key, h=p[4], pin=2 * clevis_x(p[0])))

for n, p in parts.items():
    v = p.val()
    bb = v.BoundingBox()
    print(f"{n:14s} valid={v.isValid()} vol={v.Volume():8.0f}  {bb.xlen:5.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}")
    cq.exporters.export(p, f"{OUT}/{n}.step")
    cq.exporters.export(p, f"{OUT}/{n}.stl", tolerance=0.05, angularTolerance=0.2)

# pins (one STL per length)
pin_lengths = sorted({round(c["pin"], 1) for ch in chains.values() for c in ch})
for L in pin_lengths:
    pn = x_cyl(PIN_D / 2, -L / 2, L / 2, 0, 0)
    cq.exporters.export(pn, f"{OUT}/pin_D2.7x{L}.stl", tolerance=0.03)
    cq.exporters.export(pn, f"{OUT}/pin_D2.7x{L}.step")

# ---------------- assembly (open hand) ----------------
grey, orange = cq.Color(0.42, 0.44, 0.49), cq.Color(1.0, 0.31, 0.0)
asm = cq.Assembly(name="RobotHand")
asm.add(palm, name="palm", color=cq.Color(0.30, 0.32, 0.36))


def add_chain(name, chain, base_loc):
    loc = base_loc  # location of joint centre of first joint
    for i, c in enumerate(chain):
        pin = x_cyl(PIN_D / 2, -c["pin"] / 2, c["pin"] / 2, 0, 0)
        asm.add(pin, name=f"{name}_pin{i}", loc=loc, color=orange)
        seg_loc = loc * cq.Location(cq.Vector(0, -JY, JZ))
        asm.add(parts[c["key"]], name=c["key"], loc=seg_loc, color=grey)
        loc = seg_loc * cq.Location(cq.Vector(0, JY, c["h"] + JZ))


for name, f in FINGERS.items():
    add_chain(name, chains[name], cq.Location(cq.Vector(f["x"], JY, HP + JZ)))
add_chain("thumb", chains["thumb"], thumb_loc * cq.Location(cq.Vector(0, JY, STUB_H + JZ)))
asm.save(f"{OUT}/RobotHand_assembly.step")

# ---------------- web viewer data ----------------
from stl import mesh
geo = {}
for n in parts:
    m = mesh.Mesh.from_file(f"{OUT}/{n}.stl")
    geo[n] = base64.b64encode(m.vectors.astype("<f4").tobytes()).decode()
meta = dict(
    JY=JY, JZ=JZ, HP=HP,
    fingers={n: dict(x=f["x"], chain=chains[n]) for n, f in FINGERS.items()},
    thumb=dict(t=THUMB_T, ry=THUMB_RY, rz=THUMB_RZ, stub=STUB_H, chain=chains["thumb"]),
)
json.dump(dict(geo=geo, meta=meta), open(f"{HERE}/hand.json", "w"))
print("pins", pin_lengths)
