"""Blender scene for the inchworm crawl (run INSIDE Blender, not with uv).

Input: ``out/blender/crawl_data.npz`` + ``crawl_frames.json`` from
``blender_crawl_export.py``. Builds the cell (materials by function: matte white tube, arms and DexArm links,
gold MLI frame and DexArm base box, dark anodised servos, orange grippers and
print head), a
long stationary tube (older printed sections behind the robot), a procedural
Earth-orbit backdrop (star map, sun-lit textured Earth with cloud shell and a Rayleigh/Mie scattering atmosphere), a fixed 3/4 elevated camera, and keys
the robot motion from the validated AA-45 timeline. Saves a .blend and,
unless --no-render, renders an MP4 (Cycles, 1280x720, 30 fps).

    blender.exe -b --python blender_crawl_scene.py -- --data <dir> [--still N[,N...]] [--samples S] [--no-render]
"""
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def arg(name, default=None):
    return argv[argv.index(name) + 1] if name in argv else default


DATA = arg("--data")
STILL = arg("--still")
NO_RENDER = "--no-render" in argv
FPS = 30
JAW_Y = -0.05   # wrist-frame y below which the wrist mesh is the fixed jaw
# Owner 2026-11-24 storyline: the final layer of the current section finishes
# (during the zoom-in), which triggers the regrip crawl; after the crawl the
# DexArm starts printing the next section on the same tube face.
INTRO = 60           # 2 s zoom-in from far away
P1_START, P1_END = 8, 120         # final layer
RETRACT = 15         # DexArm head to/from its stowed pose
CRAWL = 270          # 9 s crawl cycle
CRAWL_START = P1_END + RETRACT
CRAWL_END = CRAWL_START + CRAWL
P2_START = CRAWL_END + RETRACT
P2_END = P2_START + 112           # first part of the next section
HOLD_END = 20
DURATION = P2_END + HOLD_END

meta = json.load(open(os.path.join(DATA, "crawl_frames.json")))
arr = np.load(os.path.join(DATA, "crawl_data.npz"))
frames = meta["frames"]
n = len(frames)

# --- clean scene -----------------------------------------------------------
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = FPS
scene.frame_start, scene.frame_end = 1, DURATION

# --- materials by function (owner 2026-12-01 restyle) ---------------------
# Only the boom (tube) is white. Colours are sRGB hex converted to linear.
def lin(h):
    c = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c) + (1.0,)


def pbr(name, hexcol, metallic, rough, spec=0.5):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt_ = m.node_tree
    b = nt_.nodes.get("Principled BSDF")
    b.inputs["Base Color"].default_value = lin(hexcol)
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Roughness"].default_value = rough
    b.inputs["Specular IOR Level"].default_value = spec
    return m, nt_, b


def bump(nt_, b, height_socket, strength, distance):
    bm = nt_.nodes.new("ShaderNodeBump")
    bm.inputs["Strength"].default_value = strength
    bm.inputs["Distance"].default_value = distance
    nt_.links.new(height_socket, bm.inputs["Height"])
    nt_.links.new(bm.outputs["Normal"], b.inputs["Normal"])
    return bm


def obj_coords(nt_, scale=(1, 1, 1)):
    tc = nt_.nodes.new("ShaderNodeTexCoord")
    mp = nt_.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = scale
    nt_.links.new(tc.outputs["Object"], mp.inputs["Vector"])
    return mp.outputs["Vector"]


# 1. Matte white printed plastic, untextured (owner 2026-12-01 round 2): the
#    tube, the print beads, both SO-101 arms and the DexArm arm links.
mat, _, _ = pbr("MatteWhite", "E8E8E4", 0.0, 0.8, spec=0.3)

# 2. Gold MLI: the frame and the fixed DexArm base box. Owner round 2: the
#    first look did not read as MLI. Real aluminised-Kapton blanket is a
#    near-mirror amber-gold foil, wrinkled at the scale of centimetres, so in
#    space it shows bright warm glints next to dark brown facets rather than a
#    uniform satin gold. Base colour is the reflectance of the foil (amber,
#    more orange than jewellery gold); roughness low, varying with the creases.
gold, n_, b_ = pbr("GoldMLI", "E7B562", 1.0, 0.16)
wv = n_.nodes.new("ShaderNodeTexVoronoi")  # large creases (~2-3 cm facets)
wv.feature = "F1"
wv.inputs["Scale"].default_value = 35.0
wv.inputs["Randomness"].default_value = 1.0
wn = n_.nodes.new("ShaderNodeTexNoise")  # bends between the creases
wn.inputs["Scale"].default_value = 18.0
wn.inputs["Detail"].default_value = 6.0
wn.inputs["Roughness"].default_value = 0.6
n_.links.new(obj_coords(n_), wn.inputs["Vector"])
wd = n_.nodes.new("ShaderNodeVectorMath"); wd.operation = "MULTIPLY_ADD"  # warp the facets
n_.links.new(wn.outputs["Color"], wd.inputs[0]); wd.inputs[1].default_value = (0.004,) * 3
n_.links.new(obj_coords(n_), wd.inputs[2])
n_.links.new(wd.outputs[0], wv.inputs["Vector"])
wh = n_.nodes.new("ShaderNodeMath"); wh.operation = "MULTIPLY_ADD"
n_.links.new(wv.outputs["Distance"], wh.inputs[0]); wh.inputs[1].default_value = 0.6
n_.links.new(wn.outputs["Fac"], wh.inputs[2])
bump(n_, b_, wh.outputs[0], 0.6, 0.004)
rr = n_.nodes.new("ShaderNodeMapRange")  # roughness 0.10-0.28 across the foil
rr.inputs["To Min"].default_value = 0.10
rr.inputs["To Max"].default_value = 0.28
n_.links.new(wn.outputs["Fac"], rr.inputs["Value"])
n_.links.new(rr.outputs["Result"], b_.inputs["Roughness"])
tint = n_.nodes.new("ShaderNodeMix"); tint.data_type = "RGBA"  # some panels deeper amber
tint.inputs["A"].default_value = lin("E7B562")
tint.inputs["B"].default_value = lin("C88A3C")
n_.links.new(wv.outputs["Color"], tint.inputs["Factor"])
n_.links.new(tint.outputs["Result"], b_.inputs["Base Color"])

# 3. Servos: near-black anodised (camera mounts are matte white, owner round 2).
servo_mat, _, _ = pbr("AnodisedServo", "1E1F22", 0.5, 0.5)

# 4. Grippers, fixed jaws and the DexArm print head: safety orange.
grip, _, _ = pbr("GripperOrange", "FF6A13", 0.0, 0.5)

BODY = {"baseforreal": gold, "B_Fix": gold,
        "EE": grip, "lasercamera": grip,
        "left_gripper": grip, "right_gripper": grip}


def make_mesh(name, link):
    v = arr[f"{link}__v"].astype(float)
    f = arr[f"{link}__f"]
    me = bpy.data.meshes.new(name)
    me.from_pydata(v.tolist(), [], f.tolist())
    me.update()
    me.shade_smooth()
    try:
        me.set_sharpness_by_angle(angle=math.radians(35))
    except Exception:
        pass
    me.materials.append(mat if link == meta["tube_link"] else BODY.get(link, mat))
    idx = np.zeros(len(f), dtype=np.int32)
    mk = f"{link}__m"
    if mk in arr.files and arr[mk].any():
        me.materials.append(servo_mat)
        idx[arr[mk].astype(bool)] = 1
    if link.endswith("_wrist"):  # the fixed jaw (wrist end beyond the servo)
        me.materials.append(grip)
        c = v[f].mean(axis=1)
        idx[(idx == 0) & (c[:, 1] < JAW_Y)] = len(me.materials) - 1
    me.polygons.foreach_set("material_index", idx)
    me.update()
    return me


def mat4(m):
    return Matrix([list(r) for r in m])


robot = bpy.data.collections.new("Robot")
scene.collection.children.link(robot)
tubecol = bpy.data.collections.new("Tube")
scene.collection.children.link(tubecol)

# --- tube: stationary, extended with older sections -------------------------
tube_me = make_mesh("tube_section", meta["tube_link"])
for i, P in enumerate(meta["tube_sections"]):
    ob = bpy.data.objects.new(f"tube_{i:02d}", tube_me)
    ob.matrix_world = mat4(P)
    tubecol.objects.link(ob)


# --- pretend print beads: spirals on the newest tube end face, growing behind
# the nozzle (visual only; beads stay with the tube, which never moves).
hot = bpy.data.materials.new("HotTip")
hot.use_nodes = True
hb = hot.node_tree.nodes.get("Principled BSDF")
hb.inputs["Emission Color"].default_value = (1.0, 0.35, 0.05, 1)
hb.inputs["Base Color"].default_value = (1.0, 0.4, 0.1, 1)
BEAD_R = meta["print"]["bead_r"]
bpy.ops.mesh.primitive_uv_sphere_add(radius=BEAD_R * 1.3, segments=16, ring_count=8)
tip = bpy.context.active_object
tip.name = "HotTip"
tip.data.materials.append(hot)
for coll in tip.users_collection:
    coll.objects.unlink(tip)
tubecol.objects.link(tip)
tip.scale = (0.001,) * 3
tip.keyframe_insert("scale", frame=1)
hb.inputs["Emission Strength"].default_value = 0.0
hb.inputs["Emission Strength"].keyframe_insert("default_value", frame=1)

for pi, (pdata, t0, t1) in enumerate(zip(meta["print"]["prints"],
                                         (P1_START, P2_START), (P1_END, P2_END))):
    pts = pdata["bead_pts"]
    cu = bpy.data.curves.new(f"PrintBead{pi}", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = BEAD_R
    cu.bevel_resolution = 3
    cu.use_fill_caps = True
    sp = cu.splines.new("POLY")
    sp.points.add(len(pts) - 1)
    for i_, p_ in enumerate(pts):
        sp.points[i_].co = (*p_, 1.0)
    ob = bpy.data.objects.new(f"PrintBead{pi}", cu)
    tubecol.objects.link(ob)
    cu.materials.append(mat)
    for t, f in ((1, 0.0), (t0, 0.0), (t1, 1.0)):
        cu.bevel_factor_end = f
        cu.keyframe_insert("bevel_factor_end", frame=t)
    for k in range(0, len(pts), 4):
        tip.location = pts[k]
        tip.keyframe_insert("location", frame=t0 + k * (t1 - t0) / (len(pts) - 1))
    for t, on in ((t0 - 1, False), (t0, True), (t1, True), (t1 + 6, False)):
        tip.scale = (1, 1, 1) if on else (0.001,) * 3
        tip.keyframe_insert("scale", frame=t)
        hb.inputs["Emission Strength"].default_value = 6.0 if on else 0.0
        hb.inputs["Emission Strength"].keyframe_insert("default_value", frame=t)


# --- robot links, keyed from the timeline ----------------------------------
def frame_of(i):
    return CRAWL_START + i * CRAWL / (n - 1)


objs = {}
for link in meta["links"]:
    if link == meta["tube_link"]:
        continue
    ob = bpy.data.objects.new(link, make_mesh(link, link))
    ob.rotation_mode = "QUATERNION"
    robot.objects.link(ob)
    objs[link] = ob

for link, ob in objs.items():
    prev = None
    keys = [(frame_of(i), fr["poses"][link]) for i, fr in enumerate(frames)]
    pr = meta["print"]["prints"]
    if link in pr[0]["poses"][0]:  # DexArm link: print, stow, crawl, print again
        def path(pp, t0, t1):
            return [(t0 + k * (t1 - t0) / (len(pp) - 1), P[link]) for k, P in enumerate(pp)]
        keys = ([(1, pr[0]["poses"][0][link])] + path(pr[0]["poses"], P1_START, P1_END)
                + keys + path(pr[1]["poses"], P2_START, P2_END))
        keys.append((DURATION, pr[1]["poses"][-1][link]))
    else:
        keys = [(1, frames[0]["poses"][link])] + keys + [(DURATION, frames[-1]["poses"][link])]
    for t, P in keys:
        loc, q, _ = mat4(P).decompose()
        if prev is not None and prev.dot(q) < 0:
            q.negate()
        prev = q
        ob.location, ob.rotation_quaternion = loc, q
        ob.keyframe_insert("location", frame=t)
        ob.keyframe_insert("rotation_quaternion", frame=t)
    ad = ob.animation_data.action
    fcs = []
    try:
        fcs = list(ad.fcurves)
    except AttributeError:  # Blender 5 layered actions
        for layer in ad.layers:
            for strip in layer.strips:
                for bag in strip.channelbags:
                    fcs.extend(bag.fcurves)
    for fc in fcs:
        for kp in fc.keyframe_points:
            kp.interpolation = "LINEAR"

# --- camera: fixed 3/4 side view with an intro zoom-in ---------------
def centre(fr):
    ps = [np.array(P)[:3, 3] for l, P in fr["poses"].items()
          if l.startswith(("left_", "right_", "baseforreal", "B_", "In_", "EE"))]
    return Vector(np.mean(ps, axis=0).tolist())

c0, c1 = centre(frames[0]), centre(frames[-1])
target = bpy.data.objects.new("CamTarget", None)
scene.collection.objects.link(target)
target.location = (c0 + c1) / 2  # owner 2026-11-24: fixed, centred on the robot's travel

pivot = bpy.data.objects.new("CamPivot", None)
scene.collection.objects.link(pivot)
pivot.parent = target
cam_data = bpy.data.cameras.new("Cam")
cam_data.lens = 35
cam_data.clip_start, cam_data.clip_end = 0.01, 200
cam = bpy.data.objects.new("Camera", cam_data)
scene.collection.objects.link(cam)
cam.parent = pivot
elev = math.radians(24)
# owner 2026-11-24: zoom in from far away to a slightly wider final view
FINAL_DIST = 1.95
for t, dist in ((1, 4.2), (INTRO, FINAL_DIST)):
    cam.location = (dist * math.cos(elev), 0, dist * math.sin(elev))
    cam.keyframe_insert("location", frame=t)
trk = cam.constraints.new("TRACK_TO")
trk.target = target
trk.track_axis, trk.up_axis = "TRACK_NEGATIVE_Z", "UP_Y"
scene.camera = cam
az0 = math.radians(-18)  # more side-on (0 = pure side view along -X); no orbit
pivot.rotation_euler = (0, 0, az0)

# --- lights ---------------------------------------------------------------
# Owner 2026-12-01: one hard sun key (sharp shadows), almost no fill, and a
# faint blue Earth bounce from the Earth side (placed after the Earth below).
def light(name, kind, energy, loc, size=1.0, color=(1, 1, 1)):
    ld = bpy.data.lights.new(name, kind)
    ld.energy = energy
    ld.color = color
    if kind == "AREA":
        ld.size = size
    elif kind == "SUN":
        ld.angle = math.radians(0.53)  # the real sun disc: crisp shadows
    ob = bpy.data.objects.new(name, ld)
    ob.location = loc
    scene.collection.objects.link(ob)
    tr = ob.constraints.new("TRACK_TO")
    tr.target = target
    tr.track_axis, tr.up_axis = "TRACK_NEGATIVE_Z", "UP_Y"
    return ob

# Sun moved from (2,-2,3) (2026-12-01): with a sun-lit Earth the old direction
# put the visible disc just past the terminator (night side).
SUN_LOC = Vector([float(x) for x in arg("--sun", "2,1,3").split(",")])
sun = light("Sun", "SUN", 5.0, SUN_LOC, color=(1.0, 0.98, 0.95))

# --- world: low Earth orbit ----------------------------------------------
# Owner 2026-11-24: realistic space, in orbit around Earth. Textures (CC BY 4.0,
# Solar System Scope, based on NASA imagery) live in --tex; see README.md.
# The Earth is scaled down with its distance (apparent size unchanged) so the
# depth range stays small: real ratio orbit radius / Earth radius = 9371/6371.
TEX = arg("--tex", os.path.join(DATA, "tex"))
EARTH_R = 500.0
EARTH_D = EARTH_R * 9371.0 / 6371.0     # ~3000 km altitude view
# Owner 2026-11-24: Earth on the LEFT of the frame, robot against black space.
# The limb passes through this point (deg left of / below the frame centre).
LIMB_LEFT, LIMB_DOWN = math.radians(13), math.radians(4)


def img(name, non_color=False):
    im = bpy.data.images.load(os.path.join(TEX, name), check_existing=True)
    if non_color:
        im.colorspace_settings.name = "Non-Color"
    return im


def tex_node(nt, name, non_color=False):
    """Equirectangular texture on the globe: lon = atan2(y, x), lat = asin(z) in
    object space (image left edge = 180 W, standard for these maps)."""
    t = nt.nodes.new("ShaderNodeTexImage")
    t.image = img(name, non_color)
    t.interpolation = "Cubic"
    t.extension = "REPEAT"
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nrm = nt.nodes.new("ShaderNodeVectorMath"); nrm.operation = "NORMALIZE"
    nt.links.new(tc.outputs["Object"], nrm.inputs[0])
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(nrm.outputs[0], sep.inputs[0])
    at = nt.nodes.new("ShaderNodeMath"); at.operation = "ARCTAN2"
    nt.links.new(sep.outputs["Y"], at.inputs[0]); nt.links.new(sep.outputs["X"], at.inputs[1])
    u = nt.nodes.new("ShaderNodeMath"); u.operation = "MULTIPLY_ADD"
    nt.links.new(at.outputs[0], u.inputs[0])
    u.inputs[1].default_value = 1 / (2 * math.pi); u.inputs[2].default_value = 0.5
    asn = nt.nodes.new("ShaderNodeMath"); asn.operation = "ARCSINE"
    nt.links.new(sep.outputs["Z"], asn.inputs[0])
    v = nt.nodes.new("ShaderNodeMath"); v.operation = "MULTIPLY_ADD"
    nt.links.new(asn.outputs[0], v.inputs[0])
    v.inputs[1].default_value = 1 / math.pi; v.inputs[2].default_value = 0.5
    cmb = nt.nodes.new("ShaderNodeCombineXYZ")
    nt.links.new(u.outputs[0], cmb.inputs["X"]); nt.links.new(v.outputs[0], cmb.inputs["Y"])
    nt.links.new(cmb.outputs[0], t.inputs["Vector"])
    return t


# Stars: real sky map, dim (sunlit subject = short exposure), no nebula tint.
world = bpy.data.worlds.new("Space")
scene.world = world
world.use_nodes = True
nt = world.node_tree
nt.nodes.clear()
env = nt.nodes.new("ShaderNodeTexEnvironment")
env.image = img("8k_stars_milky_way.jpg")
bg = nt.nodes.new("ShaderNodeBackground")
bg.inputs["Strength"].default_value = 0.22
wout = nt.nodes.new("ShaderNodeOutputWorld")
nt.links.new(env.outputs["Color"], bg.inputs["Color"])
# Starfield unchanged for the camera; almost no ambient light on the robot.
amb = nt.nodes.new("ShaderNodeBackground")
amb.inputs["Color"].default_value = (0.012, 0.013, 0.016, 1)  # very little fill
lp = nt.nodes.new("ShaderNodeLightPath")
wmix = nt.nodes.new("ShaderNodeMixShader")
nt.links.new(lp.outputs["Is Camera Ray"], wmix.inputs["Fac"])
nt.links.new(amb.outputs[0], wmix.inputs[1]); nt.links.new(bg.outputs[0], wmix.inputs[2])
nt.links.new(wmix.outputs[0], wout.inputs[0])

# Earth placement from the final camera pose: the limb runs through the chosen
# point left of centre and the globe lies beyond it (left and slightly down).
cam_final = target.location + Matrix.Rotation(az0, 3, "Z") @ Vector(
    (FINAL_DIST * math.cos(elev), 0, FINAL_DIST * math.sin(elev)))
fwd = (target.location - cam_final).normalized()
right = fwd.cross(Vector((0, 0, 1))).normalized()
up = right.cross(fwd)
limb_dir = (fwd - math.tan(LIMB_LEFT) * right - math.tan(LIMB_DOWN) * up).normalized()
outward = -right * math.cos(math.radians(25)) - up * math.sin(math.radians(25))
outward = (outward - outward.dot(limb_dir) * limb_dir).normalized()
alpha = math.asin(EARTH_R / EARTH_D)
c_dir = limb_dir * math.cos(alpha) + outward * math.sin(alpha)
earth_c = cam_final + EARTH_D * c_dir
cam_data.clip_end = EARTH_D * 1.6


def sphere(name, radius, mat_):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=256, ring_count=128, radius=radius,
                                         location=earth_c)
    ob = bpy.context.active_object
    ob.name = name
    bpy.ops.object.shade_smooth()
    ob.data.materials.append(mat_)
    return ob


# Owner 2026-12-01: physically plausible Earth (Cycles). The globe is lit by
# the same sun light as the robot (no self-lit emission any more), clouds sit
# on a raised shell so they cast shadows and show parallax, and the
# atmosphere is a Rayleigh + Mie scattering volume whose density falls off
# exponentially with altitude. Aerial perspective near the limb, the thin
# limb glow, its fade toward the night side and the reddened terminator band
# come from the scattering itself.
SUN_TO = (SUN_LOC - target.location).normalized()  # toward the sun (light "Sun" tracks the target)
KM = EARTH_R / 6371.0                  # scene units per km at this scale
M_PER_UNIT = 1000.0 / KM


def lambert(n, gain=1.0, wrap=0.08):
    geo = n.nodes.new("ShaderNodeNewGeometry")
    dot = n.nodes.new("ShaderNodeVectorMath"); dot.operation = "DOT_PRODUCT"
    dot.inputs[1].default_value = SUN_TO
    n.links.new(geo.outputs["Normal"], dot.inputs[0])
    mr = n.nodes.new("ShaderNodeMapRange")  # soft terminator
    mr.inputs["From Min"].default_value = -wrap
    mr.inputs["From Max"].default_value = 1.0
    mr.inputs["To Max"].default_value = gain
    n.links.new(dot.outputs["Value"], mr.inputs["Value"])
    return mr.outputs["Result"], dot.outputs["Value"]


def node_material(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    m.node_tree.nodes.clear()
    out = m.node_tree.nodes.new("ShaderNodeOutputMaterial")
    return m, m.node_tree, out


# Surface: sunlit day map (diffuse, slightly glossy oceans); city lights only
# on the night side.
em, n, eo = node_material("Earth")
day = tex_node(n, "8k_earth_daymap.jpg")
night = tex_node(n, "8k_earth_nightmap.jpg")
eb = n.nodes.new("ShaderNodeBsdfPrincipled")
n.links.new(day.outputs["Color"], eb.inputs["Base Color"])
eb.inputs["Roughness"].default_value = 0.75
eb.inputs["Specular IOR Level"].default_value = 0.3
_, ndl = lambert(n)
dark = n.nodes.new("ShaderNodeMapRange")  # night lights only where ndl < 0
dark.inputs["From Min"].default_value = 0.0
dark.inputs["From Max"].default_value = -0.15
dark.inputs["To Max"].default_value = 0.6
n.links.new(ndl, dark.inputs["Value"])
n.links.new(night.outputs["Color"], eb.inputs["Emission Color"])
n.links.new(dark.outputs["Result"], eb.inputs["Emission Strength"])
n.links.new(eb.outputs[0], eo.inputs["Surface"])
earth = sphere("Earth", EARTH_R, em)

# Clouds: white diffuse shell ~15 km up (slightly exaggerated for parallax),
# alpha from the cloud map; casts real shadows onto the surface.
CLOUD_R = EARTH_R + 15 * KM
cm, n, co = node_material("Clouds")
cl = tex_node(n, "8k_earth_clouds.jpg", non_color=True)
cb = n.nodes.new("ShaderNodeBsdfPrincipled")
cb.inputs["Base Color"].default_value = (0.9, 0.9, 0.9, 1)
cb.inputs["Roughness"].default_value = 1.0
cb.inputs["Specular IOR Level"].default_value = 0.0
n.links.new(cl.outputs["Color"], cb.inputs["Alpha"])
n.links.new(cb.outputs[0], co.inputs["Surface"])
clouds = sphere("Clouds", CLOUD_R, cm)

# Atmosphere: shell 100 km thick. Real sea-level coefficients converted to
# scene units: Rayleigh beta = (5.8, 13.5, 33.1) e-6 /m, scale height 8 km;
# Mie beta = 21e-6 /m (extinction 1.1x), scale height 1.2 km, g = 0.76.
ATMO_R = EARTH_R + 100 * KM
H_R, H_M = 8 * KM, 1.2 * KM
ATMO_GAIN = float(arg("--atmo-gain", "1"))  # diagnostic only
BR = [b * 1e-6 * M_PER_UNIT * ATMO_GAIN for b in (5.8, 13.5, 33.1)]
BM = 21e-6 * M_PER_UNIT * ATMO_GAIN
am, n, ao = node_material("Atmosphere")
tc = n.nodes.new("ShaderNodeTexCoord")
ln = n.nodes.new("ShaderNodeVectorMath"); ln.operation = "LENGTH"
n.links.new(tc.outputs["Object"], ln.inputs[0])
hgt = n.nodes.new("ShaderNodeMath"); hgt.operation = "SUBTRACT"  # altitude
n.links.new(ln.outputs["Value"], hgt.inputs[0]); hgt.inputs[1].default_value = EARTH_R
hc = n.nodes.new("ShaderNodeMath"); hc.operation = "MAXIMUM"
n.links.new(hgt.outputs[0], hc.inputs[0]); hc.inputs[1].default_value = 0.0


def falloff(H, peak):
    m1 = n.nodes.new("ShaderNodeMath"); m1.operation = "MULTIPLY"
    n.links.new(hc.outputs[0], m1.inputs[0]); m1.inputs[1].default_value = -1.0 / H
    ex = n.nodes.new("ShaderNodeMath"); ex.operation = "EXPONENT"
    n.links.new(m1.outputs[0], ex.inputs[0])
    m2 = n.nodes.new("ShaderNodeMath"); m2.operation = "MULTIPLY"
    n.links.new(ex.outputs[0], m2.inputs[0]); m2.inputs[1].default_value = peak
    return m2.outputs[0]


ray = n.nodes.new("ShaderNodeVolumeScatter")
ray.inputs["Color"].default_value = tuple(b / BR[2] for b in BR) + (1,)
n.links.new(falloff(H_R, BR[2]), ray.inputs["Density"])
ray.inputs["Anisotropy"].default_value = 0.0
mie = n.nodes.new("ShaderNodeVolumeScatter")
mie.inputs["Color"].default_value = (1 / 1.1,) * 3 + (1,)  # albedo 0.9 (absorbs 10%)
mie.inputs["Anisotropy"].default_value = 0.76
n.links.new(falloff(H_M, BM * 1.1), mie.inputs["Density"])
vadd = n.nodes.new("ShaderNodeAddShader")
n.links.new(ray.outputs[0], vadd.inputs[0]); n.links.new(mie.outputs[0], vadd.inputs[1])
n.links.new(vadd.outputs[0], ao.inputs["Volume"])
atmo = sphere("Atmosphere", ATMO_R, am)
for ob in (earth, clouds, atmo):
    # The robot only gets the explicit Earth bounce light below, not the
    # globe's own diffuse bounce; metal still reflects it (glossy rays).
    ob.visible_diffuse = False

# Earth must shadow its own atmosphere (night side), so it casts shadows.
# Check that it cannot shadow the robot: the sun ray from the robot misses it.
oc = target.location - earth_c
tca = -oc.dot(SUN_TO)
miss = tca < 0 or (oc.length ** 2 - tca ** 2) > ATMO_R ** 2
print("EARTH_SHADOW_ON_ROBOT", not miss)
assert miss, "the Earth would eclipse the robot"

# Faint blue Earth bounce: area light on the Earth side of the robot.
to_earth = (earth_c - target.location).normalized()
light("EarthBounce", "AREA", 18, target.location + 2.0 * to_earth, size=2.5,
      color=(0.45, 0.62, 1.0))

# Orient the globe: the point (--earth-lat, --earth-lon) sits on the visible
# part of the disc next to the limb, north toward screen up. Default: the
# tropical Atlantic / West Africa (owner: not over a pole; dark ocean + land).
LAT = math.radians(float(arg("--earth-lat", "12")))
LON = math.radians(float(arg("--earth-lon", "-25")))
to_cam = (cam_final - earth_c).normalized()
# aim point: 70% of the way from the sub-camera point toward the limb point
limb_pt = (cam_final + limb_dir * (cam_final - earth_c).length * math.cos(alpha) - earth_c).normalized()
aim = to_cam.slerp(limb_pt, 0.7) if hasattr(to_cam, "slerp") else (to_cam + limb_pt).normalized()
print("SUN_INCIDENCE aim %.2f limb %.2f subcam %.2f" % (aim.dot(SUN_TO), limb_pt.dot(SUN_TO), to_cam.dot(SUN_TO)))
n_w = (up - up.dot(aim) * aim).normalized()
e_w = n_w.cross(aim)
p0 = Vector((math.cos(LAT) * math.cos(LON), math.cos(LAT) * math.sin(LON), math.sin(LAT)))
east0 = Vector((-math.sin(LON), math.cos(LON), 0))
north0 = p0.cross(east0)
Rw = Matrix((aim, e_w, n_w)).transposed()
Rl = Matrix((p0, east0, north0)).transposed()
R0 = Rw @ Rl.transposed()
for ob, drift in ((earth, 0.0), (clouds, 0.5), (atmo, 0.0)):
    ob.rotation_mode = "QUATERNION"
    for t, spin in ((1, 0.0), (DURATION, math.radians(0.8 + drift))):
        ob.rotation_quaternion = (R0 @ Matrix.Rotation(spin, 3, "Z")).to_quaternion()
        ob.keyframe_insert("rotation_quaternion", frame=t)

# --- spacecraft bus under the base + two solar wings (owner 2026-12-01) -----
# Attached to the robot base (moves with it during the crawl). Bus not longer
# than the base along the tube, a little wider. Gold MLI with white radiators,
# launch-adapter ring, main thruster, RCS, star trackers, patch antennas.
# Wings along +-X: one toward the camera, one behind the robot; yoke + three
# hinged panels each, tilted about the wing axis to face the sun. Visual only.
base_ob = objs["baseforreal"]
BX0, BX1 = -0.225, 0.005     # width 0.23 m (base plate 0.138 m)
BY0, BY1 = 0.105, 0.505      # length 0.40 m (base plate 0.411 m)
BZ1 = -0.006      # top face touches the frame bottom
BZ0 = BZ1 - 0.28
BXC, BYC, BZC = (BX0 + BX1) / 2, (BY0 + BY1) / 2, (BZ0 + BZ1) / 2


def attach(ob, parent=None):
    ob.parent = parent or base_ob
    ob.matrix_parent_inverse = Matrix.Identity(4)
    for c in list(ob.users_collection):
        c.objects.unlink(ob)
    robot.objects.link(ob)
    return ob


def box(name, size, loc, mats, face_mat=None, parent=None, rot=None, bevel=0.0):
    """Box mesh; face_mat maps face ('-x','+x','-y','+y','-z','+z') to a material slot."""
    sx, sy, sz = (x / 2 for x in size)
    vs = [(x, y, z) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
    fs = {"-x": (0, 1, 3, 2), "+x": (4, 6, 7, 5), "-y": (0, 4, 5, 1),
          "+y": (2, 3, 7, 6), "-z": (0, 2, 6, 4), "+z": (1, 5, 7, 3)}
    me = bpy.data.meshes.new(name)
    me.from_pydata(vs, [], list(fs.values()))
    for m_ in mats:
        me.materials.append(m_)
    if face_mat:
        me.polygons.foreach_set("material_index", [face_mat.get(k, 0) for k in fs])
    me.update()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    ob.location = loc
    if rot is not None:
        ob.rotation_euler = rot
    if bevel:
        bv = ob.modifiers.new("Bevel", "BEVEL")
        bv.width, bv.segments, bv.limit_method = bevel, 2, "ANGLE"
    return attach(ob, parent)


def subdiv(ob, levels):
    sd = ob.modifiers.new("Subdiv", "SUBSURF")
    sd.subdivision_type = "SIMPLE"
    sd.levels = sd.render_levels = levels
    return ob


def lathe(name, profile, mat_, loc, rot=(0, 0, 0), parent=None, seg=48):
    """Surface of revolution about local Z from a closed (r, z) profile loop."""
    import bmesh
    bm = bmesh.new()
    rings = [[bm.verts.new((r * math.cos(2 * math.pi * k / seg), r * math.sin(2 * math.pi * k / seg), z))
              for k in range(seg)] for r, z in profile]
    for i in range(len(rings)):
        a_, b2 = rings[i], rings[(i + 1) % len(rings)]
        for k in range(seg):
            bm.faces.new((a_[k], a_[(k + 1) % seg], b2[(k + 1) % seg], b2[k]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me); bm.free()
    me.shade_smooth()
    try:
        me.set_sharpness_by_angle(angle=math.radians(60))
    except Exception:
        pass
    me.materials.append(mat_)
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    ob.location, ob.rotation_euler = loc, rot
    return attach(ob, parent)


def bell_profile(r_t, eps, wall, r_ch_ratio=1.7, n_bell=32, lip=True):
    """Thrust-optimised (Rao) bell, revolved closed loop (r, z), z down = -.
    Outside: cylindrical chamber, rounded converging section, throat arc
    (1.5 r_t upstream, 0.382 r_t downstream), then a parabolic bell from a 35
    deg start angle to an 8 deg exit angle over 80% of a 15 deg cone length,
    so the outside visibly narrows at the throat and flares out to the exit.
    The inside follows the same contour one wall thickness in."""
    r_e = r_t * math.sqrt(eps)
    r_ch = r_t * r_ch_ratio
    th_n, th_e = math.radians(35), math.radians(8)
    L = 0.8 * (r_e - r_t) / math.tan(math.radians(15))
    # converging: chamber wall -> 30 deg cone -> throat arc (radius 1.5 r_t)
    Rc = 1.5 * r_t
    conv = []
    for k in range(9):  # arc from -30 deg (downstream end of the cone) to 0 deg (throat)
        a_ = math.radians(-30 + 30 * k / 8)
        conv.append((r_t + Rc * (1 - math.cos(a_)), Rc * math.sin(a_)))
    z_cone0 = conv[0][1] - (r_ch - conv[0][0]) / math.tan(math.radians(30))
    pts = [(r_ch, z_cone0 - 1.2 * r_ch), (r_ch, z_cone0)] + conv
    Rd = 0.382 * r_t  # downstream throat arc to the bell start angle
    for k in range(1, 7):
        a_ = th_n * k / 6
        pts.append((r_t + Rd * (1 - math.cos(a_)), Rd * math.sin(a_)))
    xN, yN = pts[-1][1], pts[-1][0]
    xE, yE = L, r_e
    # quadratic Bezier between N and E with tangents th_n, th_e
    m1, m2 = math.tan(th_n), math.tan(th_e)
    xQ = (yE - m2 * xE - yN + m1 * xN) / (m1 - m2)
    yQ = yN + m1 * (xQ - xN)
    for k in range(1, n_bell + 1):
        t = k / n_bell
        x = (1 - t) ** 2 * xN + 2 * t * (1 - t) * xQ + t * t * xE
        y = (1 - t) ** 2 * yN + 2 * t * (1 - t) * yQ + t * t * yE
        pts.append((y, x))
    z0 = pts[0][1]
    inner = [(r, z - z0) for r, z in pts]              # gas side
    outer = [(r + wall, z - z0) for r, z in pts]       # outside skin
    if lip:  # small stiffening band at the exit
        outer[-1] = (outer[-1][0] + wall, outer[-1][1])
    loop = [(r, -z) for r, z in outer] + [(r, -z) for r, z in reversed(inner)]
    return loop


def prim(kind, name, mat_, loc, rot=(0, 0, 0), parent=None, **kw):
    getattr(bpy.ops.mesh, f"primitive_{kind}_add")(**kw)
    ob = bpy.context.active_object
    ob.name = name
    ob.data.materials.append(mat_)
    bpy.ops.object.shade_smooth()
    ob.location, ob.rotation_euler = loc, rot
    return attach(ob, parent)


def strut(name, a, b, r, mat_, parent):
    a, b = Vector(a), Vector(b)
    ob = prim("cylinder", name, mat_, (a + b) / 2, parent=parent, radius=r,
              depth=(b - a).length, vertices=16)
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = (b - a).to_track_quat("Z", "Y")
    return ob


bus_alu, _, _ = pbr("BusAluminium", "A8ABAE", 1.0, 0.35)
radiator, n_, b_ = pbr("RadiatorWhite", "EDEDEA", 0.0, 0.55)  # white-paint radiator, tile seams
rt = n_.nodes.new("ShaderNodeTexBrick")
rt.inputs["Scale"].default_value = 1.0
rt.inputs["Mortar Size"].default_value = 0.012
rt.offset = 0.0
for k, v in (("Color1", (1, 1, 1, 1)), ("Color2", (1, 1, 1, 1)), ("Mortar", (0, 0, 0, 1))):
    rt.inputs[k].default_value = v
rt.inputs["Brick Width"].default_value = 0.05
rt.inputs["Row Height"].default_value = 0.05
n_.links.new(obj_coords(n_, scale=(1, 1, 1)), rt.inputs["Vector"])
bump(n_, b_, rt.outputs["Fac"], 0.3, 0.0008)
def maths(nt_):
    def M(op, a, b=None, c=None):
        nd = nt_.nodes.new("ShaderNodeMath"); nd.operation = op
        for i, x in enumerate((a, b, c)):
            if x is None:
                continue
            if isinstance(x, (int, float)):
                nd.inputs[i].default_value = x
            else:
                nt_.links.new(x, nd.inputs[i])
        return nd.outputs[0]
    return M


# Bus MLI blanket. Owner round 4: same foil as the frame/DexArm base (a copy of
# GoldMLI: identical colour, roughness and crease bump) plus gentle real
# displacement (+-0.6 mm soft puffs and a few creases) and faint tape seams
# (indent only, no colour change). Round 3 was too crinkly and too dark.
bus_mli = gold.copy()
bus_mli.name = "BusMLI"
n_ = bus_mli.node_tree
M = maths(n_)
co_ = obj_coords(n_)
nz1 = n_.nodes.new("ShaderNodeTexNoise")  # broad puffs
nz1.inputs["Scale"].default_value = 6.0
nz1.inputs["Detail"].default_value = 1.5
n_.links.new(co_, nz1.inputs["Vector"])
nz2 = n_.nodes.new("ShaderNodeTexNoise")  # occasional creases: ridged noise
nz2.inputs["Scale"].default_value = 14.0
nz2.inputs["Detail"].default_value = 3.0
nz2.inputs["Roughness"].default_value = 0.45
n_.links.new(co_, nz2.inputs["Vector"])
ridge = M("SUBTRACT", 1.0, M("MULTIPLY", M("ABSOLUTE", M("SUBTRACT", nz2.outputs["Fac"], 0.5)), 2.0))
ridge = M("POWER", ridge, 5.0)
seam = n_.nodes.new("ShaderNodeTexBrick")  # tape seams (0 on the seam)
seam.offset = 0.5
seam.inputs["Mortar Size"].default_value = 0.003
seam.inputs["Mortar Smooth"].default_value = 0.6
for k, v_ in (("Color1", (1, 1, 1, 1)), ("Color2", (1, 1, 1, 1)), ("Mortar", (0, 0, 0, 1))):
    seam.inputs[k].default_value = v_
seam.inputs["Brick Width"].default_value = 0.13
seam.inputs["Row Height"].default_value = 0.11
n_.links.new(co_, seam.inputs["Vector"])
hgt = M("MULTIPLY_ADD", ridge, 0.35, M("MULTIPLY", nz1.outputs["Fac"], 0.8))
hgt = M("MULTIPLY", hgt, M("MULTIPLY_ADD", seam.outputs["Fac"], 0.5, 0.5))
dsp = n_.nodes.new("ShaderNodeDisplacement")
dsp.inputs["Midlevel"].default_value = 0.5
dsp.inputs["Scale"].default_value = 0.0012
n_.links.new(hgt, dsp.inputs["Height"])
n_.links.new(dsp.outputs[0], n_.nodes["Material Output"].inputs["Displacement"])
bus_mli.displacement_method = "BOTH"

# Thrusters: silicide-coated niobium (dark grey, satin), lighter inside the bell.
nozzle, _, _ = pbr("NozzleNiobium", "3E3B38", 0.7, 0.5)
valve, _, _ = pbr("ValveSteel", "9A9C9E", 1.0, 0.3)

# Carbon fibre: 2x2 twill of 3 mm tows under an epoxy clear coat. Projection
# picks the object-space plane facing the normal (tows along tube/strut axes).
cfrp, n_, b_ = pbr("CFRP", "1A1B1E", 0.0, 0.4)
M = maths(n_)
tc_ = n_.nodes.new("ShaderNodeTexCoord")
sp_ = n_.nodes.new("ShaderNodeSeparateXYZ"); n_.links.new(tc_.outputs["Object"], sp_.inputs[0])
sn_ = n_.nodes.new("ShaderNodeSeparateXYZ"); n_.links.new(tc_.outputs["Normal"], sn_.inputs[0])
ax_, ay_, az_ = (M("ABSOLUTE", sn_.outputs[k]) for k in "XYZ")
f_top = M("GREATER_THAN", az_, M("MAXIMUM", ax_, ay_))
f_x = M("GREATER_THAN", ax_, ay_)
TOW = 0.003


def pick(c_xy, c_yz, c_xz):
    return M("MULTIPLY_ADD", f_top, M("SUBTRACT", c_xy, M("MULTIPLY_ADD", f_x, M("SUBTRACT", c_yz, c_xz), c_xz)),
             M("MULTIPLY_ADD", f_x, M("SUBTRACT", c_yz, c_xz), c_xz))


X_, Y_, Z_ = sp_.outputs["X"], sp_.outputs["Y"], sp_.outputs["Z"]
ua = M("DIVIDE", pick(X_, Y_, X_), TOW)
ub = M("DIVIDE", pick(Y_, Z_, Z_), TOW)
ci, cj = M("FLOOR", ua), M("FLOOR", ub)
warp = M("LESS_THAN", M("FLOORED_MODULO", M("SUBTRACT", cj, ci), 4.0), 2.0)  # warp tow on top
fa, fb = M("FRACT", ua), M("FRACT", ub)
across = M("MULTIPLY_ADD", warp, M("SUBTRACT", fa, fb), fb)  # position across the visible tow
crown = M("SINE", M("MULTIPLY", across, math.pi))
fib = n_.nodes.new("ShaderNodeTexWhiteNoise"); fib.noise_dimensions = "1D"  # fibre streaks
n_.links.new(M("FLOOR", M("MULTIPLY", across, 12.0)), fib.inputs["W"])
sheen = n_.nodes.new("ShaderNodeMix"); sheen.data_type = "RGBA"
n_.links.new(warp, sheen.inputs["Factor"])
sheen.inputs["A"].default_value = lin("17181B")
sheen.inputs["B"].default_value = lin("34363B")
dk = n_.nodes.new("ShaderNodeMix"); dk.data_type = "RGBA"; dk.blend_type = "MULTIPLY"
dk.inputs["Factor"].default_value = 1.0
n_.links.new(sheen.outputs["Result"], dk.inputs["A"])
shade = n_.nodes.new("ShaderNodeCombineColor")
g_ = M("MULTIPLY_ADD", M("MULTIPLY", crown, M("MULTIPLY_ADD", fib.outputs["Value"], 0.4, 0.6)), 0.6, 0.4)
for k in ("Red", "Green", "Blue"):
    n_.links.new(g_, shade.inputs[k])
n_.links.new(shade.outputs[0], dk.inputs["B"])
n_.links.new(dk.outputs["Result"], b_.inputs["Base Color"])
b_.inputs["Coat Weight"].default_value = 1.0
b_.inputs["Coat Roughness"].default_value = 0.06
b_.inputs["Roughness"].default_value = 0.35
bump(n_, b_, M("MULTIPLY", crown, M("MULTIPLY_ADD", fib.outputs["Value"], 0.2, 0.8)), 0.5, 0.0004)
radome, _, _ = pbr("Radome", "D8D6CC", 0.0, 0.6)

# solar cells: triple-junction GaAs (blue-black, cropped corners, silver
# busbar + fingers, cover glass), light substrate between cells.
cells, n_, b_ = pbr("SolarCells", "0B1230", 0.0, 0.3)
PANEL_L, PANEL_W, PANEL_T = 0.40, 0.36, 0.018
NX, NY, MARGIN = 5, 9, 0.03


M = maths(n_)
tcc = n_.nodes.new("ShaderNodeTexCoord")
sxyz = n_.nodes.new("ShaderNodeSeparateXYZ")
n_.links.new(tcc.outputs["Generated"], sxyz.inputs[0])
u = M("MULTIPLY", M("SUBTRACT", sxyz.outputs["X"], MARGIN), NX / (1 - 2 * MARGIN))
v = M("MULTIPLY", M("SUBTRACT", sxyz.outputs["Y"], MARGIN), NY / (1 - 2 * MARGIN))
fu, fv = M("FRACT", u), M("FRACT", v)
GX, GY = 0.02, 0.04
inside = M("MULTIPLY", M("GREATER_THAN", fu, GX), M("LESS_THAN", fu, 1 - GX))
inside = M("MULTIPLY", inside, M("MULTIPLY", M("GREATER_THAN", fv, GY), M("LESS_THAN", fv, 1 - GY)))
for w, nmax in ((u, NX), (v, NY)):
    inside = M("MULTIPLY", inside, M("MULTIPLY", M("GREATER_THAN", w, 0.0), M("LESS_THAN", w, nmax)))
corner = M("ADD", M("ABSOLUTE", M("SUBTRACT", fu, 0.5)), M("ABSOLUTE", M("SUBTRACT", fv, 0.5)))
inside = M("MULTIPLY", inside, M("LESS_THAN", corner, 0.88))
busbar = M("LESS_THAN", fu, GX + 0.035)
finger = M("LESS_THAN", M("FRACT", M("MULTIPLY", fv, 14.0)), 0.07)
metal = M("MULTIPLY", inside, M("MAXIMUM", busbar, finger))
cid = n_.nodes.new("ShaderNodeCombineXYZ")
n_.links.new(M("FLOOR", u), cid.inputs["X"]); n_.links.new(M("FLOOR", v), cid.inputs["Y"])
wn_ = n_.nodes.new("ShaderNodeTexWhiteNoise"); wn_.noise_dimensions = "2D"
n_.links.new(cid.outputs[0], wn_.inputs["Vector"])


def mixc(fac, a, b):
    mx = n_.nodes.new("ShaderNodeMix"); mx.data_type = "RGBA"
    n_.links.new(fac, mx.inputs["Factor"])
    for key, x in (("A", a), ("B", b)):
        if isinstance(x, tuple):
            mx.inputs[key].default_value = x
        else:
            n_.links.new(x, mx.inputs[key])
    return mx.outputs["Result"]


cellcol = mixc(wn_.outputs["Value"], lin("0A1030"), lin("141A44"))
cellcol = mixc(metal, cellcol, lin("C9CCCF"))
col = mixc(inside, lin("BDBDB6"), cellcol)
n_.links.new(col, b_.inputs["Base Color"])
n_.links.new(metal, b_.inputs["Metallic"])
n_.links.new(M("MULTIPLY_ADD", inside, -0.35, 0.6), b_.inputs["Roughness"])
b_.inputs["Coat Weight"].default_value = 1.0     # cover glass over the whole front
b_.inputs["Coat Roughness"].default_value = 0.03
b_.inputs["Coat IOR"].default_value = 1.5
panel_back, n_, b_ = pbr("PanelBack", "DCDCD6", 0.0, 0.7)
rb = n_.nodes.new("ShaderNodeTexBrick")  # rib grid on the honeycomb back
rb.offset = 0.0
rb.inputs["Mortar Size"].default_value = 0.006
for k, v_ in (("Color1", (1, 1, 1, 1)), ("Color2", (1, 1, 1, 1)), ("Mortar", (0, 0, 0, 1))):
    rb.inputs[k].default_value = v_
rb.inputs["Brick Width"].default_value = 0.1
rb.inputs["Row Height"].default_value = 0.09
n_.links.new(obj_coords(n_), rb.inputs["Vector"])
bump(n_, b_, rb.outputs["Fac"], -0.5, 0.002)

# bus body (MLI on every face incl. the top deck under the base), radiators
subdiv(box("BusBody", (BX1 - BX0, BY1 - BY0, BZ1 - BZ0), (BXC, BYC, BZC), [bus_mli],
           bevel=0.008), 6)
for sgn, y in ((-1, BY0), (1, BY1)):
    box(f"Radiator{'+' if sgn > 0 else '-'}Y", (BX1 - BX0 - 0.03, 0.004, BZ1 - BZ0 - 0.05),
        (BXC, y + sgn * 0.0035, BZC + 0.01), [radiator])
# bottom: launch-adapter ring, bell main engine with valve body, 4 canted RCS
prim("cylinder", "AdapterRing", bus_alu, (BXC, BYC, BZ0 - 0.012), radius=0.085,
     depth=0.024, vertices=64)
prim("cylinder", "EngineValve", valve, (BXC, BYC, BZ0 - 0.008), radius=0.012, depth=0.016,
     vertices=32)
lathe("MainEngine", bell_profile(0.0065, 25, 0.0012), nozzle, (BXC, BYC, BZ0 - 0.016), seg=64)
for i, (dx, dy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
    x_, y_ = BXC + dx * 0.085, BYC + dy * 0.165
    box(f"RCSBracket{i}", (0.016, 0.016, 0.01), (x_, y_, BZ0 - 0.004), [bus_alu])
    lathe(f"RCS{i}", bell_profile(0.0022, 20, 0.0005, n_bell=20), nozzle,
          (x_, y_, BZ0 - 0.009), rot=(math.radians(-25 * dy), math.radians(25 * dx), 0), seg=32)
# star trackers on the -Y face (black baffles), patch antennas on the +X face
for i, dx in enumerate((-0.06, 0.04)):
    y = BY0 - 0.004
    prim("cylinder", f"StarTracker{i}", servo_mat, (BXC + dx, y - 0.02, BZ0 + 0.07),
         rot=(math.radians(90), 0, 0), radius=0.022, depth=0.04, vertices=32)
    prim("cone", f"StarTrackerBaffle{i}", servo_mat, (BXC + dx, y - 0.06, BZ0 + 0.07),
         rot=(math.radians(90), 0, 0), radius1=0.034, radius2=0.022, depth=0.045,
         vertices=32, end_fill_type="NOTHING")
for i, (dy, dz) in enumerate(((-0.12, -0.21), (0.12, -0.21))):
    box(f"PatchAntenna{i}", (0.008, 0.045, 0.045), (BX1 + 0.004, BYC + dy, BZ1 + dz), [radome])

# solar wings: SADA stub, CFRP yoke, three panels with hinges
SUN_LOCAL = SUN_TO  # the base translates only, never rotates
TILT = math.atan2(-SUN_LOCAL.y, SUN_LOCAL.z)
print("WING_TILT_DEG %.1f" % math.degrees(TILT))
for sgn, xface in ((1, BX1), (-1, BX0)):
    tag = "Near" if sgn > 0 else "Far"
    subdiv(prim("cylinder", f"SADA{tag}", bus_mli, (xface + sgn * 0.02, BYC, BZC),
                rot=(0, math.radians(90), 0), radius=0.03, depth=0.04, vertices=48), 3)
    wing = bpy.data.objects.new(f"Wing{tag}", None)
    scene.collection.objects.link(wing)
    wing.location = (xface + sgn * 0.04, BYC, BZC)
    wing.rotation_euler = (TILT, 0, 0)
    attach(wing)
    YOKE = 0.16
    for k, yy in enumerate((-0.15, 0.15)):
        strut(f"Yoke{tag}{k}", (0, 0, 0), (sgn * YOKE, yy, 0), 0.007, cfrp, wing)
    strut(f"YokeBar{tag}", (sgn * YOKE, -0.16, 0), (sgn * YOKE, 0.16, 0), 0.007, cfrp, wing)
    for j in range(3):
        x0 = YOKE + 0.012 + j * (PANEL_L + 0.012)
        box(f"Panel{tag}{j}", (PANEL_L, PANEL_W, PANEL_T), (sgn * (x0 + PANEL_L / 2), 0, 0),
            [cfrp, cells, panel_back], {"+z": 1, "-z": 2}, parent=wing)
        for yy in (-0.12, 0.12):
            prim("cylinder", f"Hinge{tag}{j}{'ab'[yy > 0]}", bus_alu, (sgn * (x0 - 0.006), yy, 0),
                 rot=(math.radians(90), 0, 0), parent=wing, radius=0.006, depth=0.04,
                 vertices=16)

# --- render settings ------------------------------------------------------
# Cycles (owner 2026-12-01): the scattering atmosphere, sun-lit Earth and cloud
# shadows need a path tracer. GPU (OptiX, else CUDA) when available.
r = scene.render
r.engine = "CYCLES"
r.resolution_x, r.resolution_y, r.resolution_percentage = 1280, 720, 100
cyc = scene.cycles
prefs = bpy.context.preferences.addons["cycles"].preferences
for dev in ("OPTIX", "CUDA"):
    try:
        prefs.compute_device_type = dev
        prefs.refresh_devices()
        gpus = [d for d in prefs.devices if d.type == dev]
        if gpus:
            for d in prefs.devices:
                d.use = d.type == dev
            cyc.device = "GPU"
            print("DEVICE", dev, [d.name for d in gpus])
            break
    except TypeError:
        continue
cyc.samples = int(arg("--samples", "96"))
cyc.use_adaptive_sampling = True
cyc.adaptive_threshold = 0.02
cyc.use_denoising = True
cyc.max_bounces, cyc.diffuse_bounces, cyc.glossy_bounces = 6, 2, 3
cyc.transmission_bounces, cyc.transparent_max_bounces = 2, 8
cyc.volume_bounces = 1
cyc.volume_step_rate = 1.0
cyc.sample_clamp_indirect = 5.0

# Bloom: a small Glare (Bloom) so the bright limb and sunlit edges bleed softly.
comp = bpy.data.node_groups.new("Bloom", "CompositorNodeTree")
comp.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
rl = comp.nodes.new("CompositorNodeRLayers")
gl = comp.nodes.new("CompositorNodeGlare")
go = comp.nodes.new("NodeGroupOutput")
for k, v in (("Type", "Bloom"), ("Quality", "High"), ("Threshold", 0.85),
             ("Strength", 0.35), ("Size", 0.5)):
    if k in gl.inputs:
        try:
            gl.inputs[k].default_value = v
        except (TypeError, ValueError):
            pass
comp.links.new(rl.outputs["Image"], gl.inputs["Image"])
comp.links.new(gl.outputs["Image"], go.inputs[0])
scene.compositing_node_group = comp
r.use_compositing = True

scene.view_settings.view_transform = "AgX"
try:
    scene.view_settings.look = "AgX - Medium High Contrast"
except TypeError:
    pass

blend = os.path.join(DATA, "inchworm_crawl.blend")
bpy.ops.wm.save_as_mainfile(filepath=blend)
print("SAVED", blend)

if STILL is not None:  # one frame or a comma-separated list
    r.image_settings.file_format = "PNG"
    for fr_ in (int(x) for x in STILL.split(",")):
        scene.frame_set(fr_)
        r.filepath = os.path.join(DATA, f"still_{fr_:03d}.png")
        bpy.ops.render.render(write_still=True)
        print("STILL", r.filepath)
elif not NO_RENDER:
    ims = r.image_settings
    if hasattr(ims, "media_type"):
        ims.media_type = "VIDEO"
    ims.file_format = "FFMPEG"
    r.ffmpeg.format = "MPEG4"
    r.ffmpeg.codec = "H264"
    r.ffmpeg.constant_rate_factor = "HIGH"
    r.filepath = os.path.join(DATA, "inchworm_crawl.mp4")
    bpy.ops.render.render(animation=True)
    print("VIDEO", r.filepath)
