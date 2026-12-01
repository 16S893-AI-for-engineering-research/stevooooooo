"""Blender scene for the inchworm crawl (run INSIDE Blender, not with uv).

Input: ``out/blender/crawl_data.npz`` + ``crawl_frames.json`` from
``blender_crawl_export.py``. Builds the cell (materials by function: white quilted blanket on the tube, gold
MLI frame/DexArm base, brushed-aluminium links, dark anodised servos, orange
grippers), a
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


# 1. Boom: matte white thermal blanket, quilted (Voronoi pillows, ~2.5 cm cells,
#    stitch lines sunk) with fine fabric wrinkles.
mat, n_, b_ = pbr("BoomBlanket", "E8E8E4", 0.0, 0.8, spec=0.3)
vo = n_.nodes.new("ShaderNodeTexVoronoi")
vo.feature = "DISTANCE_TO_EDGE"
vo.inputs["Scale"].default_value = 40.0
n_.links.new(obj_coords(n_), vo.inputs["Vector"])
pil = n_.nodes.new("ShaderNodeMapRange")  # pillow profile: flat-topped, sunk at the seams
pil.inputs["From Max"].default_value = 0.12
n_.links.new(vo.outputs["Distance"], pil.inputs["Value"])
wr = n_.nodes.new("ShaderNodeTexNoise")
wr.inputs["Scale"].default_value = 260.0
wr.inputs["Detail"].default_value = 4.0
n_.links.new(obj_coords(n_), wr.inputs["Vector"])
hsum = n_.nodes.new("ShaderNodeMath"); hsum.operation = "MULTIPLY_ADD"
n_.links.new(wr.outputs["Fac"], hsum.inputs[0]); hsum.inputs[1].default_value = 0.15
n_.links.new(pil.outputs["Result"], hsum.inputs[2])
bump(n_, b_, hsum.outputs[0], 0.35, 0.002)

# 2. Gold MLI / Kapton foil: frame + DexArm base box; crinkled normals.
gold, n_, b_ = pbr("GoldMLI", "C8A24A", 0.9, 0.3)
cr = n_.nodes.new("ShaderNodeTexVoronoi")
cr.feature = "F1"; cr.distance = "EUCLIDEAN"
cr.inputs["Scale"].default_value = 90.0
n_.links.new(obj_coords(n_), cr.inputs["Vector"])
cn = n_.nodes.new("ShaderNodeTexNoise")
cn.inputs["Scale"].default_value = 35.0
cn.inputs["Detail"].default_value = 8.0
cn.inputs["Roughness"].default_value = 0.65
n_.links.new(obj_coords(n_), cn.inputs["Vector"])
cm_ = n_.nodes.new("ShaderNodeMath"); cm_.operation = "MULTIPLY_ADD"
n_.links.new(cr.outputs["Distance"], cm_.inputs[0]); cm_.inputs[1].default_value = 0.5
n_.links.new(cn.outputs["Fac"], cm_.inputs[2])
bump(n_, b_, cm_.outputs[0], 0.45, 0.001)

# 3. Brushed aluminium: arm links. Anisotropic highlight along the object Z
#    axis plus fine grooves (noise stretched along Z).
alu, n_, b_ = pbr("BrushedAluminium", "A8ABAE", 1.0, 0.4)
if "Anisotropic" in b_.inputs:
    b_.inputs["Anisotropic"].default_value = 0.6
    tg = n_.nodes.new("ShaderNodeTangent")
    tg.direction_type = "RADIAL"; tg.axis = "Z"
    n_.links.new(tg.outputs["Tangent"], b_.inputs["Tangent"])
gr = n_.nodes.new("ShaderNodeTexNoise")
gr.inputs["Scale"].default_value = 1.0
gr.inputs["Detail"].default_value = 2.0
n_.links.new(obj_coords(n_, scale=(4000, 4000, 20)), gr.inputs["Vector"])
bump(n_, b_, gr.outputs["Fac"], 0.08, 0.0005)

# 4. Servos / joints, camera mounts and the DexArm head: near-black anodised.
servo_mat, _, _ = pbr("AnodisedServo", "1E1F22", 0.5, 0.5)

# 5. Grippers: safety-orange accent (only here).
grip, _, _ = pbr("GripperOrange", "FF6A13", 0.0, 0.5)

BODY = {"baseforreal": gold, "B_Fix": gold, "B_Rot": gold,
        "EE": servo_mat, "lasercamera": servo_mat,
        "left_camera_mount": servo_mat, "right_camera_mount": servo_mat,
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
    me.materials.append(mat if link == meta["tube_link"] else BODY.get(link, alu))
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
