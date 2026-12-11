"""Blender (Cycles) render of a swarm run: quadcopters with show LEDs flying the logged trajectory.

Runs inside Blender, reads the same run folder as tools/render.py (trajectory.csv, formations.csv,
and plan.csv when the run is CBBA). Writes PNG frames plus captions.json (video-time spans of the
planning phase and each formation) for the ffmpeg step in slurm/blender_render.sbatch.

  blender -b --factory-startup -P tools/blender_render.py -- \
      --run results/emu_p5_cbba --out results/emu_p5_cbba/blender --start-offset 45
  ... -- --preview     # one still per formation, for look-dev

Video time: sim seconds [--start, --end] played at --speed x real time and --fps.
LED colors: each formation has a color ramp over its slot index; a drone takes the color of the slot
it was assigned (plan.csv), fading over --fade s once the formation becomes the target. Without
plan.csv the slot is the nearest one at the end of the formation's window.
"""
import argparse
import colorsys
import csv
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Vector

G = 9.81
LIFT = 0.12  # sim positions are the body center; the LED hangs below it, so lift it off the floor


def args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--start-offset", type=float, default=45.0, help="planning time before the show clock")
    ap.add_argument("--segment-time", type=float, default=25.0)
    ap.add_argument("--start", type=float, default=38.0, help="first sim second in the video")
    ap.add_argument("--end", type=float, help="last sim second (default: end of the log)")
    ap.add_argument("--speed", type=float, default=4.0, help="sim seconds per video second")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--fade", type=float, default=3.0, help="LED color fade per formation (sim s)")
    ap.add_argument("--room", default="20,20,8")
    ap.add_argument("--res", default="1920x1080")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--exposure", type=float, default=0.0)
    ap.add_argument("--led-scale", type=float, default=None,
                    help="LED size and brightness factor; default sqrt(room width / 20 m), so LEDs stay visible in big rooms")
    ap.add_argument("--preview", action="store_true", help="one still per formation instead of the video")
    ap.add_argument("--skip-existing", action="store_true")
    ap.add_argument("--frames", help="render only frames A-B (to split the video over several jobs)")
    ap.add_argument("--cpu", action="store_true")
    return ap.parse_args(argv)


# ------------------------------------------------------------------ data
def load_run(run):
    raw = np.loadtxt(os.path.join(run, "trajectory.csv"), delimiter=",", skiprows=1)
    n = int(raw[:, 2].max()) + 1
    times = raw[::n, 1]
    pos = raw[:, 3:6].reshape(len(times), n, 3)
    vel = raw[:, 6:9].reshape(len(times), n, 3)
    names, slots = {}, {}
    with open(os.path.join(run, "formations.csv")) as fh:
        for r in csv.DictReader(fh):
            f = int(r["formation"])
            names[f] = r["name"]
            slots.setdefault(f, {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    forms = [np.array([slots[f][s] for s in sorted(slots[f])]) for f in sorted(slots)]
    plan = None
    p = os.path.join(run, "plan.csv")
    if os.path.exists(p):
        rows = np.loadtxt(p, delimiter=",", skiprows=1, dtype=int).reshape(-1, len(forms))
        plan = np.full((n, len(forms)), -1, int)
        plan[rows[:, 0], 1:] = rows[:, 1:]
    return times, pos, vel, [names[f] for f in sorted(names)], forms, plan


def ramp(name, u):
    """LED color (linear RGB) for position u in [0, 1] along a formation's slots."""
    hsv = lambda h, s=1.0, v=1.0: colorsys.hsv_to_rgb(h % 1.0, s, v)
    if name == "ring":
        c = hsv(u)  # closed loop: the hue wraps with it
    elif name == "helix":
        c = hsv(0.8 * u)  # red at the bottom -> violet at the top
    elif name == "sphere":
        c = hsv(0.50 + 0.17 * u)  # cyan -> blue
    elif name == "heart":
        c = hsv(0.97 + 0.04 * u, 0.85)  # red -> pink
    elif name == "box":
        c = hsv(0.07 + 0.06 * u, 0.9)  # amber -> gold
    elif name == "wall":
        c = hsv(0.75 + 0.15 * u)  # violet -> magenta
    elif name == "wave":
        c = hsv(0.33 + 0.30 * u)  # green -> blue
    else:  # launch, land
        c = (1.0, 0.92, 0.8)
    return np.array(c)


def slot_param(name, P):
    """Position of each slot along the formation's color ramp, in [0, 1], from its geometry
    (slot order in the show file doesn't follow the shape)."""
    c = P - P.mean(axis=0)
    if name in ("ring", "heart", "box"):
        u = (np.arctan2(c[:, 1], c[:, 0]) + math.pi) / (2 * math.pi)  # around the shape
        return u
    v = c[:, 2] if name in ("sphere", "helix") else c[:, 0]  # bottom->top, or left->right
    return (v - v.min()) / max(np.ptp(v), 1e-9)


def led_colors(names, forms, plan, times, pos, a):
    """colors[f][i]: LED color of drone i while formation f is the target (f = 0: on the pad)."""
    n = pos.shape[1]
    out = [np.tile(ramp("launch", 0), (n, 1))]
    for f in range(1, len(forms)):
        S = len(forms[f])
        if plan is not None and (plan[:, f] >= 0).all():
            slot = plan[:, f]
        else:
            k = int(np.argmin(np.abs(times - (a.start_offset + f * a.segment_time - 0.5))))
            slot = np.argmin(np.linalg.norm(pos[k][:, None] - forms[f][None], axis=2), axis=1)
        u = slot_param(names[f], forms[f])
        out.append(np.array([ramp(names[f], u[s]) for s in slot]))
    return out


# ------------------------------------------------------------------ keyframing (Blender 4.4+ slotted actions)
def fcurves(ob):
    act = ob.animation_data.action
    if getattr(act, "layers", None):
        from bpy_extras import anim_utils
        return anim_utils.action_get_channelbag_for_slot(act, ob.animation_data.action_slot).fcurves
    return act.fcurves


def bake(ob, path, frames, values, interp="BEZIER"):
    """Keyframe ob.<path> (all components) at frames with values (len(frames) x dim), in bulk."""
    values = np.asarray(values, float).reshape(len(frames), -1)
    if values.shape[1] == 1:
        ob.keyframe_insert(path, frame=float(frames[0]))  # scalar property: no index
    else:
        for c in range(values.shape[1]):
            ob.keyframe_insert(path, index=c, frame=float(frames[0]))
    for fc in fcurves(ob):
        if fc.data_path != path:
            continue
        fc.keyframe_points.clear()
        fc.keyframe_points.add(len(frames))
        co = np.empty(2 * len(frames))
        co[0::2], co[1::2] = frames, values[:, fc.array_index]
        fc.keyframe_points.foreach_set("co", co)
        fc.keyframe_points.foreach_set("interpolation",
                                       [bpy.types.Keyframe.bl_rna.properties["interpolation"]
                                        .enum_items[interp].value] * len(frames))
        if interp == "BEZIER":
            for kp in fc.keyframe_points:
                kp.handle_left_type = kp.handle_right_type = "AUTO_CLAMPED"
        fc.update()


# ------------------------------------------------------------------ materials
def mat_principled(name, color, rough=0.4, metal=0.0, alpha=1.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Alpha"].default_value = alpha
    return m


def mat_led(strength):
    """Emission colored by the object's color (keyframed per drone)."""
    m = bpy.data.materials.new("led")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    info = nt.nodes.new("ShaderNodeObjectInfo")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Strength"].default_value = strength
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(info.outputs["Color"], em.inputs["Color"])
    nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
    return m


def mat_emit(name, color, strength):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*color, 1)
    em.inputs["Strength"].default_value = strength
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
    return m


# ------------------------------------------------------------------ geometry
def mesh_obj(name, op, mat, **kw):
    op(**kw)
    ob = bpy.context.active_object
    ob.name = name
    ob.data.materials.append(mat)
    for p in ob.data.polygons:
        p.use_smooth = True
    return ob


def drone_template(led_scale=1.0):
    """Quadcopter parts (meshes at the drone origin), sized to the sim's 0.35 m body radius."""
    carbon = mat_principled("carbon", (0.02, 0.02, 0.025), rough=0.35, metal=0.3)
    shell = mat_principled("shell", (0.75, 0.77, 0.8), rough=0.3, metal=0.3)
    disc = mat_principled("prop_disc", (0.05, 0.05, 0.06), rough=0.5, alpha=0.18)
    parts = []
    parts.append(mesh_obj("body", bpy.ops.mesh.primitive_cube_add, shell, size=1.0))
    parts[-1].scale = (0.11, 0.11, 0.035)
    parts.append(mesh_obj("top", bpy.ops.mesh.primitive_uv_sphere_add, carbon, radius=0.07,
                          segments=16, ring_count=8, location=(0, 0, 0.03)))
    parts[-1].scale = (1, 1, 0.45)
    arm_r = 0.21
    for k in range(4):
        ang = math.pi / 4 + k * math.pi / 2
        cx, cy = math.cos(ang), math.sin(ang)
        arm = mesh_obj(f"arm{k}", bpy.ops.mesh.primitive_cylinder_add, carbon, radius=0.012, depth=arm_r,
                       vertices=10, location=(cx * arm_r / 2, cy * arm_r / 2, 0),
                       rotation=(0, math.pi / 2, ang))
        motor = mesh_obj(f"motor{k}", bpy.ops.mesh.primitive_cylinder_add, carbon, radius=0.022, depth=0.04,
                         vertices=12, location=(cx * arm_r, cy * arm_r, 0.01))
        prop = mesh_obj(f"prop{k}", bpy.ops.mesh.primitive_cylinder_add, disc, radius=0.12, depth=0.003,
                        vertices=32, location=(cx * arm_r, cy * arm_r, 0.035))
        parts += [arm, motor, prop]
    for p in parts:
        bpy.ops.object.select_all(action="DESELECT")
        p.select_set(True)
        bpy.context.view_layer.objects.active = p
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    bpy.ops.object.select_all(action="DESELECT")
    for p in parts:
        p.select_set(True)
    bpy.context.view_layer.objects.active = parts[0]
    bpy.ops.object.join()
    frame = bpy.context.active_object
    frame.name = "drone_frame"
    led = mesh_obj("led", bpy.ops.mesh.primitive_uv_sphere_add, mat_led(30.0 * led_scale), radius=0.055 * led_scale,
                   segments=16, ring_count=8, location=(0, 0, -0.05))
    bpy.ops.object.transform_apply(location=True)
    for ob in (frame, led):
        for c in ob.users_collection:
            c.objects.unlink(ob)
    return frame, led


def line_box(lo, hi, mat, r=0.015, top=True):
    c = [Vector((x, y, z)) for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])]
    for a in range(8):
        for b in range(a + 1, 8):
            if sum(c[a][i] != c[b][i] for i in range(3)) == 1 and (top or min(c[a][2], c[b][2]) == lo[2]):
                d = c[b] - c[a]
                mesh_obj("edge", bpy.ops.mesh.primitive_cylinder_add, mat, radius=r, depth=d.length,
                         vertices=8, location=(c[a] + c[b]) / 2,
                         rotation=d.to_track_quat("Z", "Y").to_euler())


def stage(room):
    hx, hy, hz = room[0] / 2, room[1] / 2, room[2]
    floor = mat_principled("floor", (0.012, 0.013, 0.017), rough=0.22, metal=0.0)
    mesh_obj("floor", bpy.ops.mesh.primitive_plane_add, floor, size=120)
    grid = mat_emit("grid", (0.25, 0.4, 0.7), 0.35)
    for v in np.arange(-hx, hx + 1e-6, 2.0):
        mesh_obj("gx", bpy.ops.mesh.primitive_cube_add, grid, size=1, location=(v, 0, 0.001)).scale = (0.012, 2 * hy, 0.001)
    for v in np.arange(-hy, hy + 1e-6, 2.0):
        mesh_obj("gy", bpy.ops.mesh.primitive_cube_add, grid, size=1, location=(0, v, 0.001)).scale = (2 * hx, 0.012, 0.001)
    line_box((-hx, -hy, 0), (hx, hy, hz), mat_emit("room", (0.35, 0.5, 0.85), 0.5), top=False)
    # soft key light from above so the airframes read against the dark
    bpy.ops.object.light_add(type="AREA", location=(0, 0, hz + 6))
    key = bpy.context.active_object
    key.data.size = 2 * hx
    key.data.energy = 3000
    key.data.color = (0.75, 0.82, 1.0)
    key.visible_glossy = False  # no hot spot reflected in the glossy floor


def compositor(sc):
    ng = bpy.data.node_groups.new("comp", "CompositorNodeTree")
    ng.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
    sc.compositing_node_group = ng
    rl = ng.nodes.new("CompositorNodeRLayers")
    glare = ng.nodes.new("CompositorNodeGlare")
    glare.inputs["Type"].default_value = "Bloom"
    glare.inputs["Threshold"].default_value = 1.0
    glare.inputs["Strength"].default_value = 0.9
    glare.inputs["Size"].default_value = 0.55
    ng.links.new(rl.outputs["Image"], glare.inputs["Image"])
    out = ng.nodes.new("NodeGroupOutput")
    ng.links.new(glare.outputs["Image"], out.inputs[0])


def render_setup(sc, a):
    sc.render.engine = "CYCLES"
    rx, ry = (int(v) for v in a.res.split("x"))
    sc.render.resolution_x, sc.render.resolution_y = rx, ry
    sc.render.fps = a.fps
    sc.cycles.samples = a.samples
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 4
    sc.render.use_persistent_data = True
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.exposure = a.exposure
    try:
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    if not a.cpu:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for dev in ("OPTIX", "CUDA"):
            try:
                prefs.compute_device_type = dev
                prefs.get_devices()
                if [d for d in prefs.devices if d.type == dev]:
                    for d in prefs.devices:
                        d.use = d.type == dev
                    sc.cycles.device = "GPU"
                    print(f"[blender] {dev}")
                    break
            except Exception as e:
                print("[blender] no", dev, e)
    world = bpy.data.worlds.new("night")
    sc.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.004, 0.005, 0.01, 1)
    compositor(sc)


def ease(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3 - 2 * u)


def damped(x, tau):
    """Zero-lag exponential smoothing along axis 0 (a steady camera operator)."""
    out = x.copy(); al = 1.0 / max(tau, 1.0)
    for i in range(1, len(out)):
        out[i] = out[i - 1] + al * (x[i] - out[i - 1])
    for i in range(len(out) - 2, -1, -1):
        out[i] = out[i + 1] + al * (out[i] - out[i + 1])
    return out


def shot_list(a, names, forms, times, pos, room, end):
    """[(t0, t1, name, fn)], fn(t, u) -> (cam locs, targets, lens per frame, f-stop) with u in [0, 1].

    Every formation gets two shots: a moving one while the drones travel (first 44% of its window)
    and a composed one that shows the finished shape. Designed for the 20 x 20 x 8 m room and scaled
    with it; formations with unknown names get a follow-cam and an orbit."""
    sx = max(room[0], room[1]) / 20.0
    sz = room[2] / 8.0
    C = np.array([0.0, 0.0, 4.0 * sz])
    V = lambda *p: np.array(p, float)
    used = set()

    def path(l0, l1, t0_, t1_, lens0, lens1=None, fstop=11.0):
        l0, l1, t0_, t1_ = (np.asarray(v, float) for v in (l0, l1, t0_, t1_))
        def fn(t, u):
            e = ease(u)[:, None]
            lz = lens0 + ((lens1 or lens0) - lens0) * e[:, 0]
            return l0 + (l1 - l0) * e, t0_ + (t1_ - t0_) * e, lz, fstop
        return fn

    def orbit(r, h, a0, a1, lens, tgt=C, fstop=11.0):
        def fn(t, u):
            ang = np.radians(a0 + (a1 - a0) * u)  # constant angular speed reads as a dolly track
            L = np.stack([tgt[0] + r * np.cos(ang), tgt[1] + r * np.sin(ang), np.full(len(u), h)], 1)
            return L, np.tile(tgt, (len(u), 1)), np.full(len(u), lens), fstop
        return fn

    def follow(ta, tb, back=3.2, up=1.3, lens=38):
        """Chase the drone that travels furthest in [ta, tb]; shallow focus on it."""
        ka, kb = (int(np.argmin(np.abs(times - x))) for x in (ta, tb))
        disp = np.linalg.norm(pos[kb] - pos[ka], axis=1)
        disp[list(used)] = -1
        i = int(np.argmax(disp)); used.add(i)
        d = pos[kb, i] - pos[ka, i]; d[2] = 0
        d = d / np.linalg.norm(d) if np.linalg.norm(d) > 0.5 else V(0, 1, 0)
        side = V(-d[1], d[0], 0)
        def fn(t, u):
            P = np.stack([np.interp(t, times, pos[:, i, c]) for c in range(3)], 1)
            Ps = damped(P, 6)
            L = Ps - back * sx * d + 0.7 * back * sx * side + V(0, 0, up * sz)
            T = damped(P, 2) + 1.5 * d
            return L, T, np.full(len(t), lens), 2.8
        return fn

    Ps, T = a.start_offset, a.segment_time
    shots = [(a.start, Ps, "pad dolly",
              path(V(-7, -5.5, 0.7) * [sx, sx, sz], V(-1, -5.2, 0.6) * [sx, sx, sz],
                   V(-3, -1.5, 0.2) * [sx, sx, 1], V(2, -1.5, 0.3) * [sx, sx, 1], 32, fstop=4.0))]
    for f in range(1, len(names)):
        t0, tm, t1 = Ps + (f - 1) * T, Ps + (f - 1) * T + 0.44 * T, Ps + f * T
        if t0 >= end:
            break
        n = names[f]
        L = lambda x, y, z: V(x * sx, y * sx, z * sz)
        if n == "ring":
            A = path(L(0, -12, 0.6), L(4, -11, 1.2), L(0, 0, 1.5), L(0, 0, 4), 24)          # low angle, take-off
            B = path(L(0, -10, 19), L(-4, -13, 13), C, C, 30)                                # crane down
        elif n == "sphere":
            A = follow(t0, tm)
            B = orbit(13 * sx, 6 * sz, 200, 250, 40)
        elif n == "heart":
            A = path(L(-8, -16, 10), L(8, -16, 10), L(-3, 0, 4), L(3, 0, 4), 30)               # tracking shot
            B = path(L(0, -4, 18), L(1.5, -3.5, 17.5), L(0, 0.5, 4), L(0, 0.5, 4), 17)             # top-down
        elif n == "helix":
            def A(t, u, r=1.2 * sx):                                                         # inside, looking up
                ang = np.radians(-90 + 80 * u)
                Lc = np.stack([r * np.cos(ang), r * np.sin(ang), np.full(len(u), 0.5 * sz)], 1)
                return Lc, np.tile(V(0.3, 0.3, 7.5 * sz), (len(u), 1)), np.full(len(u), 16.0), 11.0
            B = orbit(11 * sx, 4 * sz, 300, 360, 35)
        elif n == "box":
            A = follow(t0, tm, back=4.5, up=2.5, lens=32)
            B = path(L(-15, -7, 10), L(-10.5, -5, 7), C, C, 35)                               # dolly in                        # dolly in
        elif n == "wall":
            A = path(L(12, -9, 1), L(10, -11, 4), C, C, 28)                                  # rising diagonal
            B = path(L(0, -21, 4), L(0, -15, 4), C, C, 32)                                   # frontal push-in
        elif n == "wave":
            A = path(L(-13, -9, 1.5), L(-5, -14, 1.8), C, C, 26)                             # low sweep
            B = orbit(15 * sx, 10 * sz, 250, 300, 32)
        elif n == "land":
            A = follow(t0, tm, up=1.8)
            B = path(L(-3, -10, 3), L(-9, -20, 15), L(0, 0, 2), L(0, 0, 1), 30)              # pull back, the end
        else:
            A, B = follow(t0, tm), orbit(13 * sx, 6 * sz, 0, 60, 35)
        last = f == len(names) - 1 or t1 >= end
        shots += [(t0, tm, f"{n} A", A), (tm, max(t1, end) if last else t1, f"{n} B", B)]
    return shots


def look_at(ob, target):
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = (Vector(target) - ob.location).to_track_quat("-Z", "Y")


# ------------------------------------------------------------------ main
def main():
    a = args()
    room = [float(v) for v in a.room.split(",")]
    times, pos, vel, names, forms, plan = load_run(a.run)
    N = pos.shape[1]
    end = a.end if a.end is not None else times[-1]
    fpsim = a.fps / a.speed  # video frames per sim second
    to_frame = lambda t: 1.0 + (t - a.start) * fpsim
    n_frames = int(math.floor(to_frame(end)))
    print(f"[blender] {N} drones, {len(times)} samples, sim {a.start:.0f}-{end:.0f} s -> {n_frames} frames")

    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    render_setup(sc, a)
    sc.frame_start, sc.frame_end = 1, n_frames
    stage(room)
    led_scale = a.led_scale or max(1.0, (max(room[0], room[1]) / 20.0) ** 0.5)
    frame_mesh, led_mesh = drone_template(led_scale)

    # tilt toward the acceleration, like a real multirotor (a = dv/dt, lightly smoothed)
    acc = np.gradient(vel, times, axis=0)
    ker = np.ones(3) / 3
    acc = np.apply_along_axis(lambda x: np.convolve(x, ker, mode="same"), 0, acc)
    pitch = np.arctan2(acc[..., 0], G)
    roll = -np.arctan2(acc[..., 1], G)

    cols = led_colors(names, forms, plan, times, pos, a)
    keep = (times >= a.start - 1.0) & (times <= end + 1.0)
    fr = to_frame(times[keep])
    # LED keys: dim white while CBBA negotiates on the pad, lights up at take-off,
    # then fades to each formation's color once it becomes the target
    pad = cols[0][0]
    led_keys = [(a.start, 0.6 * pad), (a.start_offset - 0.5, 0.6 * pad), (a.start_offset + 0.8, pad)]
    for f in range(1, len(forms)):
        t0 = a.start_offset + (f - 1) * a.segment_time
        led_keys += [(t0 + 1.0, None), (t0 + 1.0 + a.fade, f)]  # after the take-off key at +0.8
    for i in range(N):
        d = bpy.data.objects.new(f"drone_{i:03d}", None)
        sc.collection.objects.link(d)
        for src in (frame_mesh, led_mesh):
            ob = bpy.data.objects.new(f"{src.name}_{i:03d}", src.data)
            ob.parent = d
            sc.collection.objects.link(ob)
            if src is led_mesh:
                led = ob
        d.animation_data_create()
        bake(d, "location", fr, pos[keep, i] + [0, 0, LIFT])
        bake(d, "rotation_euler", fr, np.stack([roll[keep, i], pitch[keep, i], np.zeros(keep.sum())], 1))
        led.animation_data_create()
        lf, lc, prev = [], [], None
        for t, c in led_keys:
            if c is None:
                c = prev  # hold the previous color until the fade starts
            elif isinstance(c, int):
                c = cols[c][i]
            lf.append(to_frame(t))
            lc.append([*c, 1.0])
            prev = c
        bake(led, "color", np.array(lf), np.array(lc), interp="LINEAR")

    # camera: a cut sequence of shots (see shot_list), keyed every frame
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.clip_end = 300
    cam.data.dof.use_dof = True
    shots = shot_list(a, names, forms, times, pos, room, end)
    fr = np.arange(1, n_frames + 1)
    tt = a.start + (fr - 1) / fpsim
    locs, quats, lens, focus, fstop = [], [], [], [], []
    shot_of = np.zeros(len(fr), int)
    for k, (t0, t1, name, fn) in enumerate(shots):
        m = (tt >= t0) & (tt < t1) if k < len(shots) - 1 else tt >= t0
        shot_of[m] = k
    for k, (t0, t1, name, fn) in enumerate(shots):
        idx = np.nonzero(shot_of == k)[0]
        if not len(idx):
            continue
        L, T, lz, fs = fn(tt[idx], (tt[idx] - t0) / max(t1 - t0, 1e-6))
        for j in range(len(idx)):
            cam.location = Vector(L[j])
            look_at(cam, T[j])
            locs.append(tuple(cam.location)); quats.append(tuple(cam.rotation_quaternion))
            lens.append(lz[j]); focus.append(float(np.linalg.norm(T[j] - L[j]))); fstop.append(fs)
    cam.animation_data_create()
    bake(cam, "location", fr, locs, interp="LINEAR")
    bake(cam, "rotation_quaternion", fr, quats, interp="LINEAR")
    cam.data.animation_data_create()
    bake(cam.data, "lens", fr, lens, interp="LINEAR")
    bake(cam.data, "dof.focus_distance", fr, focus, interp="LINEAR")
    bake(cam.data, "dof.aperture_fstop", fr, fstop, interp="CONSTANT")
    first = {k: int(fr[shot_of == k][0]) for k in set(shot_of.tolist())}
    for k in sorted(first):
        print(f"[blender] shot {k:2d} {shots[k][2]:<18s} from frame {first[k]}")

    # captions (video seconds) for the ffmpeg overlay
    os.makedirs(a.out, exist_ok=True)
    vt = lambda t: max(0.0, (t - a.start) / a.speed)
    caps = [dict(t0=0.0, t1=vt(a.start_offset), text="CBBA consensus on the pad")]
    for f in range(1, len(forms)):
        t0 = a.start_offset + (f - 1) * a.segment_time
        if t0 < end:
            last = f == len(forms) - 1 or t0 + a.segment_time >= end
            caps.append(dict(t0=vt(t0), t1=vt(end if last else t0 + a.segment_time), text=f"{f}  {names[f]}"))
    json.dump(dict(captions=caps, drones=N, speed=a.speed, fps=a.fps, frames=n_frames),
              open(os.path.join(a.out, "captions.json"), "w"), indent=1)

    if a.preview:  # the middle frame of every shot
        for k in sorted(first):
            span = np.nonzero(shot_of == k)[0]
            sc.frame_set(int(fr[span[len(span) // 2]]))
            sc.render.filepath = os.path.join(a.out, f"preview_{k:02d}_{shots[k][2].replace(' ', '_')}.png")
            bpy.ops.render.render(write_still=True)
            print(f"[blender] wrote {sc.render.filepath}")
        return
    f0, f1 = (int(v) for v in a.frames.split("-")) if a.frames else (1, n_frames)
    for f in range(max(f0, 1), min(f1, n_frames) + 1):
        path = os.path.join(a.out, f"frame_{f:04d}.png")
        if a.skip_existing and os.path.exists(path):
            continue
        sc.frame_set(f)
        sc.render.filepath = path
        bpy.ops.render.render(write_still=True)
        if f % 50 == 0:
            print(f"[blender] frame {f}/{n_frames}", flush=True)

if __name__ == "__main__":  # importable by tools/blender_title.py
    main()
