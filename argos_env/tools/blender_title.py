"""Title still for a swarm run: a long-exposure photograph of the show, rendered with Blender Cycles.

Every drone leaves a light trail along its real logged path over an exposure window (as a camera on a
tripod with the shutter open would record), and the drones are shown where they are when the shutter
closes. Plain concrete floor, no grid, a physical camera (depth of field, mild lens distortion), and
grain / vignette added afterwards by tools/photo_finish.py.

  blender -b --factory-startup -P tools/blender_title.py -- --run results/emu_p5_n150 \
      --out title.png --window 45,63 --azim -62 --elev 8
"""
import argparse
import math
import os
import sys
from types import SimpleNamespace

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blender_render as br  # noqa: E402


def args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--window", default="45,63", help="exposure t0,t1 in sim seconds")
    ap.add_argument("--azim", type=float, default=-62.0, help="camera azimuth around the subject (deg)")
    ap.add_argument("--elev", type=float, default=8.0, help="camera elevation above the subject center (deg)")
    ap.add_argument("--fill", type=float, default=0.62, help="subject width as a fraction of the frame")
    ap.add_argument("--shift-x", type=float, default=-0.16, help="lens shift; negative puts the subject right")
    ap.add_argument("--lens", type=float, default=28.0)
    ap.add_argument("--fstop", type=float, default=4.0)
    ap.add_argument("--trail", type=float, default=None, help="trail radius (m); default scales with the room")
    ap.add_argument("--trail-strength", type=float, default=6.0)
    ap.add_argument("--room-width", type=float, default=20.0, help="room width (m); scales trails and LEDs")
    ap.add_argument("--res", default="3840x2160")
    ap.add_argument("--samples", type=int, default=512)
    ap.add_argument("--exposure", type=float, default=-0.3)
    ap.add_argument("--cpu", action="store_true")
    return ap.parse_args(argv)


def mat_trail(strength):
    """Emission tinted by the object color, hotter (whiter) at the core like an overexposed streak."""
    m = bpy.data.materials.new("trail")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    info = nt.nodes.new("ShaderNodeObjectInfo")
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.35
    mix = nt.nodes.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    mix.inputs["B"].default_value = (1, 1, 1, 1)
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Strength"].default_value = strength
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 0.25
    nt.links.new(lw.outputs["Facing"], inv.inputs[1])  # facing camera -> core -> whiter
    nt.links.new(info.outputs["Color"], mix.inputs["A"])
    nt.links.new(inv.outputs["Value"], mix.inputs["Factor"])
    nt.links.new(mix.outputs["Result"], em.inputs["Color"])
    nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
    return m


def mat_concrete():
    """Sealed concrete: dark, slightly glossy with uneven roughness so reflections smear like a real floor."""
    m = bpy.data.materials.new("concrete")
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    n1 = nt.nodes.new("ShaderNodeTexNoise")
    n1.inputs["Scale"].default_value = 0.35
    n1.inputs["Detail"].default_value = 8.0
    n1.inputs["Roughness"].default_value = 0.6
    n2 = nt.nodes.new("ShaderNodeTexNoise")
    n2.inputs["Scale"].default_value = 18.0
    n2.inputs["Detail"].default_value = 4.0
    rough = nt.nodes.new("ShaderNodeMapRange")
    rough.inputs["To Min"].default_value = 0.18
    rough.inputs["To Max"].default_value = 0.55
    col = nt.nodes.new("ShaderNodeMapRange")
    col.inputs["To Min"].default_value = 0.012
    col.inputs["To Max"].default_value = 0.03
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.08
    nt.links.new(tc.outputs["Object"], n1.inputs["Vector"])
    nt.links.new(tc.outputs["Object"], n2.inputs["Vector"])
    nt.links.new(n1.outputs["Fac"], rough.inputs["Value"])
    nt.links.new(n2.outputs["Fac"], col.inputs["Value"])
    nt.links.new(rough.outputs["Result"], b.inputs["Roughness"])
    nt.links.new(col.outputs["Result"], b.inputs["Base Color"])
    nt.links.new(n2.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], b.inputs["Normal"])
    return m


def trail_curve(name, pts, radius, mat, color):
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = radius
    cu.bevel_resolution = 2
    sp = cu.splines.new("POLY")
    sp.points.add(len(pts) - 1)
    sp.points.foreach_set("co", np.c_[pts, np.ones(len(pts))].ravel())
    ob = bpy.data.objects.new(name, cu)
    ob.data.materials.append(mat)
    ob.color = (*color, 1)
    ob.visible_shadow = False
    bpy.context.collection.objects.link(ob)
    return ob


def compositor(sc):
    ng = bpy.data.node_groups.new("comp", "CompositorNodeTree")
    ng.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
    sc.compositing_node_group = ng
    rl = ng.nodes.new("CompositorNodeRLayers")
    glare = ng.nodes.new("CompositorNodeGlare")  # soft halation, not a sci-fi bloom
    glare.inputs["Type"].default_value = "Bloom"
    glare.inputs["Threshold"].default_value = 1.5
    glare.inputs["Strength"].default_value = 0.35
    glare.inputs["Size"].default_value = 0.5
    lens = ng.nodes.new("CompositorNodeLensdist")  # a real wide lens: slight barrel + fringing
    lens.inputs["Distortion"].default_value = -0.012
    lens.inputs["Dispersion"].default_value = 0.006
    out = ng.nodes.new("NodeGroupOutput")
    ng.links.new(rl.outputs["Image"], glare.inputs["Image"])
    ng.links.new(glare.outputs["Image"], lens.inputs["Image"])
    ng.links.new(lens.outputs["Image"], out.inputs[0])


def main():
    a = args()
    times, pos, vel, names, forms, plan = br.load_run(a.run)
    t0, t1 = (float(v) for v in a.window.split(","))
    k0, k1 = (int(np.argmin(np.abs(times - t))) for t in (t0, t1))
    pos = pos + np.array([0, 0, 0.12])  # same lift as the video: LEDs clear the floor
    scale = max(a.room_width / 20.0, 1.0)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    br.render_setup(sc, SimpleNamespace(res=a.res, fps=30, samples=a.samples, exposure=a.exposure, cpu=a.cpu))
    sc.cycles.max_bounces = 6
    sc.world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.0015, 0.0017, 0.0022, 1)
    sc.view_settings.look = "AgX - Base Contrast"
    compositor(sc)

    # ground
    bpy.ops.mesh.primitive_plane_add(size=600)
    bpy.context.active_object.data.materials.append(mat_concrete())

    # colors: the formation the drones are flying into when the shutter closes
    colors = br.led_colors(names, forms, plan, times, pos, SimpleNamespace(start_offset=45.0, segment_time=25.0))
    f_end = min(max(int((t1 - 45.0) // 25.0) + 1, 0), len(forms) - 1) if t1 >= 45.0 else 0
    cols = colors[f_end]

    # trails (subsampled 5x per sim tick for smooth curves) + the drones at the end of the exposure
    r = a.trail if a.trail else 0.008 * scale ** 0.5
    tm = mat_trail(a.trail_strength)
    tt = np.linspace(times[k0], times[k1], max(2, (k1 - k0) * 5))
    for i in range(pos.shape[1]):
        P = np.stack([np.interp(tt, times, pos[:, i, c]) for c in range(3)], 1)
        keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-3]
        if keep.sum() >= 2:
            trail_curve(f"trail{i}", P[keep], r, tm, cols[i])
    frame_mesh, led_mesh = br.drone_template(scale ** 0.5)
    led_mesh.data.materials[0].node_tree.nodes["Emission"].inputs["Strength"].default_value = 18.0 * scale ** 0.5
    for i in range(pos.shape[1]):
        loc = Vector(pos[k1, i])
        f = bpy.data.objects.new(f"drone{i}", frame_mesh.data)
        f.location = loc
        bpy.context.collection.objects.link(f)
        l = bpy.data.objects.new(f"led{i}", led_mesh.data)
        l.location = loc
        l.color = (*cols[i], 1)
        bpy.context.collection.objects.link(l)

    # camera: fit the trails' bounding box, subject pushed right for the title text
    pts = pos[k0:k1 + 1].reshape(-1, 3)
    lo, hi = pts.min(0), pts.max(0)
    ctr = (lo + hi) / 2
    width = np.linalg.norm(hi[:2] - lo[:2])
    cam_d = bpy.data.cameras.new("cam")
    cam_d.lens = a.lens
    cam_d.sensor_width = 36.0
    cam_d.shift_x = a.shift_x
    hfov = 2 * math.atan(18.0 / a.lens)
    dist = 0.5 * width / a.fill / math.tan(hfov / 2) + 0.5 * width
    az, el = math.radians(a.azim), math.radians(a.elev)
    loc = ctr + dist * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    loc[2] = max(loc[2], 1.4)  # tripod height at least
    cam = bpy.data.objects.new("cam", cam_d)
    bpy.context.collection.objects.link(cam)
    cam.location = Vector(loc)
    cam.rotation_mode = "QUATERNION"
    cam.rotation_quaternion = (Vector(ctr) - cam.location).to_track_quat("-Z", "Y")
    cam_d.dof.use_dof = True
    cam_d.dof.focus_distance = float(np.linalg.norm(ctr - loc))
    cam_d.dof.aperture_fstop = a.fstop
    sc.camera = cam
    print(f"[title] window {t0}-{t1} s, formation {f_end} {names[f_end]}, camera {np.round(loc, 1)}, dist {dist:.1f} m")

    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_depth = "8"
    sc.render.filepath = os.path.abspath(a.out)
    bpy.ops.render.render(write_still=True)
    print("[title] wrote", a.out)


main()
