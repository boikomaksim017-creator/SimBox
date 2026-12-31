"""Read the actual Ogawa caches via Blender, with no SimBox importer."""
from pathlib import Path
import math
import sys
import bpy
from mathutils import Vector

base = Path(sys.argv[-1]).resolve()
assert bpy.app.build_options.alembic
print("Blender", bpy.app.version_string, flush=True)


def open_archive(path, expected=1):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.render.fps = 48
    s.frame_set(0)
    result = bpy.ops.wm.alembic_import(filepath=str(path), set_frame_range=True,
                                       as_background_job=False)
    assert 'FINISHED' in result, result
    meshes = sorted((o for o in s.objects if o.type == 'MESH'), key=lambda o: o.name)
    print(path.name, "objects", len(meshes), "range", s.frame_start, s.frame_end, flush=True)
    assert len(meshes) == expected
    assert any(m.type == 'MESH_SEQUENCE_CACHE' for m in meshes[0].modifiers)
    return meshes


def positions(obj, frame):
    bpy.context.scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.data
    xyz = [evaluated.matrix_world @ v.co for v in mesh.vertices]
    assert len(mesh.polygons) and all(math.isfinite(x) for v in xyz for x in v)
    print("frame", frame, "vertices", len(xyz), "faces", len(mesh.polygons), flush=True)
    return xyz


def near(p, xyz):
    assert (p - Vector(xyz)).length < 0.0003, (p, xyz)


def center(points):
    return sum(points, Vector((0, 0, 0))) / len(points)


obj, = open_archive(base / 'rigid.abc')
p = positions(obj, 0)
assert len(p) == 8
near(center(p), (2, -6, 4))
near(p[0], (2-.592, -6+.592, 4-.592))
p = positions(obj, 24)
near(p[0], (4-.592, -6-.592, 4-.592))
near(center(positions(obj, 48)), (6, -6, 4))
obj, = open_archive(base / 'cuboid.abc')
near(positions(obj, 0)[0], (2-2.25, -6+.6, 4-.25))
near(positions(obj, 24)[0], (4-.6, -6-2.25, 4-.25))
obj, = open_archive(base / 'tube.abc')
p = positions(obj, 0)
assert len(p) == 32
near(center(p), (2, -6, 4))
near(p[0], (2-2.25, -6+.6, 4-.25))
near(positions(obj, 24)[0], (4-.6, -6-2.25, 4-.25))
obj, = open_archive(base / 'shards.abc')
near(positions(obj, 0)[7], (1+.296, -3-.296, 2+.296+.12))
near(center(positions(obj, 12)), (2, -3, 2))
p = positions(obj, 15)
assert len(p) == 8
near(center(p), (2.25, -3, 2))
p = positions(obj, 18)
assert len(p) == 16
near(center(p[:8]), (3, -3, 2))
near(center(p[8:]), (4, -3, 2))
p = positions(obj, 48)
near(center(p[:8]), (5, -3, 2))
assert p[0].x > 5 and p[0].z > 2
assert len(positions(obj, 0)) == 8
obj, = open_archive(base / 'coarse.abc')
assert len(positions(obj, 0)) == 8 and len(positions(obj, 24)) == 64
first, second = open_archive(base / 'groups.abc', 2)
assert len(positions(first, 0)) == 512*8
near(center(positions(second, 48)), (512, 0, 2))
if (base.parent / 'SimBox-Replay-001.abc').exists():
    obj, = open_archive(base.parent / 'SimBox-Replay-001.abc')
    start = positions(obj, 0)
    end = positions(obj, 48)
    assert len(end) != len(start)
    assert len(positions(obj, 0)) == len(start)
print("Blender Alembic import and playback PASS", flush=True)
