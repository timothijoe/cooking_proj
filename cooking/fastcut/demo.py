"""Record simultaneous MCUT cuts of 16 held slices with native RTX/PhysX.

The blade is a visual cutting-plane guide, without collision or force control.
Released fragments move only under native gravity/contact; no pose staging.
"""

import argparse
import hashlib
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, required=True)
args = parser.parse_args()
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=False)

from isaacsim import SimulationApp

app = SimulationApp(
    {
        "headless": True,
        "width": 960,
        "height": 600,
        "renderer": "RayTracedLighting",
        "fast_shutdown": True,
    }
)
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pxr import Gf, UsdGeom, UsdShade

from cooking.cutting.geometry import Mesh, cutter_quad, ellipsoid, mass_properties
from cooking.fastcut.registry import Piece
from cooking.fastcut.scene import Scene


def write(name, value):
    (out / name).write_text(json.dumps(value, indent=2, default=lambda x: x.tolist()) + "\n")


try:
    scene = Scene(out, render=True)
    # Create a true flat slice from a closed ellipsoid, then place 16 copies.
    source = ellipsoid(radii=(0.04, 0.032, 0.024), centre=(0, 0, 0.025), rings=16, segments=32)
    for offset, side in ((-0.0025, 1), (0.0025, -1)):
        fragments, _ = scene.cutter.cut(
            source, cutter_quad([1, 0, 0], offset, bottom=-0.01, top=0.15, half_width=0.1), cut_id=1
        )
        assert len(fragments) == 2
        source = max(fragments, key=lambda m: side * mass_properties(m)["centre"][0])
    scene.stage.RemovePrim("/World/Food0")
    scene.parts.clear()
    scene.registry.pieces.clear()
    scene.centres.clear()
    # Keep the constructor's original mesh separate from this demo's inputs.
    scene.mesh_writer.saved.clear()
    for i in range(16):
        mesh = Mesh(
            source.vertices + [(i - 7.5) * 0.009, 0, 0], source.triangles.copy(), source.materials.copy()
        )
        name = f"/World/Food{i}"
        piece = Piece(name, mesh)
        scene.registry.pieces[name] = piece
        scene.parts[name] = mesh
        scene.author(name, mesh)
        scene.mesh_writer.save(piece)
    scene.registry.counter = 15
    scene.registry.initial_volume = sum(p.properties["volume"] for p in scene.registry.pieces.values())
    scene.active = set(scene.registry.pieces)
    scene.reset()
    scene.stage.RemovePrim("/World/Knife")
    guide = UsdGeom.Cube.Define(scene.stage, "/World/VisualBladeGuide")
    guide.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(guide)
    blade_position = xf.AddTranslateOp()
    xf.AddScaleOp().Set(Gf.Vec3f(0.17, 0.001, 0.06))
    UsdShade.MaterialBindingAPI.Apply(guide.GetPrim()).Bind(
        scene.material("GuideSteel", (0.48, 0.60, 0.67), 0.65, 0.28)
    )
    position = np.array([0.13, -0.24, 0.22])
    target = np.array([0, 0, 0.025])
    q = (
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*position), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        .GetInverse()
        .ExtractRotationQuat()
    )
    scene.camera.set_world_pose(
        position, np.r_[q.GetReal(), np.array(q.GetImaginary())], camera_axes="usd"
    )
    scene.camera.set_focal_length(2.4)
    font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 22, index=2)
    small = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 16, index=2)
    events = []
    frames = []
    traces = []
    completed = 0
    with ThreadPoolExecutor(max_workers=8) as executor:
        for frame in range(288):
            t = frame / 24
            # Two fully visible strokes, then release every remaining fixture.
            cut_index = 0 if t < 5.0 else 1
            start = 1.0 if cut_index == 0 else 5.0
            offset = (-0.010, 0.008)[cut_index]
            phase = t - start
            if phase < 0:
                bottom = 0.075
            elif phase < 1.5:
                bottom = 0.075 - 0.076 * phase / 1.5
            elif phase < 2.0:
                bottom = -0.001
            else:
                bottom = min(0.10, -0.001 + 0.101 * (phase - 2.0) / 1.0)
            if t >= 9.0:
                guide.CreateVisibilityAttr("invisible")
            blade_position.Set(Gf.Vec3d(0, offset, bottom + 0.03))
            if completed == cut_index and phase >= 1.5:
                scene.sync_registry()
                names = [
                    name
                    for name in scene.registry.query(
                        [0, 1, 0], offset, bottom=-0.001, top=0.15, half_width=0.085
                    )
                    if name in scene.active
                ]
                assert len(names) == 16, names
                before = len(scene.registry.pieces)
                begin = time.perf_counter()
                results = scene.split_targets(
                    [
                        {
                            "name": name,
                            "normal": [0, 1, 0],
                            "offset": offset,
                            "bottom": -0.001,
                            "top": 0.15,
                            "half_width": 0.085,
                        }
                        for name in names
                    ],
                    t,
                    completed + 1,
                    executor,
                )
                assert all(result["complete"] for result in results)
                scene.world.step(render=False)
                poses = scene.poses()
                assert len(poses) == before + 16
                assert all(np.isfinite(pose).all() for pose in poses.values())
                events.append(
                    {
                        "cut": completed + 1,
                        "time_s": t,
                        "targets": 16,
                        "before": before,
                        "after": len(poses),
                        "asset_ready_ms": (time.perf_counter() - begin) * 1000,
                    }
                )
                completed += 1
                print("VISUAL_BATCH_CUT", events[-1], flush=True)
                extra_step = 1
            else:
                extra_step = 0
            if frame == 216:
                scene.release_all(t)
            for _ in range(10 - extra_step):
                scene.world.step(render=False)
            poses = scene.poses()
            assert all(np.isfinite(pose).all() for pose in poses.values())
            traces.append({"time_s": (frame + 1) / 24, "poses": poses})
            scene.world.render()
            rgba = scene.camera.get_rgba()
            assert rgba.shape == (600, 960, 4) and rgba[:, :, :3].std() > 2
            im = Image.fromarray(rgba[:, :, :3])
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, 960, 66), fill=(17, 25, 34))
            draw.text((20, 10), "16 片食材同步切割", font=font, fill="white")
            draw.text(
                (20, 38),
                f"Isaac RTX  /  PhysX  /  MCUT        已切 {completed} / 2 刀        当前 {len(poses)} 块",
                font=small,
                fill=(175, 215, 227),
            )
            if events:
                timing = f"第 {completed} 刀   {events[-1]['asset_ready_ms']:.1f} ms"
                draw.text((936, 26), timing, font=font, fill=(110, 228, 190), anchor="rm")
            draw.rectangle((0, 541, 960, 600), fill=(17, 25, 34))
            label = (
                "夹具已松开，所有切块在重力和接触力作用下运动"
                if frame >= 216
                else "夹具固定待切部分，每刀切下的部分立即释放"
            )
            draw.text((20, 546), label, font=small, fill="white")
            draw.text(
                (20, 570),
                "刀片标示切割平面。食材已预先排好，未模拟机械臂和刀具受力。",
                font=small,
                fill=(190, 199, 207),
            )
            (out / "frames").mkdir(exist_ok=True)
            im.save(out / "frames" / f"{frame:05d}.jpg", quality=95)
            frames.append({"frame": frame, "bodies": len(poses), "cuts": completed})
            if frame % 48 == 0:
                print("VISUAL_FRAME", frame, flush=True)
    geometry = scene.registry.validate()
    assert completed == 2 and geometry["pieces"] == 48
    assert geometry["closed"] and geometry["positive_inertia"] and geometry["volume_error"] < 1e-6
    scene.save_meshes()
    scene.stage.GetRootLayer().Export(str(out / "scene.usda"))
    write("body_trace.json", traces)
    write("events.json", scene.events)
    write("frame_index.json", frames)
    write(
        "report.json",
        {
            "success": True,
            "initial_bodies": 16,
            "targets_per_cut": 16,
            "final_bodies": 48,
            "rows": events,
            "geometry": geometry,
            "frames": 288,
            "fps": 24,
            "simulated_s": 12.0,
            "scope": "Native MCUT/PhysX/RTX; prearranged held slices; visual-only blade guide; no robot or knife forces",
            "source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        },
    )

    print("VISUAL_BATCH_SUCCESS", out, flush=True)
except BaseException as error:
    import traceback

    write("error.json", {"error": str(error), "traceback": traceback.format_exc()})
    raise
finally:
    app.close()
