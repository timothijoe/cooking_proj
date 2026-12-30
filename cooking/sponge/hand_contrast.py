"""Optional depth-based inspection view of the tabletop glove. Offline only."""
import argparse
from pathlib import Path

from .tabletop_video import FPS, label, mj, np, video
from PIL import Image, ImageDraw, ImageFilter


def shade(rgb, depth, skin):
    """Light the foreground lip and shade the far side of depth discontinuities."""
    z = np.pad(depth, 1, mode="edge")
    near = np.zeros_like(depth)
    far = np.zeros_like(depth)
    for neighbour in (z[:-2, 1:-1], z[2:, 1:-1], z[1:-1, :-2], z[1:-1, 2:]):
        dz = neighbour - depth
        np.maximum(near, dz, out=near)
        np.maximum(far, -dz, out=far)

    def soften(field, radius):
        # Smoothly ramp the rim from 2 to 16 mm at 1080p.
        alpha = np.clip((field - .002) * 18000, 0, 255).astype(np.uint8)
        blur = Image.fromarray(alpha).filter(ImageFilter.GaussianBlur(radius))
        return np.asarray(blur, dtype=np.float32) / 255

    gy, gx = np.gradient(depth)
    slope = (.75 * gy - .66 * gx) / np.sqrt(gx * gx + gy * gy + .00000011)
    slope *= np.clip(1 - np.maximum(near, far) / .004, 0, 1)
    light = (180 * soften(near, 1.3) + 115 * soften(near, 4)
             - 115 * soften(far, 3) + 34 * np.maximum(slope, 0)**2)
    # Do not let the foreground highlight bleed onto an occluded finger.
    light = np.where(far > .004, np.minimum(light, -16), light)
    result = rgb.copy()
    result[skin] = np.clip(rgb[skin] * 1.36 + light[skin, None], 0, 255)
    return result


def compare(renderer, model, data, time):
    renderer.update_scene(data, camera="Cam4")
    # Fixed 1080p crop with padding for the blur, identical on both sides.
    roi = np.s_[70:830, 980:1900]
    rgb = renderer.render()[roi].copy()
    renderer.enable_depth_rendering()
    depth = renderer.render()[roi].copy()
    renderer.disable_depth_rendering()
    renderer.enable_segmentation_rendering()
    ids = renderer.render()[roi]
    renderer.disable_segmentation_rendering()
    mask = ((ids[..., 1] == int(mj.mjtObj.mjOBJ_SKIN)) &
            np.isin(ids[..., 0], [model.skin("Wuji2_knit").id, model.skin("Wuji2_grip").id]))
    if not mask.any():
        raise ValueError("Glove outside the tabletop Cam4 crop")
    enhanced = shade(rgb, depth, mask)
    canvas = Image.new("RGB", (1764, 796), "#101b25")
    draw = ImageDraw.Draw(canvas)
    for x, pixels, title in [(0, rgb, "原始渲染"), (884, enhanced, "轮廓增强")]:
        canvas.paste(Image.fromarray(pixels[20:-20, 20:-20]), (x, 76))
        label(draw, (x+25, 38), title, 30, "#72e0ca" if x else "#e7edf2", bold=True)
        label(draw, (x+850, 38), f"Cam 4    /    {time:.2f} s", 22, "#b3c4d0", anchor="rm")
    return canvas


def main(folder, out):
    model = mj.MjModel.from_xml_path(str(folder / "display.xml"))
    data = mj.MjData(model)
    with np.load(folder / "trajectory.npz") as archive:
        t, q = archive["time"], archive["qpos"]
    out.mkdir(parents=True, exist_ok=False)
    with mj.Renderer(model, 1080, 1920) as renderer, video(out / "compare.mp4", 1764, 796) as stream:
        for frame, i in enumerate(np.searchsorted(t, np.arange(0, t[-1], .5/FPS))):
            data.qpos[:] = q[i]
            mj.mj_forward(model, data)
            image = compare(renderer, model, data, t[i])
            stream.write(image.tobytes())
            if frame in (0, 48, 108, 180, 236):
                image.save(out / f"frame_{frame}.png")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path, help="Existing tabletop video trajectory and display.xml")
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    main(args.folder, args.out)
