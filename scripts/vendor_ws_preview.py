"""Create a 30 Hz preview of one synchronized capture. No Isaac or SDK needed.

Usage (from UniVTAC):
  /home/holdon/miniconda3/envs/UniVTAC/bin/python scripts/vendor_ws_preview.py \
      CAPTURE.npz VENDOR.h5 PREVIEW.mp4 [--poster PREVIEW.jpg]

Left: actual same-episode camera and rigid-object positions, viewed along two
orthogonal world axes, not a full-arm render. Right: vendor uint8 image components
displayed as R,G,B (native color order unverified), and vendor depth in mm.
"""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import subprocess
import tempfile

import cv2
import h5py
import numpy as np


W, H, FPS = 1280, 720, 30
LIGHT, DIM = (225, 231, 236), (171, 183, 191)
COLORS = [(197, 193, 74), (161, 112, 249), (82, 203, 245)]  # BGR
BG = (27, 25, 23)


def text(img, value, x, y, scale=0.55, color=LIGHT):
    cv2.putText(img, str(value), (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                1 if scale < 0.75 else 2, cv2.LINE_AA)


def trajectory(img, xyz_mm, frame, axes, box):
    x, y, w, h = box
    cv2.rectangle(img, (x, y), (x+w, y+h), (40, 37, 33), -1)
    arr = xyz_mm[:, :, list(axes)]
    lo = arr.min(axis=(0, 1))
    hi = arr.max(axis=(0, 1))
    center = (lo+hi)/2
    scale = min((w-35) / max(hi[0]-lo[0], 20.), (h-38) / max(hi[1]-lo[1], 20.))
    uv = (arr - center) * np.array([scale, -scale]) + [x+w/2, y+h/2]
    uv = np.rint(uv).astype(np.int32)
    for i, col in enumerate(COLORS):
        if frame:
            cv2.polylines(img, [np.ascontiguousarray(uv[:frame+1, i])], False, col, 2, cv2.LINE_AA)
        cv2.circle(img, tuple(uv[frame, i]), 6, col, -1, cv2.LINE_AA)
    # Scale marker fixed by this panel's physical world-coordinate scale.
    length = 10 if w/scale < 120 else 20
    line = round(length * scale)
    cv2.line(img, (x+12, y+h-13), (x+12+line, y+h-13), DIM, 1, cv2.LINE_AA)
    text(img, f"{length} mm", x+18+line, y+h-9, 0.39, DIM)


def validate(a, f):
    steps, times = a["step"], a["time_s"]
    n = len(steps)
    if n < 1 or steps.shape != (n,) or times.shape != (n,) or not np.isfinite(times).all():
        raise ValueError("Invalid source timeline")
    if n > 1 and (not np.all(np.diff(steps) > 0)
                  or not np.allclose(np.diff(times), 1/FPS, rtol=1e-5, atol=1e-8)):
        raise ValueError("Expected strictly ordered steps with a uniform 30 Hz timeline")
    if (not np.array_equal(steps, f["step"][:]) or f["time_s"].shape != times.shape
            or not np.allclose(times, f["time_s"][:], rtol=0, atol=5e-7)):
        raise ValueError("Vendor step/time timeline differs from capture")
    pads = a["pad_names"].astype(str).tolist()
    if pads != ["left_tactile", "right_tactile"]:
        raise ValueError("Expected left_tactile, right_tactile in source order")
    if "pad_names" in f and f["pad_names"].asstr()[:].tolist() != pads:
        raise ValueError("Vendor pad order differs from source")
    if (f["image_native"].shape != (n, 2, 700, 400, 3) or f["image_native"].dtype != np.uint8
            or f["depth_mm"].shape != (n, 2, 100, 64) or f["depth_mm"].dtype != np.float32
            or a["depth_m"].shape != (n, 2, 100, 64)):
        raise ValueError("Wrong source/vendor image shape or dtype")
    c, o = a["camera_pose_w"], a["object_pose_w"]
    if c.shape != (n, 2, 7) or o.shape != c.shape or not np.allclose(o[:, 0], o[:, 1]):
        raise ValueError("Expected the same rigid actor for both sensors")
    if not (np.isfinite(c).all() and np.isfinite(o).all()):
        raise ValueError("Nonfinite measured pose")
    return steps, times, np.concatenate((c[:, :, :3], o[:, :1, :3]), axis=1) * 1000.


def visualize(src, vendor, output, poster):
    output.parent.mkdir(parents=True, exist_ok=True)
    with np.load(src, allow_pickle=False) as a, h5py.File(vendor, "r") as f:
        steps, times, xyz = validate(a, f)
        d = f["depth_mm"]
        lo, hi = np.inf, -np.inf
        for i in range(0, len(steps), 20):
            chunk = d[i:i+20]
            if not np.isfinite(chunk).all():
                raise ValueError("Nonfinite vendor depth")
            lo, hi = min(lo, float(chunk.min())), max(hi, float(chunk.max()))
        obj = str(a["object_name"]) if "object_name" in a else "object"
        # Poster: strongest observed simultaneous hit, measured in the input depth.
        raw = a["depth_m"]
        peak = np.argmin(raw.min(axis=(2, 3)).mean(axis=1))
        with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
            tmp = Path(scratch)/"preview.mp4"
            cmd = ["ffmpeg", "-v", "error", "-nostdin", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
                   "-s", f"{W}x{H}", "-r", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
                   "-threads", "2", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(tmp)]
            proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
            try:
                for i, (step, t) in enumerate(zip(steps, times)):
                    img = np.full((H, W, 3), BG, np.uint8)
                    text(img, "Franka  /  Xense WS", 28, 43, 1.0)
                    text(img, f"grasp_classify   /   {obj}   /   step {step}   /   t = {t:.3f} s", 30, 74, 0.60)
                    text(img, "Measured trajectories", 30, 121, 0.73)
                    text(img, "World XY  /  top view", 32, 155, 0.50, DIM)
                    trajectory(img, xyz, i, (0, 1), (30, 166, 435, 181))
                    text(img, "World XZ  /  side view", 32, 379, 0.50, DIM)
                    trajectory(img, xyz, i, (0, 2), (30, 390, 435, 180))
                    for label, col, x in zip(("Left camera", "Right camera", "Object"), COLORS, (32, 170, 319)):
                        cv2.circle(img, (x+4, 602), 5, col, -1)
                        text(img, label, x+18, 608, 0.49)
                    text(img, "Positions from this episode; no full-arm render.", 30, 640, 0.47, DIM)
                    images, depths = f["image_native"][i], d[i]
                    for side, x in enumerate((510, 893)):
                        text(img, ("Left tactile", "Right tactile")[side], x, 120, 0.76)
                        text(img, "Vendor image", x, 153, 0.52, DIM)
                        text(img, "Depth (mm)", x+178, 153, 0.52, DIM)
                        rgb = cv2.resize(images[side], (160, 280), interpolation=cv2.INTER_AREA)
                        img[177:457, x:x+160] = rgb[:, :, ::-1]  # show native channels 0,1,2 as R,G,B
                        scaled = np.clip((depths[side]-lo) / max(hi-lo, 1e-12), 0, 1)
                        color = cv2.applyColorMap((255*scaled).astype(np.uint8), cv2.COLORMAP_TURBO)
                        img[192:442, x+178:x+338] = cv2.resize(color, (160, 250), interpolation=cv2.INTER_NEAREST)
                        text(img, f"Frame range  {depths[side].min():.3f} .. {depths[side].max():.3f} mm",
                             x, 507, 0.47)
                    ramp = cv2.applyColorMap(np.arange(256, dtype=np.uint8)[None, :], cv2.COLORMAP_TURBO)
                    img[555:572, 511:1231] = cv2.resize(ramp, (720,17))
                    text(img, f"{lo:.4g} mm", 512, 597, 0.52)
                    text(img, "Fixed vendor depth scale", 754, 597, 0.52)
                    text(img, f"{hi:.4g} mm", 1145, 597, 0.52)
                    text(img, "Vendor image: native components displayed as RGB; color order unverified.", 510, 642, 0.46, DIM)
                    text(img, f"Frame {i+1} / {len(steps)}     |     30 Hz", 30, 692, 0.58)
                    cv2.line(img, (450, 684), (1232, 684), (60, 58, 53), 2)
                    cv2.line(img, (450, 684), (450+round(782*(i+1)/len(steps)), 684), COLORS[0], 3)
                    proc.stdin.write(img.tobytes())
                    if poster and i == peak:
                        poster.parent.mkdir(parents=True, exist_ok=True)
                        if not cv2.imwrite(str(poster), img):
                            raise OSError(f"Cannot write poster {poster}")
            finally:
                proc.stdin.close()
                rc = proc.wait()
            if rc:
                raise RuntimeError(f"FFmpeg encoding failed (exit {rc})")
            info = json.loads(subprocess.check_output(["ffprobe", "-v", "error", "-count_frames",
                "-select_streams", "v:0", "-show_entries", "stream=width,height,avg_frame_rate,nb_read_frames",
                "-of", "json", str(tmp)]))["streams"][0]
            if (int(info["nb_read_frames"]) != len(steps) or Fraction(info["avg_frame_rate"]) != FPS
                    or (info["width"], info["height"]) != (W,H)):
                raise RuntimeError(f"Encoded video does not match input timeline: {info}")
            tmp.replace(output)
        print(f"{output}: verified {len(steps)} frames, 30 fps, {W}x{H}; depth scale [{lo:.5g}, {hi:.5g}] mm")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", type=Path)
    parser.add_argument("vendor", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--poster", type=Path)
    args = parser.parse_args()
    visualize(args.capture, args.vendor, args.output, args.poster)
