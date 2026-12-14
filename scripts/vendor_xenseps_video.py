"""Render the recorded Franka and both PS optical streams side by side."""
import argparse
from fractions import Fraction
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from envs.sensors.xenseps import PADS, digest, validate_clock

WIDTH, HEIGHT = 640, 576


def check_movie(path, n, hz):
    cmd = ["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
           "-show_entries", "stream=nb_read_frames,avg_frame_rate,width,height", "-of", "json", str(path)]
    info = json.loads(subprocess.check_output(cmd))["streams"][0]
    if Fraction(info["avg_frame_rate"]) != hz or int(info["nb_read_frames"]) != n:
        raise ValueError(f"{path}: expected {n} frames at {hz} Hz, got {info}")
    return info["width"], info["height"]


def validate_pair(capture, h):
    if h.attrs.get("model") != "xenseps" or h.attrs.get("capture_sha256") != digest(capture):
        raise ValueError("PS HDF5 and depth capture do not belong together")
    with np.load(capture, allow_pickle=False) as a:
        steps, times = a["step"], a["time_s"]
        hz = int(a["sample_hz"].item())
        validate_clock(steps, times, float(a["physics_dt"].item()), hz)
        if (a["model"].item() != "xenseps" or tuple(a["pad_names"]) != PADS
                or tuple(h["pad_names"].asstr()[:]) != PADS
                or not np.array_equal(h["step"][:], steps) or not np.array_equal(h["time_s"][:], times)):
            raise ValueError("PS HDF5 and depth capture disagree on timeline or pad order")
        status = str(a["episode_result"].item())
    images = [h[f"{pad}/image"] for pad in PADS]
    for pad, img in zip(PADS, images):
        if (img.ndim != 4 or img.shape[0] != len(steps) or img.shape[-1] != 3
                or min(img.shape[1:3]) <= 0 or img.dtype != np.uint8):
            raise ValueError(f"{pad}: video requires native (frame, row, col, 3) uint8 images; got {img.shape}")
    return steps, times, hz, status, images


def panel(images, step, time_s, status):
    frame = np.full((HEIGHT, WIDTH, 3), 30, dtype=np.uint8)

    def label(text, x, y, size=.55):
        cv2.putText(frame, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, (232, 237, 241), 1, cv2.LINE_AA)

    label("Xense PS optical replay", 18, 36, .8)
    label(f"Step {step} | {time_s:.3f} s | grasp: {status}", 18, 64)
    for j, (name, image) in enumerate(zip(("Left finger", "Right finger"), images)):
        bx = j * 320 + 14
        label(name, bx + 5, 112)
        h, w = image.shape[:2]
        scale = min(292 / w, 393 / h)
        rw, rh = max(1, round(w * scale)), max(1, round(h * scale))
        x, y = bx + (292 - rw) // 2, 125 + (393 - rh) // 2
        frame[y:y+rh, x:x+rw] = cv2.resize(image[..., ::-1], (rw, rh))
    label("Native channels shown as RGB; order unverified", 18, 550, .47)
    return frame


def combine(capture, tactile, robot, output):
    """Combine a robot movie produced from this capture with the checked optical frames."""
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(tactile, "r") as h, tempfile.TemporaryDirectory(dir=output.parent) as temp:
        steps, times, hz, status, images = validate_pair(capture, h)
        if check_movie(robot, len(steps), hz) != (1120, HEIGHT):
            raise ValueError("unexpected robot frame size")
        tmp = Path(temp) / "combined.mp4"
        cmd = ["ffmpeg", "-v", "error", "-nostdin", "-i", str(robot), "-f", "rawvideo",
               "-pix_fmt", "bgr24", "-s", f"{WIDTH}x{HEIGHT}", "-r", str(hz), "-i", "pipe:0",
               "-filter_complex", "[0:v]setsar=1[a];[1:v]setsar=1[b];[a][b]hstack=inputs=2[v]",
               "-map", "[v]", "-an", "-c:v", "libx264", "-threads", "2", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(tmp)]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        try:
            for i, (step, time_s) in enumerate(zip(steps, times)):
                proc.stdin.write(panel([d[i] for d in images], step, time_s, status).tobytes())
        finally:
            try:
                proc.stdin.close()
            finally:
                rc = proc.wait()
        if rc:
            raise RuntimeError(f"FFmpeg PS encoding failed: {rc}")
        if check_movie(tmp, len(steps), hz) != (1120 + WIDTH, HEIGHT):
            raise ValueError("unexpected combined video dimensions")
        os.link(tmp, output)
    print(f"{output}: {len(steps)} frames at {hz} fps", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="physics probe output (contains robot_state.npz)")
    parser.add_argument("capture", type=Path, help="vendor_ps/<seed>.npz")
    parser.add_argument("tactile", type=Path, help="PS replay HDF5")
    parser.add_argument("output", type=Path, help="new combined MP4")
    args = parser.parse_args()
    from vendor_ws_robot_view import render
    try:
        if args.output.exists():
            raise FileExistsError(args.output)
        with h5py.File(args.tactile, "r") as h:
            validate_pair(args.capture, h)
        render(args.run, args.capture)
        combine(args.capture, args.tactile, args.run / "robot.mp4", args.output)
    except (KeyError, ValueError, OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"PS video: {exc}\n")


if __name__ == "__main__":
    main()
