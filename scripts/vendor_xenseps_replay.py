"""Replay a profile-bound UniVTAC PS capture with the vendor Python 3.10 FemSensor."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from envs.sensors.xenseps import (
    CAPTURE_VERSION, PADS, WS_FIXTURE, XG1_FIXTURE, capture_id, digest, fem_options,
    profile, profile_id, validate_clock,
)


def load_capture(path, cfg):
    with np.load(path, allow_pickle=False) as z:
        if "model" not in z or str(z["model"]) != "xenseps":
            raise ValueError("expected a vendor_ps capture; a WS recording cannot be relabelled")
        if "capture_version" not in z or z["capture_version"].item() != CAPTURE_VERSION:
            raise ValueError("PS capture predates hit masks and physics clock; record a new capture")
        if str(z["capture_id"]) != capture_id(cfg) or tuple(z["pad_names"]) != PADS:
            raise ValueError("PS capture geometry, rate or finger order does not match")
        if z["sample_hz"].item() != cfg["hz"]:
            raise ValueError("PS capture sample rate differs from profile")
        raw, hits, cams, objs, steps, times = (z[k] for k in (
            "depth_m", "hit_mask", "camera_pose_w", "object_pose_w", "step", "time_s"))
        metadata = dict(physics_dt=float(z["physics_dt"].item()), sample_hz=cfg["hz"],
                        object_name=str(z["object_name"].item()),
                        episode_result=str(z["episode_result"].item()),
                        mechanical_fixture=str(z["mechanical_fixture"].item()) if "mechanical_fixture" in z
                        else WS_FIXTURE)
    fixture = metadata["mechanical_fixture"]
    if fixture != cfg.get("mechanical_fixture", WS_FIXTURE):
        raise ValueError(f"PS capture fixture does not match profile: {fixture}")
    results = ("probe",) if fixture == XG1_FIXTURE else ("success", "fail")
    if metadata["episode_result"] not in results:
        raise ValueError(f"refusing incomplete PS capture (episode_result={metadata['episode_result']})")
    validate_clock(steps, times, metadata["physics_dt"], cfg["hz"])
    n = steps.size
    if (raw.shape != (n, len(PADS), cfg["height_px"], cfg["width_px"]) or raw.dtype != np.float32
            or not np.isfinite(raw).all() or raw.min() < np.float32(cfg["near_m"])
            or raw.max() > np.float32(cfg["far_m"])):
        raise ValueError("PS capture depth dimensions or metre values differ from profile")
    if (hits.shape != raw.shape or hits.dtype != np.bool_
            or np.any(raw[~hits] != np.float32(cfg["far_m"]))):
        raise ValueError("invalid PS hit_mask or no-hit depth")
    for poses in (cams, objs):
        if (poses.shape != (n, len(PADS), 7) or not np.isfinite(poses).all()
                or not np.allclose(np.linalg.norm(poses[..., 3:], axis=-1), 1, atol=1e-4)):
            raise ValueError("invalid xyz+wxyz world poses")
    if not np.allclose(objs[:, 0], objs[:, 1], atol=1e-8, rtol=0):
        raise ValueError("both PS fingers must use the same rigid object pose")
    return raw, hits, cams, objs, steps, times, metadata


def encode(raw, hits, cfg):
    delta = raw - np.float32(cfg["rest_depth_m"])
    depth = np.clip(delta, cfg["clip_min_m"], cfg["clip_max_m"]) * cfg["scale"]
    depth = np.ascontiguousarray(np.where(hits, depth, 0.), dtype=np.float32)
    if not np.isfinite(depth).all():
        raise ValueError("PS depth encoding overflow")
    return depth


def replay(source, output, cfg, assets, make_sensor, pose):
    if output.exists():
        raise FileExistsError(output)
    with source.open("rb") as capture:
        # Hash and load the same open file, including if its path is replaced.
        source_hash = hashlib.sha256()
        for block in iter(lambda: capture.read(1048576), b""):
            source_hash.update(block)
        capture.seek(0)
        raw, hits, cams, objs, steps, times, metadata = load_capture(capture, cfg)
    for pad in PADS:
        for path, sha in assets[pad].values():
            if digest(path) != sha:
                raise ValueError(f"PS asset changed since preflight: {path}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmpdir:
        tmp = Path(tmpdir) / "partial.h5"
        with h5py.File(tmp, "w") as h:
            h.attrs.update(model="xenseps", backend="xensim.core.FemSensor",
                           feedback_to_robot=False,
                           force_units="unverified vendor units", profile_json=json.dumps(cfg),
                           profile_id=profile_id(cfg), capture_id=capture_id(cfg),
                           capture_version=CAPTURE_VERSION, capture_sha256=source_hash.hexdigest(),
                           **metadata)
            h["step"], h["time_s"], h["pad_names"] = steps, times, np.asarray(PADS, dtype="S")
            for j, pad in enumerate(PADS):
                group = h.create_group(pad)
                kwargs = {k: str(v[0]) for k, v in assets[pad].items()}
                for k, (_, sha) in assets[pad].items():
                    group.attrs[k + "_sha256"] = sha
                sensor = make_sensor(**kwargs, depth_size=(cfg["width_px"], cfg["height_px"]),
                                     visible=False, title=pad, **fem_options(cfg["pads"][pad]))
                for i in range(len(steps)):
                    sensor.step(pose(*map(float, objs[i, j])), pose(*map(float, cams[i, j])),
                                encode(raw[i, j], hits[i, j], cfg), nstep=cfg["nstep"])
                    sensor.update()
                    for key in ("image", "depth", "marker", "force"):
                        getter = getattr(sensor, "get_" + key, None)
                        if getter is None and key != "image":
                            continue
                        if getter is None:
                            raise ValueError("PS optical getter get_image is missing")
                        value = np.asarray(getter())
                        if not value.size or value.dtype.kind not in "iuf" or not np.isfinite(value).all():
                            raise ValueError(f"{pad} step {steps[i]}: invalid {key}")
                        if i == 0:
                            group.create_dataset(key, (len(steps), *value.shape), dtype=value.dtype,
                                                 chunks=(1, *value.shape), compression="lzf")
                        ds = group[key]
                        if ds.shape[1:] != value.shape or ds.dtype != value.dtype:
                            raise ValueError(f"{pad} step {steps[i]}: {key} shape/dtype changed")
                        ds[i] = value
                del sensor
        os.link(tmp, output)  # publish only a complete file; never overwrite an existing replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--check", action="store_true", help="validate profile/assets without loading XenseSim")
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("output", type=Path, nargs="?")
    args = parser.parse_args()
    if (args.check and (args.capture or args.output)) or (not args.check and not (args.capture and args.output)):
        parser.error("use --check alone with --profile, or supply both capture.npz and output.h5")
    try:
        cfg, assets = profile(args.profile)
        if args.check:
            print("PS profile and basic NPZ roles checked; vendor compatibility has not been tested.")
            return
        from xensim.core import FemSensor
        from xensesdk.ezgl.transform3d import Matrix4x4
        replay(args.capture, args.output, cfg, assets, FemSensor, Matrix4x4.fromVector7d)
        print(args.output)
    except (ValueError, OSError, KeyError, ImportError) as exc:
        parser.exit(1, f"PS replay: {exc}\n")


if __name__ == "__main__":
    main()
