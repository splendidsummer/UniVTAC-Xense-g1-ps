"""X-G1 UMI USD assembly and fixture-specific G1-PS ray capture."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os

import numpy as np

from .vendor_ws_capture import orthographic_depth, pose7
from .xenseps import CAPTURE_VERSION, PADS, XG1_FIXTURE, capture_id, validate_clock

ASSET = Path(__file__).resolve().parents[2] / "assets/embodiments/xg1_umi/usd/taccap_g1_slave.usda"
FINGER_LINKS = dict(zip(PADS, ("taccap_left_finger_link", "taccap_right_finger_link")))


def mount_gripper(stage, prim_path):
    """Compose the vendor's fixed-base articulation into a metre, Z-up stage."""
    from pxr import Sdf, UsdGeom

    path = Sdf.Path(prim_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError("expected an absolute USD prim path for X-G1 UMI")
    if stage.GetPrimAtPath(path):
        raise ValueError(f"X-G1 UMI prim already exists: {path}")
    if not np.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1) or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("X-G1 UMI requires metre units and Z up")
    if not ASSET.is_file():
        raise FileNotFoundError(ASSET)
    root = UsdGeom.Xform.Define(stage, path).GetPrim()
    if not root.GetReferences().AddReference(str(ASSET)):
        raise ValueError(f"could not reference X-G1 UMI USD: {ASSET}")
    if any(not root.GetChild(name) for name in FINGER_LINKS.values()):
        raise ValueError("missing finger links in X-G1 UMI USD")
    return root


class XG1Capture:
    def __init__(self, cfg, physics_dt, triangles):
        if cfg.get("mechanical_fixture") != XG1_FIXTURE:
            raise ValueError("expected an X-G1 UMI PS profile")
        self.cfg, self.dt, self.triangles = cfg, float(physics_dt), triangles
        if not np.isfinite(self.dt) or self.dt <= 0:
            raise ValueError("invalid X-G1 physics step")
        self.stride = round(1 / (cfg["hz"] * self.dt))
        if self.stride < 1 or not np.isclose(self.stride * self.dt, 1 / cfg["hz"], atol=1e-9, rtol=0):
            raise ValueError("G1-PS sample rate must divide the X-G1 physics step rate")
        self.mounts = [np.asarray(cfg["pads"][pad]["case_from_camera"], dtype=float) for pad in PADS]
        self.camera = dict(width=cfg["width_px"], height=cfg["height_px"], width_m=cfg["width_m"],
                           near_m=cfg["near_m"], far_m=cfg["far_m"], return_hits=True)
        self.frames = []

    def sample(self, step, world_from_finger, vertices, object_pose):
        if step % self.stride:
            return
        cams = [world_from_finger[pad] @ mount for pad, mount in zip(PADS, self.mounts)]
        depths, hits = zip(*(orthographic_depth(vertices, self.triangles, cam, **self.camera) for cam in cams))
        self.frames.append((step, np.stack(depths), np.stack(hits), [pose7(cam) for cam in cams],
                            np.repeat(np.asarray(object_pose)[None, :], len(PADS), axis=0)))

    def save(self, path):
        path = Path(path)
        if not self.frames:
            raise ValueError("no X-G1 PS frames recorded")
        steps, depths, hits, cameras, objects = map(np.asarray, zip(*self.frames))
        times = steps * self.dt
        validate_clock(steps, times, self.dt, self.cfg["hz"])
        path.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=path.parent) as tmpdir:
            partial = Path(tmpdir) / "capture.npz"
            np.savez_compressed(partial, model="xenseps", mechanical_fixture=XG1_FIXTURE,
                                capture_version=CAPTURE_VERSION, capture_id=capture_id(self.cfg),
                                sample_hz=self.cfg["hz"], pad_names=PADS, step=steps, time_s=times,
                                physics_dt=self.dt, depth_m=depths, hit_mask=hits,
                                camera_pose_w=cameras, object_pose_w=objects,
                                object_name="calibration_cube", episode_result="probe")
            os.link(partial, path)
