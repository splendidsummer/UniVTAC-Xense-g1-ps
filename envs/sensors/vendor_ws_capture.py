"""Vendor WS input capture for the native UniVTAC Franka; no vendor binary or RTX required.

This is an object-only orthographic software camera. It intersects the selected
actor's *live UIPC surface triangles*, not the gel or other scene objects. Its
synthetic mounting convention is defined by the native WS USD's unloaded
surface, not a calibration of the physical Xense sensor. See camera_mounts().
"""
from pathlib import Path
import os
import tempfile

import numpy as np

WIDTH, HEIGHT, HZ = 64, 100, 30
WIDTH_M, NEAR_M, FAR_M = 0.0195, 1e-9, 0.005
PITCH_M = WIDTH_M / WIDTH
PAD_NAMES = ("left_tactile", "right_tactile")


def bind_authored_gel_vertices(robot):
    """Use the fixed base vertices stored alongside each native WS tet mesh."""
    from pxr import Usd
    stage = Usd.Stage.Open(str(robot.robot.spawn.usd_path))
    pads = {cfg.name: cfg for cfg in robot.tactiles}
    for side, name in zip(("left", "right"), PAD_NAMES):
        mesh = stage.GetDefaultPrim().GetChild(f"XenseWS_gelpad_{side}").GetChild("mesh")
        pts = np.asarray(mesh.GetAttribute("tet_points").Get())
        idx = np.asarray(mesh.GetAttribute("tet_att_indices").Get())
        if (idx.ndim != 1 or not np.issubdtype(idx.dtype, np.integer) or idx.size < 3
                or idx.min() < 0 or idx.max() >= len(pts) or np.unique(idx).size != idx.size
                or np.max(np.abs(pts[idx, 2]-pts[:, 2].min())) > 1e-5):
            raise ValueError(f"Invalid native gel attachment metadata in {mesh.GetPath()}")
        pads[name].gelpad_attachment_cfg.attachment_point_indices = idx.tolist()


def camera_mounts(asset_path):
    """Return case_from_camera column transforms in the actual native WS assembly.

    Center the vendor window on the free-surface bounding box. USD camera -Z
    looks out of the finger; +Y points along long mesh +X, +X along short mesh
    +Y; image rows go downward. Put the unloaded face at the far plane. These
    axes are an explicit mounting choice; no vendor Franka extrinsics are used.
    The vendor Camera.set_horizontal_aperture accepts stage units (metres for
    these assets); raw UsdGeom horizontalAperture uses tenths of a stage unit.
    In our ray camera the window width is directly specified in metres.
    """
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(str(asset_path))
    if not stage or not np.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0):
        raise ValueError("Expected a native Franka assembly with metre stage units")
    root = stage.GetDefaultPrim()
    xf = UsdGeom.XformCache()
    mounts = []
    for side in ("left", "right"):
        case = root.GetChild(f"XenseWS_{side}")
        mesh = root.GetChild(f"XenseWS_gelpad_{side}").GetChild("mesh")
        if not case or not mesh:
            raise ValueError(f"Missing native WS case or gel mesh for {side}")
        surface = np.asarray(mesh.GetAttribute("tet_surf_points").Get(), dtype=float)
        volume = np.asarray(mesh.GetAttribute("tet_points").Get(), dtype=float)
        # Be explicit about the assumptions on these particular native assets.
        span = np.ptp(surface, axis=0)
        if not (0.020 < span[0] < 0.035 and 0.010 < span[1] < 0.021
                and span[2] < 1e-5 and surface[:, 2].mean() > volume[:, 2].mean()):
            raise ValueError(f"Unexpected native {side} gel dimensions/orientation: {span}")
        mesh_from_camera = np.eye(4)
        mesh_from_camera[:3, :3] = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
        center = (surface.max(axis=0) + surface.min(axis=0)) * 0.5
        mesh_from_camera[:3, 3] = center - [0, 0, FAR_M]
        # Gf stores row-vector transforms; convert once to column convention.
        case_from_mesh = np.array(xf.GetLocalToWorldTransform(mesh)
                                  * xf.GetLocalToWorldTransform(case).GetInverse()).T
        transform = case_from_mesh @ mesh_from_camera
        rot = transform[:3, :3]
        if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-5) or np.linalg.det(rot) < 0:
            raise ValueError("Scaled or reflected native sensor assembly")
        mounts.append(transform)
    return np.stack(mounts)


def orthographic_depth(vertices_w, triangles, world_from_camera, *, width=WIDTH, height=HEIGHT,
                       width_m=WIDTH_M, near_m=NEAR_M, far_m=FAR_M, return_hits=False):
    """Nearest two-sided triangle hit along parallel -Z rays at pixel centers.

    Depth is in metres. When requested, return a separate validity mask to
    distinguish misses from valid hits exactly at the far plane.
    """
    pitch_m = width_m / width
    pose = np.asarray(world_from_camera)
    vertices = (np.asarray(vertices_w) - pose[:3, 3]) @ pose[:3, :3]
    if not np.isfinite(vertices).all():
        raise ValueError("Nonfinite input geometry or camera transform")
    # (column, row, image-plane distance); integer coordinates are pixel centers.
    image = np.column_stack((vertices[:, 0] / pitch_m + (width - 1) / 2,
                             -vertices[:, 1] / pitch_m + (height - 1) / 2,
                             -vertices[:, 2]))
    tri = image[triangles]
    lo, hi = tri.min(axis=1), tri.max(axis=1)
    visible = ((hi >= [0, 0, near_m]) & (lo <= [width - 1, height - 1, far_m])).all(axis=1)
    out = np.full((height, width), far_m, np.float32)
    hits = np.zeros(out.shape, dtype=bool) if return_hits else None
    for t, low, high in zip(tri[visible], lo[visible], hi[visible]):
        x0, y0 = np.ceil(np.maximum(low[:2], 0)).astype(int)
        x1, y1 = np.floor(np.minimum(high[:2], [width-1, height-1])).astype(int)
        if x1 < x0 or y1 < y0:
            continue
        a, b, c = t
        bx, by = b[:2] - a[:2]
        cx, cy = c[:2] - a[:2]
        det = bx * cy - by * cx
        if abs(det) < 1e-12:
            continue
        xx = np.arange(x0, x1 + 1) - a[0]
        yy = np.arange(y0, y1 + 1)[:, None] - a[1]
        u, v = (cy * xx - cx * yy) / det, (bx * yy - by * xx) / det
        d = a[2] + u * (b[2]-a[2]) + v * (c[2]-a[2])
        mask = ((u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
                & (d >= near_m) & (d <= far_m))
        patch = out[y0:y1+1, x0:x1+1]
        np.minimum(patch, d, where=mask, out=patch)
        if hits is not None:
            hits[y0:y1+1, x0:x1+1] |= mask
    return (out, hits) if return_hits else out


def pose7(matrix):
    # Symmetric quaternion fit; unlike trace-only formulas, remains well
    # conditioned at the 180-degree rotations common on opposed fingers.
    r = matrix[:3, :3]
    v = [r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]
    k = np.empty((4, 4))
    k[0, 0], k[0, 1:], k[1:, 0] = r.trace(), v, v
    k[1:, 1:] = r + r.T - r.trace()*np.eye(3)
    q = np.linalg.eigh(k)[1][:, -1]  # wxyz
    return np.r_[matrix[:3, 3], q if q[0] >= 0 else -q]


class VendorWSCapture:
    """One vendor depth archive per episode, including the grasp during task pre_move."""
    def __init__(self, task, actor_spec):
        if task.mode != "collect" or task.cfg.tactile_sensor_type != "xensews" or task.num_envs != 1:
            raise ValueError("vendor_ws_actor requires single-env native Franka xensews collect")
        self.task = task
        self.spec = actor_spec
        self.camera = dict(width=WIDTH, height=HEIGHT, width_m=WIDTH_M, near_m=NEAR_M, far_m=FAR_M)
        self.directory = "vendor_ws"
        self.extra = {}
        self.is_ps = bool(task.cfg.vendor_ps_profile)
        hz = HZ
        if self.is_ps:
            from .xenseps import CAPTURE_VERSION, WS_FIXTURE, capture_id, capture_profile
            cfg = capture_profile(task.cfg.vendor_ps_profile)
            if cfg.get("mechanical_fixture", WS_FIXTURE) != WS_FIXTURE:
                raise ValueError("the Franka WS camera cannot use an X-G1 UMI PS profile")
            self.directory = "vendor_ps"
            self.extra = dict(model="xenseps", capture_id=capture_id(cfg), capture_version=CAPTURE_VERSION,
                              sample_hz=cfg["hz"])
            self.camera = dict(width=cfg["width_px"], height=cfg["height_px"], width_m=cfg["width_m"],
                               near_m=cfg["near_m"], far_m=cfg["far_m"])
            self.mounts = np.array([cfg["pads"][p]["case_from_camera"] for p in PAD_NAMES])
            hz = cfg["hz"]
        else:
            self.mounts = camera_mounts(task.cfg.robot.robot.spawn.usd_path)
        self.dt = float(task.physics_dt)
        self.stride = round(1 / (hz * self.dt))
        if self.stride < 1 or not np.isclose(self.dt * self.stride, 1 / hz, atol=1e-9, rtol=0):
            raise ValueError(f"Capture cannot sample {hz} Hz at a physics step of {self.dt:g} s")
        self.active = False
        self.frames = []

    def begin(self):
        from uipc.geometry import extract_surface
        actors = self.task._actor_manager.actors
        if self.spec.startswith("task:"):
            attr = self.spec[5:]
            if not attr.isidentifier() or attr.startswith("_"):
                raise ValueError(f"Invalid public task actor attribute: {self.spec!r}")
            actor = getattr(self.task, attr, None)
        else:
            actor = actors.get(self.spec)
        if actor is None or not any(actor is entry for entry in actors.values()):
            raise ValueError(f"Unknown WS actor {self.spec!r}; registered names: {list(actors)}")
        if actor.body_type != "rigid":
            raise ValueError("Vendor WS object pose requires a rigid actor")
        self.actor = actor
        surf = extract_surface(actor.body.uipc_meshes[0])
        self.faces = np.asarray(surf.triangles().topo().view()).reshape(-1, 3).copy()
        self.vertex_count = len(surf.positions().view().reshape(-1, 3))
        if not self.faces.size or self.faces.min() < 0 or self.faces.max() >= self.vertex_count:
            raise ValueError("Invalid UIPC object surface topology")
        self.frames = []
        self.first_step = self.task._physics_step_count
        self.active = True
        self.capture(self.first_step)

    def capture(self, step):
        if not self.active or (step - self.first_step) % self.stride:
            return
        vertices = self.actor.vertices
        if vertices.shape != (self.vertex_count, 3):
            raise ValueError("UIPC live surface does not match the selected actor's topology")
        # Live PhysX case link poses and UIPC vertices are sampled on the same
        # physics step after world.advance()/retrieve(), even without rendering.
        cases = self.task._tactile_manager.tactiles
        world_cams = [cases[name].get_attach_pose().to_transformation_matrix() @ mount
                      for name, mount in zip(PAD_NAMES, self.mounts)]
        samples = [orthographic_depth(vertices, self.faces, m, return_hits=self.is_ps, **self.camera)
                   for m in world_cams]
        if self.is_ps:
            depths, masks = zip(*samples)
            raw, hit_mask = np.stack(depths), np.stack(masks)
        else:
            raw, hit_mask = np.stack(samples), None
        obj_pose = np.array(self.actor.get_pose().tolist(), dtype=np.float64)
        if not np.isfinite(obj_pose).all() or not np.isclose(np.linalg.norm(obj_pose[3:]), 1, atol=1e-5):
            raise ValueError("Invalid live UIPC object pose")
        self.frames.append((step, raw, np.stack([pose7(m) for m in world_cams]), obj_pose, hit_mask))

    def finish(self, status):
        self.active = False
        if not self.frames:
            return
        steps, raw, poses, objects, hits = zip(*self.frames)
        extra = dict(self.extra, hit_mask=np.stack(hits), physics_dt=self.dt) if self.is_ps else {}
        root = self.task.save_root / self.directory
        root.mkdir(parents=True, exist_ok=True)
        destination = root / f"{self.task.cfg.seed}.npz"
        fd, tmp = tempfile.mkstemp(prefix=".ws-", suffix=".npz", dir=root)
        try:
            with os.fdopen(fd, "wb") as f:
                np.savez_compressed(f, depth_m=np.stack(raw), camera_pose_w=np.stack(poses),
                    object_pose_w=np.repeat(np.asarray(objects)[:, None, :], len(PAD_NAMES), axis=1),
                    step=np.asarray(steps, dtype=np.int64), time_s=np.asarray(steps) * self.dt,
                    pad_names=np.asarray(PAD_NAMES), object_name=self.actor.cfg.name,
                    episode_result=status, backend="live_uipc_selected_actor_orthographic",
                    case_from_camera=self.mounts, width_m=self.camera["width_m"], height_m=self.camera["width_m"]*self.camera["height"]/self.camera["width"],
                    near_m=self.camera["near_m"], far_m=self.camera["far_m"], **extra)
            os.replace(tmp, destination)
        finally:
            Path(tmp).unlink(missing_ok=True)
        self.frames.clear()
        print(f"{self.directory} raw capture: {destination} ({len(steps)} frames; {status})")
