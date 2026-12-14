"""Open and close the X-G1 UMI in Isaac Sim, optionally recording PS depth."""
import argparse
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from envs.sensors.xenseps import PADS, capture_profile
from envs.sensors.xg1_umi import FINGER_LINKS, XG1Capture, mount_gripper

ROOT = "/World/XG1"
CUBE_TRIANGLES = np.array([
    [0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5],
    [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6],
    [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3],
])


def compose(stage, usd, geom):
    geom.SetStageMetersPerUnit(stage, 1)
    geom.SetStageUpAxis(stage, geom.Tokens.z)
    world = geom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    root = mount_gripper(stage, ROOT)
    meshes = [geom.Mesh(prim) for prim in usd.PrimRange(root) if prim.IsA(geom.Mesh)]
    if not meshes or any(not mesh.GetPointsAttr().Get() for mesh in meshes):
        raise RuntimeError("X-G1 USD mesh references did not resolve")
    return root, len(meshes)


def run(args, cfg):
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation, RigidPrim
    from pxr import Gf, Usd, UsdGeom

    stage = omni.usd.get_context().get_stage()
    root, count = compose(stage, Usd, UsdGeom)
    dt = 1 / args.physics_hz
    world = World(physics_dt=dt, rendering_dt=dt, backend="numpy", device="cpu")
    articulation = world.scene.add(Articulation(str(root.GetPath()), reset_xform_properties=False))
    fingers = world.scene.add(RigidPrim(
        [f"{ROOT}/{FINGER_LINKS[pad]}" for pad in PADS], reset_xform_properties=False))
    world.reset()
    left = articulation.get_dof_index("taccap_left_finger_joint")
    right = articulation.get_dof_index("taccap_right_finger_joint")
    initial = articulation.get_joint_positions()[0, [left, right]].copy()
    recorder = XG1Capture(cfg, dt, CUBE_TRIANGLES) if cfg else None
    center = np.asarray(args.target_center_m)
    offsets = np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1], indexing="ij")).reshape(3, -1).T
    vertices = center + offsets * (args.target_size_m / 2)
    object_pose = [*center, 1, 0, 0, 0]
    maxima = np.zeros(2)
    for step in range(args.steps + 1):
        if recorder and step % recorder.stride == 0:
            positions, quaternions = fingers.get_world_poses()
            if tuple(str(path) for path in fingers.prim_paths) != tuple(f"{ROOT}/{FINGER_LINKS[pad]}" for pad in PADS):
                raise RuntimeError("unexpected finger pose order")
            rotations = [Gf.Matrix3d(Gf.Quatd(float(quat[0]), Gf.Vec3d(*map(float, quat[1:]))))
                         for quat in quaternions]
            transforms = [np.eye(4) for _ in PADS]
            for mat, pos, rot in zip(transforms, positions, rotations):
                mat[:3, :3], mat[:3, 3] = np.asarray(rot).T, pos
            recorder.sample(step, dict(zip(PADS, transforms)), vertices, object_pose)
        if step == args.steps:
            break
        target = args.angle_deg if step < args.steps // 2 else 0
        articulation.set_joint_position_targets(np.array([[np.deg2rad(target)]], dtype=np.float32),
                                                joint_indices=np.array([right]))
        world.step(render=False)
        positions = articulation.get_joint_positions()[0, [left, right]]
        if not np.isfinite(positions).all():
            raise RuntimeError("X-G1 joint state became nonfinite")
        maxima = np.maximum(maxima, np.abs(positions - initial))
    if (maxima < np.deg2rad(1)).any():
        raise RuntimeError(f"both fingers should move by at least 1 degree; saw {np.rad2deg(maxima)}")
    print(f"X-G1 UMI: {count} meshes; peak left/right movement (deg): {np.rad2deg(maxima)}")
    if recorder:
        recorder.save(args.capture)
        print(f"G1-PS ray capture: {args.capture} ({len(recorder.frames)} frames)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="check USD composition without starting Isaac Sim")
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--capture", type=Path, help="output NPZ; requires an X-G1 PS camera profile")
    parser.add_argument("--physics-hz", type=int, default=120)
    parser.add_argument("--steps", type=int, default=240)
    parser.add_argument("--angle-deg", type=float, default=20)
    parser.add_argument("--target-center-m", type=float, nargs=3, default=(.036575, 0, .2009217))
    parser.add_argument("--target-size-m", type=float, default=.012)
    args = parser.parse_args()
    if bool(args.profile) != bool(args.capture) or (args.check and args.capture):
        parser.error("use --check by itself, or supply both --profile and --capture for simulation")
    if (args.physics_hz <= 0 or args.steps < 2 or not 1 < args.angle_deg <= 28.92
            or not np.isfinite(args.target_center_m).all()
            or not np.isfinite(args.target_size_m) or args.target_size_m <= 0):
        parser.error("invalid physics rate, step count, finger angle or ray target dimensions")
    cfg = capture_profile(args.profile) if args.profile else None
    if cfg and cfg.get("mechanical_fixture") != "xense-xg1-umi":
        parser.error("use an X-G1 UMI camera profile")
    if args.capture and args.capture.exists():
        parser.error(f"capture already exists: {args.capture}")
    if args.check:
        from pxr import Usd, UsdGeom

        _, count = compose(Usd.Stage.CreateInMemory(), Usd, UsdGeom)
        print(f"X-G1 UMI USD: {count} composed meshes, two finger links")
        return
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        run(args, cfg)
    finally:
        app.close()


if __name__ == "__main__":
    main()
