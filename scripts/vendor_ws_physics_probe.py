"""Run native Franka/WS and grasp_classify without creating the RTX sensors."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, required=True, help="fresh output directory")
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--ps-profile", type=Path, help="Use explicit PS virtual camera mounts on the WS mechanical fixture")
args = parser.parse_args()
capture_dir = "vendor_ps" if args.ps_profile else "vendor_ws"
if args.ps_profile:
    from envs.sensors.xenseps import capture_profile
    capture_profile(args.ps_profile)  # fail before starting Isaac
out = args.output.resolve()
if (out / "episode.json").exists() or (out / capture_dir / f"{args.seed}.npz").exists():
    raise FileExistsError(f"Choose a fresh output directory: {out}")
out.mkdir(parents=True, exist_ok=True)
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, kit_args="--enable omni.ui").app


def run():
    import numpy as np
    import envs.sensors.tactile as tactile
    from envs.grasp_classify import Task, TaskCfg
    from tacex_uipc.objects import uipc_object
    from isaacsim.core.prims import XFormPrim

    class NoRTX:
        def __init__(self, cfg, gel):
            self.cfg = cfg
            self.marker_motion_simulator = None

    # Sensor wrappers still construct the two original UIPC gels and constraints;
    # replace *only* the reader of RTX frames. No cached optics substitute.
    tactile.GelSightSensor = NoRTX
    def usd_view(*args, **kwargs):
        kwargs["usd"] = True
        return XFormPrim(*args, **kwargs)
    uipc_object.XFormPrim = usd_view

    class NoRTXTask(Task):
        def _update_render(self):
            dt = self.physics_dt * max(1, self._physics_step_count - self._last_render_physics_step)
            self.scene.update(dt=dt)
            self._actor_manager.update(dt=dt)
            for pad in self._tactile_manager.tactiles.values():
                pad.gelpad.update(dt=dt)
            self.last_render = self.step_count
            self._last_render_physics_step = self._physics_step_count

    cfg = TaskCfg()
    cfg.save_dir = out
    cfg.reset_time_limit = 900
    cfg.scene.num_envs = 1
    cfg.camera_names = []
    cfg.tactile_sensor_type = "xensews"
    cfg.vendor_ps_profile = str(args.ps_profile.resolve()) if args.ps_profile else None
    cfg.vendor_ws_actor = "task:prism"
    cfg.save_frequency = cfg.video_frequency = 0
    cfg.render_frequency = 2
    assert not cfg.use_adaptive_grasp
    task = NoRTXTask(cfg, mode="collect")
    # The existing begin() calls self.capture() also on the very first step.
    # Only read PhysX links after a tactile frame was actually accepted.
    capture = task._vendor_ws
    record_tactile = capture.capture
    body_names = tuple(task._robot_manager.robot.body_names)
    robot_rows = []

    def record_both(step):
        before = len(capture.frames)
        record_tactile(step)
        if len(capture.frames) == before:
            return
        if len(capture.frames) != before + 1 or capture.frames[-1][0] != step:
            raise RuntimeError(f"Unexpected WS recorder step {step}")
        if before == 0:
            robot_rows.clear()
        body = task._robot_manager.robot.root_physx_view.get_link_transforms()[0]
        robot_rows.append((step, body.detach().cpu().numpy().copy(),
                           np.asarray(task.prism.get_pose().tolist()),
                           np.asarray(task.green_pad.get_pose().tolist()),
                           np.asarray(task.orange_pad.get_pose().tolist())))

    capture.capture = record_both
    status = "error"
    try:
        task.reset(seed=args.seed)
        task.play_once()
        ok = bool(task.plan_success and task.check_success() and not task.check_early_stop())
        status = "success" if ok else "fail"
        print("NATIVE TASK RESULT", status, flush=True)
    finally:
        report = {"episode_result":status,"seed":args.seed,
                  "object":getattr(getattr(getattr(task, "prism", None),"cfg",None),"name",None),
                  "scene":"native Franka xensews, UniVTAC grasp_classify, UIPC/PhysX",
                  "body_names":list(task._robot_manager.robot.body_names), "capture_dir":capture_dir}
        task.clean_cache(result=status)
        if robot_rows:
            source = task.save_root / capture_dir / f"{args.seed}.npz"
            steps, links, objects, green, orange = [np.asarray(a) for a in zip(*robot_rows)]
            with np.load(source, allow_pickle=False) as raw:
                times = steps * float(task.physics_dt)
                if (not np.array_equal(steps, raw["step"])
                        or not np.array_equal(times, raw["time_s"])
                        or not np.allclose(objects, raw["object_pose_w"][:, 0], atol=1e-10, rtol=0)
                        or links.shape != (len(steps),len(body_names),7)):
                    raise ValueError("Robot capture does not match this episode's depth capture")
                # Bind the offline files to this specific capture, including its raw depths.
                np.savez_compressed(out / "robot_state.npz", step=steps, time_s=times,
                    body_names=np.asarray(body_names), link_pose_w_xyzw=links,
                    object_pose_w_wxyz=objects, green_wxyz=green, orange_wxyz=orange,
                    object_name=str(raw["object_name"]), seed=args.seed,
                    capture_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    robot_usd_path=str(cfg.robot.robot.spawn.usd_path))
        (out / "episode.json").write_text(json.dumps(report, indent=2))
        task.close()
    return 0 if ok else 2


try:
    result = run()
except BaseException:
    traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(1)
app.close()
sys.exit(result)
