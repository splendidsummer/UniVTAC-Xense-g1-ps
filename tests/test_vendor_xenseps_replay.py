"""Adapter contract only: no fixture here is a real PS model."""
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import vendor_xenseps_replay as ps
from envs.sensors import xenseps
from envs.sensors.vendor_ws_capture import VendorWSCapture, orthographic_depth


class AdapterTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.source, self.output = root / "capture.npz", root / "replay.h5"
        self.path = root / "profile.json"
        np.savez(root / "model.npz", node=np.zeros((3, 3)), elements=[[0, 1, 2]])
        np.savez(root / "table.npz", weights=[1], ref=np.zeros((5, 8, 3)))
        pad = dict(fem_file="model.npz", calibrate_file="table.npz", case_from_camera=np.eye(4).tolist(),
                   fem_options=dict(mesh_size=[10, 12], render_size=[8, 5], marker_row_col=[3, 2],
                                    marker_dx_dy_mm=[1.2, 1.7], marker_radius=1))
        self.cfg = dict(model="xenseps", pads={p: copy.deepcopy(pad) for p in ps.PADS},
                        width_px=7, height_px=3, width_m=.01, near_m=.001, far_m=.01,
                        rest_depth_m=.008, clip_min_m=-.002, clip_max_m=.001, scale=200., nstep=5, hz=20)
        self.cfg["pads"]["right_tactile"]["fem_options"]["render_size"] = [6, 4]
        self.path.write_text(json.dumps(self.cfg))
        _, self.assets = ps.profile(self.path)
        poses = np.zeros((2, 2, 7))
        poses[..., 3] = 1
        depth = np.full((2, 2, 3, 7), .01, dtype=np.float32)
        depth[1, 0] = .002
        self.record = dict(model="xenseps", capture_version=2, sample_hz=20, pad_names=ps.PADS,
                           step=[2, 5], time_s=[2/60, 5/60], physics_dt=1/60,
                           depth_m=depth, hit_mask=depth < .01, camera_pose_w=poses,
                           object_pose_w=poses.copy(), object_name="prism", episode_result="fail")

    def write_capture(self, **change):
        np.savez(self.source, **(self.record | dict(capture_id=xenseps.capture_id(self.cfg)) | change))

    def test_retuning_and_per_pad_constructor_options(self):
        self.write_capture()
        cfg = self.cfg | dict(nstep=6, scale=250.)
        test = self
        calls = []
        class Sensor:
            def __init__(self, depth_size, title, *, mesh_size, render_size, marker_row_col,
                         marker_dx_dy_mm, marker_radius, **kwargs):
                test.assertEqual(depth_size, (7, 3))
                test.assertEqual(mesh_size, (10, 12))
                test.assertEqual(marker_row_col, (3, 2))
                test.assertEqual(marker_dx_dy_mm, (1.2, 1.7))
                test.assertEqual(marker_radius, 1)
                self.width, self.height = render_size
                calls.append(title)
            def step(self, obj, cam, depth, nstep):
                test.assertEqual(nstep, 6)
                test.assertEqual(depth.shape, (3, 7))
                self.depth = depth
            def update(self):
                pass
            def get_image(self):
                return np.full((self.height, self.width, 3), int(self.depth.min() < 0), dtype=np.uint8)
            def get_depth(self):
                return self.depth
        ps.replay(self.source, self.output, cfg, self.assets, Sensor, lambda *p: p)
        self.assertEqual(calls, list(ps.PADS))
        with h5py.File(self.output) as h:
            np.testing.assert_array_equal(h["step"], [2, 5])
            np.testing.assert_allclose(h["left_tactile/depth"][1], -.5)
            np.testing.assert_array_equal(h["right_tactile/depth"][:], 0)
            self.assertEqual(h["left_tactile/image"].shape, (2, 5, 8, 3))
            self.assertEqual(h["right_tactile/image"].shape, (2, 4, 6, 3))
            self.assertNotIn("force", h["right_tactile"])
            self.assertEqual(h.attrs["episode_result"], "fail")
            self.assertEqual(h.attrs["object_name"], "prism")
            self.assertEqual(json.loads(h.attrs["profile_json"])["scale"], 250.)

    def test_rejects_ws_geometry_mismatch_and_invalid_step_clock(self):
        self.write_capture(model="g1-ws")
        with self.assertRaisesRegex(ValueError, "vendor_ps"):
            ps.load_capture(self.source, self.cfg)
        self.write_capture()
        with self.assertRaisesRegex(ValueError, "geometry"):
            ps.load_capture(self.source, self.cfg | dict(width_m=.02))
        self.write_capture(step=[2, 10000])
        with self.assertRaisesRegex(ValueError, "clock"):
            ps.load_capture(self.source, self.cfg)
        self.write_capture(episode_result="error")
        with self.assertRaisesRegex(ValueError, "error"):
            ps.load_capture(self.source, self.cfg)

    def test_distinguishes_far_plane_hit_and_miss(self):
        vertices = np.array([[-1,-1,-.01],[1,-1,-.01],[1,1,-.01],[-1,1,-.01]])
        triangles = [[0,1,2], [0,2,3]]
        kwargs = dict(width=7, height=3, width_m=.01, near_m=.001, far_m=.01, return_hits=True)
        far, hits = orthographic_depth(vertices, triangles, np.eye(4), **kwargs)
        miss, no_hits = orthographic_depth(vertices * [1, 1, 2], triangles, np.eye(4), **kwargs)
        np.testing.assert_array_equal(far, miss)
        np.testing.assert_allclose(ps.encode(far, hits, self.cfg), .2)
        np.testing.assert_array_equal(ps.encode(miss, no_hits, self.cfg), 0)

    def test_camera_only_capture_is_readable_by_replay(self):
        root = self.source.parent
        # Neither model path exists during capture. Restore the model-bearing
        # profile in replay without changing geometry.
        camera_only = copy.deepcopy(self.cfg)
        for pad in camera_only["pads"].values():
            pad.update(fem_file="not-yet.npz", calibrate_file="not-yet-table.npz")
        self.path.write_text(json.dumps(camera_only))
        actor = NS(vertices=np.array([[-.01,-.01,-.01],[.01,-.01,-.01],
                                      [.01,.01,-.01],[-.01,.01,-.01]]),
                   cfg=NS(name="prism"), get_pose=lambda: np.array([0,0,0,1,0,0,0]))
        pad = NS(get_attach_pose=lambda: NS(to_transformation_matrix=lambda: np.eye(4)))
        task = NS(mode="collect", num_envs=1, physics_dt=1/120, save_root=root,
                  cfg=NS(vendor_ps_profile=self.path, tactile_sensor_type="xensews", seed=0),
                  _tactile_manager=NS(tactiles=dict.fromkeys(ps.PADS, pad)))
        capture = VendorWSCapture(task, "task:prism")
        capture.actor, capture.active, capture.first_step = actor, True, 2
        capture.vertex_count, capture.faces = len(actor.vertices), [[0,1,2],[0,2,3]]
        for step in (2, 3, 8):
            capture.capture(step)
        capture.finish("success")
        raw, hits, _, _, steps, _, meta = ps.load_capture(root / "vendor_ps/0.npz", self.cfg)
        np.testing.assert_array_equal(steps, [2, 8])
        np.testing.assert_array_equal(raw, np.full((2, 2, 3, 7), .01, dtype=np.float32))
        self.assertTrue(hits.all())
        self.assertEqual(meta["episode_result"], "success")

    def test_preflight_checks_assets_and_zero(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["pads"]["left_tactile"].update(fem_file="table.npz", calibrate_file="model.npz")
        self.path.write_text(json.dumps(cfg))
        # Camera geometry can still be captured with an unfinished replay configuration.
        xenseps.capture_profile(self.path)
        with self.assertRaisesRegex(ValueError, "fem_file"):
            ps.profile(self.path)
        self.path.write_text(json.dumps(self.cfg | dict(clip_min_m=.0001)))
        with self.assertRaisesRegex(ValueError, "zero"):
            ps.profile(self.path)


if __name__ == "__main__":
    unittest.main()
