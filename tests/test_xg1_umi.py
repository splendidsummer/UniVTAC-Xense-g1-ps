from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from vendor_xenseps_replay import load_capture
from envs.sensors.xg1_umi import XG1Capture, mount_gripper
from envs.sensors.xenseps import PADS


class XG1Test(unittest.TestCase):
    def test_vendored_gripper_composes_with_real_meshes_and_joint_targets(self):
        try:
            from pxr import Usd, UsdGeom, UsdPhysics
        except ImportError:
            self.skipTest("needs OpenUSD")
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        root = mount_gripper(stage, "/World/Gripper")
        meshes = [UsdGeom.Mesh(prim) for prim in Usd.PrimRange(root) if prim.IsA(UsdGeom.Mesh)]
        self.assertGreaterEqual(len(meshes), 6)
        self.assertTrue(all(len(mesh.GetPointsAttr().Get()) > 0 for mesh in meshes))
        for side in ("left", "right"):
            joint = UsdPhysics.RevoluteJoint.Get(stage, f"/World/Gripper/joints/taccap_{side}_finger_joint")
            self.assertEqual(joint.GetBody1Rel().GetTargets(), [f"/World/Gripper/taccap_{side}_finger_link"])
        with self.assertRaisesRegex(ValueError, "already exists"):
            mount_gripper(stage, "/World/Gripper")

    def test_capture_uses_each_finger_pose_and_replays_with_xg1_provenance(self):
        pad = {"case_from_camera": np.eye(4).tolist()}
        cfg = dict(width_px=3, height_px=3, width_m=.01, near_m=.001, far_m=.01,
                   hz=20, pads={name: pad for name in PADS}, mechanical_fixture="xense-xg1-umi")
        vertices = np.array([[-.01, -.01, -.005], [.01, -.01, -.005], [.0, .01, -.005]])
        target_pose = [0, 0, -.005, 1, 0, 0, 0]
        left, right = np.eye(4), np.eye(4)
        right[0, 3] = .1
        recorder = XG1Capture(cfg, 1 / 60, [[0, 1, 2]])
        recorder.sample(0, dict(zip(PADS, (left, right))), vertices, target_pose)
        recorder.sample(3, dict(zip(PADS, (left, right))), vertices, target_pose)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "xg1.npz"
            recorder.save(path)
            raw, hits, cameras, _, steps, _, metadata = load_capture(path, cfg)
            self.assertTrue(hits[:, 0, 1, 1].all())
            self.assertFalse(hits[:, 1].any())
            np.testing.assert_allclose(raw[:, 0, 1, 1], .005)
            np.testing.assert_allclose(cameras[:, 1, 0], .1)
            np.testing.assert_array_equal(steps, [0, 3])
            self.assertEqual(metadata["mechanical_fixture"], "xense-xg1-umi")
            self.assertEqual(metadata["episode_result"], "probe")
            with self.assertRaisesRegex(ValueError, "geometry"):
                load_capture(path, cfg | {"mechanical_fixture": "Franka xensews"})
            with self.assertRaises(FileExistsError):
                recorder.save(path)


if __name__ == "__main__":
    unittest.main()
