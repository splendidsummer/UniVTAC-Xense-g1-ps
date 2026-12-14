"""Video contract test with two stand-in finger streams and a robot fixture."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import vendor_xenseps_video as video


class VideoTest(unittest.TestCase):
    def test_two_frame_video_requires_same_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            capture = run / "capture.npz"
            steps, times = [2, 8], [2/120, 8/120]
            np.savez(capture, model="xenseps", step=steps, time_s=times, physics_dt=1/120,
                     sample_hz=20, pad_names=video.PADS, episode_result="fail", object_name="prism")
            tactile = run / "ps.h5"
            robot = run / "robot.mp4"
            output = run / "combined.mp4"
            subprocess.run(["ffmpeg", "-v", "error", "-f", "lavfi", "-i",
                            "color=black:size=1120x576:rate=20", "-frames:v", "2", str(robot)], check=True)
            with h5py.File(tactile, "w") as h:
                h.attrs.update(model="xenseps", capture_sha256="wrong")
                h["step"], h["time_s"], h["pad_names"] = steps, times, np.asarray(video.PADS, dtype="S")
                h["left_tactile/image"] = np.zeros((2, 7, 4, 3), dtype="u1")
                h["right_tactile/image"] = np.zeros((2, 3, 6, 3), dtype="u1")
            with self.assertRaisesRegex(ValueError, "capture"):
                video.combine(capture, tactile, robot, output)
            self.assertFalse(output.exists())
            with h5py.File(tactile, "r+") as h:
                h.attrs["capture_sha256"] = hashlib.sha256(capture.read_bytes()).hexdigest()
            video.combine(capture, tactile, robot, output)
            info = json.loads(subprocess.check_output(["ffprobe", "-v", "error", "-count_frames",
                    "-show_streams", "-of", "json", str(output)]))["streams"][0]
            self.assertEqual((info["avg_frame_rate"], info["nb_read_frames"]), ("20/1", "2"))


if __name__ == "__main__":
    unittest.main()
