"""Independently check the recorded data against grasp_classify's geometric criteria."""
from pathlib import Path
import json, sys
import numpy as np, h5py
from scipy.spatial.transform import Rotation
folder = Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent
meta = json.loads((folder/'success.json').read_text())
with h5py.File(folder/f"seed-{meta['seed']}.h5") as f:
    assert json.loads(f.attrs['episode']) == meta and meta['success']
    assert all(np.isfinite(ds[:]).all() for ds in f.values())
    p, goal = np.array(meta['final']), np.array(meta['target_pose'])
    def rot(pose):
        return Rotation.from_quat(pose[[4,5,6,3]])
    local_error = rot(goal).inv().apply(p[:3]-goal[:3])
    relative = rot(goal).inv() * rot(p)
    axis_z = relative.as_matrix()[2,2]
    assert np.all(np.abs(local_error)<[.02,.02,.01]) and axis_z > .965
    prism = f['prism'][:]
    rise = prism[:,2].max() - prism[0,2]
    joints = f['joints'][:]
    assert rise>.04 and np.ptp(joints,axis=0).max()>.1
    assert (np.diff(f['step'][:])==2).all()
    for k in ['left_tactile','right_tactile']:
        assert f[k].shape == (len(prism),169,3)
    print(json.dumps(dict(seed=meta['seed'],object=meta['object'],frames=len(prism),peak_rise_cm=round(float(rise)*100,2),target_error_mm=(local_error*1000).round(2).tolist(),tilt_deg=round(float(np.rad2deg(np.arccos(np.clip(axis_z,-1,1)))),2)),indent=2))
