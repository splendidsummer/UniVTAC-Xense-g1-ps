"""Convert a UniVTAC orthographic WS capture to native XenseSim optical and FEM outputs."""
import argparse
import os
from pathlib import Path
import tempfile
import h5py
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    from xensim import PROJ_DIR
    from xensim.core import FemSensor
    from xensesdk.ezgl.transform3d import Matrix4x4

    with np.load(args.capture, allow_pickle=False) as z:
        raw, cams, objects = (z[k] for k in ("depth_m", "camera_pose_w", "object_pose_w"))
        steps, times, names = (z[k] for k in ("step", "time_s", "pad_names"))
    n, pads = len(steps), len(names)
    if (n == 0 or len(set(names)) != pads or not pads or raw.shape != (n,pads,100,64)
            or cams.shape != (n,pads,7) or cams.shape != objects.shape or times.shape != (n,)
            or not np.isfinite(times).all() or not np.all(np.diff(steps)>0) or not np.all(np.diff(times)>0)
            or not np.isfinite(raw).all() or raw.min() < 0 or raw.max() > 0.005001):
        raise ValueError("Expected ordered timestamps, metres, and native 100x64 depth")
    for poses in [cams,objects]:
        if not np.isfinite(poses).all() or not np.allclose(np.linalg.norm(poses[...,3:],axis=-1),1,atol=1e-4):
            raise ValueError("Invalid xyz+wxyz poses")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=args.output.parent,prefix=".g1ws-",suffix=".h5",delete=False) as f:
        partial = Path(f.name)
    try:
        with h5py.File(partial,"w") as h:
            h.attrs.update(backend="xensim.core.FemSensor",model="g1-ws",input_file=str(args.capture.resolve()),
                           runtime="isaac_xensesim4.5_dist_v1.1.0",step_depth_rule="clip(raw_m - .005, -.004, .001)*500",
                           optical_channels="vendor-native ordering; not calibrated as RGB or BGR",
                           force_units="unspecified by vendor; do not interpret as newtons")
            h["step"],h["time_s"],h["pad_names"] = steps,times,np.asarray(names,dtype="S")
            fields = {"image_native":("image",(700,400,3),"u1"),"depth_mm":("depth",(100,64),"<f4"),
                      "marker_native":("marker",(20,11,3),"<f8"),"force_native":("force",(700,3),"<f8")}
            for key,(_,shape,dtype) in fields.items():
                h.create_dataset(key,(n,pads,*shape),dtype=dtype,chunks=(1,1,*shape),compression="lzf")
            data = Path(PROJ_DIR)/"assets/fem"
            for j,name in enumerate(names):
                sensor = FemSensor(calibrate_file=str(data/"g1-ws_table.npz"),fem_file=str(data/"g1-ws.npz"),
                                   depth_size=(64,100),visible=False,title=str(name))
                for i in range(n):
                    cam = Matrix4x4.fromVector7d(*map(float,cams[i,j]))
                    obj = Matrix4x4.fromVector7d(*map(float,objects[i,j]))
                    depth = np.ascontiguousarray(np.clip(raw[i,j]-.005,-.004,.001)*500,dtype=np.float32)
                    sensor.step(obj,cam,depth,nstep=3)
                    sensor.update()
                    for key,(getter,shape,dtype) in fields.items():
                        val = np.asarray(getattr(sensor,"get_"+getter)())
                        if val.shape!=shape or not np.isfinite(val).all() or (key=="image_native" and val.dtype!=np.uint8):
                            raise ValueError(f"{name} frame {i}: invalid vendor {key} {val.shape} {val.dtype}")
                        h[key][i,j] = val
                print(f"{name}: {n} vendor frames",flush=True)
                del sensor
        os.replace(partial,args.output)
    finally:
        partial.unlink(missing_ok=True)
    print(args.output,flush=True)


if __name__ == "__main__":
    main()
