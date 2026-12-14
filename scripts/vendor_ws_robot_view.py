"""Render the measured Franka / Xense WS links and object from a paired episode.
Usage: LIBGL_ALWAYS_SOFTWARE=1 .cache/grasp-retry/visenv/bin/python scripts/vendor_ws_robot_view.py RUN_DIR
Outputs RUN_DIR/{robot.mp4,robot.png}; no Isaac, GPU, or display needed.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
import cv2
import moderngl
import numpy as np
from pxr import Usd, UsdGeom
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from envs.sensors.xenseps import digest, validate_clock

VERT = """#version 330
uniform mat4 mvp, model; in vec3 p, n; out vec3 normal;
void main(){gl_Position=mvp*vec4(p,1);normal=mat3(model)*n;}"""
FRAG = """#version 330
uniform vec3 color; in vec3 normal; out vec4 frag;
void main(){vec3 light=normalize(vec3(.4,-.6,.8)); float d=abs(dot(normalize(normal),light));
frag=vec4(color*(.56+.44*d),1);}"""


def check(run, raw_path=None):
    with np.load(run / "robot_state.npz", allow_pickle=False) as a:
        state = {k: a[k] for k in a}
    if raw_path is None:
        raw_path = run / "vendor_ws" / f"{int(state['seed'])}.npz"
    if digest(raw_path) != str(state["capture_sha256"]):
        raise ValueError("Robot state and tactile archive are from different captures")
    steps = state["step"]
    n = len(steps)
    with np.load(raw_path, allow_pickle=False) as t:
        is_ps = "model" in t and t["model"].item() == "xenseps"
        hz = int(t["sample_hz"].item()) if is_ps else 30
        if is_ps:
            validate_clock(t["step"], t["time_s"], float(t["physics_dt"].item()), hz)
        if (not n or not np.array_equal(steps, t["step"])
                or not np.array_equal(state["time_s"], t["time_s"])
                or str(state["object_name"]) != str(t["object_name"])
                or not np.allclose(state["object_pose_w_wxyz"][:,None,:], t["object_pose_w"], atol=1e-10, rtol=0)
                or (n > 1 and (not np.all(np.diff(steps)>0)
                    or not np.allclose(np.diff(t["time_s"]),1/hz,atol=1e-9,rtol=0)))):
            raise ValueError("Robot and tactile frame order/targets differ")
        for k in ("link_pose_w_xyzw", "object_pose_w_wxyz", "green_wxyz", "orange_wxyz"):
            arr=state[k]
            if (arr.shape != ((n,len(state["body_names"]),7) if k.startswith("link") else (n,7))
                    or not np.isfinite(arr).all() or not np.allclose(np.linalg.norm(arr[...,3:],axis=-1),1,atol=1e-4)):
                raise ValueError("Invalid measured poses: "+k)
    return state, hz


def T(p, wxyz=False):
    a=np.eye(4); a[:3,3]=p[:3]
    a[:3,:3]=Rotation.from_quat(p[[4,5,6,3]] if wxyz else p[3:]).as_matrix()
    return a


def camera(eye, at, size, fov):
    eye=np.asarray(eye); z=eye-at; z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
    view=np.eye(4);view[:3,:3]=[x,np.cross(z,x),z];view[:3,3]=-view[:3,:3]@eye
    k=1/np.tan(np.radians(fov/2));w,h=size
    proj=np.array([[k*h/w,0,0,0],[0,k,0,0],[0,0,-1.002002,-.02002002],[0,0,-1,0]])
    return proj@view


def triangles(mesh):
    counts=np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    idx=np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    if np.all(counts == 3):
        faces=idx.reshape(-1,3)
    else:
        acc=[];i=0
        for count in counts:
            acc.extend((idx[i],idx[i+j],idx[i+j+1]) for j in range(1,count-1));i+=count
        faces=np.asarray(acc)
    return np.asarray(mesh.GetPointsAttr().Get())[faces]


def load_meshes(ctx, prog, state):
    meshes=[];cache=UsdGeom.XformCache(); names=set(state["body_names"].tolist())
    def add(key, xyz, local, color):
        v=np.asarray(xyz,dtype="f4");n=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
        n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
        buf=ctx.buffer(np.concatenate([v,np.broadcast_to(n[:,None,:],v.shape)],axis=2).astype("f4").tobytes())
        meshes.append((key,local,color,ctx.vertex_array(prog,[(buf,"3f 3f","p","n")])))
    def stage(path):
        s=Usd.Stage.Open(str(path),Usd.Stage.LoadNone)
        if s is None or not s.GetDefaultPrim():raise ValueError(f"Missing USD default prim: {path}")
        s.Load(s.GetDefaultPrim().GetPath())
        return s
    path=Path(str(state["robot_usd_path"]))
    s=stage(path if path.is_absolute() else ROOT/path)
    def visible(p):
        im=UsdGeom.Imageable(p)
        return p.IsA(UsdGeom.Mesh) and im.ComputeVisibility()!="invisible" and im.ComputePurpose() not in ("guide","proxy")
    for p in Usd.PrimRange(s.GetDefaultPrim(),Usd.TraverseInstanceProxies()):
        if not visible(p):continue
        b=p
        while b and b.GetName() not in names:b=b.GetParent()
        if not b:continue   # deforming gelpads not part of measured articulation
        key=b.GetName()
        color=(.11,.39,.43) if key.startswith("XenseWS") else (.22,.26,.32) if key in ("WristCamera","panda_hand") else (.76,.80,.85)
        add(key,triangles(UsdGeom.Mesh(p)),np.asarray(cache.ComputeRelativeTransform(p,b)[0]).T,color)
    loaded={m[0] for m in meshes}
    if not {*(f"panda_link{i}" for i in range(8)), "panda_hand","XenseWS_left","XenseWS_right"} <= loaded:
        raise ValueError(f"Missing measured Franka or original WS meshes: {loaded}")
    objects={"plain_prism":"PlainPrism","rough_prism":"RoughPrism"}
    for key,stem,color in (("object",objects[str(state["object_name"])],(.21,.46,.85)),
                           ("green","GreenPad",(.21,.65,.36)),("orange","OrangePad",(.99,.50,.13))):
        s=stage(ROOT/"assets/objects"/(stem+".usd"))
        for p in Usd.PrimRange(s.GetDefaultPrim(),Usd.TraverseInstanceProxies()):
            if visible(p):add(key,triangles(UsdGeom.Mesh(p)),np.asarray(cache.GetLocalToWorldTransform(p)).T,color)
    corners=np.array([[-1,-1,-.003],[1,-1,-.003],[1,1,-.003],[-1,1,-.003]])
    add("floor",corners[[[0,1,2],[0,2,3]]],np.eye(4),(.63,.66,.69))
    return meshes


def render(run, raw_path=None):
    state,hz=check(run, raw_path);ctx=moderngl.create_standalone_context(backend="egl");prog=ctx.program(vertex_shader=VERT,fragment_shader=FRAG)
    meshes=load_meshes(ctx,prog,state)
    views=[]
    for size,eye,at,fov in [((704,494),[1.15,-1.38,.95],[.15,0,.37],34),
                             ((416,494),[.67,-.51,.31],[.36,.02,.105],30)]:
        views.append((ctx.simple_framebuffer(size,components=3),camera(eye,np.array(at),size,fov)))
    poster_idx=int(np.argmax(state["object_pose_w_wxyz"][:,2]))
    with tempfile.TemporaryDirectory(dir=run) as scratch:
        tmp=Path(scratch); ff=subprocess.Popen(["ffmpeg","-v","error","-y","-f","rawvideo","-pix_fmt","bgr24","-s","1120x576","-r",str(hz),"-i","pipe:0","-an","-c:v","libx264","-threads","2","-crf","18","-pix_fmt","yuv420p","-movflags","+faststart",str(tmp/"robot.mp4")],stdin=subprocess.PIPE)
        try:
            for i,step in enumerate(state["step"]):
                world={key:T(p) for key,p in zip(state["body_names"],state["link_pose_w_xyzw"][i])}
                for key,k in (("object","object_pose_w_wxyz"),("green","green_wxyz"),("orange","orange_wxyz")):
                    world[key]=T(state[k][i],True)
                world["floor"]=np.eye(4);canvas=np.full((576,1120,3),(38,32,28),np.uint8)
                x=0
                for fb,pv in views:
                    fb.use();fb.clear(.93,.95,.97,1,depth=1);ctx.enable(moderngl.DEPTH_TEST)
                    for key,local,color,geom in meshes:
                        model=world[key]@local
                        prog["mvp"].write((pv@model).T.astype("f4").tobytes());prog["model"].write(model.T.astype("f4").tobytes());prog["color"].value=color;geom.render()
                    w,h=fb.size
                    canvas[36:36+h,x:x+w]=np.frombuffer(fb.read(components=3,alignment=1),np.uint8).reshape(h,w,3)[::-1,:,::-1]
                    x+=w
                for x,y,label,size in [(15,25,"FRANKA / FULL ARM",.55),(718,25,"XENSE WS / GRASP",.55),(16,559,f"Measured pose replay | {str(state['object_name'])} | seed {int(state['seed'])} | step {step} | t = {state['time_s'][i]:.3f} s",.59)]:
                    cv2.putText(canvas,label,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,(230,235,237),1,cv2.LINE_AA)
                if i==poster_idx and not cv2.imwrite(str(tmp/"robot.png"),canvas):raise ValueError("PNG failed")
                ff.stdin.write(canvas.tobytes())
        finally:
            ff.stdin.close();rc=ff.wait()
        if rc:raise RuntimeError(f"ffmpeg failed: {rc}")
        (tmp/"robot.mp4").replace(run/"robot.mp4");(tmp/"robot.png").replace(run/"robot.png")
    print(f"{len(state['step'])} matching frames at {hz} Hz; {run/'robot.mp4'} ({ctx.info['GL_RENDERER']})")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("run",type=Path)
    render(p.parse_args().run.resolve())
