"""Bounded, headless run of vendored libuipc/python/tests/test_finite_element.py."""
from pathlib import Path
import sys, numpy as np, cv2
out=Path(__file__).resolve().parent
src=out.parents[1]/'third_party/TacEx/source/tacex_uipc/libuipc/python/tests'
sys.path.insert(0,str(src))
from test_finite_element import *
import test_finite_element as demo
def no_window():
    pass
def export(name, v, t):
    class Capture:
        def set_edge_width(self,x): pass
        def update_vertex_positions(self,v):
            frames.append(np.array(v,copy=True))
    global faces
    faces=np.array(t,copy=True);frames.append(np.array(v,copy=True));return Capture()
frames=[]; faces=None
callbacks=[]
demo.ps.init=no_window
demo.ps.set_ground_plane_mode=lambda mode:None
demo.ps.register_surface_mesh=export
demo.ps.set_user_callback=callbacks.append
demo.psim.Button=lambda label:False
demo.run=True
demo.ps.show=lambda:[callbacks[0]() for i in range(90)]
demo.test_finite_element()
vs=np.asarray(frames); f=faces.reshape(-1,3)
assert len(vs)==91 and np.isfinite(vs).all() and np.abs(vs[-1]-vs[0]).max()>0.05
np.savez_compressed(out/'mesh-trajectory.npz',vertices=vs,faces=f)
writer=cv2.VideoWriter(str(out/'contact.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),24,(640,640))
assert writer.isOpened()
for idx,v in enumerate(vs):
    im=np.full((640,640,3),246,np.uint8)
    uv=np.stack([320+190*(v[:,0]+.46*v[:,2]),575-190*(v[:,1]-.19*v[:,2])],axis=1).astype(np.int32)
    cv2.line(im,(30,575),(610,575),(180,180,180),1)
    for tri in f[np.argsort(v[f,2].mean(axis=1))]:
        cv2.fillConvexPoly(im,uv[tri],(166,133,76),lineType=cv2.LINE_AA)
        cv2.polylines(im,[uv[tri]],True,(86,70,42),1,cv2.LINE_AA)
    cv2.putText(im,'UniVTAC / CUDA finite element contact',(22,36),cv2.FONT_HERSHEY_SIMPLEX,.65,(50,50,50),1,cv2.LINE_AA)
    cv2.putText(im,f'Physics step {idx:02d} / 90',(22,62),cv2.FONT_HERSHEY_SIMPLEX,.5,(70,70,70),1,cv2.LINE_AA)
    writer.write(im)
writer.release()
print('FEM PASS:',vs.shape, 'max displacement:',np.linalg.norm(vs[-1]-vs[0],axis=-1).max(),flush=True)
