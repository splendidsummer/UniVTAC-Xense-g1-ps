"""OpenGL replay of measured PhysX link poses and UIPC object poses, using project USD meshes."""
from pathlib import Path
import json, sys, subprocess
import numpy as np, h5py, cv2, moderngl
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom
out=Path(__file__).resolve().parent;root=out.parents[1]
source=Path(sys.argv[1]) if len(sys.argv)>1 else out/f"seed-{json.loads((out/'success.json').read_text())['seed']}.h5"
f=h5py.File(source,'r');meta=json.loads(f.attrs['episode']);dest=Path(sys.argv[2]) if len(sys.argv)>2 else out
links=f['links'][:]; prism=f['prism'][:];steps=f['step'][:]; names=meta['body_names']
ctx=moderngl.create_standalone_context(backend='egl')
prog=ctx.program(vertex_shader="""#version 330
uniform mat4 mvp, model; in vec3 pos,norm; out vec3 n;
void main(){gl_Position=mvp*vec4(pos,1); n=mat3(model)*norm;}""",fragment_shader="""#version 330
uniform vec3 color;in vec3 n;out vec4 frag;
void main(){float d=abs(dot(normalize(n),normalize(vec3(.4,-.65,.8)))); frag=vec4(color*(.60+.40*d),1);}""")
def T(p,xyzw=True):
 a=np.eye(4); a[:3,3]=p[:3];a[:3,:3]=Rotation.from_quat(p[3:] if xyzw else p[[4,5,6,3]]).as_matrix();return a
def look(eye,at):
 eye=np.array(eye);d=eye-at;d=d/np.linalg.norm(d); x=np.cross([0,0,1],d);x/=np.linalg.norm(x);y=np.cross(d,x)
 a=np.eye(4);a[:3,:3]=np.array([x,y,d]).T;a[:3,3]=eye;return a
def persp(fovy,w,h):
 k=1/np.tan(np.deg2rad(fovy)/2);near=.001;far=10
 return np.array([[k*h/w,0,0,0],[0,k,0,0],[0,0,-(far+near)/(far-near),-2*far*near/(far-near)],[0,0,-1,0]])
def geom(v,tri):
 vt=np.array(v)[np.array(tri)].astype('f4');norm=np.cross(vt[:,1]-vt[:,0],vt[:,2]-vt[:,0]);norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-14)
 buf=ctx.buffer(np.concatenate([vt,np.repeat(norm[:,None,:],3,axis=1)],axis=-1).astype('f4').tobytes());return ctx.vertex_array(prog,[(buf,'3f 3f','pos','norm')])
objs=[];cache=UsdGeom.XformCache()
def usdmesh(n,key,mat,color):
 m=UsdGeom.Mesh(n);v=np.asarray(m.GetPointsAttr().Get());fc=np.asarray(m.GetFaceVertexCountsAttr().Get());idx=np.asarray(m.GetFaceVertexIndicesAttr().Get())
 if np.all(fc==3):tri=idx.reshape(-1,3)
 else:
  tri=[];i=0
  for c in fc:
   tri.extend([[idx[i],idx[i+j],idx[i+j+1]] for j in range(1,c-1)]);i+=c
 objs.append((key,mat,geom(v,tri),color))
p=next((root/'third_party/TacEx').rglob('uipc_gelpads_high_res_wrist.usd'));s=Usd.Stage.Open(str(p));rootp=s.GetDefaultPrim()
for n in Usd.PrimRange(rootp,Usd.TraverseInstanceProxies()):
 if not n.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(n).ComputeVisibility()=='invisible' or UsdGeom.Imageable(n).ComputePurpose()=='guide':continue
 b=n
 while b and b.GetName() not in names:b=b.GetParent()
 if not b:continue
 key=b.GetName();rel=np.array(cache.ComputeRelativeTransform(n,b)[0]).T
 color=(.82,.85,.89) if key.startswith('panda_link') else (.27,.31,.36)
 if 'case' in key:color=(.16,.34,.37)
 usdmesh(n,key,rel,color)
cam=s.GetPrimAtPath('/panda/WristCamera/Camera');wrel=np.array(cache.ComputeRelativeTransform(cam,cam.GetParent())[0]).T
for name,key,color in [('GreenPad','green',(.21,.64,.34)),('OrangePad','orange',(.98,.51,.13)),(meta['object'].capitalize()+'Prism','prism',(.14,.46,.80))]:
 s2=Usd.Stage.Open(str(root/'assets/objects'/f'{name}.usd'))
 for n in s2.Traverse():
  if n.IsA(UsdGeom.Mesh):usdmesh(n,key,np.array(cache.GetLocalToWorldTransform(n)).T,color)
objs.append(('floor',np.eye(4),geom([[-1,-1,-.002],[1,-1,-.002],[1,1,-.002],[-1,1,-.002]],[[0,1,2],[2,3,0]]),(.63,.65,.66)))
def matbytes(a):return a.T.astype('f4').tobytes()
def panel(w,h):
 fb=ctx.simple_framebuffer((w,h),components=3);return fb
def draw(fb,view,proj,world):
 fb.use();fb.clear(.92,.94,.95,1.,depth=1);ctx.enable(moderngl.DEPTH_TEST)
 pv=proj@np.linalg.inv(view)
 for key,local,mesh,c in objs:
  m=world[key]@local;prog['mvp'].write(matbytes(pv@m));prog['model'].write(matbytes(m));prog['color'].value=c;mesh.render()
 w,h=fb.size
 return np.frombuffer(fb.read(components=3,alignment=1),np.uint8).reshape(h,w,3)[::-1,:,::-1].copy()
overview=look([1.12,-1.32,.91],np.array([.16,0,.37]))
detail=look([.60,-.44,.26],np.array([.375,.022,.07]))
fb1=panel(656,544);fb2=panel(464,272);fb3=panel(464,272)
vid=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','1120x600','-r','30','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','18','-movflags','+faststart',str(dest/'grasp.mp4')],stdin=subprocess.PIPE)
for i,row in enumerate(links):
 world={key:T(p) for key,p in zip(names,row)};world['floor']=np.eye(4);world['prism']=T(prism[i],False)
 for key,y in [('orange',-.08),('green',.08)]:
  world[key]=T(f[key][i],False) if key in f else T(np.array([.4,y,.002,1,0,0,0]),False)
 a=draw(fb1,overview,persp(36,*fb1.size),world);b=draw(fb2,detail,persp(23,*fb2.size),world);c=draw(fb3,world['WristCamera']@wrel,persp(43,*fb3.size),world)
 canvas=np.zeros((600,1120,3),np.uint8);canvas[:544,:656]=a;canvas[:272,656:]=b;canvas[272:544,656:]=c
 for x,y,msg in [(12,24,'FRANKA / OVERVIEW'),(668,24,'OBJECT / CLOSE-UP'),(668,296,'WRIST / REPLAY')]:
  cv2.putText(canvas,msg,(x,y),0,.52,(245,245,245),3,cv2.LINE_AA)
  cv2.putText(canvas,msg,(x,y),0,.52,(28,35,38),1,cv2.LINE_AA)
 cv2.putText(canvas,f"UniVTAC   grasp_classify   |   seed {meta['seed']}   |   step {steps[i]}   |   physics replay  /  0.5x", (18,580),0,.68,(235,236,233),1,cv2.LINE_AA)
 vid.stdin.write(canvas.tobytes())
 if i==int(np.argmax(prism[:,2])):cv2.imwrite(str(dest/'preview.jpg'),canvas)
vid.stdin.close();assert vid.wait()==0
print('VIDEO',len(links),'frames',flush=True)
