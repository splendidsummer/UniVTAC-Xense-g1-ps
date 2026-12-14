"""Replay measured FEM surface deflection alongside the synchronized grasp close-up."""
from pathlib import Path
import json, runpy, sys, subprocess
import cv2, h5py, numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

here=Path(__file__).resolve().parent
folder=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else here
meta=json.loads((folder/'success.json').read_text())
topo=runpy.run_path(str(here.parents[1]/'third_party/TacEx/source/tacex/tacex/simulation_approaches/fem_based/sim/gelpad_info.py'))
faces=topo['SURFACE_FACES']['gsmini']
base=topo['CONSTRAIN_PTS']['gsmini']
skin=np.unique(faces)
def field(f,side):
    nodes=f[side+'_tactile'][:]*1000
    i=np.flatnonzero(f['step'][:]==22)[0]
    L=f['links'][i,meta['body_names'].index('gelsight_mini_case_'+side)]
    ref=(nodes[i]-1000*L[:3])@Rotation.from_quat(L[3:]).as_matrix()
    # Align the housing attachment nodes, leaving elastic motion in the free surface.
    ref-=ref[base].mean(0)
    cur=nodes-nodes[:,base].mean(1)[:,None,:]
    u,s,vh=np.linalg.svd(cur[:,base].transpose(0,2,1)@ref[base])
    u[:,:,-1]*=np.linalg.det(u@vh)[:,None]
    assert np.allclose(np.linalg.det(u@vh),1)
    z=np.linalg.svd(ref[skin]-ref[skin].mean(0))[2][-1]
    z*=np.sign(ref[skin].mean(0)@z)
    depth=(ref-cur@(u@vh))@z
    assert np.max(np.abs(depth[i]))<1e-6
    return ref[:,:2],np.maximum(depth,0)
with h5py.File(folder/f"seed-{meta['seed']}.h5") as f:
    steps=f['step'][:]; fields=[field(f,side) for side in ['left','right']]
W,H=1120,480
lo=np.array([145,61,26]); # BGR color map, shared scale
palette=cv2.applyColorMap(np.arange(256,dtype=np.uint8),cv2.COLORMAP_VIRIDIS).reshape(256,3)
def prepare(xy):
    mid=(xy[skin].max(0)+xy[skin].min(0))/2
    v=(xy-mid)*np.array([10.2,-10.2])+[153,131]
    indices=np.full((263,307,3),0,int);weights=np.zeros((263,307,3))
    for t in faces:
        a,b,c=v[t]
        x0,y0=np.maximum(0,np.floor(v[t].min(0)).astype(int))
        x1,y1=np.minimum([306,262],np.ceil(v[t].max(0)).astype(int))
        y,x=np.mgrid[y0:y1+1,x0:x1+1]
        uv=(np.stack([x-a[0],y-a[1]],-1)@np.linalg.inv(np.array([b-a,c-a])))
        w=np.dstack([1-uv.sum(2),uv]);m=w.min(2)>=-1e-8
        indices[y[m],x[m]]=t;weights[y[m],x[m]]=w[m]
    return indices,weights,v[skin].round().astype(int)
maps=[prepare(xy) for xy,d in fields]
fonts='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
def txt(im,p,s,size,fill):
    ImageDraw.Draw(im).text(p,s,font=ImageFont.truetype(fonts,size,index=2),fill=fill)
bg=(241,245,246);ink=(19,40,50);sub=(62,84,92)
base_img=Image.new('RGB',(W,H),bg)
txt(base_img,(22,10),'抓取时，两个指尖如何形变',29,ink)
txt(base_img,(22,56),'抓取特写',19,ink)
for x,label in [(462,'左指尖'),(794,'右指尖')]:txt(base_img,(x,56),label,19,ink)
txt(base_img,(22,383),'颜色表示凝胶表面向内的位移；点是仿真节点。',18,sub)
txt(base_img,(22,420),'相对于抓取前的形状，已扣除夹爪整体运动。',17,sub)
txt(base_img,(773,382),'向内位移（毫米）',17,ink)
for x,s in [(773,'0'),(901,'0.7'),(1046,'1.4')]:txt(base_img,(x,433),s,16,sub)
base_img=cv2.cvtColor(np.array(base_img),cv2.COLOR_RGB2BGR)
base_img[422:431,777:1067]=cv2.resize(palette[None],(290,9))
cap=cv2.VideoCapture(str(folder/'grasp.mp4'))
assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT))==len(steps)
out=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','bgr24','-video_size',f'{W}x{H}','-framerate','30','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','17','-movflags','+faststart',str(folder/'tactile.mp4')],stdin=subprocess.PIPE)
peak=np.array([d[:,skin].max(1) for _,d in fields])
for i,step in enumerate(steps):
    ok,robot=cap.read();assert ok
    view=base_img.copy()
    view[116:351,20:440]=cv2.resize(robot[29:272,656:],(420,235))
    for j,x in enumerate((462,794)):
        ids,w,uv=maps[j];d=fields[j][1][i]
        image=palette[np.uint8(255*np.clip((d[ids]*w).sum(2)/1.4,0,1))].copy()
        image[w.sum(2)==0]=[231,232,224]
        for a,b in uv: cv2.circle(image,(a,b),1,(165,178,178),-1)
        view[91:354,x:x+307]=image
        cv2.putText(view,f'Peak: {peak[j,i]:.2f} mm',(x+3,376),0,.53,(70,70,65),1,cv2.LINE_AA)
    cv2.putText(view,f"step {step}  |  0.5x",(22,376),0,.52,(70,70,65),1,cv2.LINE_AA)
    out.stdin.write(view.tobytes())
    if i==np.argmax(peak.min(0)):cv2.imwrite(str(folder/'tactile-preview.jpg'),view)
out.stdin.close();assert out.wait()==0
print('Peak inward deflection (mm):',peak.max(1))
