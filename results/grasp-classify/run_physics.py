"""Run the original UniVTAC grasp_classify controller without RTX optical sensors."""
from pathlib import Path
import sys, json, traceback, os
root=Path(__file__).resolve().parents[2]
out=Path(os.environ.get('UNIVTAC_GRASP_OUTPUT', Path(__file__).resolve().parent)).resolve()
out.mkdir(parents=True,exist_ok=True)
os.chdir(root)
sys.path.insert(0,str(root))
from isaaclab.app import AppLauncher
launcher=AppLauncher(headless=True,kit_args="--enable omni.ui")
app=launcher.app
def main():
 import numpy as np, h5py
 import envs.sensors.tactile as tact
 from envs.grasp_classify import Task,TaskCfg
 from types import SimpleNamespace
 # VisualTactileSensor constructs and attaches its FEM gelpad before creating the optical reader.
 # No optical data or camera buffers are produced or used in this mode.
 class NoOptics:
  def __init__(self,cfg,gel): self.cfg=cfg;self.marker_motion_simulator=None
 tact.GelSightSensor=NoOptics
 from tacex_uipc.objects import uipc_object
 from isaacsim.core.prims import XFormPrim
 def usd_view(*a,**kw):
  kw["usd"]=True;return XFormPrim(*a,**kw)
 uipc_object.XFormPrim=usd_view
 class Capture(Task):
  def _update_render(self):
   dt=self.physics_dt*max(1,self._physics_step_count-self._last_render_physics_step)
   self.scene.update(dt=dt)
   self._actor_manager.update(dt=dt)
   for pad in self._tactile_manager.tactiles.values():pad.gelpad.update(dt=dt)
   self.last_render=self.step_count;self._last_render_physics_step=self._physics_step_count
  def _step(self,*a,**kw):
   super()._step(*a,**kw)
   if self.step_count%2 or not hasattr(self,'prism'):return
   r=self._robot_manager.robot
   snap=dict(joints=r.root_physx_view.get_dof_positions()[0].cpu().numpy().copy(),links=r.root_physx_view.get_link_transforms()[0].cpu().numpy().copy(), prism=np.array(self.prism.get_pose().tolist()), step=self.step_count,green=np.array(self.green_pad.get_pose().tolist()),orange=np.array(self.orange_pad.get_pose().tolist()))
   for k,pad in self._tactile_manager.tactiles.items():
    snap[k]=pad.gelpad.data.nodal_pos_w.cpu().numpy().copy()
   self.frames.append(snap)
 cfg=TaskCfg();cfg.save_dir=out/'work';cfg.scene.num_envs=1
 cfg.reset_time_limit=900.0
 cfg.camera_names=[];cfg.save_frequency=cfg.video_frequency=0;cfg.render_frequency=2
 assert cfg.use_adaptive_grasp is False
 task=Capture(cfg,mode='collect')
 for seed in range(6):
  task.frames=[]
  task.reset(seed=seed)
  task.play_once()
  ok=bool(task.plan_success and task.check_success() and not task.check_early_stop())
  meta=dict(success=ok,seed=seed,object=task.choice,goal=task.target.get_pose().tolist(),target_pose=task.target_pose.tolist(),final=task.prism.get_pose().tolist(),body_names=task._robot_manager.robot.body_names,simulation_hz=1/cfg.sim.dt,stride=2,link_quaternion='xyzw',object_quaternion='wxyz',renderer='no optical sensors; simulated FEM and articulation states')
  print('EPISODE',meta,flush=True)
  if task.frames:
   with h5py.File(out/f'seed-{seed}.h5','w') as f:
    f.attrs['episode']=json.dumps(meta)
    for k in task.frames[0]: f.create_dataset(k,data=np.asarray([s[k] for s in task.frames]),compression='gzip')
  if ok:
   (out/'success.json').write_text(json.dumps(meta,indent=2));break
 else: raise RuntimeError('No successful grasp in six seeds')
 task.close()
try: main()
except BaseException:
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
app.close()
