from pathlib import Path
import sys,numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
H=Path(__file__).resolve().parent.parent/'GuideBot_wall_target_reach_01';sys.path.insert(0,H)
from hover_search_r3 import prepare as hover_plan,G,RightArm,screen_path,position
from gravity_model import parameters

# r3x: press DEEPER and HUNT up-right for the button.
# Field 2026-12-14: r3w aligned/executed but the button did not light. The r3w wiggle
# stopped at ~8mm modelled penetration and only nudged 8mm in 4 directions. The deployed
# target_press_quick_deep binary's own --verify-contact-plan requires the press path's
# min corrected gap >= -0.01099m and endpoint <= -0.00799m, and its RUNTIME stops the
# arm if the measured mesh gap ever reaches -0.012m. So there is ~2.5mm of safe headroom
# beyond the old 8mm stroke. This planner:
#   (1) pushes the static press toward DEEP_TARGET=-10.3mm (gracefully accepting anything
#       >= -8mm if the arm cannot reach further -- never worse than the r3w 8mm press), with
#       every waypoint kept shallower than DEEP_FLOOR=-10.8mm so it passes verify;
#   (2) at that deep depth, instead of the old 4-way nudge, sweeps UP then RIGHT across the
#       wall plane (staying ~1mm off the deepest contact so the tangential drag keeps
#       pressing) to catch a button the modelled contact point missed.
# Real contact guards (raw>=3Nm, residual 3Nm/120ms, following-error) are untouched -- the
# C++ binary still stops on genuine resistance. New file; press_contact_planner_wiggle /
# _deep untouched.
DEEP_TARGET=-.0103   # aim this deep (was -.008); push deeper only while safe
DEEP_ACCEPT=-.0080   # must reach at least 8mm (verify endpoint floor is -.00799); never regress
DEEP_FLOOR=-.0108    # no waypoint may go below this (verify min floor is -.01099)
SWEEP_AMP=.010       # up / right sweep amplitude (m) at the deep contact
SWEEP_SETBACK=.0010  # pull this far off the deepest pose for the tangential sweep (m)


def prepare(state,calibration,scene,urdf,raise_m=.02):
 if not 0<=raise_m<=.03:raise ValueError('本次上移范围0～3厘米')
 scene=dict(scene);n=np.array(scene['normal_torso']);up=np.array([0.,0.,raise_m]);up-=n*(up@n);scene['original_target_torso_m']=scene['target_torso_m'];scene['target_torso_m']=(np.array(scene['target_torso_m'])+up).tolist();scene['manual_raise_m']=raise_m
 p=hover_plan(state,calibration,scene,urdf);m=RightArm(urdf);last=np.array(p['command_path_rad'][-1]);q0=last[5:];start=np.array(p['hover_goal_torso_m']);target=np.array(scene['target_torso_m']);axes=[0,1,2,3];lo=np.array([-1.60,-.7,-.35,-.85]);hi=np.array([.4,.15,.23,1.50]);seed=q0[axes].copy()
 mesh=G/'official_mesh/right_wrist_roll_rubber_hand.STL';raw=mesh.read_bytes();verts=np.frombuffer(raw,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),offset=84)['v'].reshape(-1,3);verts=np.unique(verts,axis=0);support=verts[ConvexHull(verts).vertices].astype(float)
 if len(support)>2000:raise ValueError('手部支撑模型过大，未生成试按路径')
 def clearance(q):
  T=m.fk(q);return float(np.min((support@T[:3,:3].T+T[:3,3]-target)@n))
 press=[last.tolist()];travel=0.;gap=clearance(q0)
 # Search only as far as current modeled wall gap requires; push toward DEEP_TARGET.
 search_distance=max(.001,float(np.ceil((gap+.05)*1000)/1000))
 if search_distance>.32:raise ValueError('墙面超出本次有限规划范围，请调整站位；不执行盲目前伸')
 for distance in np.arange(.001,search_distance+.0001,.001):
  goal=start-n*distance
  def pose(x):
   q=q0.copy();q[axes]=x;return q
  fit=least_squares(lambda x:np.r_[(position(m,pose(x))-goal)*1000,(x-seed)*.1],seed,bounds=(lo,hi),max_nfev=150)
  q=pose(fit.x)
  if np.linalg.norm(position(m,q)-goal)>.001:
   # already deep enough -> stop here rather than abort; otherwise genuinely unreachable
   if gap<=DEEP_ACCEPT:break
   raise ValueError('试按路径在当前关节范围内不可达')
  row=last.copy();row[5:]=q
  before=np.array(press[-1]);count=max(1,int(np.ceil(max(abs(row-before))/.01)))
  if count>20:
   if gap<=DEEP_ACCEPT:break
   raise ValueError('试按逆解变化过大，未生成路径')
  done=False
  for t in np.linspace(0,1,count+1)[1:]:
   middle=before+(row-before)*t;middle_gap=clearance(middle[5:])
   if middle_gap<DEEP_FLOOR:done=True;break   # would cross verify/floor -> keep last safe pose
   press.append(middle.tolist());gap=middle_gap
   if gap<=DEEP_TARGET:done=True;break
  seed=fit.x;travel=float(distance)
  if done:break
 if gap>DEEP_ACCEPT:raise ValueError('当前姿态无法到达模型墙面接近点，请调整站位；不执行未完成路径')
 if len(press)>512:raise ValueError('接触路径过长，请调整站位')
 # --- deep up/right sweep: best-effort hunt for the button at the deep contact ---
 # Slides on the wall plane (no deeper than the guarded stroke) and finishes back at the
 # deepest pose (so the C++ endpoint stays >=8mm past the wall). At full forward extension
 # the arm may have little tangential slack, so try the largest up/right sweep that still
 # solves, pulling a little further off the wall (setback) to reclaim slack; if nothing is
 # feasible, keep the plain DEEP press (still deeper than the old 8mm stroke). Never
 # regress below r3w.
 _pre_wiggle=len(press);sweep_info=None
 try:
  nvec=np.asarray(n,float);nvec=nvec/np.linalg.norm(nvec)
  def _in_plane(a):
   a=np.asarray(a,float);a=a-nvec*(a@nvec);nm=np.linalg.norm(a)
   return a/nm if nm>1e-6 else None
  upv=_in_plane([0.,0.,1.]);leftv=_in_plane([0.,1.,0.])
  if upv is None or leftv is None:raise ValueError('墙面法向接近竖直，无法生成上右扫动')
  rightv=-leftv                                   # image-right = robot-right = -y
  deep_q=np.asarray(press[-1],float)[5:]
  base_pos=position(m,deep_q)                      # the deepest (pressed) hand position
  base_seed=np.asarray(press[-1],float)[5:][axes].copy()
  def _solve(goal,seedv):
   def pz(x):
    q=q0.copy();q[axes]=x;return q
   fit=least_squares(lambda x:np.r_[(position(m,pz(x))-goal)*1000,(x-seedv)*.1],seedv,bounds=(lo,hi),max_nfev=150)
   q=pz(fit.x)
   if np.linalg.norm(position(m,q)-goal)>.001:raise ValueError('扫动方向在当前关节范围内不可达')
   return fit.x,q
  def _move_to(goal,guard,wseed):
   wseed,q=_solve(goal,wseed)
   row=last.copy();row[5:]=q
   before=np.array(press[-1]);cnt=max(1,int(np.ceil(max(abs(row-before))/.01)))
   if cnt>40:raise ValueError('扫动方向逆解变化过大，未生成路径')
   for t in np.linspace(0,1,cnt+1)[1:]:
    mid=before+(row-before)*t;mg=clearance(mid[5:])
    if mg<guard:raise ValueError('扫动提前穿过墙面，未生成路径')
    press.append(mid.tolist())
   return wseed
  # largest amplitude first; increasing setback (off-wall) reclaims tangential reach
  last_err=None;swept=False
  for amp,setback in ((SWEEP_AMP,SWEEP_SETBACK),(.008,.003),(.006,.004),(.005,.005),(.004,.006)):
   del press[_pre_wiggle:]
   try:
    deep_goal=base_pos+nvec*setback
    w=base_seed.copy()
    # up -> up-right -> right -> back to the DEEPEST pose (ends pressed into the button)
    for g in (deep_goal+upv*amp,deep_goal+upv*amp+rightv*amp,
              deep_goal+rightv*amp,base_pos):
     w=_move_to(g,DEEP_FLOOR,w)
    if len(press)>512:raise ValueError('接触+扫动路径过长，请调整站位')
    swept=True;sweep_info=dict(amplitude_m=amp,setback_m=setback);break
   except ValueError as e:
    last_err=e
  if not swept:
   del press[_pre_wiggle:]
   print('[SWEEP_SKIP] 上右扫动生成失败，退回纯深按（原因：%s）'%last_err,flush=True)
 except ValueError as e:
  del press[_pre_wiggle:]
  print('[SWEEP_SKIP] 上右扫动生成失败，退回纯深按（原因：%s）'%e,flush=True)
 screen_path(m,press)
 p.update(schema_version=7,contact_motion_enabled=True,press_path_rad=press,press_max_travel_m=travel,predicted_mesh_end_gap_m=gap,press_expected_model_contact=gap<=0,press_contact_guard=dict(extra_joint_error_rad=.02,torque_change_nm=1.0,mesh_min_gap_m=-.012),support_points=support.tolist(),press_endpoint_policy="modeled_wall_10mm_stroke_plus_up_right_sweep",press_sweep_m=sweep_info,press_search_distance_m=search_distance)
 p['gravity_contact_model']=parameters(urdf,-9.80665*np.array(p['model_plan']['floor_reference']['torso_rotation_to_gravity'])[2])
 p['contact_policy_version']='bounded_surface_stroke_v1'
 return p
