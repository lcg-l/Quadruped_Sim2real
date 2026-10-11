# 在配有 Isaac Gym 环境的 Stage_Wise 训练主机运行。
# 用法：export_flips.py left /absolute/output_dir [--replay]
# 当前前翻源动作未通过 CPU 回归，故明确拒绝导出为可执行动作。
import os,sys,json,csv
from pathlib import Path
ROOT=Path(os.environ.get('STAGE_WISE_ROOT','/home/sunteng/Stage_Wise'))
sys.path.insert(0,str(ROOT))
os.chdir(str(ROOT))
from tasks import task_dict
from tasks.go1_backflip import Env
import torch
seed_value=os.environ.get('FLIP_SEED','123')
motion=sys.argv[1]; out=Path(sys.argv[2]).resolve(); out.mkdir(parents=True,exist_ok=True)
rows=[]
full_rows=[]
current={}
replay = "--replay" in sys.argv
replay_rows=list(csv.reader((out/(motion+"_full.csv")).open())) if replay else []
original_limit=Env.limit_motor_torques
def limit(e, requested, velocities):
    if replay:
        r=[float(x) for x in replay_rows[len(full_rows)]]
        q=torch.tensor(r[5:],device=e.device)[None]
        requested=r[2]*(q-e.dof_positions)-r[3]*velocities
    result=original_limit(e,requested,velocities)
    return result.clamp(-r[4],r[4]) if replay else result
Env.limit_motor_torques=limit
from tasks.load_monitor import LoadMonitor
original_monitor=LoadMonitor.before_simulate
def monitor(m,torques,velocities,requested):
    e=current["env"]; r=list(current["frame"])
    r[0]=len(full_rows)*e.sim_dt
    r[5:]=e.lag_joint_target_buffer[0][0].tolist()
    full_rows.append(r)
    return original_monitor(m,torques,velocities,requested)
LoadMonitor.before_simulate=monitor
original=Env.pre_physics_step

def capture(e,actions):
    if replay and not rows:
        command_time=next(float(r[0]) for r in replay_rows if int(r[1])!=0)
        e.start_time_buf.fill_(command_time-.01)
        # 回放增益和力矩上限来自记录，不再根据可能不同的实际触地时刻叠加第二层状态相关限制。
        c=e.cfg['env']['control'];c['landing']['torque_limit']=c['command_torque_limit']
        c['landing']['settled']['torque_limit']=c['command_torque_limit']
    original(e,actions)
    if len(rows)>=500:return
    c=e.cfg['env']['control']; stage=int(e.stage_buf[0].argmax()); t=float(e.progress_buf[0])*e.control_dt
    kp=float(c['stiffness']); kd=float(c['damping']); cap=float(c.get('command_torque_limit',10))
    if stage==4:
        land=c['landing']; kp=float(land['stiffness']);kd=float(land['damping']);cap=min(cap,float(land['torque_limit']))
        if 'settled' in land:
            s=land['settled']; w=max(0,min(1,(t-float(e.land_time_buf[0])-s['start_s'])/s['ramp_s']))
            kp+=w*(s['stiffness']-kp);kd+=w*(s['damping']-kd)
            cap=min(c.get('command_torque_limit',10),land['torque_limit']+w*(s['torque_limit']-land['torque_limit']))
    if stage==0 and 'standing' in c:kp=c['standing']['stiffness'];kd=c['standing']['damping']
    frame=[t,stage,kp,kd,cap]+e.joint_targets[0].tolist()
    rows.append(frame)
    current.update(env=e,frame=frame)
Env.pre_physics_step=capture
for name,cls in list(task_dict.items()):
    def create(*args,_cls=cls,**kw):
        cfg=kw['cfg']
        cfg['sim']['use_gpu_pipeline']=False;cfg['sim']['physx']['use_gpu']=False
        cfg['sim']['physx']['num_threads']=4
        kw['rl_device']='cpu';kw['sim_device']='cpu';kw['graphics_device_id']=-1
        e=_cls(*args,**kw)
        from isaacgym import gymapi
        for eh,rh in zip(e.env_handles,e.robot_handles):
            props=e.gym.get_actor_dof_properties(eh,rh)
            props['driveMode'].fill(gymapi.DOF_MODE_EFFORT)
            props['stiffness'].fill(0);props['damping'].fill(0)
            e.gym.set_actor_dof_properties(eh,rh,props)
        return e
    task_dict[name]=create
if motion in ('front','back'):
    from scripts.evaluate_policy import main
    seed,model=(1,2000000) if motion=='front' else (9,4000000)
    main(['--task','ri_4438_'+motion+'flip','--policy','teacher','--seed',str(seed),'--model-num',str(model),'--eval-seed',seed_value,'--episodes','1','--num-envs','1','--device','cpu','--quality-check','--task-config',str(ROOT/'tasks'/('ri_4438_'+motion+'flip_torque_margin.yaml')),'--output',str(out/(motion+'_evaluation.json'))])
else:
    from experiments.ri_flips.evaluate_reference import main
    main(['--motion',motion+'_sideflip','--profile',str(ROOT/'experiments/ri_flip_torque_margin'/(motion+'_reference.json')),'--seed',seed_value,'--episodes','1','--num-envs','1','--quality-check','--output',str(out/(motion+'_evaluation.json'))])
report=json.loads((out/(motion+'_evaluation.json')).read_text())
if report['success_rate'] != 1.0: raise RuntimeError('Source/replay episode failed; refusing export')
if replay:
    print('REPLAY PASSED',motion);sys.exit(0)
with (out/(motion+'_full.csv')).open('w') as f:csv.writer(f).writerows(full_rows)
rows=full_rows
start=next(i for i,r in enumerate(rows) if r[1]!=0)
# 保留 0.5 秒源站立目标，用于从行走平滑过渡。
start=max(0,start-200);base=rows[start][0]
with (out/(motion+'.csv')).open('w') as f:
    f.write('# Stage_Wise 力矩余量轨迹；列为时间、阶段、kp、kd、力矩上限及关节目标 q；腿顺序为前左、前右、后左、后右，每腿依次为髋、大腿、小腿。\n')
    w=csv.writer(f)
    for row in rows[start:]:row[0]-=base;w.writerow(row)
print('EXPORTED',motion,len(rows)-start,flush=True)
