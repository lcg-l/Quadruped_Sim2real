# 仅供归档导出；部署默认禁用此前空翻。
import json,csv,os,sys
from pathlib import Path
src=Path(os.environ.get('STAGE_WISE_ROOT','/home/sunteng/Stage_Wise'))/'experiments/ri_flip_feet_landing/front_trace.json'
d=json.loads(src.read_text());ep=d['episode_results'][0]
assert ep['flip_success'] and not ep['failed']
assert set(ep['quality_failures']) <= {'first_ground_not_only_feet','nonfoot_ground_clearance'}
c=d['task_config']['env']['control'];trace=d['trace'];rows=[]
land_time=next(x['time'] for x in trace if x['stage']==4)
qprev=[0.,.9,-1.8]*4
# 轨迹在每个控制步之后记录：目标属于当前步，阶段属于下一步。严格应用源策略六个物理步的动作延迟。
for k,rec in enumerate(trace[:-1]):
 stage=trace[k-1]['stage'] if k else 0;t=k*.02
 kp=c['stiffness'];kd=c['damping'];cap=c['command_torque_limit']
 if stage==4:
  l=c['landing'];st=l['settled'];w=max(0.,min(1.,(t-land_time-st['start_s'])/st['ramp_s']))
  kp=l['stiffness']+w*(st['stiffness']-l['stiffness']);kd=l['damping']+w*(st['damping']-l['damping'])
  cap=min(cap,l['torque_limit']+w*(st['torque_limit']-l['torque_limit']))
 for j in range(8):rows.append([t+j*.0025,stage,kp,kd,cap]+(qprev if j<6 else rec['joint_targets']))
 qprev=rec['joint_targets']
# 回合结束后源代码会重置最后一次评估目标；保持前一个已稳定目标，不导出复位产生的伪目标。
for j in range(8):rows.append([9.98+j*.0025,4,kp,kd,cap]+qprev)
out=Path(sys.argv[1]).resolve();out.mkdir(parents=True,exist_ok=True)
with (out/'front_full.csv').open('w') as f:csv.writer(f).writerows(rows)
start=max(0,next(i for i,r in enumerate(rows) if r[1]!=0)-200);base=rows[start][0]
with (out/'front.csv').open('w') as f:
 f.write('# Stage_Wise 录制的 GPU 前空翻，包含残差和 15 毫秒动作延迟。\n')
 w=csv.writer(f)
 for r in rows[start:]:r[0]-=base;w.writerow(r)
(out/'front_recorded_source.json').write_text(json.dumps(dict(source=str(src),land_time=land_time,source_episode=ep),indent=2))
print('exported recorded frontflip',len(rows)-start,'rotation',ep['rotation_before_touchdown_deg'],'seed',d.get('eval_seed'))
