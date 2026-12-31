"""Offline checkpoint, never change admission state."""
import json
import statistics as st
from pathlib import Path

base = Path('runs/step3_multiseed/batch3a')
rows = json.loads((base/'checkpoint_trials.json').read_text())
methods = list(dict.fromkeys(r['method'] for r in rows))
assert len(rows)==20 and len({(r['method'],r['seed']) for r in rows})==20
assert all(r['completed']==r['first_return']==r['endpoint'] for r in rows)
assert [r['run'] for r in rows if not r['completed']]==[431105,431020]
keys = [k for k in rows[0] if k not in 'run scene seed method engineering completed'.split()]
doc = Path('docs/STEP_3A.md')
marker = '## 早期检查点原文（历史状态）'
history = doc.read_text().split(marker)[-1].strip()
out = ['''# Step 3A Bookstore S0 动态批次最终检查点

**HOLD · 20/20 已 Start，19 份工程有效回执，18 局科研完成并首次返航。** 431005 未发车，恢复号 431105 计入 4301。续跑 15 局无换号。431105 与 431020 均保留在失败分母，配准未核实，ROI 仅作诊断，未执行导航，未知残影与耗时不填零。

431020 在 (2.11, 1.12) 单候选上两次 NavFn 已找到合法势值但路径提取失败（208）。与 431105 同类。前 400 帧无掩码，尚不能把失败归因于过滤。终止事件 EXPLORATION_RECOVERY_EXHAUSTED 在约 15 ms 内识别，Start 到结束识别 2.176 s，Stop 确认约 2.219 s。十组清空，观察器 CLOSED。Gazebo、lifecycle_manager 与 bt_navigator 均在 SIGINT 窗口返回 -2，后两者超出现行例外，保留 CHILD_EXIT，未补签。只读统计分别见 review/431105 与 diagnostic/431020。

所有完成局 ROI 100%。两圆柱心跳全部在线，接触事件 0。过程最小宽度取可评价且动态体已离开断面时，末帧取 1.40 m 参考断面最长连续非致命区间，可能含现场动态体。时间 s，距离和间隙 m，面积 m²，GCR 和 ROI 为百分数，hz 为控制频率，tf 为单局最大定位误差。matrix_fail 是决策矩阵查询失败，planner_logs 包含执行期日志。aborted、canceled 独立计数，恢复按目标 UUID 取最大后求和。

Ours 两局完成时两层末图均为 2 格与 0 格，过程及末帧通道均为 1.40 m。但另外两局未派发，且共同完成种子上 Ours 全程均慢于 Raw 和 Cluster-KF。不能据此宣称稳定占优。下表仅对完成局作均值±样本标准差，分母含失败。完整分布见 summary.json，配对胜负与相对改善见 paired.json。''']
def table(header, body):
    out.extend(['','|'+'|'.join(header)+'|','|'+'---|'*len(header)])
    out.extend('|'+'|'.join(map(str,line))+'|' for line in body)
def fmt(x):
    return '—' if x is None else f'{x:.4f}'.rstrip('0').rstrip('.') if isinstance(x,float) else str(x)
def dist(a):
    if a:
        return dict(n=len(a),mean=st.mean(a),sd=st.stdev(a),median=st.median(a),minimum=min(a),maximum=max(a))
summary={}
for label,seeds in [('全部',[4301,4302,4303,4304]),('续跑窗口',[4302,4303,4304]),('共同完成',[4302,4303])]:
    out.append('\n## '+label+' '+str(seeds))
    group=summary[label]={}
    for m in methods:
        a=[r for r in rows if r['seed'] in seeds and r['method']==m]
        valid=[r for r in a if r['completed']]
        group[m]=dict(completed=len(valid),slots=len(a),stats={k:dist([r[k] for r in valid if r[k]!=None]) for k in keys})
    def cell(s):
        return f"{s['mean']:.3f}±{s['sd']:.3f}" if s else '—'
    table(['指标']+[f"{m} {v['completed']}/{v['slots']}" for m,v in group.items()],[[k]+[cell(v['stats'][k]) for v in group.values()] for k in keys])
paired={}
for m in methods[:-1]:
    paired[m]={}
    for k in 'map_peak map_end map_gcr global_peak global_end global_gcr map_width global_width map_final_width global_final_width total_time_s total_distance_m explore_time_s explore_distance_m matrix_fail recoveries'.split():
        x,y=[ [next(r[k] for r in rows if r['method']==method and r['seed']==s) for s in (4302,4303)] for method in (m,'ours')]
        sign=1 if 'width' in k else -1
        w=sum(sign*(b-a)>0 for a,b in zip(x,y))
        paired[m][k]=dict(wins=w,win_rate=w/2,ties=sum(a==b for a,b in zip(x,y)),improvement_pct=sign*100*(sum(y)-sum(x))/sum(x) if sum(x) else None)
out.append('\n## 共同完成两对的胜场数与相对均值改善百分比（宽度越大越好，其他越小越好）')
table(['指标']+methods[:-1],[[k]+[str(paired[m][k]['wins'])+'/2 · '+fmt(paired[m][k]['improvement_pct']) for m in paired] for k in paired['raw']])
for i in range(0,len(keys),9):
    cols=['run','seed','method','engineering']+keys[i:i+9]
    out.append('\n## 逐局记录 '+str(i//9+1))
    table(cols,[[fmt(r[k]) for k in cols] for r in rows])
for name,obj in [('summary',summary),('paired',paired)]:
    (base/(name+'.json')).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
doc.write_text('\n'.join(out)+'\n\n'+marker+'\n\n'+history+'\n')
