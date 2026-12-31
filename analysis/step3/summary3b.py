"""Run from repository root: python3 -B analysis/step3/summary3b.py 3B."""
from report import *
from static_review import section
assert batch=='3B' and read(base/'batch_status.json')['state']=='COMPLETE'
output=Path(tempfile.mkdtemp(prefix="3b-",dir=root/".tmp"))
print(output)
def save(name,data):
 (output/name).write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False))
data=[]
for row in plan:
 r=trial(row)
 f=base/str(r['run'])
 r['slot']=row[0]
 for n in range(row[0],r['run'],100):
  cold=read(base/str(n)/'cold.json')
  assert cold['starts']==0 and cold['state']=='COLD' and (base/str(n)/'removed.json').exists()
 assert r['run']-row[0]<=300
 r['completed']=int(r['endpoint'] and r['first_return'])
 end=section(f,'corridor')
 assert abs(end['reference_m']-.7)<1e-6
 for layer in ('map','global'):
  r[layer+'_final_width']=float(end[layer]['width_m']) if min(end[layer]['values'])>=0 else None
  peak=read(f/'layers.json')[layer]['peak']
  r[layer+'_peak_gcr']=100*peak['ratio'] if peak['ratio']!=None else None
 if r['method'] in ('ours','cluster_kf'):
  assert read(f/'filter.json')['total_frames']==r['filter_total_frames']
  g=read(f/'episode/graph.json')
  assert ('global_costmap' in g['/scan_static']['sub'])==(r['method']=='ours')
 data.append(r)
 print(r['run'],*[round(r[k],3) if r[k]!=None else '-' for k in 'roi completed map_peak map_end global_peak global_end map_width map_final_width global_width global_final_width explore_time_s explore_distance_m total_time_s matrix_fail aborted canceled recoveries contacts gap filter_post_bootstrap_tf_fallback_frames filter_core_fallback_frames'.split()])
save('trials.json',data)
with (output/'trials.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=data[0]);w.writeheader();w.writerows(data)
data=read(output/'trials.json')
methods=['raw','static_global','denoise','cluster_kf','ours']
groups={m:[r for r in data if r['method']==m] for m in methods}
assert all([q['seed'] for q in g]==[4301,4302,4303,4304] for g in groups.values())
assert [q['run'] for q in data if not q['completed']]==[432106]
warn=Counter()
for r in data:
 f=base/str(r['run'])
 warn.update((v['node'],v['code']) for v in read(f/'receipt.json')['warning'])
 for n in range(r['slot'],r['run']+1,100):
  p=base/str(n)
  a=list(rows(p/'episode/timeline.jsonl'))
  assert sum(v['kind']=='START_ATTEMPT' for v in a)==int(n==r['run'])
  reaps=[v for v in a if v['kind']=='REAP']
  assert reaps and all(v['empty'] for v in reaps)
  assert (p/'removed.json').exists()
keys=[k for k in data[0] if k not in ('run','scene','method','seed','slot')]
def values(r,k):
 if k=='hz':return abs(r[k]-12.5)
 if k=='filter_hz':return abs(r[k]-20)
 return r[k]
summary={m:{k:stats([r[k] for r in g if r[k]!=None]) for k in keys} for m,g in groups.items()}
paired={}
for m in methods[:-1]:
 paired[m]={}
 for k in keys:
  if k in ['queries','filter_total_frames','filter_masked_beams','filter_bootstrap_tf_fallback_frames']:continue
  pairs=[(a['seed'],values(a,k),values(b,k)) for a,b in zip(groups[m],groups['ours']) if None not in (a[k],b[k])]
  if not pairs:continue
  sign=1 if 'width' in k or k in ('completed','endpoint','first_return','roi','heartbeat','gap') else -1
  diff=[sign*(y-x) for _,x,y in pairs]
  wins=sum(t>1e-9 for t in diff)
  denom=sum(x for _,x,y in pairs)
  paired[m][k]=dict(seeds=[s for s,x,y in pairs],delta=diff,wins=wins,ties=sum(abs(t)<=1e-9 for t in diff),n=len(diff),win_rate=wins/len(diff),improvement_pct=100*sum(diff)/denom if denom else None)
save('summary_4seed.json',summary);save('paired_4seed.json',paired)
def fmt(x):
 if x==None:return '—'
 return f'{x:.4f}'.rstrip('0').rstrip('.') if isinstance(x,float) else str(x)
def row(a):return '|'+'|'.join(map(str,a))+'|'
out=['# Step 3B · Corridor C0 动态四种子','',
'20 个正式槽位，19 局科研成功。432005、432006、432015 因 MULTIPLE_RPC_FAILURES 在 Start 前清理并分别换号 432105、432106、432115。所有接受样本仅 Start 一次。432106 Raw 达到 ROI 100% 且配准通过，WALL_TIMEOUT 时无探索结束事件、无返航。时间序列末累计 29.16 m 仅供诊断。阶段指标和 MPPI 频率按可得数据统计，Raw 阶段耗时和里程 n=3。失败局保留在成功率、地图、安全及事件统计中，末图为最后有效观测，超时暴露时长更长。','',
'方案 A 四局探索及首次返航均通过，两层峰值均逐种子低于所有对照。门洞物理宽 0.74 m，栅格参考 0.70 m。过程最小值取动态体离开且断面全部已知的帧。末图按最后收到的栅格计算，可能包含真实动态占用；零残影不保证门宽完全恢复。方案 A 末图 SLAM 仅一局达到 0.70 m，不能宣称完全消除收窄。Cluster-KF 两局各一次启动后 TF 回退。关机告警计数 '+str(dict(warn))+'。','',
'单位为 s、m、m²、Hz，GCR 与 ROI 按百分数。peak_gcr 取残影格数峰值帧占比。tf 为单局最大定位误差，gap 为单局最小几何间隙。matrix_fail 单独统计矩阵查询失败。取消包括抢占，恢复按导航 UUID 最大值求和。']
def table(title,head,body):out.extend(['','## '+title,'',row(head),row(['---']*len(head)),*body])
def cell(v):return fmt(v['mean'])+'±'+fmt(v['sd']) if v else '—'
table('四种子均值±样本标准差',['指标']+methods,[row([k]+[cell(summary[m][k]) for m in methods]) for k in keys])
out.extend(['','配对改善率按共同可用种子均值相对对照计算，正为改善，宽度、成功、覆盖、心跳及间隙取大，频率按绝对偏离，其他取小。零分母不算百分比，严格胜场不含平局。'])
def pair(v):return (fmt(v['improvement_pct'])+f" · {v['wins']}/{v['n']}") if v else '—'
table('方案 A 改善百分比 · 严格胜场',['指标']+methods[:-1],[row([k]+[pair(paired[m].get(k)) for m in paired]) for k in keys if k in paired['cluster_kf']])
for i in range(0,len(keys),9):
 cols=['run','seed','method']+keys[i:i+9]
 table('逐局数据 '+str(i//9+1),cols,[row([fmt(r[k]) for k in cols]) for r in data])
text='\n'.join(out)+'\n'
(output/'STEP_3B.md').write_text(text)
