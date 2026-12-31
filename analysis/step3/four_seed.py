from pathlib import Path
import json,statistics as st,csv,zipfile,hashlib
D=Path('runs/step3_multiseed/batch3a_r3')
def load(p):return json.loads(p.read_text())
def save(name,obj): (D/name).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
assert load(D/'batch_status.json')['state']=='COMPLETE'
old=load(D.parent/'batch3a/checkpoint_trials.json')
new=load(D/'checkpoint_trials.json')
assert [r['run'] for r in new]==list(range(431201,431205))
with zipfile.ZipFile(D/'first_pair/batch3a_r3.zip') as z:
 for line in (D/'first_pair/SHA256SUMS').read_text().splitlines():
  sha,name=line.split('  ',1)
  assert hashlib.sha256(z.read(name)).hexdigest()==sha
  if name.startswith(('431201/','431204/')):assert hashlib.sha256((D/name).read_bytes()).hexdigest()==sha
for r in new:
 r['method']='ours_A'
 folder=D/str(r['run'])
 assert all((folder/f).stat().st_size>0 for f in ('map_series.json','global_series.json','filter.json','layers.json'))
 p=folder/'episode'
 g=load(p/'graph.json')
 for topic,yes,no in [('/scan',{'local_costmap','collision_monitor'},{'slam_toolbox','global_costmap'}),('/scan_static',{'slam_toolbox','global_costmap'},{'local_costmap','collision_monitor'})]:
  assert yes<=set(g[topic]['sub']) and not no.intersection(g[topic]['sub'])
 assert load(p/'global_costmap_params.json')['actual']['obstacle_layer.scan.topic']=='/scan_static'
assert new[::3]==[dict(r,method='ours_A') for r in load(D/'first_pair/checkpoint_trials.json')]
main=[r for r in old if r['method']!='ours']+new
legacy=[r for r in old if r['method']=='ours']
methods=['raw','static_global','denoise','cluster_kf','ours_A']
groups={m:sorted([r for r in main if r['method']==m],key=lambda r:r['seed']) for m in methods}
assert all([r['seed'] for r in g]==[4301,4302,4303,4304] for g in groups.values())
with (D/'trials.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=main[0]);w.writeheader();w.writerows(sorted(main,key=lambda r:r['seed']))
save('legacy_ours.json',legacy)
keys=[k for k in main[0] if k not in ('scene','run','method','seed','engineering')]
def stats(a):
 return None if None in a else dict(mean=st.mean(a),sd=st.stdev(a),median=st.median(a),min=min(a),max=max(a))
summary={m:{k:stats([r[k] for r in g]) for k in keys} for m,g in groups.items()}
save('summary_4seed.json',summary)
paired={}
for m in methods[:-1]:
 paired[m]={}
 for k in keys:
  if not summary[m][k] or k in ('queries','filter_total_frames','filter_masked_beams','filter_bootstrap_tf_fallback_frames'):continue
  direction=1 if 'width' in k or k in ('completed','endpoint','first_return','roi','heartbeat','gap') else -1
  def score(r):
   if k in ('hz','filter_hz'):return abs(r[k]-(12.5 if k=='hz' else 20))
   return r[k]
  a,b=([score(r) for r in groups[i]] for i in (m,'ours_A'))
  d=[direction*(y-x) for x,y in zip(a,b)]
  wins=sum(v>1e-9 for v in d)
  paired[m][k]=dict(delta=d,win_rate=wins/4,wins=wins,ties=sum(abs(v)<=1e-9 for v in d),improvement_pct=100*sum(d)/sum(a) if sum(a) else None)
save('paired_4seed.json',paired)
out=['## Step 3A-R3 四种子补齐 · Bookstore S0','',
'本次仅新增 431202、431203。四种子均完成并首次返航，431203 ROI 99.9595%，其余 100%。旧 Ours 2/4 单列，431105、431020 仍为零派发失败。主表从原批提取四个对照各四局，方案 A 仅取 431201–431204。首对归档保存在 first_pair/，外围指纹仅计划及编号校验变化，原两局数据及指标逐项核验一致。','',
'4302、4303 末图未退化，两层最小和末图通道宽度均为 1.40 m。4303 峰值与全程耗时上升，出现一次恢复。4301、4304 过程仍收窄，4301 末图仅 0.85 m。四种子不足以证明稳定泛化。','']
def line(a):return '|'+'|'.join(map(str,a))+'|'
def tab(title,heads,body):
 out.extend([title,'',line(['指标']+heads),line(['---']*(len(heads)+1)),*body,''])
def fmt(v):return '—' if v is None else f'{v:.4f}'.rstrip('0').rstrip('.')
direct=[legacy[1],new[1],legacy[2],new[2]]
tab('### 同种子直比（s、m、GCR %）',[r['run'] for r in direct],[line([k]+[fmt(r[k]) for r in direct]) for k in keys])
def cell(v):return '—' if v is None else fmt(v['mean'])+'±'+fmt(v['sd'])
tab('### 主表（均值±样本标准差）',methods,[line([k]+[cell(summary[m][k]) for m in methods]) for k in keys])
out.append('配对改善百分比按对照均值归一化。宽度、完成率、首次返航率、ROI、心跳和间隙越大越好，频率按偏离额定值的绝对量，其余取越小越好。取消次数仅描述，不能等同导航失败。零分母不算百分比。严格胜率分母为 4，平局不计胜。')
def pair(v):
 if not v:return '—'
 return fmt(v['improvement_pct'])+' / '+str(v['wins'])+' / '+str(v['ties'])
tab('### 改善百分比 / 胜场 / 平局',methods[:-1],[line([k]+[pair(paired[m].get(k)) for m in methods[:-1]]) for k in keys if k in paired['cluster_kf']])
(D/'R3_4seed.md').write_text('\n'.join(out)+'\n')
