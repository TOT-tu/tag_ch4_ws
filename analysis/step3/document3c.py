import json,statistics as st
from pathlib import Path
import sys
b=Path(sys.argv[1]).resolve()
if b.parent != Path(".tmp").resolve() or not b.name.startswith("3c-"):
 raise ValueError("Expected audit3c output directory")
D=json.loads((b/'audit.json').read_text())
p=[]
def line(s):p.append(s)
def table(h):
 line('\n|'+h+'|');line('|'+'---|'*(h.count('|')+1))
def row(*args):line('|'+'|'.join(map(str,args))+'|')
line("""# Step 3C 纯静态回归

12/12 工程回执、科研终点和首次返航通过，冷启动恢复 0，无重跑。方案 A 接线原已覆盖 3C。批内 offline.py 仅将容器网络改为 none、根文件系统只读、临时目录使用 tmpfs，Gazebo 使用回环通信，禁止拉取。首次通信预检 gz topic 不支持 -r，改用单消息收发后通过。每局 graph.json 与参数回读验证 Raw 四路原始激光，Ours 的 SLAM 和 Global 使用静态激光，局部地图及 collision_monitor 沿用原始激光。无 QoS 不兼容告警。

方案 B 使用原版机器人，世界真值几何间隙复核，非接触传感器实测。逐样本检查 URDF 底盘、轮、脚轮等矩形包络。Bookstore 使用碰撞网格高度 0.005–0.315 m 切片投影，边采样 ≤5 mm，Corridor 使用 5 cm 占据格中心距减半格对角线。世界真值 49.97–53.20 Hz，最大间隔 30 ms。未发现穿越障碍边界或相交，不能排除采样间瞬时接触。

## 逐局结果

时间为仿真秒，距离及误差为米。矩阵失败与 NavigateToPose 中止/取消/恢复分别统计。""")
table('编号|种子|方法|ROI %|探索 s/m|全程 s/m|间隙|最大 TF|MPPI Hz|矩阵失败|中/取/恢')
for a in D:
 row(a['run'],a['seed'],a['method'],f"{a['roi']:.4f}",*[f"{a[k+'_time_s']:.2f}/{a[k+'_distance_m']:.2f}" for k in ('explore','total')],*[f'{a[k]:.4f}' for k in ('clearance','tf','hz')],a['matrix_fail'],f"{a['aborted']}/{a['canceled']}/{a['recoveries']}")
line("""
静态误掩码按全部帧 × 720 束位计，含无效束位。初始化/后/核心三类回退均为帧数。原始扫描经 TF 插值投影，5 m 内至少 10 帧命中且末图已知的格子，若距末图占据格超过 15 cm 则记缺失。未覆盖未知、稀疏区域及细小缺口。零行人无扫掠分母，动态 GCR 不适用。另查 SLAM/Global 末图占据中心偏离对齐参考占据中心超过 15 cm 的格数，12 局均为 0，仅作离群残影筛查。

截面以 1.40 m 书架通道、0.70 m 栅格窄门（物理 0.74 m）为参考，统计完整已知截面最长连续非致命宽度。""")
paired={}
keys='explore_time_s total_time_s explore_distance_m total_distance_m tf hz'.split()
for sc in ['bookstore','corridor']:
 line('\n## '+sc)
 g=[a for a in D if a['scene']==sc]
 table('编号|帧|误掩码|占比 %|初/后/核心|缺失/重复命中|保留 %|SLAM 最小/末|Global 最小/末')
 for a in g:
  row(a['run'],a['filter_total_frames'] or '—',a['filter_masked_beams'] or '—',round(a['mask_pct'],5) if 'mask_pct' in a else '—','/'.join(str(a['filter_'+k+'_fallback_frames']) for k in ['bootstrap_tf','post_bootstrap_tf','core']) if a['method']=='ours' else '—',f"{a['lost']}/{a['samples']}",a['retain'],*[f"{a[k+'_min']:.2f}/{a[k+'_end']:.2f}" for k in ['map','global']])
 table('均值|探索 s|全程 s|探索 m|全程 m|最大 TF m|Hz')
 paired[sc]={}
 for m in ['raw','ours']:
  v=[st.mean(a[k] for a in g if a['method']==m) for k in keys]
  paired[sc][m]=dict(zip(keys,v));row(m,*[round(i,4) for i in v])
 for k in keys:paired[sc][k]=[y[k]-x[k] for x,y in zip(g[::2],g[1::2])]
 row('Ours−Raw',*[round(st.mean(paired[sc][k]),4) for k in keys])
line("""
## 异常及解释

- 433003 ROI 99.98735%，未满 100%。433005 过程中短暂少一格。Corridor 4301、4303 两方法末图均少一格，4302 均恢复到 0.70 m。
- 433002、433006、433010 全程慢于配对 Raw。433002 有 14 次取消，433006 第 8 目标反馈跨度约 15.8 s，返航也多走约 3.48 m。433010 第 6 目标反馈跨度 39.5 s，触发 NO_PROGRESS_MEMORY (13.155111, 2.048811)，两次短暂 approach 后恢复。433009 有一次 Nav2 恢复。路线与目标序列存在差异，无法据此把耗时差单独归因于滤波计算。
- 433012 请求 TF 107.55 s 时最新仅到 107.52 s，初始化后回退一次。433001、433005、433010 关机日志含 slam_toolbox -6。存在 FollowPath halt 取结果告警及关机子进程 -2、255，清理回执通过，导航目标无反馈缺失。原通用配对输出遇 NumPy 整数序列化异常，改从 audit.json 按场景及种子配对，paired.json 差值顺序为 4301–4303。
- 结构保留与完成率通过。严格零误掩码、零初始化后回退、逐种子效率无退化未全部满足，三种子不足以判定稳定增益。

证据位于 runs/step3_multiseed/batch3c/，归档为同级 batch3c.zip。详见 trials.csv、audit.json、paired.json、SHA256SUMS。""")
(b/'paired.json').write_text(json.dumps(paired,indent=2))
(b/'STEP_3C.md').write_text('\n'.join(p)+'\n')
print(sum(a['samples'] for a in D))
for i in [0,6]:
 z=D[i+1:i+6:2];t=sum(a['filter_total_frames'] for a in z);m=sum(a['filter_masked_beams'] for a in z);print(t,m,100*m/t/720)
