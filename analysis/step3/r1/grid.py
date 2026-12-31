from pathlib import Path
import numpy as np,json,base64,zlib,re
from scipy.ndimage import label
base=Path('runs/step3_multiseed/batch3a')
def read(p):return json.loads(p.read_bytes())
def lines(p):
 with p.open() as f:
  for l in f:yield json.loads(l)
def unpack(row):
 t,_,w,h,r,o,s=row
 return np.frombuffer(zlib.decompress(base64.b64decode(s)),dtype='i1').reshape(h,w)
def run(k,i):
 e=base/str(k)/'episode'
 d=read(e/f'decision_{i}.json')['candidate_pool_pre_truncation']
 goals=[(v['goal_point']['x'],v['goal_point']['y'],v['frontier_size']) for v in d['valid_candidates']]
 msg=(e/'explorer.log').read_text()
 n=int(re.search(fr'phase=request session=\S+ decision={i} ns=(\d+)',msg)[1])
 a=list(lines(e/'nav_diagnostic/observer_clock_anchors.jsonl'))
 x=[v['receive_monotonic_ns'] for v in a];y=[v['latest_clock_ns']/1e9 for v in a]
 t=np.interp(n,x,y)
 print(k,i,n,t,y[np.searchsorted(x,n)-1:np.searchsorted(x,n)+1],goals)
 for name in ['map','global']:
  frames=[]
  for row in lines(e/(name+'.jsonl')):
   frames.append(row)
   if row[0]>1e9*(t+.8):break
  row=min(frames,key=lambda v:abs(v[0]/1e9-t))
  g=unpack(row)
  pos=np.floor((np.array([(0,0),*(v[:2] for v in goals)])-row[5][:2])/row[4]).astype(int)
  print(name,row[0],len(set(v[-1] for v in frames)),[(p.tolist(),g[p[1],p[0]]) for p in pos],row[5][:2])
  for ok in [(g>=0)&(g<99),g<99,g<100]:
   lab,_=label(ok)
   print(lab[pos[:,1],pos[:,0]],end=' ')
  print()
  if k==431105 and i==1 and name=='global':
   for j in range(53,14,-2):print(j,''.join('?' if a<0 else '#' if a==100 else 'X' if a==99 else '+' if a else '.' for a in g[j,:98]))
if __name__=='__main__':
 for k in [431002,431004,431105]:run(k,1)
 run(431105,2)
