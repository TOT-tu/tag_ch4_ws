from motion import Rail
import json
from pathlib import Path
for spec in json.loads(Path('scenes/routes.json').read_text())['bookstore']['bodies'].values():
 for mode in [True,False]:
  rail=Rail(spec,mode)
  events=[]
  def emit(reason,t,*rest):events.append((reason,t))
  def move(t,pose,robot):return rail.step(t,pose,robot,emit)
  p=list(spec['start'])
  robot=p.copy()
  robot[rail.axis]+=.8
  p[rail.axis]+=.2
  assert move(0,p,robot)==0 and move(2.49,p,robot)==0
  assert move(2.5,p,robot)==0 and abs(move(2.75,p,robot)+.3)<1e-8
  assert move(3,p,robot)==-.6
  rail=Rail(spec,mode)
  p=list(spec['start'])
  for i in range(3200):
   v=move(i*.02,p,[12,12])
   p[rail.axis]=min(rail.hi,max(rail.lo,p[rail.axis]+v*.02))
  assert sum(k=='ENDPOINT' for k,t in events)>=4
  pauses=[t for k,t in events if k=='DWELL']
  assert bool(pauses)==mode
  for a,b in zip(pauses,[t for k,t in events if k=='RESUME']):assert 3.999<=b-a<=4.021
  print(rail.axis,mode,events[:8])
