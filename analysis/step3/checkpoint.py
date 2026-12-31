from report import *
from static_review import section
data=[]
for row in plan:
    f=base/str(row[0])
    held=base/'diagnostic'/f.name
    v=trial(row,held if held.exists() else None)
    f=base/str(v['run'])
    valid=v['total_time_s'] is not None
    v['engineering']='HOLD' if held.exists() else 'accepted'
    v['completed']=int(valid)
    for k in ['map','global']:
        v[k+'_final_width']=None
    if valid:
        end=section(f,'bookstore')
        for k in ['map','global']:
            v[k+'_final_width']=end[k]['width_m'] if min(end[k]['values'])>=0 else None
    data.append(v)
save('checkpoint_trials.json',data)
with (base/'trials.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=data[0].keys());w.writeheader();w.writerows(data)
