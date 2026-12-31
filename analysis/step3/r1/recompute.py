from pathlib import Path
import sys
root=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(root/'step2b/scripts'))
import batch
folder=root/'runs/step3_multiseed/batch3a/431105'
out=folder.parent/'review'/folder.name
r=batch.request('3A',batch.plan('3A')[4],1)
assert folder.name==str(r['run_id'])
out.mkdir(parents=True,exist_ok=False)
batch.accept(folder,r,out)
