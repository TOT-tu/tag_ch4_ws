from pathlib import Path
import zipfile,hashlib,tempfile,sys
base=Path('runs/step3_multiseed')/('batch'+sys.argv[1].lower())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=[p for p in sorted(base.rglob('*')) if p.is_file()]
sums=base/'SHA256SUMS'
with sums.open('x') as f:
 for p in files:print(sha(p),'',p.relative_to(base),file=f)
target=base/(base.name+'.zip')
with zipfile.ZipFile(target,'x',zipfile.ZIP_DEFLATED,compresslevel=3) as z:
 for p in files+[sums]:z.write(p,p.relative_to(base))
with tempfile.TemporaryDirectory(dir='.tmp') as d,zipfile.ZipFile(target) as z:
 z.extractall(d)
 for p in files+[sums]:
  assert sha(p)==sha(Path(d)/p.relative_to(base))
 print(len(files),len(z.namelist()),sha(sums),sha(target),target.stat().st_size)
