from pathlib import Path
import os,subprocess,sys
for scene in sys.argv[1:]:
 for f in sorted(Path(scene+'/snap').glob('*.txt'),key=lambda x:int(x.stem)):
  if '\nK ' not in f.read_text():continue
  o=Path(scene)/('study'+os.getenv('R1_EXP','8000'))
  o.mkdir(exist_ok=True)
  d=o/f.name
  if not d.exists():d.write_text(subprocess.check_output(['./probe',str(f),str(f.with_suffix('.bin'))],text=True))
  u=d.read_text().splitlines()
  print(scene,f.stem,u[0],next(x for x in u if x.startswith('ALL')),[(r.split()[1:9]) for r in u if r.startswith('V ')],flush=True)
