from pathlib import Path
import subprocess as sp,os,sys,shlex,hashlib,json,shutil
nav=Path(__file__).resolve().parent
t=nav.parents[2];old=t/'build/cmu_loop_OoHoLKUD/nav'
diag=nav/'diag'
(diag/'ht_cost').mkdir(exist_ok=True,parents=True)
meta=json.load(open(old/'provenance.json'))
for name in ('planning_env/planning_env','viewpoint_manager/viewpoint_manager'):
 f='src/tare_planner/include/'+name+'.h'
 v=sp.check_output(['git','show','HEAD:'+f],cwd=t)
 assert hashlib.sha256(v).hexdigest()==meta['compiled_inputs'][f]
 dest=diag/(name+'.h');dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(v)
h=(old/'diag/ht_cost/xytheta_integration.h').read_text()
tag='    metrics_ = result.m3_graph.metrics();'
assert h.count(tag)==1
(diag/'ht_cost/xytheta_integration.h').write_text(h.replace(tag,tag+'\n'+(nav/'dump.inc').read_text()))
shutil.copy(old/'diag/local_coverage_planner.cpp',diag)
for f in ('run.sh','tunnel.yaml','forest.yaml','indoor.yaml'):shutil.copy(old/f,nav)
s=(old/'diagnose.py').read_text()
build=t/'build/tare_planner'
os.environ.update(TMPDIR=str(diag),OPENBLAS_NUM_THREADS='1')
s=s[s.index("cfg=build/"):]
s=s.replace("sp.run(args,check=True,cwd=build)\nprint('DONE')","sp.run(args,check=True,cwd=build)\nprint('DONE')")
s=s.replace("name='liblocal_coverage_planner.a'","name='liblocal_coverage_planner.a'\nif (diag/name).exists():(diag/name).unlink()")
s=s.replace("'-MD',","'-O1','-MD',")
exec(s)
