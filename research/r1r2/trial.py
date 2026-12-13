import sys,os,subprocess
from pathlib import Path
x=Path(__file__).resolve().parent
w=x.parent/'cmu_shift_p1'
assert sys.argv[2]=='full' and 15<=float(sys.argv[3])<=360
os.environ.update(AEDE_LIGHT='1',AEDE_SHORT='1',AEDE_CHECK_ONLY='1')
subprocess.run(['bash',str(x/'nav/run.sh'),'diagnostic','tunnel',str(x/'config')],check=True)
os.environ.pop('AEDE_CHECK_ONLY')
test='import rclpy,time; rclpy.init();n=rclpy.create_node("aede_r1_check");time.sleep(1.5);print(n.get_node_names());assert n.get_node_names()==["aede_r1_check"];n.destroy_node();rclpy.shutdown()'
subprocess.run([str(w/'py'),'-c',test],check=True,env=dict(os.environ,OUT=str(x/'config')))
orig=(w/'run.py').read_text()
orig=orig.replace("out=base/name;out.mkdir()","out=x/name;out.mkdir();(out/'snap').mkdir()")
orig=orig.replace('env=os.environ.copy()',"""env=dict(os.environ,AEDE_R1_LOG=str(out/'snap'))""")
orig=orig.replace("start('planner','bash',str(old/'nav/run.sh')","start('planner','bash',str(x/'nav/run.sh')")
orig=orig.replace("scene,angle,mode='tunnel'","scene,angle,mode=os.environ.get('R1_SCENE','tunnel')")
orig=orig.replace('    if (out/\'finish\').exists():raise SystemExit','    if (out/"finish").exists():raise SystemExit')
__file__=str(w/'run.py')
exec(compile(orig,__file__,'exec'))
