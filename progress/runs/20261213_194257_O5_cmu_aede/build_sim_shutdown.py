"""Clone four CMU nodes with orderly ROS shutdown for local isolated tests only."""
from pathlib import Path
import difflib
import hashlib
import json
import os
import shlex
import subprocess
import sys

root = Path(__file__).resolve().parent
os.chdir(root)
if root.name != "clean":
    raise SystemExit("Run this archived build script only in a new experiment's clean directory")
ws = Path(os.environ["AEDE_INSTALL"]) / "build_ws"
template = root.parent.parent / 'cmu_loop_OoHoLKUD' / 'sim'
local = root / 'build_ws' / 'install'
nodes = [('vehicle_simulator', 'vehicleSimulator', ['pubScanPointer']),
         ('sensor_scan_generation', 'sensorScanGeneration', ['tfBroadcasterPointer', 'pubLaserCloud', 'pubOdometryPointer']),
         ('terrain_analysis', 'terrainAnalysis', []), ('terrain_analysis_ext', 'terrainAnalysisExt', [])]
def change(text, prev, updated):
    if text.count(prev) != 1:
        raise RuntimeError('CMU source mismatch: ' + prev)
    return text.replace(prev, updated)
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def apply(path, target, old, new):
    target.write_text(new)
    return ''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),str('a/'+path),str('b/'+path)))
header = '''#include <atomic>
#include <csignal>

// Request a stop without invalidating rclcpp while a callback is active.
namespace {
std::atomic<bool> stopping{false};
static_assert(std::atomic<bool>::is_always_lock_free, "signal must not lock");
void request_stop(int) { stopping.store(true, std::memory_order_relaxed); }
}

'''
init = '''  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  {'''
spin = '''  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);
  while (rclcpp::ok() && !stopping.load(std::memory_order_relaxed)) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  executor.remove_node(nh);'''
patch = ''
manifest = {}
steps = []
for pkg, name, pointers in nodes:
    prefix = local / pkg
    exe = prefix / 'lib' / pkg / name
    exe.parent.mkdir(exist_ok=True, parents=True)
    orig = ws / 'install' / pkg
    share = prefix / 'share'
    if not share.is_symlink():
        share.symlink_to(orig / 'share',target_is_directory=True)
    assert share.resolve(strict=True)==(orig/'share').resolve(strict=True)
    input_path = Path('src')/pkg/'src'/(name+'.cpp')
    orig_source = ws / input_path
    target = root/input_path
    target.parent.mkdir(parents=True, exist_ok=True)
    text = orig_source.read_text()
    mod = header + change(text, '  rclcpp::init(argc, argv);', init)
    if name == 'sensorScanGeneration':
        mod = change(mod, '  rclcpp::spin(nh);', spin)
    else:
        mod = change(mod, 'while (status)', 'while (status && !stopping.load(std::memory_order_relaxed))')
    reset = ''.join('  ' + var + '.reset();\n' for var in pointers)
    mod = change(mod, '  return 0;\n}', reset+'  }\n  rclcpp::shutdown();\n  return 0;\n}')
    patch += apply(str(input_path),target,text,mod)
    obj = Path('CMakeFiles')/(name+'.dir')/'src'/(name+'.cpp.o')
    info = ws /'build'/pkg/obj.parent.parent
    args = [item for line in (info/'flags.make').read_text().splitlines() if line.startswith('CXX_') for item in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split((info/'link.txt').read_text())
    assert link[link.index('-o')+1] == name
    obj.parent.mkdir(exist_ok=True, parents=True)
    link[link.index('-o')+1] = str(exe)
    cc = [link[0],*args,'-o',str(obj),'-c',str(target)]
    manifest[name] = {k:sha(f) for k,f in [('upstream',orig_source),('shutdown_source',target),('flags',info/'flags.make'),('link',info/'link.txt'),('original_binary',orig/'lib'/pkg/name)]}
    steps.append((name,exe,cc,link))
Path('shutdown.patch').write_text(patch)
Path('build.commands').write_text('\n'.join(shlex.join(cmd) for entry in steps for cmd in entry[2:])+'\n')
run = (template/'run.sh').read_text()
run = change(run, 'export ROS_LOCALHOST_ONLY=1', '''export AEDE_INSTALL="$base"
for pkg in vehicle_simulator terrain_analysis terrain_analysis_ext sensor_scan_generation; do
    export AMENT_PREFIX_PATH="$base/build_ws/install/$pkg:${AMENT_PREFIX_PATH:-}"
done
export ROS_LOCALHOST_ONLY=1''')
Path('run.sh').write_text(run)
Path('run.sh').chmod(0o755)
Path('isolated.launch.py').write_bytes((template/'isolated.launch.py').read_bytes())
if '--prepare' in sys.argv:
    sys.exit(0)
os.environ['TMPDIR']=str(root)
for name,exe,cc,link in steps:
    print('compile',name,flush=True)
    subprocess.run(cc,check=True)
    subprocess.run(link,check=True)
    manifest[name]['binary'] = sha(exe)
    print('built',name,manifest[name]['binary'],flush=True)
Path('manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
