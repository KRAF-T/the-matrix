"""Live Hawkeye record/replay benchmark; requires the camera fidelity branch.

Run from a combined checkout on macOS: python3 validation/benchmark_recording_live_16mp.py --session /tmp/new-session
Use --direct to retain the acquired JPEGs and compare bytes at replay (higher memory use).
"""
import sys
import argparse, contextlib, ctypes, hashlib, io, json, os, resource, socket, subprocess, threading, time
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource
from sensor_foundations.recording import ReplaySensorSource, inspect_session, validate_session
from sensor_foundations.contracts import CameraFrame
from sensor_session import record
p=argparse.ArgumentParser(); p.add_argument('--seconds',type=float,default=20); p.add_argument('--session',type=Path,required=True); p.add_argument('--direct',action='store_true'); args=p.parse_args()
def port():
 s=socket.socket(); s.bind(('127.0.0.1',0)); n=s.getsockname()[1]; s.close(); return n
stream,control=port(),port()
config=json.loads((root/'sensor_config.json').read_text()); sim=config['simulation']
for name in sim['cameras']: sim['cameras'][name]={'enabled':name=='central','profile':'hawkeye_reference'}
sim['lidar']['overrides']['latency_s']=0.2
sim['dynamics_overrides']={'encoder':{'latency_s':0.2},'imu':{'latency_s':0.2}}
session=args.session.resolve()
if session.exists(): raise RuntimeError('output session exists')
config_path=session.with_name(session.name + '-config.json')
with config_path.open('x') as output: output.write(json.dumps(config))
log=open(str(session.with_name(session.name + '-godot.log')),'w')
godot=subprocess.Popen(['godot','--path',str(root),'--','--sensor-foundations','--clean',f'--sensor-config={config_path}',f'--stream-port={stream}',f'--bridge-port={control}'],stdout=log,stderr=subprocess.STDOUT)
peaks={'godot':0,'recorder':0}; stop=threading.Event()
def sample():
 while not stop.wait(.1):
  for key,pid in [('godot',godot.pid),('recorder',os.getpid())]:
   p=subprocess.run(['ps','-o','rss=','-p',str(pid)],capture_output=True,text=True)
   if p.stdout.strip().isdigit(): peaks[key]=max(peaks[key],int(p.stdout.strip()))
threading.Thread(target=sample,daemon=True).start()
hashes={}; original=SimulationSensorSource._decode_frame
def observed(self,frame):
 for value in original(self,frame):
  if isinstance(value,CameraFrame): hashes[(value.metadata.sensor_id,value.metadata.sequence)]=value.image if args.direct else hashlib.sha256(value.image).hexdigest()
  yield value
SimulationSensorSource._decode_frame=observed
try:
 deadline=time.monotonic()+40
 while True:
  try:
   conn=SimulationConnection(port=control,timeout=.2); conn.close(); break
  except OSError:
   if godot.poll() is not None or time.monotonic()>deadline: raise RuntimeError('Godot startup failed; see log')
   time.sleep(.1)
 namespace=argparse.Namespace(config=str(config_path),host='127.0.0.1',command_port=control,camera_port=stream,session=str(session),seconds=args.seconds,drain_timeout=15,forward=None,ground_truth=False)
 class Usage(ctypes.Structure):
  _fields_=[("uuid",ctypes.c_ubyte*16),("values",ctypes.c_uint64*18)]
 def disk_io():
  u=Usage()
  if ctypes.CDLL("/usr/lib/libproc.dylib").proc_pid_rusage(os.getpid(),2,ctypes.byref(u)) != 0: raise OSError("proc_pid_rusage failed")
  return u.values[16],u.values[17]
 io_before=disk_io()
 begin=time.monotonic()
 with contextlib.redirect_stdout(io.StringIO()): code=record(namespace)
 elapsed=time.monotonic()-begin
 io_after=disk_io()
 record_peak=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
finally:
 godot.terminate()
 try: godot.wait(timeout=10)
 except subprocess.TimeoutExpired: godot.kill(); godot.wait()
 log.close()
 stop.set()
size=(session/'session.sqlite3').stat().st_size
info=inspect_session(session); start=time.monotonic(); replayed={}; total=0
for sample in ReplaySensorSource(session).measurements():
 total+=1
 if isinstance(sample,CameraFrame): replayed[(sample.metadata.sensor_id,sample.metadata.sequence)]=sample.image if args.direct else hashlib.sha256(sample.image).hexdigest()
replay_s=time.monotonic()-start
errors=validate_session(session)
print(json.dumps({'record_exit':code,'status':info['status'],'wall_record_s':elapsed,'simulation_s':info.get('completion_barrier',{}).get('time_s'),'sqlite_bytes':size,'logical_write_mib_s':size/elapsed/1048576,'measurements':total,'camera_frames_observed':len(hashes),'camera_frames_replayed':len(replayed),'jpeg_comparison': 'bytes' if args.direct else 'sha256', 'jpeg_match':hashes==replayed and bool(hashes),'replay_s':replay_s,'logical_replay_mib_s':size/replay_s/1048576,'sampled_peak_rss_kib_recording':peaks,'recorder_peak_rss_bytes':record_peak,'process_disk_read_bytes':io_after[0]-io_before[0],'process_disk_write_bytes':io_after[1]-io_before[1],'process_disk_write_mib_s':(io_after[1]-io_before[1])/elapsed/1048576,'validation_errors':errors,'accounting':info.get('loss_accounting')},indent=2))
if code or errors or not hashes or hashes != replayed:
 sys.exit(1)
