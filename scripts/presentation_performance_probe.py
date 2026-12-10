import json,os,subprocess,time,sys
import rospy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
rospy.init_node('presentation_performance_probe',anonymous=True)
status={}
def update(msg):
 status.update(json.loads(msg.data))
sub=rospy.Subscriber('/presentation/state',String,update,queue_size=1)
clock=[]
def stamp(msg):
 clock[:] = [msg.clock.to_sec()]
clock_sub=rospy.Subscriber('/clock',Clock,stamp,queue_size=1)
rospy.wait_for_service('/presentation/play',timeout=85)
deadline=time.monotonic()+10
while not clock and time.monotonic()<deadline:
 time.sleep(.05)
assert clock
def snapshot():
 result={}
 for pid in os.listdir('/proc'):
  if not pid.isdigit(): continue
  try:
   with open('/proc/'+pid+'/stat') as f: line=f.read()
   a,b=line.rsplit(')',1); name=a.split('(',1)[1]; values=b.split()
   if name in ('gzserver','gzclient','rviz'):
    result[pid]=(name,int(values[11])+int(values[12]),int(values[21])*os.sysconf('SC_PAGE_SIZE')/1048576)
  except (OSError,ValueError,IndexError): pass
 return result
start=time.monotonic(); sim=clock[0]; before=snapshot()
if len(sys.argv)>1 and sys.argv[1]=='record':
 rec=subprocess.Popen(['gst-launch-1.0','-qe','ximagesrc','use-damage=false','num-buffers=80','!','video/x-raw,framerate=10/1','!','videoscale','!','videoconvert','!','video/x-raw,format=I420,width=960,height=540','!','vp8enc','deadline=1','cpu-used=8','threads=2','!','webmmux','!','fakesink'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
else: rec=None
time.sleep(8)
end=time.monotonic(); end_sim=clock[0]; after=snapshot()
if rec:
 try: rec.wait(timeout=2)
 except subprocess.TimeoutExpired: rec.terminate();rec.wait()
total={}
for pid,(name,ticks,rss) in after.items():
 if pid in before:
  p=total.setdefault(name,{'cpu_pct_one_core':0.,'rss_mib':0.})
  p['cpu_pct_one_core']+=(ticks-before[pid][1])/os.sysconf('SC_CLK_TCK')/(end-start)*100
  p['rss_mib']+=rss
print(json.dumps(dict(clock_source='/clock',wall_s=end-start,sim_s=end_sim-sim,rtf=(end_sim-sim)/(end-start),processes=total,capture_exit=rec.returncode if rec else None)),flush=True)
