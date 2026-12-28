import csv,os,time,ctypes,threading
from pathlib import Path
o=Path(__file__).resolve().parent
cpu=Path('/sys/devices/system/cpu')
pkg=cpu/'cpu0/thermal_throttle'
probe=ctypes.CDLL(str(o/'probe.so')).us
probe.restype=ctypes.c_double
def read(f):
 try: return int(f.read_text())
 except (OSError,ValueError):return -1
def watch(stop):
 zones=[p.parent for p in Path('/sys/class/hwmon').glob('hwmon*/name') if p.read_text().strip()=='coretemp']
 mon=o/'monitor.csv'
 with mon.open('a',buffering=1) as log:
  w=csv.writer(log)
  if not log.tell():w.writerow(['wall','slot','cpu','preKHz','postKHz','chainUS','package_mC','throttle','throttleMS','load1'])
  it=0
  while not stop.is_set():
   c=it%16
   os.sched_setaffinity(0,{c})
   freq=cpu/f'cpu{c}/cpufreq/scaling_cur_freq'
   pre=read(freq)
   cost=min(probe() for _ in range(3))
   w.writerow([time.time(),(c%8)//2,c,pre,read(freq),round(cost,3),read(zones[0]/'temp1_input') if zones else -1,read(pkg/'package_throttle_count'),read(pkg/'package_throttle_total_time_ms'),os.getloadavg()[0]])
   it+=1
   stop.wait(.25)
def begin():
 stop=threading.Event()
 threading.Thread(target=watch,args=(stop,),daemon=True).start()
 return stop
