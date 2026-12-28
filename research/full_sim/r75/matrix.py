from launch import *
from watch import begin
import signal
def chunk(n):
 # Three matched trials plus one rotating method from the fourth scene in each wave.
 r=1
 group=n
 maps=seeds[group*4:group*4+4]
 for j in range(3):
  jobs=[(a,maps[j]) for a in arms]+[(arms[(j+group+r)%3],maps[3])]
  with ThreadPoolExecutor(4) as pool:
   tasks=[]
   for idx,(a,s) in enumerate(jobs):
    cpu=(idx+group+j+2*(r-1))%4
    tasks.append(pool.submit(trial,a,s,r,cpu))
    time.sleep(.5)
   for t in tasks:t.result()
if __name__=='__main__':
 stop=begin()
 try:
  for x in sys.argv[1:]:
   i=int(x);assert 0<=i<2
   chunk(i)
 finally:stop.set()
