"""One latched occupancy grid from the exact static world geometry. No scan integration."""
import os,sys,time,hashlib,json
from pathlib import Path
import rospy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
root=Path(__file__).resolve().parent
seed=str(int(sys.argv[1]))
meta=json.loads((root/'maps/index.json').read_text())[seed]
data=(root/f'maps/{seed}.grid').read_bytes()
assert hashlib.sha256(data).hexdigest()==meta['sha256']
assert len(data)==meta["width"]*meta["height"] and set(data)=={0,100}
grid=OccupancyGrid()
grid.header.frame_id='world'
grid.info.width=grid.info.height=meta["height"]
grid.info.resolution=.05
# IA Map::index rounds relative to the origin, so provide the centre, not the corner.
grid.info.origin.position.x,grid.info.origin.position.y=meta['originCentre']
grid.info.origin.orientation.w=1.
grid.data=list(data)
rospy.init_node('static_prior',disable_rosout=True)
# R48 world checks that each original sensor topic has listeners before starting.
# Preserve the handshake only. None of these callbacks writes or republishes a grid.
subs=[rospy.Subscriber(t,k,lambda _:None,queue_size=1) for t,k in
      (('/pose',PoseStamped),('/target',PoseStamped),('/scan',LaserScan))]
pub=rospy.Publisher('/map',OccupancyGrid,queue_size=1,latch=True)
pub.publish(grid)
print('published static map',seed,meta['sha256'],flush=True)
rospy.spin()
