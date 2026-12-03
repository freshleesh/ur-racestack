"""Quick check of a camera recording (cams.sh rec): per-topic rate, gaps, receive lag, and a sample image sheet.

    python3 bag_check.py <bag dir> [out.jpg]      (inside the ur-cams container, ROS 2 sourced)
"""
import sys, collections, numpy as np, cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
B=sys.argv[1]
OUT=sys.argv[2] if len(sys.argv)>2 else B.rstrip("/")+"_samples.jpg"
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=B, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr","cdr"))
types={t.name:t.type for t in r.get_all_topics_and_types()}
want={"/oak/rgb/image_raw/compressed":30,"/oak/left/image_rect":30,"/oak/depth/image_raw":30,"/zed2/left/image_raw/compressed":30,"/zed2/imu":400,"/oak/imu":200,"/hokuyo/scan":40,"/livox/lidar":10,"/imu/data":200,"/vesc/odom":50}
st=collections.defaultdict(list); rx=collections.defaultdict(list); samples={}; vel=[]
r.set_filter(rosbag2_py.StorageFilter(topics=list(want)))
while r.has_next():
    t,data,trecv=r.read_next()
    m=deserialize_message(data,get_message(types[t]))
    s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    st[t].append(s); rx[t].append(trecv*1e-9)
    if t=="/vesc/odom": vel.append(m.twist.twist.linear.x)
    n=len(st[t])
    if t in ("/oak/rgb/image_raw/compressed","/zed2/left/image_raw/compressed") and n in (300,1500):
        samples[(t,n)]=cv2.imdecode(np.frombuffer(bytes(m.data),np.uint8),1)
    if t=="/oak/depth/image_raw" and n==1500:
        d=np.frombuffer(bytes(m.data),np.uint16).reshape(m.height,m.width).astype(np.float32)/1000
        samples[(t,n)]=cv2.applyColorMap((255-np.clip((d-0.3)/7.7,0,1)*255).astype(np.uint8),cv2.COLORMAP_TURBO)*(d[...,None]>0)
t0=min(v[0] for v in st.values())
for t,hz in want.items():
    s=np.array(st[t]); d=np.diff(s); big=np.flatnonzero(d>3/hz)
    print("%-32s n %6d  rate %6.1f  max gap %.3f s  gaps>3x %3d  first %+.1f last %+.1f  recv-stamp lag p50 %.0f ms"%(t,len(s),(len(s)-1)/(s[-1]-s[0]),d.max(),len(big),s[0]-t0,s[-1]-t0,1e3*np.median(np.array(rx[t])-s)))
    if t.startswith("/zed2/left") and len(big):
        print("   zed gaps at (s from start):", [round(float(s[i]-t0),1) for i in big[:10]], "len", [round(float(d[i]),2) for i in big[:10]])
v=np.array(vel); print("vesc speed: max %.2f m/s, moving(>0.2) %.0f%% of time"%(np.abs(v).max(), (np.abs(v)>0.2).mean()*100))
tiles=[cv2.resize(samples[k],(480,270)) for k in sorted(samples)]
while len(tiles)%3: tiles.append(np.zeros((270,480,3),np.uint8))
cv2.imwrite(OUT,np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)]))
print("samples", sorted(samples))
