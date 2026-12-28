#!/usr/bin/env python3
"""Verify real vehicle sensor streams and TF in a running integration scene."""
import argparse,json,math,time
from pathlib import Path
import numpy as np
from PIL import Image as PILImage,ImageDraw
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,LaserScan
from tf2_ros import Buffer,TransformListener
from scipy.spatial.transform import Rotation
parser=argparse.ArgumentParser();parser.add_argument('--output',default='sensor_results');args=parser.parse_args()
out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
names=[f'trailer{i}_{side}' for i in [1,2,3] for side in ['left','right']]+['trailer3_rear']
rclpy.init();node=rclpy.create_node('verify_vehicle_sensors');buf=Buffer();listener=TransformListener(buf,node)
d={n:{'times':[],'stamps':[],'image':None,'info':None,'info_count':0} for n in names};subs=[];scans=[]
for name in names:
 def image(m,name=name):
  a=d[name];a['times'].append(time.monotonic());a['stamps'].append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);a['image']=m
 def info(m,name=name):d[name]['info']=m;d[name]['info_count']+=1
 subs.append(node.create_subscription(Image,f'/vehicle/{name}/image_raw',image,qos_profile_sensor_data));subs.append(node.create_subscription(CameraInfo,f'/vehicle/{name}/camera_info',info,qos_profile_sensor_data))
subs.append(node.create_subscription(LaserScan,'/scan',lambda m:scans.append((time.monotonic(),m)),qos_profile_sensor_data))
start=time.monotonic()
while time.monotonic()-start<4:rclpy.spin_once(node,timeout_sec=.1)
for a in d.values():a['times']=[];a['stamps']=[];a['info_count']=0
scans=[];start=time.monotonic()
while time.monotonic()-start<15:rclpy.spin_once(node,timeout_sec=.1)
results=[];sheet=PILImage.new('RGB',(960,4*220),(28,28,28));draw=ImageDraw.Draw(sheet)
for i,name in enumerate(names):
 a=d[name];m=a['image'];info=a['info'];r={'name':name,'images':len(a['times']),'camera_info_messages':a['info_count']}
 if m:
  arr=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
  im=PILImage.fromarray(arr);im.save(out/(name+'.png'));im.thumbnail((440,185));x=(i%2)*480;y=(i//2)*220;sheet.paste(im,(x,y+25));draw.text((x+5,y+5),name,fill='white')
  r.update(width=m.width,height=m.height,encoding=m.encoding,frame=m.header.frame_id,pixel_stddev=float(arr.std()),info_matches=bool(info and info.header.frame_id==m.header.frame_id and info.width==m.width and info.height==m.height and info.k[0]>0))
  if len(a['times'])>1:r['wall_hz']=(len(a['times'])-1)/(a['times'][-1]-a['times'][0])
  try:
   t=buf.lookup_transform('base_link',m.header.frame_id,rclpy.time.Time());q=t.transform.rotation;pos=t.transform.translation;r['position_in_base']=[pos.x,pos.y,pos.z];r['forward_in_base']=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply([0,0,1]).tolist();r['tf_available']=True
  except Exception as e:r['tf_error']=str(e)
 r['passed']=bool(r.get('info_matches') and r.get('tf_available') and len(a['times'])>1 and r.get('pixel_stddev',0)>1 and r.get('frame')==name+'_optical_frame');results.append(r)
lr={'messages':len(scans)}
if scans:
 m=scans[-1][1];finite=[v for v in m.ranges if math.isfinite(v)];lr.update(frame=m.header.frame_id,samples=len(m.ranges),finite_samples=len(finite),range_min=m.range_min,range_max=m.range_max,closest_return=min(finite) if finite else None)
 if len(scans)>1:lr['wall_hz']=(len(scans)-1)/(scans[-1][0]-scans[0][0])
 try:
  t=buf.lookup_transform('base_link','lidar_scan',rclpy.time.Time());v=t.transform.translation;lr['position_in_base']=[v.x,v.y,v.z];lr['tf_matches']=max(abs(a-b) for a,b in zip(lr['position_in_base'],[0,0,0.21]))<1e-6
 except Exception as e:lr['tf_error']=str(e)
lr['passed']=bool(lr.get('frame')=='lidar_scan' and lr.get('samples')==360 and lr.get('finite_samples',0)>0 and lr.get('tf_matches'))
report={'mode':'static mounted sensor inspection, not driving validation','seconds':15,'cameras':results,'lidar':lr,'all_passed':all(r['passed'] for r in results) and lr['passed']}
(out/'verification.json').write_text(json.dumps(report,indent=2)+'\n');sheet.save(out/'camera_contact_sheet.png');print(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown();raise SystemExit(0 if report['all_passed'] else 1)
