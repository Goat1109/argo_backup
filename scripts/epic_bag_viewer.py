#!/usr/bin/env python3
"""Recorded EPIC/SUPER visualization only; never launches a flight algorithm.

LiDAR display uses recorded IMU poses, per-point timestamps and configured
LiDAR-in-IMU calibration. It is a reconstructed display, not the planner map.
"""
import argparse,array,json,math,sqlite3,struct
from pathlib import Path
import numpy as np
import rclpy,yaml
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry,Path as NavPath
from geometry_msgs.msg import Point,PoseStamped
from sensor_msgs.msg import PointCloud2,PointField
from visualization_msgs.msg import Marker
from std_msgs.msg import String,Header
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg
from mars_quadrotor_msgs.msg import PolynomialTrajectory

def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def pose_rows(bag):
    rows=[]
    for dbfile in sorted(Path(bag).glob('*.db3')):
        with sqlite3.connect('file:'+str(dbfile)+'?mode=ro',uri=True) as db:
            topics={n:i for i,n in db.execute('select id,name from topics')}
            name=next((n for n in ('/super_lio/imu/odom','/super_lio/odom') if n in topics),None)
            if name is None:continue
            for data, in db.execute('select data from messages where topic_id=? order by timestamp',(topics[name],)):
                m=deserialize_message(data,Odometry);p=m.pose.pose.position;q=m.pose.pose.orientation
                rows.append([stamp(m),p.x,p.y,p.z,q.w,q.x,q.y,q.z])
    if not rows:raise ValueError('Recorded SUPER-LIO IMU odometry is required for the LiDAR display')
    rows=np.asarray(rows);rows=rows[np.argsort(rows[:,0])];rows=rows[np.r_[True,np.diff(rows[:,0])>0]]
    for i in range(1,len(rows)):
        if rows[i,4:]@rows[i-1,4:]<0:rows[i,4:]*=-1
    return rows

def decode_raw_cloud(data):
    """Read CDR1 Livox fields as strided arrays, avoiding thousands of Python points."""
    if len(data)<16 or data[0]!=0 or data[1] not in (0,1):raise ValueError('Expected CDR1 Livox cloud')
    endian='<' if data[1]==1 else '>'
    sec,nsec,length=struct.unpack_from(endian+'iII',data,4)
    if not 1<=length<=1024:raise ValueError('Invalid cloud frame string')
    offset=4+((12+length+7)//8)*8
    if len(data)<offset+20:raise ValueError('Truncated Livox header')
    timebase,point_num=struct.unpack_from(endian+'QI',data,offset)
    count=struct.unpack_from(endian+'I',data,offset+16)[0];begin=offset+20
    if count!=point_num or count>1000000 or (count and begin+(count-1)*20+19>len(data)):raise ValueError('Invalid Livox point layout')
    xyz=np.ndarray((count,3),dtype=endian+'f4',buffer=data,offset=begin+4,strides=(20,4))[::3]
    intensity=np.ndarray(count,dtype='u1',buffer=data,offset=begin+16,strides=(20,))[::3]
    offsets=np.ndarray(count,dtype=endian+'u4',buffer=data,offset=begin,strides=(20,))[::3]
    return Header(stamp=Time(sec=sec,nanosec=nsec),frame_id='world'),timebase,np.column_stack((xyz,intensity,offsets)).astype(float)

def project_cloud(msg,poses,extrinsic):
    # Keep one point in three for display; retain original per-point timestamps.
    points=np.asarray([(p.x,p.y,p.z,p.reflectivity,p.offset_time)for p in msg.points[::3]],dtype=float)
    return project_points(msg.timebase,points,poses,extrinsic)

def project_points(timebase,points,poses,extrinsic):
    if not len(points):return None
    times=timebase*1e-9+points[:,4]*1e-9
    valid=np.isfinite(points).all(axis=1)&(np.linalg.norm(points[:,:3],axis=1)>.5)&(np.linalg.norm(points[:,:3],axis=1)<30.)
    valid&=(times>=poses[0,0])&(times<=poses[-1,0]);points=points[valid];times=times[valid]
    if not len(points):return None
    idx=np.clip(np.searchsorted(poses[:,0],times,side='right'),1,len(poses)-1)
    low,high=poses[idx-1],poses[idx];weight=(times-low[:,0])/(high[:,0]-low[:,0])
    # Reject gaps in the recorded pose stream rather than extrapolating a map.
    good=high[:,0]-low[:,0]<.25;points=points[good];low=low[good];high=high[good];weight=weight[good,None]
    q=low[:,4:]*(1-weight)+high[:,4:]*weight;q/=np.linalg.norm(q,axis=1)[:,None]
    xyz=points[:,:3]@extrinsic[3:].reshape(3,3).T+extrinsic[:3]
    xyz+=2*np.cross(q[:,1:],np.cross(q[:,1:],xyz)+q[:,:1]*xyz)
    xyz+=low[:,1:4]*(1-weight)+high[:,1:4]*weight
    return np.column_stack((xyz,points[:,3])).astype('<f4')

def sample_polynomial(msg):
    count=msg.piece_num_pos
    if msg.order_pos!=7 or not 0<count<=1000 or len(msg.time_pos)!=count:return None
    if any(len(getattr(msg,'coef_pos_'+k))!=count*8 for k in 'xyz'):return None
    output=[];co=[np.asarray(getattr(msg,'coef_pos_'+k)).reshape(-1,8)for k in 'xyz']
    for i,duration in enumerate(msg.time_pos):
        if not math.isfinite(duration) or duration<=0:return None
        t=np.linspace(0,duration,min(300,max(2,math.ceil(duration/.05))))
        output.extend(np.column_stack([np.polyval(c[i],t)for c in co]).tolist())
    return output if np.isfinite(output).all() else None

class Viewer(Node):
    def __init__(self,bag,calibration):
        super().__init__('epic_recorded_viewer');self.poses=pose_rows(bag);self.extrinsic=np.asarray(calibration,dtype=float)
        self.history=NavPath();self.history.header.frame_id='world';self.last_pose=-math.inf;self.position=[0.,0.,0.];self.epic={};self.controller={}
        self.cloud_pub=self.create_publisher(PointCloud2,'/epic_replay/cloud_world',1)
        self.path_pub=self.create_publisher(NavPath,'/epic_replay/flown_path',1)
        self.poly_pub=self.create_publisher(NavPath,'/epic_replay/super_polynomial',1)
        self.status_pub=self.create_publisher(Marker,'/epic_replay/status',1)
        self.create_subscription(CustomMsg,'/livox/lidar',self.cloud,qos_profile_sensor_data,raw=True)
        self.create_subscription(Odometry,'/argo/super/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(PolynomialTrajectory,'/planning_cmd/poly_traj',self.poly,qos_profile_sensor_data)
        self.create_subscription(String,'/zav/epic/status',lambda m:self.status(m,'epic'),qos_profile_sensor_data)
        self.create_subscription(String,'/zav/super/controller_status',lambda m:self.status(m,'controller'),qos_profile_sensor_data)
        self.create_timer(.2,self.draw_status)
        self.get_logger().info('Recorded view only: cyan=EPIC guide; orange=published SUPER polynomial (may be rejected); green=recorded flight. Cloud uses recorded poses/current calibration, not the original planner map.')
    def cloud(self,msg):
        try:header,timebase,points=decode_raw_cloud(msg)
        except (ValueError,struct.error) as error:
            self.get_logger().error(str(error));return
        data=project_points(timebase,points,self.poses,self.extrinsic)
        if data is None or not len(data):return
        cloud=PointCloud2(header=header,height=1,width=len(data),
            fields=[PointField(name=k,offset=i*4,datatype=7,count=1)for i,k in enumerate(('x','y','z','intensity'))],
            point_step=16,row_step=len(data)*16,is_dense=True,data=array.array('B',data.tobytes()))
        self.cloud_pub.publish(cloud)
    def odom(self,msg):
        t=stamp(msg);p=msg.pose.pose.position;self.position=[p.x,p.y,p.z]
        if t<self.last_pose:self.history.poses.clear()
        if t-self.last_pose<.1 and t>=self.last_pose:return
        self.last_pose=t;self.history.header=msg.header;self.history.poses.append(PoseStamped(header=msg.header,pose=msg.pose.pose));self.history.poses=self.history.poses[-12000:];self.path_pub.publish(self.history)
    def poly(self,msg):
        if not msg.type&msg.POSITION_TRAJ:return
        points=sample_polynomial(msg)
        if points is None:return
        path=NavPath(header=msg.header)
        for xyz in points:
            p=PoseStamped(header=msg.header);p.pose.position=Point(x=xyz[0],y=xyz[1],z=xyz[2]);p.pose.orientation.w=1.;path.poses.append(p)
        self.poly_pub.publish(path)
    def status(self,msg,kind):
        try:setattr(self,kind,json.loads(msg.data))
        except ValueError:pass
    def draw_status(self):
        m=Marker();m.header=Header(stamp=self.get_clock().now().to_msg(),frame_id='world');m.ns='recorded_status';m.id=1;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.pose.position=Point(x=self.position[0],y=self.position[1],z=self.position[2]+1.5);m.scale.z=.22
        m.color.r=1.;m.color.g=1. if self.controller.get('valid') else .2;m.color.b=.2;m.color.a=1.
        m.text=f"EPIC [{self.epic.get('profile','')}]: {self.epic.get('fsm','')}\n{self.epic.get('reason','')}\nSUPER: {self.controller.get('phase','')} / valid={self.controller.get('valid')}"
        self.status_pub.publish(m)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--bag',required=True);parser.add_argument('--calibration',required=True);args,ros=parser.parse_known_args()
    cfg=yaml.safe_load(Path(args.calibration).read_text())['/**']['ros__parameters'];extrinsic=cfg['lio.extrinsic.lidar_imu']
    rclpy.init(args=ros);node=Viewer(args.bag,extrinsic)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
