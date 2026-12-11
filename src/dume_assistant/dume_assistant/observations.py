"""Registered RGB-D baseline for one lab block and an optional single-person observation."""
import math
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import Subscriber, ApproximateTimeSynchronizer
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField

class Observations(Node):
    def __init__(self):
        super().__init__('dume_observations')
        self.bridge=CvBridge()
        self.camera=None
        self.create_subscription(CameraInfo,'/dume/camera/camera_info',self.info,qos_profile_sensor_data)
        self.cloud=self.create_publisher(PointCloud2,'/dume/camera/points',qos_profile_sensor_data)
        self.block=self.create_publisher(PointStamped,'/dume/objects/calibration_block',5)
        self.person=self.create_publisher(PointStamped,'/dume/human/candidate',5)
        self.hog=cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.people=self.declare_parameter('detect_people',False).value
        self.frames=0
        self.images=[Subscriber(self,Image,'/dume/camera/'+topic,qos_profile=qos_profile_sensor_data) for topic in ('image_raw','depth')]
        self.sync=ApproximateTimeSynchronizer(self.images,queue_size=4,slop=.035)
        self.sync.registerCallback(self.observe)

    def info(self,msg): self.camera=msg

    def observe(self,rgb,depth):
        cam=self.camera
        if not cam or cam.k[0]<=0 or cam.k[4]<=0 or any((m.width,m.height)!=(cam.width,cam.height) for m in (rgb,depth)): return
        if rgb.header.frame_id!=depth.header.frame_id or rgb.header.frame_id!='camera_optical_frame': return
        image=self.bridge.imgmsg_to_cv2(rgb,'bgr8')
        if depth.encoding not in ('32FC1','16UC1'): return
        ranges=self.bridge.imgmsg_to_cv2(depth,'passthrough').astype(np.float32)
        if depth.encoding=='16UC1': ranges*=.001
        if self.cloud.get_subscription_count():
            self.publish_cloud(rgb.header,ranges,image,cam.k)
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        mask=cv2.inRange(hsv,(66,95,45),(88,255,255))
        count,labels,stats,centers=cv2.connectedComponentsWithStats(mask)
        candidates=[i for i in range(1,count) if stats[i,cv2.CC_STAT_AREA]>=32]
        objects=[]
        for i in candidates:
            x,y=centers[i]
            valid=ranges[(labels==i)&np.isfinite(ranges)&(ranges>.075)]
            if valid.size<20: continue
            z=float(np.median(valid))
            width=stats[i,cv2.CC_STAT_WIDTH]*z/cam.k[0]
            if .025<=width<=.080 and np.percentile(valid,90)-np.percentile(valid,10)<.065:
                objects.append((x,y,z+.0225))
        if len(objects)==1: self.emit(self.block,rgb.header,*objects[0])
        self.frames+=1
        if self.people and self.frames%4==0:
            boxes,_=self.hog.detectMultiScale(image,winStride=(8,8),padding=(8,8),scale=1.08)
            if len(boxes)==1:
                x,y,w,h=boxes[0]
                roi=ranges[y+h//3:y+2*h//3,x+w//3:x+2*w//3]
                valid=roi[np.isfinite(roi)&(roi>.25)&(roi<5.)]
                if valid.size>=20: self.emit(self.person,rgb.header,x+w/2,y+h/2,float(np.median(valid)))

    def publish_cloud(self,header,depth,bgr,k):
        # Project aligned depth into the same optical axes used by object poses.
        stride=2
        z=depth[::stride,::stride].copy()
        z[(z<=.075)|(z>6.)|~np.isfinite(z)]=np.nan
        height,width=z.shape
        y,x=np.ogrid[:height,:width]
        cloud=np.empty((height,width,4),dtype='<f4')
        cloud[:,:,0]=(x*stride-k[2])*z/k[0]
        cloud[:,:,1]=(y*stride-k[5])*z/k[4]
        cloud[:,:,2]=z
        pixels=bgr[::stride,::stride].astype('<u4')
        rgb=(pixels[:,:,2]<<16)|(pixels[:,:,1]<<8)|pixels[:,:,0]
        cloud[:,:,3]=rgb.view('<f4')
        fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,name in enumerate(('x','y','z','rgb'))]
        self.cloud.publish(PointCloud2(header=header,height=height,width=width,fields=fields,
            is_bigendian=False,point_step=16,row_step=16*width,data=cloud.tobytes(),is_dense=False))

    def emit(self,pub,header,x,y,z):
        p=PointStamped(header=header)
        p.point.x=(x-self.camera.k[2])*z/self.camera.k[0]
        p.point.y=(y-self.camera.k[5])*z/self.camera.k[4]
        p.point.z=z
        pub.publish(p)

def main():
    rclpy.init()
    node=Observations()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.try_shutdown()
