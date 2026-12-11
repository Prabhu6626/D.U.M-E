"""Single-writer task arbitration. Blocking action waits run outside the ROS I/O group."""
import json
import math
import threading
import time

import rclpy
import tf2_geometry_msgs  # registers stamped geometry transforms
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState, Image, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from dume_interfaces.action import WorkshopTask
from .commands import parse, capability
from .common import config, nanos
from .dataset import Dataset
from .planning import Planner, pose

# Only the task owner advances motion phases. Terminal, operator pause and
# independent safety states are handled outside this sequence.
NEXT_PHASES={
    'IDLE':{'READY'},
    'READY':{'ARM_MOVING','GRASPING','DRIVING','NAVIGATING','FOLLOWING','REPLAYING'},
    'ARM_MOVING':{'ARM_MOVING','GRASPING','DRIVING','NAVIGATING','FOLLOWING'},
    'GRASPING':{'ARM_MOVING','GRASPING'},
}

class Interrupted(Exception): pass

class Supervisor(Node):
    def __init__(self):
        super().__init__('dume_supervisor')
        self.io=ReentrantCallbackGroup()
        self.lock=threading.RLock()
        self.spec=config('dume_assistant','robot.json')
        self.stations=config('dume_navigation','stations.json')
        self.dataset=Dataset(self.declare_parameter('dataset_directory','~/.local/share/dume/recordings').value)
        self.record_images=self.declare_parameter('record_images',False).value
        self.image_time=0
        self.follow_distance=float(self.declare_parameter('following_distance',1.4).value)
        if not math.isfinite(self.follow_distance) or self.follow_distance<1.: raise ValueError('following_distance must be at least 1 m')
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self)
        self.planner=Planner(self)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose',callback_group=self.io)
        self.estop=self.create_client(Trigger,'/dume/safety/stop',callback_group=self.io)
        self.halt_server=self.create_service(Trigger,'/dume/cancel',self.cancel_service,callback_group=self.io)
        self.mode='IDLE'
        self.paused=False
        self.busy=False
        self.active=None
        self.stage=''
        self.interrupt=''
        self.safety=''
        self.safety_time=0.
        self.js=None
        self.odom=None
        self.points={}
        self.pads={}
        self.sensor_stamps={}
        self.held=''
        self.monitor_payload=False
        self.needs_inspection=False
        self.payload_lost=False
        self.known_locations={}
        self.auth=self.create_publisher(String,'/dume/authority',1)
        self.label=self.create_publisher(Marker,'/dume/status_marker',1)
        self.state=self.create_publisher(String,'/dume/robot_state',5)
        self.manual=self.create_publisher(Twist,'/dume/teleop/velocity',1)
        self.create_subscription(String,'/dume/safety_status',self.safety_cb,1,callback_group=self.io)
        self.create_subscription(JointState,'/joint_states',self.joint_cb,3)
        self.create_subscription(Odometry,'/base_controller/odom',self.odom_cb,3)
        self.create_subscription(Image,'/dume/camera/image_raw',self.image_cb,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.scan_cb,qos_profile_sensor_data)
        for key,topic in [('calibration_block','objects/calibration_block'),('person','human/candidate')]:
            self.create_subscription(PointStamped,'/dume/'+topic,lambda m,k=key:self.point_cb(k,m),3)
        for digit in ('thumb','index','middle','ring','little'):
            self.create_subscription(Contacts,'/dume/contact/'+digit,lambda m,d=digit:self.pad_cb(d,m),qos_profile_sensor_data)
        self.server=ActionServer(self,WorkshopTask,'/dume/task',execute_callback=self.execute,
                                 goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.io)
        self.create_timer(.06,self.heartbeat,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.last_record=0

    def image_cb(self,msg):
        stamp=nanos(msg.header.stamp)
        self.sensor_stamps['rgb']=stamp
        if self.record_images and self.dataset.stream and not self.dataset.paused and stamp-self.image_time>=500_000_000:
            import cv2
            from cv_bridge import CvBridge
            self.image_time=stamp
            ok,encoded=cv2.imencode('.jpg',CvBridge().imgmsg_to_cv2(msg,'bgr8'))
            if ok:
                try: self.dataset.image(stamp,encoded.tobytes())
                except OSError as exc:
                    self.dataset.pause(True)
                    self.get_logger().error('Image recording paused: '+str(exc))
    def scan_cb(self,msg): self.sensor_stamps['scan']=nanos(msg.header.stamp)
    def odom_cb(self,msg): self.odom=msg
    def point_cb(self,key,msg):
        if msg.header.frame_id and all(math.isfinite(v) for v in (msg.point.x,msg.point.y,msg.point.z)):
            self.points[key]=msg

    def safety_cb(self,msg):
        with self.lock:
            self.safety=msg.data.split()[0]
            self.safety_time=time.monotonic()
            if self.busy and self.safety!='READY': self.interrupt='Safety interlock'

    def joint_cb(self,msg):
        self.js=msg
        stamp=nanos(msg.header.stamp)
        if self.dataset.stream and (stamp-self.last_record>=50_000_000 or stamp<self.last_record):
            self.last_record=stamp
            positions=dict(zip(msg.name,msg.position))
            velocities=dict(zip(msg.name,msg.velocity))
            if not all(math.isfinite(v) for v in [*positions.values(),*velocities.values()]): return
            observations={k:{'stamp_ns':nanos(p.header.stamp),'frame':p.header.frame_id,
                                'xyz':[p.point.x,p.point.y,p.point.z]} for k,p in self.points.copy().items() if self.fresh_point(k,.45)}
            sample={'stamp_ns':stamp,'position':positions,'velocity':velocities,'base':self.base_sample(),
                    'base_frame':'odom','held':self.held,'contacts':self.contacts('calibration_block'),
                    'observations':observations,'sensor_stamps_ns':self.sensor_stamps.copy(),'mode':self.mode}
            try: self.dataset.append(sample)
            except (OSError,ValueError) as exc:
                self.dataset.pause(True)
                self.get_logger().error('Recording paused: '+str(exc))

    def pad_cb(self,digit,msg):
        names=set()
        for contact in msg.contacts:
            for entity in (contact.collision1,contact.collision2):
                names.update(part for part in entity.name.replace('::','/').split('/') if part in self.planner.registry)
        self.pads[digit]=(nanos(msg.header.stamp),time.monotonic(),names)

    def contact_stamps(self, target):
        now = self.get_clock().now().nanoseconds
        received = time.monotonic()
        return {digit: stamp for digit, (stamp, wall, names) in self.pads.copy().items()
                if target in names and 0 <= now - stamp < 220_000_000 and received - wall < .35}

    def contacts(self, target):
        return list(self.contact_stamps(target))

    def opposed(self,target):
        contact=self.contacts(target)
        return 'thumb' in contact and len(contact)>=2

    def heartbeat(self):
        with self.lock:
            mode=self.mode
            if self.monitor_payload and self.held and not self.opposed(self.held) and not self.payload_lost:
                self.payload_lost=True
                self.interrupt='Payload contact lost'
                self.hard_stop()
            self.auth.publish(String(data=mode if self.busy else 'IDLE'))
            state=({'DRIVING':'NAVIGATING','FOLLOWING':'NAVIGATING'}.get(mode,mode) if self.busy else
                   ('ERROR' if self.needs_inspection or self.payload_lost else 'PAUSED' if self.paused else 'HOLDING_OBJECT' if self.held else 'TEACHING' if self.dataset.stream else 'READY'))
            state=self.safety if self.safety in ('EMERGENCY_STOP','RECOVERING') else state
            self.state.publish(String(data=state))
            label=Marker(type=Marker.TEXT_VIEW_FACING,text=state+'  '+self.safety)
            label.header.frame_id='base_footprint'
            label.pose=pose((0,0,1.22))
            label.scale.z=.06
            label.color.g=label.color.b=label.color.a=1.
            self.label.publish(label)

    def fresh(self,stamp,limit):
        return 0<=self.get_clock().now().nanoseconds-nanos(stamp)<=limit*1e9

    def positions(self):
        if not self.js or not self.fresh(self.js.header.stamp,.35): raise ValueError('Missing or stale joint feedback')
        data=dict(zip(self.js.name,self.js.position))
        if any(j not in data or not math.isfinite(data[j]) for j in self.spec['limits']): raise ValueError('Incomplete joint feedback')
        return data

    def base_sample(self):
        msg=self.odom
        if not msg or not self.fresh(msg.header.stamp,.4): return None
        p=msg.pose.pose
        q=p.orientation
        values=[p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        return values if all(math.isfinite(v) for v in values) else None

    def fresh_point(self,key,age):
        p=self.points.get(key)
        return p is not None and self.fresh(p.header.stamp,age)

    def point_in(self,key,frame):
        if not self.fresh_point(key,.50): raise ValueError('No fresh observation of '+key)
        return self.tf.transform(self.points[key],frame).point

    def hard_stop(self):
        self.manual.publish(Twist())
        if self.estop.service_is_ready(): return self.estop.call_async(Trigger.Request())

    def cancel_service(self,req,res):
        with self.lock:
            self.interrupt='Operator cancellation'
            self.manual.publish(Twist())
        res.success=True
        res.message='Cancellation requested'
        return res

    def accept(self,goal):
        try: kind=parse(goal.command).kind
        except ValueError: kind='invalid'
        if kind in ('cancel','estop','pause','resume'): return GoalResponse.ACCEPT
        with self.lock:
            if self.busy: return GoalResponse.REJECT
            self.busy=True
            self.interrupt=''
            return GoalResponse.ACCEPT

    def check(self):
        if self.active and self.active.is_cancel_requested: raise Interrupted('Action cancelled')
        if self.interrupt: raise Interrupted(self.interrupt)
        if self.safety!='READY' or time.monotonic()-self.safety_time>.4: raise Interrupted('Safety is not ready')

    def wait(self,future,timeout):
        end=time.monotonic()+timeout
        while not future.done():
            self.check()
            if time.monotonic()>=end: raise TimeoutError('Subsystem response timed out')
            time.sleep(.012)
        self.check()
        return future.result()

    def service(self,client,request):
        self.check()
        if not client.service_is_ready(): raise ValueError('Unavailable service '+client.srv_name)
        return self.wait(client.call_async(request),3.)

    def action(self,client,goal,timeout,moveit=False,watch=None):
        self.check()
        if not client.server_is_ready(): raise ValueError('Required action server unavailable')
        future=client.send_goal_async(goal)
        handle=None
        try:
            handle=self.wait(future,3)
            if not handle.accepted: raise ValueError('Subsystem rejected goal')
            result=handle.get_result_async()
            end=time.monotonic()+timeout
            while not result.done():
                self.check()
                if watch: watch()
                if time.monotonic()>end: raise TimeoutError('Motion timeout')
                time.sleep(.025)
            result=result.result()
            self.check()
            if result.status!=GoalStatus.STATUS_SUCCEEDED: raise ValueError('Action ended with status '+str(result.status))
            if moveit and result.result.error_code.val!=1: raise ValueError('MoveIt error '+str(result.result.error_code.val))
            return result.result
        except BaseException:
            if handle is None:
                # A delayed acceptance must not outrun cancellation.
                def late(f):
                    h=f.result()
                    if h and h.accepted: h.cancel_goal_async()
                future.add_done_callback(late)
                self.hard_stop()
            elif handle.accepted:
                handle.cancel_goal_async()
                done=handle.get_result_async()
                end=time.monotonic()+1.
                while not done.done() and time.monotonic()<end: time.sleep(.015)
                if not done.done(): self.hard_stop()
            raise

    def progress(self,mode,stage):
        if mode not in NEXT_PHASES.get(self.mode,set()):
            raise ValueError(f'Invalid task transition {self.mode} to {mode}')
        self.mode=mode
        self.stage=stage
        self.active.publish_feedback(WorkshopTask.Feedback(state=mode,stage=stage))

    def still(self):
        if not self.base_sample() or max(abs(self.odom.twist.twist.linear.x),abs(self.odom.twist.twist.angular.z))>.025:
            raise ValueError('Requires stationary base with current odometry')

    def transport(self):
        if self.held: raise ValueError('Payload travel pending retention validation')
        self.still()
        q=self.positions()
        if any(abs(q[j])>.045 for j in self.spec['joints']['arm']):
            self.progress('ARM_MOVING','Planning transport posture')
            self.planner.update_scene()
            self.planner.joints('arm',self.spec['poses']['arm']['safe'])
        if any(abs(self.positions()[j])>.055 for j in self.spec['joints']['arm']): raise ValueError('Arm stow unconfirmed')

    def navigate(self,xyz,watch=None):
        x,y,yaw=xyz
        goal=NavigateToPose.Goal()
        goal.pose.header.frame_id='map'
        goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose=pose((x,y,0.),(0.,0.,math.sin(yaw/2),math.cos(yaw/2)))
        self.action(self.nav,goal,100.,watch=watch)

    def follow(self):
        self.transport()
        self.progress('FOLLOWING','Following selected, single visible candidate')
        previous=None
        def observe():
            nonlocal previous
            p=self.point_in('person','map')
            now=time.monotonic()
            if previous:
                dt=now-previous[2]
                if math.hypot(p.x-previous[0],p.y-previous[1])>.16+1.5*dt:
                    raise ValueError('Candidate changed; select again')
            previous=(p.x,p.y,now)
            return p
        while True:
            self.check()
            p=observe()
            t=self.tf.lookup_transform('map','base_footprint',Time()).transform.translation
            dx,dy=p.x-t.x,p.y-t.y
            d=math.hypot(dx,dy)
            if d<self.follow_distance+.15:
                time.sleep(.05)
                continue
            stride=min(.45,d-self.follow_distance)
            def watch():
                point=observe()
                b=self.tf.lookup_transform('map','base_footprint',Time()).transform.translation
                if math.hypot(point.x-b.x,point.y-b.y)<self.follow_distance-.10: raise ValueError('Stand-off reached')
            self.navigate((t.x+stride*dx/d,t.y+stride*dy/d,math.atan2(dy,dx)),watch)

    def stable_grip(self, target):
        # Require both pads of the same pair to supply fresh evidence across the
        # interval. Polling a single cached pair cannot establish retention.
        starts = {}
        previous = {}
        deadline = time.monotonic() + 1.6
        while time.monotonic() < deadline:
            self.check()
            stamps = self.contact_stamps(target)
            thumb = stamps.pop('thumb', None)
            pairs = {digit: (thumb, stamp) for digit, stamp in stamps.items() if thumb is not None}
            for digit, pair in pairs.items():
                last = previous.get(digit)
                if last is None or any(not 0 <= t - old < 220_000_000 for t, old in zip(pair, last)):
                    starts[digit] = max(pair)
                if min(pair) - starts[digit] >= 300_000_000:
                    return
            previous = pairs
            time.sleep(.02)
        raise ValueError('Opposed contacts on the named object were not sustained')

    def grasp(self,target,lift):
        if target!='calibration_block': raise ValueError('Only the calibration block has a configured detector and grasp candidate')
        self.still()
        p=self.point_in(target,self.planner.scene_frame)
        frame=self.planner.scene_frame
        approach=self.planner.grasp_orientation(target,p.x,p.y)
        self.progress('ARM_MOVING','Opening hand and planning pregrasp')
        self.planner.update_scene()
        self.planner.joints('hand',self.spec['poses']['hand']['open'])
        self.planner.cartesian((p.x,p.y,p.z+.11),frame,approach)
        p=self.point_in(target,frame)
        self.needs_inspection=True
        self.progress('GRASPING','Approaching observed centre')
        self.planner.cartesian((p.x,p.y,p.z+.003),frame,approach,touch_target=target)
        for scale in (.30,.55,.78,1.):
            if self.opposed(target): break
            self.planner.joints('hand',[v*scale for v in self.spec['poses']['hand']['power']],touch_target=target,closing=True)
        self.stable_grip(target)
        self.planner.set_attached(target, True)
        self.held=target
        self.monitor_payload=True
        if lift:
            self.progress('ARM_MOVING','Checking retention during 60 mm lift')
            self.planner.cartesian((p.x,p.y,p.z+.063),frame,approach)
            raised=self.point_in(target,frame)
            if raised.z-p.z<.04: raise ValueError('Object lift unconfirmed')
            self.stable_grip(target)
        self.needs_inspection=False

    def release(self,destination=None):
        target=self.held or 'calibration_block'
        frame=self.planner.scene_frame
        attached = self.planner.is_attached(target)
        if destination and (not self.held or not attached or self.needs_inspection
                            or self.payload_lost or not self.opposed(target)):
            raise ValueError('Placement requires a verified, retained payload; inspect and authorize release')
        self.planner.update_scene(attached_target=target if attached else None)
        if destination:
            self.progress('ARM_MOVING','Lowering held block to the specified support')
            self.planner.cartesian((destination[0],destination[1],destination[2]+.005),frame,self.planner.grasp_orientation(target,*destination[:2]))
        self.progress('GRASPING','Opening fingers')
        self.monitor_payload=False
        self.needs_inspection=True
        self.planner.joints('hand',self.spec['poses']['hand']['release'],touch_target=target)
        self.planner.set_attached(target, False)
        self.held=''
        # Event-driven Gazebo contacts are silent after separation. Require
        # observed clearance and a stable visual track after a small withdrawal.
        p=self.point_in(target,frame)
        resting=[p.x,p.y,p.z]
        self.known_locations[target]=resting
        self.planner.update_scene()
        self.progress('ARM_MOVING','Withdrawing for visual release verification')
        tool=self.tf.lookup_transform(frame,'tool0',Time()).transform
        self.planner.cartesian((tool.translation.x,tool.translation.y,tool.translation.z+.085),frame,tool.rotation,touch_target=target)
        withdrawn_at = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 2.
        stable_since = None
        previous_stamp = None
        anchor = None
        while time.monotonic() < deadline:
            self.check()
            observation = self.points.get(target)
            if (observation is None or not self.fresh(observation.header.stamp, .30)
                    or self.contacts(target)):
                stable_since = None
            else:
                stamp = nanos(observation.header.stamp)
                if stamp >= withdrawn_at and stamp != previous_stamp:
                    p = self.tf.transform(observation, frame).point
                    hand = self.tf.transform(observation, 'tool0').point
                    at = [p.x, p.y, p.z]
                    q = self.positions()
                    opened = all(abs(q[j]) < .065 for j in self.spec['joints']['hand'])
                    clear = math.hypot(hand.x, hand.y, hand.z) > .06
                    if not (opened and clear and math.dist(at, destination or resting) < .035):
                        stable_since = None
                    elif (stable_since is None or not 0 < stamp - previous_stamp <= 300_000_000
                          or math.dist(at, anchor) > .012):
                        stable_since, anchor = stamp, at
                    elif stamp - stable_since >= 350_000_000:
                        self.known_locations[target] = at
                        self.needs_inspection = self.payload_lost = False
                        return
                    previous_stamp = stamp
            time.sleep(.03)
        raise ValueError('Release or placement could not be verified')

    def dispatch(self,i):
        k=i.kind
        if k in ('deliver','organize'): raise ValueError('PLANNED: delivery and organization require validated autonomous grasp and handover')
        if k=='record':
            session=self.dataset.start(i.target)
            self.dataset.command(self.active.request.command,self.get_clock().now().nanoseconds)
            return session
        if k in ('record_pause','record_continue'):
            self.dataset.pause(k=='record_pause')
            return 'Recording state updated'
        if k=='record_stop': return self.dataset.finish(i.target)
        if k=='save':
            if self.dataset.stream: return self.dataset.finish('unrated')
            if self.dataset.last_saved: return self.dataset.last_saved
            raise ValueError('No demonstration to save')
        self.check()
        self.positions()
        recovery=(k=='hand' and i.target in ('open','release'))
        if (self.needs_inspection or self.payload_lost or self.held) and not (recovery or k=='place'):
            raise ValueError('Inspect payload and authorize release before another task')
        if k in ('navigate','follow','drive'):
            if k=='follow': self.follow(); return
            self.transport()
            if k=='navigate':
                if i.destination not in self.stations: raise ValueError('Unknown station')
                self.progress('NAVIGATING','Navigating to '+i.destination)
                self.navigate(self.stations[i.destination])
            else:
                start=self.base_sample()
                self.progress('DRIVING','Bounded drive pulse')
                msg=Twist()
                msg.linear.x,msg.angular.z=map(float,i.values)
                end=time.monotonic()+.40
                while time.monotonic()<end: self.check(); self.manual.publish(msg); time.sleep(.04)
                self.manual.publish(Twist())
                final=self.base_sample()
                if not final or not start or (math.dist(start[:2],final[:2])<.002 and abs(math.remainder(final[2]-start[2],2*math.pi))<.008):
                    raise ValueError('Drive pulse produced no confirmed wheel odometry')
            return
        self.still()
        if k in ('pick','grip'): return self.grasp(i.target,k=='pick')
        if k=='place':
            if i.target and i.target!=self.held: raise ValueError('Requested object is not held')
            if i.destination and i.destination not in ('workbench','table'): raise ValueError('Unknown placement support')
            return self.release(i.values or (1.19,.19,.837))
        if recovery and (self.held or self.needs_inspection or self.payload_lost): return self.release()
        self.planner.update_scene()
        if k=='replay':
            self.progress('REPLAYING','Validating recorded path against current scene')
            return self.planner.replay(self.dataset.read(i.target))
        self.progress('GRASPING' if k in ('hand','finger') else 'ARM_MOVING','Planning '+k)
        if k in ('arm','hand'):
            if i.target not in self.spec['poses'][k]: raise ValueError('Unknown named pose')
            return self.planner.joints(k,self.spec['poses'][k][i.target])
        if k in ('joint','finger'):
            group='hand' if k=='finger' else 'arm'
            names=self.spec['joints'][group]
            if i.target not in names: raise ValueError('Unknown joint')
            values=[self.positions()[j] for j in names]
            values[names.index(i.target)]=i.values[0]
            return self.planner.joints(group,values)
        if k in ('head','arm_joints'): return self.planner.joints('head' if k=='head' else 'arm',i.values)
        if k=='look':
            p=self.point_in('person','mast_link')
            return self.planner.joints('head',[math.atan2(p.y,p.x),math.atan2(.457-p.z,math.hypot(p.x,p.y))])
        if k in ('xyz','jog'):
            tool=self.tf.lookup_transform('base_footprint','tool0',Time()).transform
            xyz=i.values
            if k=='jog': xyz=[v+a for v,a in zip(xyz,(tool.translation.x,tool.translation.y,tool.translation.z))]
            return self.planner.cartesian(xyz,'base_footprint',tool.rotation)
        raise ValueError('Unsupported command')

    def execute(self,handle):
        res=WorkshopTask.Result()
        normal=True
        try:
            intent=parse(handle.request.command)
            res.intent,res.target,res.destination=intent.kind,intent.target,intent.destination
            normal=intent.kind not in ('estop','cancel','pause','resume')
            if normal:
                with self.lock: self.active=handle
                if self.paused and intent.kind not in ('record_stop','save'): raise ValueError('Paused; resume to accept a new task')
                self.dataset.command(handle.request.command,self.get_clock().now().nanoseconds)
                self.progress('READY',capability(intent.kind))
                detail=self.dispatch(intent)
            else:
                with self.lock:
                    if intent.kind in ('pause','resume'): self.paused=intent.kind=='pause'
                    if intent.kind!='resume':
                        self.interrupt=intent.kind
                        self.manual.publish(Twist())
                    if intent.kind=='estop':
                        ack=self.hard_stop()
                        if ack is None: raise ValueError('Stop service unavailable')
                if intent.kind=='estop':
                    until=time.monotonic()+1.5
                    while not ack.done() and time.monotonic()<until: time.sleep(.01)
                    if not ack.done() or not ack.result().success: raise ValueError('Stop acknowledgement unavailable')
                detail='Request acknowledged'
            res.success=True
            res.detail=str(detail or 'Completed')
            res.final_state='HOLDING_OBJECT' if self.held else 'PAUSED' if self.paused else 'READY'
            if intent.kind=='estop': res.final_state='EMERGENCY_STOP'
            handle.succeed()
        except Exception as exc:
            res.success=False
            res.detail=str(exc)
            res.final_state='EMERGENCY_STOP' if self.safety=='EMERGENCY_STOP' else 'ERROR'
            if handle.is_cancel_requested: handle.canceled()
            else: handle.abort()
        finally:
            if normal:
                with self.lock:
                    self.manual.publish(Twist())
                    self.active=None
                    self.mode='IDLE'
                    self.busy=False
        return res

def main():
    rclpy.init()
    node=Supervisor()
    executor=MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try: executor.spin()
    finally:
        node.hard_stop()
        executor.shutdown(timeout_sec=2.)
        node.destroy_node()
        rclpy.try_shutdown()
