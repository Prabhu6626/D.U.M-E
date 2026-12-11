"""Independent software interlock for the trusted simulation graph."""
import math
import time
import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from threading import Lock
from .common import config, nanos

ACTUATORS=['base_controller','arm_controller','hand_controller','head_controller']
TRAVEL={'NAVIGATING','FOLLOWING','DRIVING'}

class Safety(Node):
    def __init__(self):
        super().__init__('dume_safety')
        self.wall=Clock(clock_type=ClockType.STEADY_TIME)
        self.lock=Lock()
        self.io=ReentrantCallbackGroup()
        self.ready=False
        self.reason='Startup interlock'
        self.generation=0
        self.resetting=False
        self.last_switch=None
        self.verify_stop=None
        self.stop_poll=0.
        self.stop_confirmed=0.
        self.switched=False
        self.last_try=0.
        self.health_query=None
        self.health_poll=0.
        self.mode='IDLE'
        self.beat=self.jtime=self.last_velocity=self.scan_time=0.
        self.state={}
        self.velocity={}
        self.scan=None
        self.cmd=Twist()
        self.spec=config('dume_assistant','robot.json')
        self.out=self.create_publisher(TwistStamped,'/base_controller/cmd_vel',1)
        self.status=self.create_publisher(String,'/dume/safety_status',1)
        self.switch=self.create_client(SwitchController,'/controller_manager/switch_controller',callback_group=self.io)
        self.listing=self.create_client(ListControllers,'/controller_manager/list_controllers',callback_group=self.io)
        self.create_service(Trigger,'/dume/safety/stop',self.stop,callback_group=self.io)
        self.create_service(Trigger,'/dume/safety/reset',self.reset,callback_group=self.io)
        self.create_subscription(String,'/dume/authority',self.authority,1)
        self.create_subscription(JointState,'/joint_states',self.joints,2)
        from rclpy.qos import qos_profile_sensor_data
        self.create_subscription(PointStamped,'/dume/human/candidate',self.proximity,1)
        self.create_subscription(LaserScan,'/scan',self.scan_cb,qos_profile_sensor_data)
        for topic,modes in [('/cmd_vel',{'NAVIGATING','FOLLOWING'}),('/dume/teleop/velocity',{'DRIVING'})]:
            self.create_subscription(Twist,topic,lambda m,allowed=modes:self.input(m,allowed),1)
        self.create_timer(.04,self.tick,clock=self.wall)

    def authority(self,msg):
        with self.lock:
            if self.mode!=msg.data: self.last_velocity=0.
            self.mode=msg.data
            self.beat=time.monotonic()

    def joints(self,msg):
        age=(self.get_clock().now().nanoseconds-nanos(msg.header.stamp))*1e-9
        if not -.02<=age<=.30: return
        with self.lock:
            self.state = dict(zip(msg.name, msg.position))
            self.velocity = dict(zip(msg.name, msg.velocity))
            expected = self.spec['limits']
            complete = (len(msg.name) == len(set(msg.name)) == len(msg.position) == len(msg.velocity)
                        and all(math.isfinite(self.state.get(j, math.nan))
                                and math.isfinite(self.velocity.get(j, math.nan)) for j in expected))
            self.jtime = time.monotonic() if complete else 0.

    def scan_cb(self,msg):
        age=(self.get_clock().now().nanoseconds-nanos(msg.header.stamp))*1e-9
        if -.02<=age<=.30 and msg.ranges:
            self.scan=msg
            self.scan_time=time.monotonic()

    def proximity(self,msg):
        p=msg.point
        age=(self.get_clock().now().nanoseconds-nanos(msg.header.stamp))*1e-9
        if 0<=age<.35 and 0<math.hypot(p.x,p.y,p.z)<.75:
            with self.lock:
                if self.ready: self.latch('Person in near field')

    def input(self,msg,allowed):
        with self.lock:
            if self.ready and self.mode in allowed and math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
                self.cmd=msg
                self.last_velocity=time.monotonic()

    def latch(self,reason):
        self.generation+=1
        self.ready=False
        self.reason=reason
        self.switched=False
        self.stop_confirmed=0.
        self.stop_poll=0.
        if self.verify_stop is not None:
            self.listing.remove_pending_request(self.verify_stop)
            self.verify_stop=None
        self.last_velocity=0.
        self.emit(0.,0.)
        if self.switch.service_is_ready():
            self.last_try=time.monotonic()
            self.last_switch=self.switch_request([],ACTUATORS,False)

    def stop(self,req,response):
        with self.lock: self.latch('Operator stop')
        response.success=True
        response.message='Stop latched; controller acknowledgement on /dume/safety_status'
        return response

    def recent(self):
        return time.monotonic()-min(self.jtime,self.beat)<.4

    def stowed(self):
        return all(abs(self.state.get(j,math.inf))<.055 and abs(self.velocity.get(j,math.inf))<.09 for j in self.spec['joints']['arm'])

    def emit(self,x,z):
        cmd=TwistStamped()
        cmd.header.stamp=self.get_clock().now().to_msg()
        cmd.twist.linear.x=float(x)
        cmd.twist.angular.z=float(z)
        self.out.publish(cmd)

    def switch_request(self,activate,deactivate,strict):
        req=SwitchController.Request()
        req.activate_controllers=activate
        req.deactivate_controllers=deactivate
        req.strictness=req.STRICT if strict else req.BEST_EFFORT
        req.timeout.sec=2
        return self.switch.call_async(req)

    @staticmethod
    def result(future):
        end=time.monotonic()+3
        while not future.done() and time.monotonic()<end: time.sleep(.015)
        if not future.done(): raise ValueError('Controller manager timeout')
        return future.result()

    def reset(self,req,res):
        with self.lock:
            if self.ready: res.success=True; res.message='READY'; return res
            if (self.resetting or not self.switched or time.monotonic()-self.stop_confirmed>1.2
                    or self.last_switch is not None or not self.recent() or self.mode!='IDLE'):
                res.message='Requires fresh idle supervisor, joint feedback and completed stop'; return res
            version=self.generation
            self.resetting=True
        try:
            before=self.result(self.listing.call_async(ListControllers.Request()))
            states={c.name:c.state for c in before.controller}
            if any(states.get(c)!='inactive' for c in ACTUATORS): raise ValueError('Expected four inactive controllers')
            with self.lock:
                if version!=self.generation or not self.recent() or self.mode!='IDLE':
                    raise ValueError('Recovery superseded before activation')
                activation=self.switch_request(ACTUATORS,[],True)
            if not self.result(activation).ok: raise ValueError('Controller activation failed')
            after=self.result(self.listing.call_async(ListControllers.Request()))
            if not set(ACTUATORS)<=set(c.name for c in after.controller if c.state=='active'): raise ValueError('Controller activation incomplete')
            with self.lock:
                if self.generation!=version or not self.recent() or self.mode!='IDLE': raise ValueError('Stop or feedback change during recovery')
                self.health_query=None
                self.ready=True
                self.reason=''
                res.success=True
                res.message='READY'
        except Exception as e:
            with self.lock: self.latch(str(e))
            res.message=str(e)
        finally:
            with self.lock: self.resetting=False
        return res

    def observe_stop(self, now):
        # The controllers can be inactive before our first switch (normal
        # startup), or can change after a previous stop acknowledgement.
        if self.last_switch is not None:
            if self.last_switch.done():
                self.last_switch = None
            elif now - self.last_try > 3.:
                self.switch.remove_pending_request(self.last_switch)
                self.last_switch = None
            else:
                return
            self.stop_poll = 0.
        if self.verify_stop is not None:
            if self.verify_stop.done():
                try:
                    states = {c.name: c.state for c in self.verify_stop.result().controller}
                except Exception:
                    states = {}
                self.verify_stop = None
                self.switched = all(states.get(c) == 'inactive' for c in ACTUATORS)
                if self.switched:
                    self.stop_confirmed = self.stop_poll
                elif self.last_switch is None and self.switch.service_is_ready():
                    active = [c for c in ACTUATORS if states.get(c) == 'active']
                    if active:
                        self.last_try = now
                        self.last_switch = self.switch_request([], active, False)
                        return
            elif now - self.stop_poll > 1.:
                self.listing.remove_pending_request(self.verify_stop)
                self.verify_stop = None
        if now - self.stop_confirmed > 1.2:
            self.switched = False
        if self.verify_stop is None and now - self.stop_poll >= .5 and self.listing.service_is_ready():
            self.verify_stop = self.listing.call_async(ListControllers.Request())
            self.stop_poll = now

    def tick(self):
        with self.lock:
            now=time.monotonic()
            if self.ready:
                if self.health_query and self.health_query.done():
                    try:
                        active={c.name for c in self.health_query.result().controller if c.state=='active'}
                        if not set(ACTUATORS)<=active: self.latch('Controller inactive or missing')
                    except Exception: self.latch('Controller health query failed')
                    self.health_query=None
                if self.health_query and now-self.health_poll>1.5: self.latch('Controller manager heartbeat timeout')
                if self.health_query is None and now-self.health_poll>.45:
                    self.health_poll=now
                    self.health_query=self.listing.call_async(ListControllers.Request())
            if self.ready and not self.recent(): self.latch('Joint or supervisor heartbeat timeout')
            if self.ready and self.mode in TRAVEL and not self.stowed(): self.latch('Unsafe transport posture')
            if self.ready and self.mode in TRAVEL and now-self.scan_time>.5: self.latch('Scan timeout')
            x=z=0.
            if self.ready and self.mode in TRAVEL and now-self.last_velocity<.20:
                x=max(-.24,min(.24,self.cmd.linear.x))
                z=max(-.65,min(.65,self.cmd.angular.z))
                scan=self.scan
                # Scanner is forward of the deck. Only consider rays toward travel.
                if scan and any(scan.range_min<r<.30 for i,r in enumerate(scan.ranges)
                                if abs(scan.angle_min+i*scan.angle_increment)<1.3) and x>0:
                    x=z=0.
            if self.ready or not self.switched: self.emit(x,z)
            if not self.ready and not self.resetting:
                self.observe_stop(now)
            status='READY' if self.ready else ('RECOVERING' if self.resetting else 'EMERGENCY_STOP')
            detail=self.reason
            if status=='EMERGENCY_STOP': detail+=', controllers '+('inactive' if self.switched else 'awaiting acknowledgement')
            self.status.publish(String(data=status+' '+detail))

def main():
    rclpy.init()
    node=Safety()
    executor=MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try: executor.spin()
    finally: executor.shutdown(); node.destroy_node(); rclpy.try_shutdown()
