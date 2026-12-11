"""Local text and keyboard clients; speech frontends may submit the same task action."""
import curses
import json
import sys
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger
from dume_interfaces.action import WorkshopTask
from .common import config

class Operator(Node):
    def __init__(self):
        super().__init__('dume_operator')
        self.tasks=ActionClient(self,WorkshopTask,'/dume/task')
        self.stop=self.create_client(Trigger,'/dume/safety/stop')
        self.cancel=self.create_client(Trigger,'/dume/cancel')
        self.message='Waiting for input'
        self.done=False
        self.success=False

    def send(self,command):
        self.done=False
        if command in ('cancel','estop','stop everything'):
            service=self.cancel if command=='cancel' else self.stop
            if not service.service_is_ready():
                self.finish(False,'Service unavailable')
                return
            future=service.call_async(Trigger.Request())
            future.add_done_callback(lambda f:self.finish(f.result().success,f.result().message))
        elif self.tasks.server_is_ready():
            self.message='Requested '+command
            f=self.tasks.send_goal_async(WorkshopTask.Goal(command=command),feedback_callback=self.feedback)
            f.add_done_callback(self.accepted)
        else: self.finish(False,'Task server unavailable')

    def accepted(self,f):
        handle=f.result()
        if not handle.accepted: self.finish(False,'Another task has control'); return
        handle.get_result_async().add_done_callback(self.result)

    def result(self,f):
        r=f.result().result
        self.finish(r.success,r.detail)

    def feedback(self,msg): self.message=msg.feedback.state+'  '+msg.feedback.stage
    def finish(self,ok,text): self.success,self.message,self.done=ok,text,True

def command():
    rclpy.init()
    n=Operator()
    try:
        args=rclpy.utilities.remove_ros_args(sys.argv)[1:]
        if not args: raise SystemExit('Usage: ros2 run dume_assistant command "arm ready"')
        if not n.tasks.wait_for_server(timeout_sec=3.) and ' '.join(args) not in ('estop','stop everything','cancel'):
            raise SystemExit('Task server unavailable')
        n.send(' '.join(args))
        while rclpy.ok() and not n.done: rclpy.spin_once(n,timeout_sec=.1)
        print(n.message)
        if not n.success: raise SystemExit(1)
    except KeyboardInterrupt:
        if n.cancel.service_is_ready(): rclpy.spin_until_future_complete(n,n.cancel.call_async(Trigger.Request()),timeout_sec=1.)
    finally: n.destroy_node(); rclpy.try_shutdown()

def keyboard():
    rclpy.init()
    n=Operator()
    path=n.declare_parameter('keymap','').value
    keys=json.loads(Path(path).read_text()) if path else config('dume_assistant','keys.json')
    def loop(win):
        win.timeout(40)
        win.keypad(True)
        speed=1.
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=0.)
            win.erase()
            rows,cols=win.getmaxyx()
            for i,line in enumerate(['D.U.M-E   |   keyboard control','WASD/QE drive   Space emergency stop   Esc cancel   Ctrl-C exit',
                                     f'Speed {speed:.1f}x',n.message]):
                if i<rows-1 and cols>1: win.addnstr(i,0,line,cols-1)
            win.refresh()
            k=win.getch()
            if k==-1: continue
            key='ESC' if k==27 else chr(k) if 0<=k<128 else curses.keyname(k).decode()
            action=keys.get(key)
            if action in ('faster','slower'): speed=max(.25,min(2.,speed+(.25 if action=='faster' else -.25)))
            elif action:
                if action.startswith('drive '):
                    _,x,z=action.split()
                    action=f'drive {float(x)*speed:.4f} {float(z)*speed:.4f}'
                n.send(action)
    try: curses.wrapper(loop)
    except KeyboardInterrupt: pass
    finally:
        if n.cancel.service_is_ready(): rclpy.spin_until_future_complete(n,n.cancel.call_async(Trigger.Request()),timeout_sec=1.)
        n.destroy_node()
        rclpy.try_shutdown()
