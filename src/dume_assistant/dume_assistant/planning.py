"""Build MoveIt requests for the stationary robot in the registered workshop."""
import math
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, CollisionObject,
    Constraints, JointConstraint, OrientationConstraint, PlanningSceneComponents, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from .common import config

def pose(xyz,rotation=(0.,0.,0.,1.)):
    p=Pose()
    p.position.x,p.position.y,p.position.z=map(float,xyz)
    p.orientation=Quaternion(**dict(zip(('x','y','z','w'),map(float,rotation))))
    return p

def primitive(kind,size):
    p=SolidPrimitive()
    p.type=p.BOX if kind=='box' else p.CYLINDER
    p.dimensions=list(map(float,size if kind=='box' else [size[1],size[0]]))
    return p

def scene_object(name,frame,parts,origin):
    obj=CollisionObject(id=name)
    obj.header.frame_id=frame
    obj.operation=obj.ADD
    obj.pose=pose(origin)
    for kind,size,xyz in parts:
        obj.primitives.append(primitive(kind,size))
        obj.primitive_poses.append(pose(xyz))
    return obj

class Planner:
    def __init__(self,n):
        self.n=n
        self.move=ActionClient(n,MoveGroup,'/move_action',callback_group=n.io)
        self.exec=ActionClient(n,ExecuteTrajectory,'/execute_trajectory',callback_group=n.io)
        self.apply=n.create_client(ApplyPlanningScene,'/apply_planning_scene',callback_group=n.io)
        self.get=n.create_client(GetPlanningScene,'/get_planning_scene',callback_group=n.io)
        self.valid=n.create_client(GetStateValidity,'/check_state_validity',callback_group=n.io)
        self.goal_pose=n.create_publisher(PoseStamped,'/dume/arm/target',1)
        self.scene_frame=n.declare_parameter('fixture_frame','odom').value
        self.fixtures=config('dume_motion_planning','workshop.json')
        self.registry={p['id']:p for p in config('dume_simulation','objects.json')}

        self.pending_attachment = None
        self.touch_links = ['palm_link'] + [
            digit + '_' + segment
            for digit in ('thumb', 'index', 'middle', 'ring', 'little')
            for segment in ('proximal', 'middle', 'distal')
        ]

    def registered_object(self, name, xyz):
        parts = [(p['type'], p['size'], p['xyz']) for p in self.registry[name]['geometry']]
        return scene_object(name, self.scene_frame, parts, xyz)

    def update_scene(self, attached_target=None):
        n=self.n
        req=ApplyPlanningScene.Request()
        scene=req.scene
        scene.is_diff=scene.robot_state.is_diff=True
        for obj in self.fixtures:
            scene.world.collision_objects.append(scene_object(obj['id'],self.scene_frame,
                [(obj['type'],obj['size'],[0,0,0])],obj['xyz']))
        scene.world.collision_objects.append(scene_object('floor',self.scene_frame,[('box',[8.,6.,.10],[0,0,0])],[0,0,-.056]))
        for name,prop in self.registry.items():
            if name == attached_target: continue
            xyz=n.known_locations.get(name,prop['initial_xyz'])
            if name=='calibration_block' and n.fresh_point(name,.45):
                point=n.point_in(name,self.scene_frame)
                xyz=[point.x,point.y,point.z]
            scene.world.collision_objects.append(self.registered_object(name, xyz))
        if not n.service(self.apply,req).success: raise ValueError('Workshop planning scene rejected')

    def contact_matrix(self, target):
        """Copy the current matrix into one MoveGroup goal's private scene diff."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix = self.n.service(self.get, req).scene.allowed_collision_matrix
        for name in (target, *self.touch_links):
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
        i = matrix.entry_names.index(target)
        for name in self.touch_links:
            j = matrix.entry_names.index(name)
            matrix.entry_values[i].enabled[j] = True
            matrix.entry_values[j].enabled[i] = True
        return matrix

    def is_attached(self, target):
        # A cancelled wait can leave an ApplyPlanningScene request in flight.
        # Read back the scene only after the manager has answered that request.
        pending = self.pending_attachment
        if pending is not None:
            if not pending.done():
                self.n.wait(pending, 3.)
            self.pending_attachment = None
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        robot_state = self.n.service(self.get, req).scene.robot_state
        for body in robot_state.attached_collision_objects:
            if body.object.id == target:
                if body.link_name != 'tool0':
                    raise ValueError(f'{target} is attached to unexpected link {body.link_name}')
                return True
        return False

    def set_attached(self, target, attach):
        if self.is_attached(target) == attach:
            return
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = req.scene.robot_state.is_diff = True
        body = AttachedCollisionObject(link_name='tool0')
        if attach:
            point = self.n.point_in(target, self.scene_frame)
            body.object = self.registered_object(target, [point.x, point.y, point.z])
            body.touch_links = self.touch_links
        else:
            body.object.id = target
            body.object.operation = CollisionObject.REMOVE
        # MoveIt transfers the object between the world and the robot in this
        # single operation, preserving its registered shape and orientation.
        req.scene.robot_state.attached_collision_objects.append(body)
        self.n.check()
        if not self.apply.service_is_ready():
            raise ValueError('Planning scene service unavailable')
        self.pending_attachment = self.apply.call_async(req)
        result = self.n.wait(self.pending_attachment, 3.)
        self.pending_attachment = None
        if not result.success or self.is_attached(target) != attach:
            raise ValueError('Payload planning attachment could not be confirmed')

    def plan(self,group,constraints,touch_target=None):
        goal=MoveGroup.Goal()
        req=goal.request
        req.group_name=group
        req.pipeline_id='ompl'
        req.allowed_planning_time=4.
        req.num_planning_attempts=3
        req.max_velocity_scaling_factor=.30
        req.max_acceleration_scaling_factor=.24
        req.start_state.is_diff=True
        req.goal_constraints=[constraints]
        goal.planning_options.planning_scene_diff.is_diff=True
        goal.planning_options.planning_scene_diff.robot_state.is_diff=True
        if touch_target:
            goal.planning_options.planning_scene_diff.allowed_collision_matrix = self.contact_matrix(touch_target)
        self.n.action(self.move,goal,45.,moveit=True)

    def joints(self,group,values,*,touch_target=None,closing=False):
        names=self.n.spec['joints'][group]
        if len(names)!=len(values): raise ValueError('Wrong joint vector length')
        c=Constraints()
        for j,v in zip(names,values):
            lim=self.n.spec['limits'][j]
            if not math.isfinite(v) or not lim['lower']<=v<=lim['upper']: raise ValueError('Joint limit at '+j)
            c.joint_constraints.append(JointConstraint(joint_name=j,position=float(v),tolerance_above=.008,tolerance_below=.008,weight=1.))
        self.plan(group,c,touch_target)
        actual=self.n.positions()
        tolerance=.065 if group=='hand' else .035
        if any(abs(actual[j]-v)>tolerance for j,v in zip(names,values)):
            if not (closing and touch_target and self.n.contacts(touch_target)):
                raise ValueError('Measured '+group+' posture did not reach its target')

    def grasp_orientation(self,target,x,y):
        from rclpy.time import Time
        shoulder=self.n.tf.lookup_transform(self.scene_frame,'arm_base_link',Time()).transform.translation
        yaw=math.atan2(y-shoulder.y,x-shoulder.x)/2
        pitch=self.registry[target]['approach_pitch_rad']/2
        return Quaternion(x=-math.sin(yaw)*math.sin(pitch),y=math.cos(yaw)*math.sin(pitch),
                          z=math.sin(yaw)*math.cos(pitch),w=math.cos(yaw)*math.cos(pitch))

    def cartesian(self,xyz,frame,rotation,*,touch_target=None):
        c=Constraints()
        marker=PoseStamped()
        marker.header.frame_id=frame
        marker.header.stamp=self.n.get_clock().now().to_msg()
        marker.pose=pose(xyz)
        marker.pose.orientation=rotation
        self.goal_pose.publish(marker)
        pc=PositionConstraint(link_name='tool0',weight=1.)
        pc.header.frame_id=frame
        pc.constraint_region.primitives=[primitive('box',[.009]*3)]
        pc.constraint_region.primitive_poses=[pose(xyz)]
        oc=OrientationConstraint(link_name='tool0',weight=1.)
        oc.header.frame_id=frame
        oc.orientation=rotation
        oc.absolute_x_axis_tolerance=oc.absolute_y_axis_tolerance=oc.absolute_z_axis_tolerance=.09
        c.position_constraints=[pc]
        c.orientation_constraints=[oc]
        self.plan('arm',c,touch_target)

    def replay(self,rows):
        n=self.n
        names=n.spec['joints']['arm']+n.spec['joints']['hand']
        current=n.positions()
        ref=rows[0]
        if n.held or any(r.get('held') or r.get('contacts') for r in rows):
            raise ValueError('Contact or loaded replay requires a feedback policy')
        base=n.base_sample()
        head=n.spec['joints']['head']
        def near_base(a,b):
            return bool(a and b and math.dist(a[:2],b[:2])<.015 and abs(math.remainder(a[2]-b[2],2*math.pi))<.025)
        if not near_base(base,ref['base']): raise ValueError('Reproduce the recorded base pose')
        traj=ExecuteTrajectory.Goal()
        jt=traj.trajectory.joint_trajectory
        jt.joint_names=names
        prev=None
        prior_vel=[0.]*len(names)
        for row in rows:
            if not near_base(row['base'],base) or any(abs(current[j]-row['position'][j])>.035 for j in head):
                raise ValueError('Replay requires a stationary base and head')
            values=[row['position'][j] for j in names]
            if any(not math.isfinite(v) or not n.spec['limits'][j]['lower']<=v<=n.spec['limits'][j]['upper'] for j,v in zip(names,values)):
                raise ValueError('Out-of-range recorded position')
            if prev is None:
                if max(abs(current[j]-v) for j,v in zip(names,values))>.025: raise ValueError('Start joint posture differs')
            else:
                dt=(row['stamp_ns']-previous_ns)*1e-9
                if not .015<=dt<=.22: raise ValueError('Sample timing discontinuity')
                velocity=[(v-p)/dt for v,p in zip(values,prev)]
                for j,v,last in zip(names,velocity,prior_vel):
                    lim=n.spec['limits'][j]
                    if abs(v)>lim['velocity'] or abs(v-last)/dt>lim['acceleration']:
                        raise ValueError('Recorded motion exceeds replay limits at '+j)
                prior_vel=velocity
            start=prev or [current[j] for j in names]
            steps=max(1,math.ceil(max(abs(v-p) for v,p in zip(values,start))/.015))
            for step in range(1,steps+1):
                req=GetStateValidity.Request()
                req.group_name='arm_hand'
                req.robot_state.is_diff=True
                req.robot_state.joint_state=JointState(name=names,position=[a+(b-a)*step/steps for a,b in zip(start,values)])
                if not n.service(self.valid,req).valid: raise ValueError('Replay collides with the current scene')
            elapsed=row['stamp_ns']-ref['stamp_ns']+100_000_000
            jt.points.append(JointTrajectoryPoint(positions=values,time_from_start=Duration(sec=elapsed//10**9,nanosec=elapsed%10**9)))
            prev,previous_ns=values,row['stamp_ns']
        if any(abs(v)>.025 for v in prior_vel): raise ValueError('Recording ends in motion')
        n.action(self.exec,traj,elapsed*1e-9+10,moveit=True)
