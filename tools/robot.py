"""Mechanical source of truth. Run with a stock Python interpreter to export assets."""
import json
import math
import xml.etree.ElementTree as E
from pathlib import Path
import components as c
from mesh import ASSETS, ROOT, Mesh, FINISH

SRC=ROOT/'src'
DESC=SRC/'dume_description'
parts={}
nodes={}
groups={name:[] for name in ('base','arm','head','hand')}
modules={}
limits={}
XNS='http://www.ros.org/wiki/xacro'
E.register_namespace('xacro',XNS)

def numbers(values):
    return ' '.join(f'{v:.8g}' for v in values)

def write_xml(path, elem):
    path.parent.mkdir(parents=True,exist_ok=True)
    E.indent(elem,space='  ')
    E.ElementTree(elem).write(path,encoding='utf-8',xml_declaration=True)

def write_json(path,data):
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')

def sub(parent,tag,**attrs):
    return E.SubElement(parent,tag,attrs)

def module(name):
    if name not in modules: modules[name]=E.Element('robot',name='dume')
    return modules[name]

def box(x,y,z,at=(0,0,0)):
    return ('box',(x,y,z),at)

def cyl(r,h,at=(0,0,0),axis='z'):
    return ('cylinder_'+axis,(r,h),at)

def link(section,name,visual,mass=0,shapes=(),weights=None):
    elem=sub(module(section),'link',name=name)
    if visual:
        key,mesh=visual
        if key not in parts:
            parts[key]=mesh
            mesh.dae(ASSETS/'meshes'/(key+'.dae'))
        geom=sub(sub(elem,'visual',name=name+'_assembly'),'geometry')
        sub(geom,'mesh',filename='package://dume_description/assets/meshes/'+key+'.dae')
    if shapes:
        # Allocate measured component masses here when available. Uniform-density
        # box/cylinder inertias, principal axes parallel to the link axes.
        fractions=weights or [1/len(shapes)]*len(shapes)
        assert abs(sum(fractions)-1)<1e-6 and mass>0
        com=[sum(f*s[2][i] for f,s in zip(fractions,shapes)) for i in range(3)]
        diag=[0,0,0]
        off=[0,0,0]
        for index,((kind,size,at),f) in enumerate(zip(shapes,fractions)):
            obj=sub(elem,'collision',name=f'{name}_collision_{index}')
            rpy={'cylinder_y':(math.pi/2,0,0),'cylinder_x':(0,math.pi/2,0)}.get(kind,(0,0,0))
            sub(obj,'origin',xyz=numbers(at),rpy=numbers(rpy))
            geom=sub(obj,'geometry')
            m=mass*f
            if kind=='box':
                sub(geom,'box',size=numbers(size))
                inertia=[m*sum(v*v for j,v in enumerate(size) if j!=i)/12 for i in range(3)]
            else:
                rad,h=size
                sub(geom,'cylinder',radius=str(rad),length=str(h))
                inertia=[m*(3*rad**2+h**2)/12]*3
                inertia['xyz'.index(kind[-1])]=m*rad**2/2
            d=[x-y for x,y in zip(at,com)]
            for i in range(3): diag[i]+=inertia[i]+m*sum(v*v for j,v in enumerate(d) if j!=i)
            for i,(a,b) in enumerate([(0,1),(0,2),(1,2)]): off[i]-=m*d[a]*d[b]
        iner=sub(elem,'inertial')
        sub(iner,'origin',xyz=numbers(com))
        sub(iner,'mass',value=str(mass))
        sub(iner,'inertia',**{k:f'{v:.10g}' for k,v in zip(('ixx','iyy','izz','ixy','ixz','iyz'),diag+off)})
    if shapes: sub(sub(module(section),'gazebo',reference=name),'selfCollide').text='true'
    nodes[name]={'visual':visual[0] if visual else None,'mass':mass,'com':com if shapes else [0]*3}
    return name

def joint(section,name,parent,child,xyz=(0,0,0),rpy=(0,0,0),axis=None,bounds=None,group=None):
    typ='fixed' if not axis else ('continuous' if group=='base' else 'revolute')
    elem=sub(module(section),'joint',name=name,type=typ)
    sub(elem,'parent',link=parent)
    sub(elem,'child',link=child)
    sub(elem,'origin',xyz=numbers(xyz),rpy=numbers(rpy))
    nodes[child].update(parent=parent,xyz=xyz,rpy=rpy,axis=axis,joint=name)
    if axis:
        low,high,speed,torque,accel=bounds
        sub(elem,'axis',xyz=numbers(axis))
        attrs={'velocity':str(speed),'effort':str(torque)}
        if typ=='revolute': attrs.update(lower=str(low),upper=str(high))
        sub(elem,'limit',**attrs)
        sub(elem,'dynamics',damping=str({'hand':.012,'arm':.6,'head':.1,'base':.04}[group]),friction='0.001')
        groups[group].append(name)
        limits[name]={'lower':low,'upper':high,'velocity':speed,'effort':torque,'acceleration':accel}
    return child

def fixed(sec,parent,name,xyz,visual=None,mass=0,shapes=(),rpy=(0,0,0),weights=None):
    link(sec,name,visual,mass,shapes,weights)
    return joint(sec,name+'_mount',parent,name,xyz,rpy)

def create():
    link('base','base_footprint',None)
    fixed('base','base_footprint','base_link',(0,0,.095),('chassis/ladder_deck',c.chassis()),25,
          [box(.55,.37,.072,(0,0,.023)),box(.61,.392,.080,(0,0,.112))],weights=[.72,.28])
    wheel=c.wheel()
    for end,x in [('front',.20),('rear',-.20)]:
        for side,y in [('left',.23),('right',-.23)]:
            name=f'{end}_{side}_wheel'
            link('base',name,('wheels/lugged_drive',wheel),1.35,[cyl(.095,.078,axis='y')])
            joint('base',name+'_joint','base_link',name,(x,y,0),axis=(0,1,0),bounds=(None,None,6.,14.,8.),group='base')
            gz=sub(module('base'),'gazebo',reference=name)
            sub(gz,'mu1').text='0.9'
            sub(gz,'mu2').text='0.75'
    fixed('body','base_link','body_link',(0,0,.153),('body/compute_bay',c.body()),6.1,
          [box(.38,.322,.282,(-.013,0,.141)),cyl(.025,.031,(-.104,-.089,.302))],weights=[.99,.01])
    fixed('body','body_link','arm_base_link',(.040,-.085,.282),('shoulder/load_bridge',c.support()),1.8,[box(.142,.13,.11,(0,0,.055))])
    fixed('head','body_link','mast_link',(-.148,.094,.282),('head/extrusion',c.mast()),.82,[box(.061,.064,.39,(0,0,.195))])
    pan=c.gearbox(.041,.040,(0,0,0))
    for y in [-.060,.060]: pan.rod((0,y*.40,0),(0,y,.046),.010,'aluminium')
    link('head','neck_link',('head/azimuth_yoke',pan),.36,[box(.084,.137,.058,(0,0,.016))])
    joint('head','head_pan','mast_link','neck_link',(0,0,.404),axis=(0,0,1),bounds=(-2.1,2.1,.65,4.,1.2),group='head')
    link('head','head_link',('head/triview',c.head()),.59,[box(.12,.206,.086,(.012,0,0))])
    joint('head','head_tilt','neck_link','head_link',(0,0,.053),axis=(0,1,0),bounds=(-.55,1.05,.65,4.,1.2),group='head')
    fixed('head','head_link','camera_link',(.076,0,.005))
    fixed('head','camera_link','camera_optical_frame',(0,0,0),rpy=(-math.pi/2,0,-math.pi/2))
    lidar=c.gearbox(.034,.042,(0,0,0))
    fixed('head','base_link','laser_link',(.246,0,.193),('sensors/lidar',lidar),.19,[cyl(.034,.042)])
    arm=[
        ('shoulder_yaw','shoulder_link','shoulder/turret',(0,0,.126),(0,0,1),.042,.065,1.0,(-2.65,2.65,.65,68.,.75)),
        ('shoulder_pitch','shoulder_cradle','shoulder/cradle',(0,0,.064),(0,1,0),.047,.068,1.18,(-1.45,1.45,.62,72.,.70)),
        ('shoulder_roll','upper_arm_link','arm/humerus',(0,0,.056),(1,0,0),.041,.255,1.62,(-1.15,1.15,.65,54.,.75)),
        ('elbow_flex','elbow_link','elbow/forearm',(0,0,.255),(0,1,0),.034,.235,1.13,(-2.58,.08,.74,42.,.86)),
        ('wrist_pitch','wrist_link','wrist/pitch',(0,0,.235),(0,1,0),.026,.041,.34,(-1.22,1.22,.90,10.,1.2)),
        ('wrist_yaw','wrist_carrier','wrist/deviation',(0,0,.043),(1,0,0),.023,.037,.24,(-1.20,1.20,.90,8.,1.2)),
        ('wrist_roll','tool_flange','wrist/flange',(0,0,.037),(0,0,1),.022,.030,.19,(-2.90,2.90,1.,6.,1.4))]
    parent='arm_base_link'
    for j,name,key,at,axis,r,h,mass,bounds in arm:
        axial='xyz'[axis.index(1)]
        mesh=c.gearbox(r,h,{'x':c.FRONT,'y':c.AXLE,'z':(0,0,0)}[axial])
        shapes=[cyl(r,h,axis=axial)]
        if name in ('upper_arm_link','elbow_link'):
            mesh=c.boom(h,r)
            shapes=[cyl(r,r*1.58,axis=axial),box(r*1.55,r*1.50,h*.83,(0,0,h*.53))]
        link('arm',name,(key,mesh),mass,shapes,[.47,.53] if len(shapes)>1 else None)
        parent=joint('arm',j,parent,name,at,(0,2.62 if j=='elbow_flex' else 0,0),axis,bounds,'arm')
    fixed('hand',parent,'palm_link',(0,0,.016),('hand/palm',c.palm()),.41,[box(.046,.092,.090,(0,0,.045))])
    fixed('hand','palm_link','tool0',(.033,0,.093))
    thumb=c.gearbox(.011,.018,c.FRONT)
    link('hand','thumb_saddle',('hand/opposition',thumb),.031,[cyl(.011,.018,axis='x')])
    joint('hand','thumb_opposition','palm_link','thumb_saddle',(.033,.052,.037),(-.70,0,0),(1,0,0),(-.40,.85,.7,.8,1.2),'hand')
    for digit,y,lengths,w in [('thumb',0,[.034,.025,.021],.019),('index',.033,[.040,.025,.020],.017),
                              ('middle',.011,[.044,.028,.020],.018),('ring',-.011,[.040,.025,.019],.017),
                              ('little',-.033,[.033,.021,.017],.015)]:
        parent='thumb_saddle' if digit=='thumb' else 'palm_link'
        at=(.005,0,.008) if digit=='thumb' else (0,y,.088)
        for i,(segment,length) in enumerate(zip(('proximal','middle','distal'),lengths)):
            name=digit+'_'+segment
            mesh=c.phalanx(length,w)
            link('hand',name,('fingers/'+name,mesh),length*w*26,[box(w,w,length,(0,0,length/2))])
            # Thumb flexion sweeps from the radial edge across the palm.
            rpy=(0,.65,-1.10) if digit=='thumb' and i==0 else (0,0,0)
            joint('hand',name+'_joint',parent,name,at,rpy,(0,1,0),(0,1.32,.85,.42 if i==0 else .23,1.4),'hand')
            at=(0,0,length)
            parent=name
            if segment=='distal':
                gz=sub(module('hand'),'gazebo',reference=name)
                for tag,value in [('mu1','1.1'),('mu2','1.1'),('kp','45000'),('kd','5')]: sub(gz,tag).text=value
                s=sub(gz,'sensor',name=digit+'_pad',type='contact')
                sub(s,'always_on').text='true'
                sub(s,'update_rate').text='100'
                sub(s,'topic').text='/dume/contact/'+digit
                sub(sub(s,'contact'),'collision').text=name+'_collision_0_collision'

def export():
    create()
    for name,elem in modules.items(): write_xml(DESC/'urdf'/(name+'.xacro'),elem)
    main=E.Element('robot',name='dume')
    for name in [*modules,'sensors']:
        sub(main,'{'+XNS+'}include',filename='$(find dume_description)/urdf/'+name+'.xacro')
    sub(main,'{'+XNS+'}include',filename='$(find dume_control)/urdf/control.xacro')
    write_xml(DESC/'urdf/dume.urdf.xacro',main)
    export_control()
    export_semantics()
    write_json(ASSETS/'materials/finishes.json',FINISH)

def export_control():
    root=E.Element('robot',name='dume')
    system=sub(root,'ros2_control',name='GazeboSystem',type='system')
    sub(sub(system,'hardware'),'plugin').text='gz_ros2_control/GazeboSimSystem'
    configs={}
    manager={'update_rate':100}
    manager['joint_state_broadcaster']={'type':'joint_state_broadcaster/JointStateBroadcaster'}
    for group,joints in groups.items():
        name=group+'_controller'
        manager[name]={'type':'diff_drive_controller/DiffDriveController' if group=='base' else 'joint_trajectory_controller/JointTrajectoryController'}
        for j in joints:
            elem=sub(system,'joint',name=j)
            interface={'base':'velocity','hand':'effort'}.get(group,'position')
            cmd=sub(elem,'command_interface',name=interface)
            lim=limits[j]
            lo,hi=(-lim['velocity'],lim['velocity']) if group=='base' else (lim['lower'],lim['upper'])
            if interface=='effort': lo,hi=-lim['effort'],lim['effort']
            for k,v in [('min',lo),('max',hi)]: sub(cmd,'param',name=k).text=str(v)
            sub(sub(elem,'state_interface',name='position'),'param',name='initial_value').text='0.0'
            sub(elem,'state_interface',name='velocity')
        if group=='base':
            cfg={'left_wheel_names':[j for j in joints if 'left' in j],'right_wheel_names':[j for j in joints if 'right' in j],
                 'wheel_separation':.46,'wheel_radius':.095,'base_frame_id':'base_footprint','odom_frame_id':'odom','tf_frame_prefix_enable':False,
                 'publish_rate':50.,'cmd_vel_timeout':.25,'open_loop':False,'enable_odom_tf':True,
                 'pose_covariance_diagonal':[.015,.025,1e3,1e3,1e3,.04],'twist_covariance_diagonal':[.03,.05,1e3,1e3,1e3,.08]}
            for axis,speed,acc in [('linear.x',.24,.32),('angular.z',.65,.8)]:
                for key,val in [('max_velocity',speed),('min_velocity',-speed),('max_acceleration',acc),('max_deceleration',-acc)]:
                    cfg[axis+'.'+key]=val
        else:
            cfg={'joints':joints,'command_interfaces':[interface],'state_interfaces':['position','velocity'],'allow_partial_joints_goal':False}
        if group in ('arm','head'):
            cfg['constraints']={'goal_time':1.0,'stopped_velocity_tolerance':0.035,
                                **{j:{'trajectory':0.15,'goal':0.025} for j in joints}}
        if group=='hand':
            cfg['gains']={j:{'p':1.2,'d':0.045,'i':0.0,'u_clamp_max':limits[j]['effort'],'u_clamp_min':-limits[j]['effort']} for j in joints}
        configs[name]={'ros__parameters':cfg}
    plug=sub(sub(root,'gazebo'),'plugin',filename='libgz_ros2_control-system.so',name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    sub(plug,'parameters').text='$(find dume_control)/config/controllers.yaml'
    write_xml(SRC/'dume_control/urdf/control.xacro',root)
    write_json(SRC/'dume_control/config/controllers.yaml',{'controller_manager':{'ros__parameters':manager},**configs})

def export_semantics():
    srdf=E.Element('robot',name='dume')
    sub(srdf,'virtual_joint',name='mobile_root',type='planar',parent_frame='odom',child_link='base_footprint')
    sub(sub(srdf,'group',name='arm'),'chain',base_link='arm_base_link',tip_link='tool0')
    for g in ['head','hand','arm_hand']:
        group=sub(srdf,'group',name=g)
        if g=='arm_hand':
            for subgroup in ['arm','hand']: sub(group,'group',name=subgroup)
        else:
            for j in groups[g]: sub(group,'joint',name=j)
    arm={'home':[0]*7,'safe':[0]*7,'rest':[0,-.08,0,-.12,.05,0,0],
         'ready':[0,.17,0,-.70,-.16,0,0],'reach':[0,.65,0,-1.65,-.24,0,0],
         'pick':[0,.88,0,-1.02,.46,0,0],'place':[.28,.72,0,-1.09,.30,0,.1],
         'inspection':[.25,-.12,-.08,-1.10,-.33,.20,.12]}
    hand={}
    for pose,angles in {'open':(0,0,0),'release':(0,0,0),'fist':(.98,1.15,1.08),'power':(.86,.98,.82),
                        'pinch':(.67,.54,.48),'precision':(.43,.48,.36),'three_finger':(.70,.78,.58)}.items():
        vals=[.55 if pose not in ('open','release') else 0.]
        for digit in ('thumb','index','middle','ring','little'):
            active=pose not in ('pinch','precision','three_finger') or digit in ('thumb','index') or (pose=='three_finger' and digit=='middle')
            vals.extend(tuple(v*.62 for v in angles) if digit=='thumb' else angles if active else (0.,0.,0.))
        hand[pose]=vals
    for group,poses in [('arm',arm),('hand',hand)]:
        for pose,values in poses.items():
            state=sub(srdf,'group_state',name=pose,group=group)
            for j,v in zip(groups[group],values): sub(state,'joint',name=j,value=str(v))
    for child,info in nodes.items():
        if 'parent' in info:
            sub(srdf,'disable_collisions',link1=info['parent'],link2=child,reason='Adjacent')
    config=SRC/'dume_motion_planning/config'
    write_xml(config/'dume.srdf',srdf)
    jlimits={j:{'has_velocity_limits':True,'max_velocity':l['velocity'],'has_acceleration_limits':True,'max_acceleration':l['acceleration']} for j,l in limits.items() if j not in groups['base']}
    write_json(config/'joint_limits.yaml',{'joint_limits':jlimits})
    write_json(config/'moveit_controllers.yaml',{'controller_names':[g+'_controller' for g in ['arm','hand','head']],
        **{g+'_controller':{'type':'FollowJointTrajectory','action_ns':'follow_joint_trajectory','default':True,'joints':groups[g]} for g in ['arm','hand','head']}})
    write_json(SRC/'dume_assistant/config/robot.json',{'joints':groups,'limits':limits,'poses':{'arm':arm,'hand':hand}})

if __name__=='__main__': export()
