"""Read-only project audit. Standard library only, no ROS imports or subprocesses."""
import ast
import itertools
import json
import math
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET
from mesh import ROOT, placed, rotate
from clearance import review

SRC=ROOT/'src'
def read(path): return json.loads(path.read_text())
def nums(s): return list(map(float,s.split()))
def check(ok,detail):
    if not ok: raise ValueError(detail)

def description():
    fragments=[]
    def part(path):
        for e in ET.parse(path).getroot():
            if e.tag=='{http://www.ros.org/wiki/xacro}include':
                pkg,rel=re.fullmatch(r'\$\(find (dume_\w+)\)/(.+)',e.get('filename')).groups()
                part(SRC/pkg/rel)
            else: fragments.append(e)
    part(SRC/'dume_description/urdf/dume.urdf.xacro')
    return fragments

def world_point(name,p,parents,angles):
    while name in parents:
        joint=parents[name]
        axis=joint.find('axis')
        if axis is not None:
            r=tuple(a*angles.get(joint.get('name'),0.) for a in nums(axis.get('xyz')))
            p=rotate(p,r)
        orig=joint.find('origin')
        p=placed(p,nums(orig.get('xyz')),nums(orig.get('rpy')))
        name=joint.find('parent').get('link')
    return p

def check_workstation(spec,parents):
    registry=read(SRC/'dume_simulation/config/objects.json')
    block=next(p for p in registry if p['id']=='calibration_block')
    pitch=block['approach_pitch_rad']
    bx,by,heading=read(SRC/'dume_navigation/config/stations.json')['workbench']
    shoulder=world_point('shoulder_cradle',(0,0,0),parents,{})
    # Neutral lateral roll admits an analytic two-link solution in the radial
    # plane. Include the wrist stack and the eccentric palm-to-tool offset.
    def offset(name): return nums(parents[name].find('origin').get('xyz'))
    upper=offset('upper_arm_link')[2]+offset('elbow_link')[2]
    fore=offset('wrist_link')[2]
    hand=sum(offset(name)[2] for name in ('wrist_carrier','tool_flange','palm_link','tool0'))
    pad=offset('tool0')[0]
    index=nums(parents['elbow_link'].find('origin').get('rpy'))[1]
    sx,sy,_=placed(shoulder,(bx,by,0),(0,0,heading))
    fixtures=read(SRC/'dume_motion_planning/config/workshop.json')
    nest=next(f for f in fixtures if f['id']=='placement_nest_0')
    target=[*nest['xyz'][:2],nest['xyz'][2]+nest['size'][2]/2+.0225]
    for point,heights in [(block['initial_xyz'],(.11,.003,.063)),(target,(.005,.09))]:
        for lift in heights:
            x,y,z=point
            yaw=math.atan2(y-sy,x-sx)-heading
            dx=math.hypot(x-sx,y-sy)-hand*math.sin(pitch)-pad*math.cos(pitch)
            dz=z+lift-shoulder[2]-hand*math.cos(pitch)+pad*math.sin(pitch)
            elbow=math.acos((dx*dx+dz*dz-upper*upper-fore*fore)/(2*upper*fore))
            angle=math.atan2(dx,dz)-math.atan2(fore*math.sin(elbow),upper+fore*math.cos(elbow))
            q=dict(zip(spec['joints']['arm'],[yaw,angle,0,elbow-index,pitch-angle-elbow,0,0]))
            for j,v in q.items():
                check(spec['limits'][j]['lower']<=v<=spec['limits'][j]['upper'],'Nominal nest reach at '+j)
            tcp=placed(world_point('tool0',(0,0,0),parents,q),(bx,by,0),(0,0,heading))
            check(math.dist(tcp,(x,y,z+lift))<.001,'Workbench transform mismatch')
    print('Nominal nest approach, lift and release endpoints have in-limit analytic IK.')

def main():
    for p in ROOT.rglob('*.py'):
        if not any(x in p.parts for x in ('build','install','log')): ast.parse(p.read_text(),filename=str(p),feature_version=(3,12))
    packages={p.parent.name:ET.parse(p).getroot() for p in SRC.glob('*/package.xml')}
    for name,pkg in packages.items():
        check(pkg.findtext('name')==name,name)
        for dep in pkg.findall('exec_depend'):
            if dep.text.startswith('dume_'): check(dep.text in packages,dep.text)
        cmake=SRC/name/'CMakeLists.txt'
        if cmake.exists():
            for dirs in re.findall(r'install\(DIRECTORY (.*?) DESTINATION',cmake.read_text()):
                for d in dirs.split(): check((cmake.parent/d).is_dir(),d)
    assistant = SRC/'dume_assistant'
    setup = ast.parse((assistant/'setup.py').read_text())
    call = next(node for node in ast.walk(setup) if isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name) and node.func.id == 'setup')
    entries = ast.literal_eval(next(kw.value for kw in call.keywords if kw.arg == 'entry_points'))
    executables = set()
    for entry in entries['console_scripts']:
        executable, target = (part.strip() for part in entry.split('='))
        module, function = target.split(':')
        tree = ast.parse((assistant / (module.replace('.', '/') + '.py')).read_text())
        check(any(isinstance(node, ast.FunctionDef) and node.name == function for node in tree.body), entry)
        check(executable not in executables, 'Duplicate entry point ' + executable)
        executables.add(executable)
    check('startup_check' in executables, 'Missing stopped-graph check')
    print(f'{len(executables)} installed operator and system entry points resolve in source.')
    xml=description()
    links={e.get('name'):e for e in xml if e.tag=='link'}
    joints={e.get('name'):e for e in xml if e.tag=='joint'}
    parents={j.find('child').get('link'):j for j in joints.values()}
    check(len(links)==1+len(joints)==1+len(parents),'Tree cardinality')
    check(set(links)-set(parents)=={'base_footprint'},'Root link')
    total=0.
    for child,elem in links.items():
        seen=set()
        while child in parents:
            check(child not in seen,'TF cycle')
            seen.add(child)
            child=parents[child].find('parent').get('link')
            check(child in links,'Missing parent '+child)
        check(child=='base_footprint','Orphan link')
        inertia=elem.find('inertial')
        if elem.find('visual') is None: continue
        check(inertia is not None and elem.find('collision') is not None,elem.get('name'))
        total+=float(inertia.find('mass').get('value'))
        I=inertia.find('inertia')
        a,b,c,d,e,f=[float(I.get(k)) for k in ('ixx','iyy','izz','ixy','ixz','iyz')]
        check(a>0 and a*b>d*d and a*b*c+2*d*e*f-a*f*f-b*e*e-c*d*d>0,'Tensor '+elem.get('name'))
        uri=elem.find('.//mesh').get('filename').removeprefix('package://')
        check((SRC/uri).is_file(),uri)
    spec=read(SRC/'dume_assistant/config/robot.json')
    srdf=ET.parse(SRC/'dume_motion_planning/config/dume.srdf').getroot()
    control=next(e for e in xml if e.tag=='ros2_control')
    cfg=read(SRC/'dume_control/config/controllers.yaml')
    mctrl=read(SRC/'dume_motion_planning/config/moveit_controllers.yaml')
    lim=read(SRC/'dume_motion_planning/config/joint_limits.yaml')['joint_limits']
    commanded={j.get('name'):j for j in control.findall('joint')}
    movable={n for n,j in joints.items() if j.get('type')!='fixed'}
    check(commanded.keys()==movable==spec['limits'].keys(),'Actuator coverage')
    flat=[j for group in spec['joints'].values() for j in group]
    check(len(flat)==len(set(flat)) and set(flat)==movable,'Overlapping actuator ownership')
    for group,names in spec['joints'].items():
        params=cfg[group+'_controller']['ros__parameters']
        if group=='base':
            check(set(params['left_wheel_names']+params['right_wheel_names'])==set(names),'Wheel assignment')
            continue
        check(names==mctrl[group+'_controller']['joints']==params['joints'],'Trajectory order')
        for name in names:
            cmd=commanded[name].find('command_interface')
            check([cmd.get('name')]==params['command_interfaces'],name)
            limit=joints[name].find('limit')
            check(float(limit.get('velocity'))==lim[name]['max_velocity'],name)
            for k in ('lower','upper','velocity','effort'):
                check(float(limit.get(k))==spec['limits'][name][k],name)
    for state in srdf.findall('group_state'):
        group=state.get('group')
        values=spec['poses'][group][state.get('name')]
        for elem,j,v in zip(state.findall('joint'),spec['joints'][group],values,strict=True):
            check(elem.get('name')==j and float(elem.get('value'))==v and spec['limits'][j]['lower']<=v<=spec['limits'][j]['upper'],j)
    sdf=ET.parse(SRC/'dume_simulation/worlds/workshop.sdf').getroot()
    models={m.get('name'):m for m in sdf.findall('world/model')}
    for obj in read(SRC/'dume_simulation/config/objects.json'):
        m=models[obj['id']]
        check(m.findtext('static')=='false' and float(m.findtext('link/inertial/mass'))==obj['mass_kg'],obj['id'])
        check(len(obj['geometry'])==len(m.findall('link/collision')),obj['id'])
    for p in SRC.rglob('*.json'): read(p)
    meshes=list((SRC/'dume_description/assets/meshes').rglob('*.dae'))
    ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
    for path in meshes:
        dae=ET.parse(path)
        for tri in dae.findall('.//c:triangles',ns):
            indices=tri.findtext('c:p',namespaces=ns).split()
            check(len(indices)==int(tri.get('count'))*6,path.name)
    binary=(SRC/'dume_description/assets/visual/dume.glb').read_bytes()
    check(struct.unpack('<4sII',binary[:12])==(b'glTF',2,len(binary)),'GLB header')
    for link in srdf.findall('disable_collisions'):
        check({link.get('link1'),link.get('link2')}<=set(links),'SRDF collision pair')
    bridges=read(SRC/'dume_simulation/config/bridge.yaml')
    for gz in [e for e in xml if e.tag=='gazebo' and e.find('sensor/contact') is not None]:
        name=gz.get('reference')
        check(gz.findtext('.//contact/collision')==links[name].find('collision').get('name')+'_collision',name)
        check(any(b['gz_topic_name']==gz.findtext('sensor/topic') for b in bridges),name)
    for doc in [ROOT/'README.md',*(ROOT/'docs').glob('*.md')]:
        if not doc.exists(): continue
        for url in re.findall(r'\]\(([^) ]+)\)',doc.read_text()):
            if '://' not in url and not url.startswith('#'): check((doc.parent/url.split('#')[0]).exists(),str(doc)+': '+url)
    print(f'{len(packages)} packages, {len(links)} links, {len(joints)} joints, {len(movable)} actuators, {len(meshes)} visual meshes.')
    check_workstation(spec,parents)
    for group,poses in spec['poses'].items():
        for values in poses.values():
            review(links,parents,dict(zip(spec['joints'][group],values)),world_point)
    # Quasi-static gravity-only calculation from authored inertial origins.
    for name,angles in spec['poses']['arm'].items():
        q=dict(zip(spec['joints']['arm'],angles))
        moments=[0.]*3
        for link,elem in links.items():
            inert=elem.find('inertial')
            if inert is None: continue
            p=world_point(link,nums(inert.find('origin').get('xyz')),parents,q)
            m=float(inert.find('mass').get('value'))
            moments=[v+m*x for v,x in zip(moments,p)]
        tcp=world_point('tool0',(0,0,0),parents,q)
        payload=.064
        com=[(v+payload*x)/(total+payload) for v,x in zip(moments,tcp)]
        margin=min(.20-abs(com[0]),.23-abs(com[1]))
        check(margin>.05,'Nominal static support margin '+name)
        print(f'{name:11} mass {total:.3f} kg  CoM {tuple(round(v,3) for v in com)} m  margin {margin:.3f} m')
    print('Source and asset checks complete. All runtime scenarios NOT RUN.')

if __name__=='__main__': main()
