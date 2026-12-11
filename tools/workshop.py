"""One layout supplies the physical world, collision scene, object registry and map."""
from pathlib import Path
import xml.etree.ElementTree as E
from robot import SRC, write_xml, write_json, numbers, sub
from mesh import FINISH
import math

fixtures=[]
props=[]
world=E.Element('world',name='workshop')
def val(parent,tag,value): sub(parent,tag).text=str(value)
def geometry(parent,kind,size):
    geom=sub(sub(parent,'geometry'),kind)
    if kind=='box': val(geom,'size',numbers(size))
    elif kind=='cylinder':
        val(geom,'radius',size[0])
        val(geom,'length',size[1])

def item(name,parts,static=True,mass=0,origin=(0,0,0)):
    model=sub(world,'model',name=name)
    val(model,'static',str(static).lower())
    val(model,'pose',numbers((*origin,0,0,0)))
    link=sub(model,'link',name='solid')
    volumes=[]
    for index,(kind,size,at,finish) in enumerate(parts):
        volumes.append(math.prod(size) if kind=='box' else math.pi*size[0]**2*size[1])
        for tag in ('collision','visual'):
            elem=sub(link,tag,name=f'{tag}_{index}')
            val(elem,'pose',numbers((*at,0,0,0)))
            geometry(elem,kind,size)
            if tag=='collision':
                surf=sub(elem,'surface')
                ode=sub(sub(surf,'friction'),'ode')
                val(ode,'mu',.85)
                val(ode,'mu2',.85)
                contact=sub(sub(surf,'contact'),'ode')
                val(contact,'kp',80000)
                val(contact,'kd',8)
            else:
                rgb,metal,rough=FINISH.get(finish,(finish,0.12,.58))
                material=sub(elem,'material')
                val(material,'diffuse',numbers((*rgb,1)))
                val(material,'ambient',numbers((*(v*.58 for v in rgb),1)))
                pbr=sub(sub(material,'pbr'),'metal')
                val(pbr,'metalness',metal)
                val(pbr,'roughness',rough)
        if static and name!='floor':
            fixtures.append({'id':f'{name}_{index}','type':kind,'size':size,'xyz':[x+y for x,y in zip(at,origin)]})
    if not static:
        # All compound props use axis-aligned, coaxial profiles.
        masses=[mass*v/sum(volumes) for v in volumes]
        center=[sum(m*p[2][i] for m,p in zip(masses,parts))/mass for i in range(3)]
        I=[0.,0.,0.]
        for m,(kind,size,at,_) in zip(masses,parts):
            for i in range(3):
                if kind=='box': intrinsic=m*sum(v*v for j,v in enumerate(size) if j!=i)/12
                else:
                    r,h=size
                    intrinsic=m*r*r/2 if i==2 else m*(3*r*r+h*h)/12
                I[i]+=intrinsic+m*sum((a-b)**2 for j,(a,b) in enumerate(zip(at,center)) if i!=j)
        inertial=sub(link,'inertial')
        val(inertial,'pose',numbers((*center,0,0,0)))
        val(inertial,'mass',mass)
        tensor=sub(inertial,'inertia')
        for tag,num in zip(('ixx','iyy','izz','ixy','ixz','iyz'),I+[0]*3): val(tensor,tag,num)
        props.append({'id':name,'class':name.split('_')[0],'mass_kg':mass,'initial_xyz':origin,
                      'geometry':[{'type':p[0],'size':p[1],'xyz':p[2]} for p in parts]})

def panel(size,at,mat='graphite'): return ('box',size,at,mat)
def roundpart(r,h,z,mat): return ('cylinder',(r,h),(0,0,z),mat)

def table(name,origin,length,width,height):
    pieces=[panel((length,width,.052),(0,0,height-.026),'titanium')]
    for x in [-1,1]:
        for y in [-1,1]:
            pieces.append(panel((.052,.052,height-.052),(x*(length/2-.052),y*(width/2-.052),(height-.052)/2)))
    item(name,pieces,origin=origin)

def visible_detail(model_name,name,kind,size,xyz,rgb):
    """Small print, recesses and surface finishes share the fixture's rigid link."""
    link=next(m.find('link') for m in world.findall('model') if m.get('name')==model_name)
    visual=sub(link,'visual',name=name)
    val(visual,'pose',numbers((*xyz,0,0,0)))
    geometry(visual,kind,size)
    material=sub(visual,'material')
    val(material,'diffuse',numbers((*rgb,1)))
    val(material,'ambient',numbers((*(v*.75 for v in rgb),1)))
    metal=sub(sub(material,'pbr'),'metal')
    val(metal,'metalness',.17)
    val(metal,'roughness',.55)

def dress_workshop():
    for i in range(-3,4):
        visible_detail('floor','seam_x_'+str(i),'box',(.004,5.90,.0005),(i,0,-.0001),(.29,.33,.34))
    for i in range(-2,3):
        visible_detail('floor','seam_y_'+str(i),'box',(7.90,.004,.0005),(0,i,-.0001),(.29,.33,.34))
    item('test_instrument',[panel((.24,.135,.15),(0,0,.075),'graphite')],origin=(1.68,-.58,.73))
    visible_detail('test_instrument','screen','box',(.004,.085,.076),(-.121,-.009,.088),(.06,.20,.25))
    for i in range(4):
        visible_detail('test_instrument','trace_'+str(i),'box',(.005,.016,.004),(-.122,-.041+.017*i,.072+.01*(i%2)),(.06,.78,.88))
    item('solder_fixture',[panel((.12,.076,.013),(0,0,.0065),'rubber'),
                           panel((.096,.060,.003),(0,0,.016),(.12,.21,.45))],origin=(1.57,.67,.73))
    for i in range(4):
        visible_detail('solder_fixture','ic_'+str(i),'box',(.011,.014,.003),(-.031+i*.019,0,.019),(.08,.09,.1))
        for j in range(2):
            visible_detail('solder_fixture',f'pad_{i}_{j}','box',(.004,.004,.0008),(-.031+i*.019,(j-.5)*.04,.018),(.65,.49,.20))
    item('tool_board',[panel((.76,.032,.48),(0,0,.24),'titanium')],origin=(-2.7,-1.90,.83))
    for i in range(7):
        x=-.27+.088*i
        visible_detail('tool_board','shaft_'+str(i),'box',(.009,.014,.17),(x,.023,.23),(.64,.66,.67))
        visible_detail('tool_board','handle_'+str(i),'box',(.024,.025,.067),(x,.025,.33),(.72,.32,.06))
    visible_detail('computer','keyboard','box',(.32,.12,.012),(0,-.23,.767),(.12,.14,.16))

def build():
    for file,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),
                      ('sensors','Sensors'),('contact','Contact')]:
        p=sub(world,'plugin',filename='gz-sim-'+file+'-system',name='gz::sim::systems::'+name)
        if file=='physics': val(sub(p,'contacts'),'include_entity_names','true')
        if file=='sensors': val(p,'render_engine','ogre2')
    phy=sub(world,'physics',name='contact_step',type='ignored')
    val(phy,'max_step_size',.001)
    val(phy,'real_time_factor',1.)
    scene=sub(world,'scene')
    val(scene,'ambient','0.43 0.45 0.48 1')
    val(scene,'background','0.56 0.60 0.63 1')
    for i,xyz in enumerate([(-2,-1,4),(2,1,4)]):
        light=sub(world,'light',name='overhead_'+str(i),type='directional')
        val(light,'pose',numbers((*xyz,0,0,0)))
        val(light,'direction',numbers((.32 if i==0 else -.5,.18,-1)))
        val(light,'diffuse','0.78 0.80 0.84 1' if i==0 else '0.42 0.40 0.38 1')
        val(light,'cast_shadows','true')
    item('floor',[panel((8,6,.10),(0,0,-.05),(.38,.42,.43))])
    for sign in [-1,1]: item('end_wall_'+str(sign),[panel((.08,6,1.9),(3.96*sign,0,.95),(.66,.69,.69))])
    item('north_wall',[panel((8,.08,1.9),(0,2.96,.95),(.66,.69,.69))])
    item('entrance',[panel((2.7,.08,1.9),(-2.65,-2.96,.95)),panel((4.25,.08,1.9),(1.875,-2.96,.95)),
                     panel((1.05,.07,1.85),(-.775,-2.96,.925),'titanium')])
    table('workbench',(1.45,0,0),.84,1.58,.73)
    table('computer_desk',(-2.65,1.68,0),1.30,.70,.76)
    item('computer',[panel((.42,.12,.025),(0,0,.773)),panel((.042,.045,.17),(0,0,.85),'aluminium'),
                     panel((.55,.045,.32),(0,0,1.08)),panel((.51,.008,.28),(0,-.025,1.08),'lens')],origin=(-2.65,1.8,0))
    table('chair',(-2.50,.94,0),.44,.44,.44)
    item('backrest',[panel((.41,.05,.43),(-2.50,.72,.61),'rubber')])
    for name,x,y in [('shelves',2.90,1.65),('equipment_rack',2.9,-1.85)]:
        parts=[panel((.84,.48,.036),(0,0,z),'titanium') for z in [.055,.46,.9,1.34]]
        for xx in [-.39,.39]:
            for yy in [-.21,.21]: parts.append(panel((.036,.036,1.42),(xx,yy,.71)))
        for z in [.57,1.01]: parts.append(panel((.53,.39,.18),(0,0,z),'graphite'))
        item(name,parts,origin=(x,y,0))
    item('tool_storage',[panel((.75,.48,.83),(-2.7,-1.78,.415),'titanium')]+
         [panel((.64,.025,.135),(-2.7,-1.529,.15+i*.16)) for i in range(4)])
    item('charging_station',[panel((.18,.62,.38),(-1.87,0,.19)),panel((.014,.30,.084),(-1.772,0,.15),'aluminium')])
    item('parts_tray',[panel((.28,.18,.012),(1.61,.43,.736),'graphite'),
                       panel((.28,.012,.035),(1.61,.512,.75),'titanium')])
    for key,x,y in [('pickup_nest',1.13,-.04),('placement_nest',1.19,.19)]:
        item(key,[panel((.024,.024,.084),(x,y,.772),'aluminium')])
    item('calibration_block',[panel((.045,.045,.045),(0,0,0),(.02,.84,.56))],False,.064,(1.13,-.04,.837))
    item('bottle',[roundpart(.026,.102,0,(.16,.36,.70)),roundpart(.014,.020,.061,'graphite')],False,.095,(1.34,-.47,.782))
    item('screwdriver',[roundpart(.014,.068,0,'amber'),roundpart(.003,.065,.0665,'aluminium')],False,.044,(1.56,.08,.765))
    item('wrench',[panel((.091,.014,.007),(0,0,0),'aluminium'),panel((.027,.028,.007),(.052,0,0),'titanium')],False,.038,(1.58,-.19,.734))
    item('component_box',[panel((.078,.048,.030),(0,0,0),'graphite')],False,.052,(1.62,.43,.758))
    dress_workshop()
    sdf=E.Element('sdf',version='1.9')
    sdf.append(world)
    write_xml(SRC/'dume_simulation/worlds/workshop.sdf',sdf)
    write_json(SRC/'dume_motion_planning/config/workshop.json',fixtures)
    for p in props:
        p['affordances']={'calibration_block':['opposed side pads'],'screwdriver':['handle'],
                          'wrench':['shank'],'bottle':['cylindrical body'],'component_box':['side faces']}[p['id']]
        p['grasp']='pinch' if p['id']=='wrench' else 'power'
        if p['id']=='calibration_block': p['approach_pitch_rad']=2.22
    write_json(SRC/'dume_simulation/config/objects.json',props)
    # Conservative occupied projections include tabletops above the scan plane.
    w,h=160,120
    cells=bytearray([254])*(w*h)
    for obj in fixtures:
        x,y,_=obj['xyz']
        sx,sy,_=obj['size']
        for row in range(h):
            for col in range(w):
                if abs((col+.5)*.05-4-x)<=sx/2+.025 and abs(3-(row+.5)*.05-y)<=sy/2+.025:
                    cells[row*w+col]=0
    (SRC/'dume_navigation/maps/workshop.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode()+cells)
    bridges=[]
    def bridge(gz,ros,gtype,rtype):
        bridges.append(dict(gz_topic_name=gz,ros_topic_name=ros,gz_type_name='gz.msgs.'+gtype,ros_type_name=rtype,direction='GZ_TO_ROS'))
    bridge('/clock','/clock','Clock','rosgraph_msgs/msg/Clock')
    for gz,ros,gt,rt in [('rgbd/image','camera/image_raw','Image','Image'),('rgbd/depth_image','camera/depth','Image','Image'),
                         ('camera_info','camera/camera_info','CameraInfo','CameraInfo')]:
        bridge('/dume/'+gz,'/dume/'+ros,gt,'sensor_msgs/msg/'+rt)
    bridge('/dume/lidar','/scan','LaserScan','sensor_msgs/msg/LaserScan')
    for digit in ('thumb','index','middle','ring','little'):
        t='/dume/contact/'+digit
        bridge(t,t,'Contacts','ros_gz_interfaces/msg/Contacts')
    write_json(SRC/'dume_simulation/config/bridge.yaml',bridges)

if __name__=='__main__': build()
