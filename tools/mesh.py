"""Mechanical mesh primitives. Metres, right-handed, Z up; outward triangle winding."""
import math
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'src/dume_description/assets'
# sRGB base colour, metallic fraction, microfacet roughness
FINISH = {
    'graphite': ((.17,.20,.23), .68,.37), 'aluminium': ((.68,.73,.76),.92,.32),
    'titanium': ((.40,.46,.49),.86,.40), 'rubber': ((.075,.085,.092),.01,.83),
    'tread': ((.115,.125,.13),.02,.76), 'blue': ((.10,.69,.95),.18,.20),
    'amber': ((1,.48,.065),.30,.35), 'lens': ((.036,.17,.23),.65,.11),
    'red': ((.80,.07,.04),.16,.42), 'cable': ((.065,.076,.085),.11,.56),
}
TAU = 2*math.pi

def rotate(p, r):
    x,y,z = p
    a,b,c = r
    y,z = y*math.cos(a)-z*math.sin(a), y*math.sin(a)+z*math.cos(a)
    x,z = x*math.cos(b)+z*math.sin(b), -x*math.sin(b)+z*math.cos(b)
    return (x*math.cos(c)-y*math.sin(c), x*math.sin(c)+y*math.cos(c), z)

def placed(p, origin, rpy):
    return tuple(a+b for a,b in zip(rotate(p,rpy),origin))

def normal(a,b,c):
    u = [j-i for i,j in zip(a,b)]
    v = [j-i for i,j in zip(a,c)]
    n = (u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
    length = math.hypot(*n)
    return tuple(x/length for x in n) if length else (0,0,1)

class Mesh:
    def __init__(self):
        self.faces = defaultdict(list)

    def loft(self, rings, mat, at=(0,0,0), r=(0,0,0)):
        rows = [[placed(p,at,r) for p in row] for row in rings]
        count = len(rows[0])
        faces = self.faces[mat]
        for j in range(1,count-1):
            faces.extend([(rows[0][0],rows[0][j+1],rows[0][j]),
                          (rows[-1][0],rows[-1][j],rows[-1][j+1])])
        for low,high in zip(rows,rows[1:]):
            for i in range(count):
                j = (i+1)%count
                faces.extend([(low[i],low[j],high[j]),(low[i],high[j],high[i])])

    def panel(self, size, at, mat='graphite', r=(0,0,0), bevel=None):
        x,y,z = [v/2 for v in size]
        cut = min(x,y)*.30
        edge = min(x,y,z)*.19 if bevel is None else bevel
        rings = []
        for h,inset in [(-z,edge),(-z+edge,0),(z-edge,0),(z,edge)]:
            a,b = x-inset,y-inset
            k = min(cut,a*.8,b*.8)
            ring = [(a,b-k),(a-k,b),(-a+k,b),(-a,b-k),(-a,-b+k),(-a+k,-b),(a-k,-b),(a,-b+k)]
            rings.append([(px,py,h) for px,py in ring])
        self.loft(rings,mat,at,r)

    def turned(self, profile, at, mat, r=(0,0,0), sides=32):
        self.loft([[(rad*math.cos(TAU*i/sides),rad*math.sin(TAU*i/sides),z)
                    for i in range(sides)] for z,rad in profile],mat,at,r)

    def disc(self, radius, length, at, mat, r=(0,0,0), sides=32):
        h = length/2
        lip = min(h*.28,radius*.13)
        self.turned([(-h,radius-lip),(-h+lip,radius),(h-lip,radius),(h,radius-lip)],at,mat,r,sides)

    def rod(self,a,b,radius,mat):
        d = [y-x for x,y in zip(a,b)]
        self.disc(radius,math.hypot(*d),[(x+y)/2 for x,y in zip(a,b)],mat,
                  (0,math.atan2(math.hypot(*d[:2]),d[2]),math.atan2(d[1],d[0])),12)

    def dae(self,path):
        root = ET.Element('COLLADA',xmlns='http://www.collada.org/2005/11/COLLADASchema',version='1.4.1')
        def el(parent,tag,txt=None,**attrs):
            n = ET.SubElement(parent,tag,attrs)
            n.text = txt
            return n
        asset=el(root,'asset')
        el(asset,'created','2026-12-11T00:00:00Z')
        el(asset,'modified','2026-12-11T00:00:00Z')
        el(asset,'unit',name='meter',meter='1')
        el(asset,'up_axis','Z_UP')
        effects=el(root,'library_effects')
        materials=el(root,'library_materials')
        geom=el(el(root,'library_geometries'),'geometry',id='part')
        mesh=el(geom,'mesh')
        arrays={'position':{},'normal':{}}
        indices={}
        for mat,faces in self.faces.items():
            color,metal,rough=FINISH[mat]
            phong=el(el(el(el(effects,'effect',id=mat+'FX'),'profile_COMMON'),'technique',sid='common'),'phong')
            for tag,vals in [('emission',[v*.35 for v in color] if mat in ('blue','amber') else [0]*3),
                             ('diffuse',color),('specular',[metal*(1-rough)]*3)]:
                el(el(phong,tag),'color',' '.join(str(v) for v in [*vals,1]))
            el(el(phong,'shininess'),'float',str(int(100*(1-rough))))
            el(el(materials,'material',id=mat),'instance_effect',url='#'+mat+'FX')
            data=[]
            for face in faces:
                n = normal(*face)
                for p in face:
                    for tag,v in [('position',p),('normal',n)]:
                        key=tuple(round(i,7) for i in v)
                        lookup=arrays[tag]
                        data.append(lookup.setdefault(key,len(lookup)))
            indices[mat]=data
        for tag,vals in arrays.items():
            src=el(mesh,'source',id=tag)
            el(src,'float_array',' '.join(f'{v:g}' for row in vals for v in row),id=tag+'Data',count=str(3*len(vals)))
            acc=el(el(src,'technique_common'),'accessor',source='#'+tag+'Data',count=str(len(vals)),stride='3')
            for axis in 'XYZ': el(acc,'param',name=axis,type='float')
        el(el(mesh,'vertices',id='verts'),'input',semantic='POSITION',source='#position')
        for mat,idx in indices.items():
            tri=el(mesh,'triangles',material=mat,count=str(len(idx)//6))
            el(tri,'input',semantic='VERTEX',source='#verts',offset='0')
            el(tri,'input',semantic='NORMAL',source='#normal',offset='1')
            el(tri,'p',' '.join(map(str,idx)))
        node=el(el(el(root,'library_visual_scenes'),'visual_scene',id='assembly'),'node',id='component')
        bind=el(el(el(node,'instance_geometry',url='#part'),'bind_material'),'technique_common')
        for mat in self.faces: el(bind,'instance_material',symbol=mat,target='#'+mat)
        el(el(root,'scene'),'instance_visual_scene',url='#assembly')
        path.parent.mkdir(parents=True,exist_ok=True)
        ET.indent(root)
        ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
