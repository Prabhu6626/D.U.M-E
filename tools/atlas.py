"""Export the engineered mesh hierarchy to PBR glTF and an orthographic design plate."""
import json
import math
import struct
import zlib
from mesh import ASSETS, FINISH, ROOT, normal, placed
from robot import export, nodes, parts

def png(path,w,h,pixels):
    def chunk(tag,data):
        return struct.pack('>I',len(data))+tag+data+struct.pack('>I',zlib.crc32(tag+data))
    scan=b''.join(b'\0'+pixels[i*w*3:(i+1)*w*3] for i in range(h))
    data=b'\x89PNG\r\n\x1a\n'
    data+=chunk(b'IHDR',struct.pack('>2I5B',w,h,8,2,0,0,0))
    path.write_bytes(data+chunk(b'IDAT',zlib.compress(scan,8))+chunk(b'IEND',b''))

def quaternion(rpy):
    a,b,c=[t/2 for t in rpy]
    sx,sy,sz=map(math.sin,(a,b,c))
    cx,cy,cz=map(math.cos,(a,b,c))
    return [sx*cy*cz-cx*sy*sz,cx*sy*cz+sx*cy*sz,cx*cy*sz-sx*sy*cz,cx*cy*cz+sx*sy*sz]

def glb(part_name=None):
    doc={'asset':{'version':'2.0','generator':'D.U.M-E mechanical asset exporter'},
         'scene':0,'scenes':[{'nodes':[0]}],'nodes':[{'name':'Z-up assembly','rotation':quaternion((-math.pi/2,0,0)),'children':[1]}],
         'meshes':[],'materials':[],'accessors':[],'bufferViews':[]}
    buffer=bytearray()
    def accessor(data):
        width=len(data[0])
        offset=len(buffer)
        for row in data: buffer.extend(struct.pack('<'+'f'*width,*row))
        view=len(doc['bufferViews'])
        i=len(doc['accessors'])
        doc['bufferViews'].append({'buffer':0,'byteOffset':offset,'byteLength':len(buffer)-offset,'target':34962})
        doc['accessors'].append({'bufferView':view,'componentType':5126,'count':len(data),'type':'VEC'+str(width),
                                 'min':list(map(min,zip(*data))),'max':list(map(max,zip(*data)))})
        return i
    textures=ASSETS/'textures'
    textures.mkdir(exist_ok=True)
    grain=textures/'brushed_normal.png'
    pixels=bytearray()
    for y in range(64):
        for x in range(64):
            slope=.12*math.sin(2*math.pi*(y/8+.04*math.sin(2*math.pi*x/64)))+.055*math.sin(2*math.pi*y/3.2)
            pixels.extend((128,round(127.5*(1+slope)),round(127.5*(1+math.sqrt(1-slope*slope)))))
    png(grain,64,64,pixels)
    data=grain.read_bytes()
    doc['bufferViews'].append({'buffer':0,'byteOffset':0,'byteLength':len(data)})
    buffer.extend(data+b'\0'*(-len(data)%4))
    doc['images']=[{'name':'Directional brushing','bufferView':0,'mimeType':'image/png'}]
    doc['textures']=[{'source':0}]
    for name,(rgb,m,r) in FINISH.items():
        # Convert sRGB swatches to glTF's linear baseColorFactor.
        color=[((v+.055)/1.055)**2.4 if v>.04045 else v/12.92 for v in rgb]
        material={'name':name,'pbrMetallicRoughness':{'baseColorFactor':color+[1.],'metallicFactor':m,'roughnessFactor':r}}
        if name in ('aluminium','titanium'): material['normalTexture']={'index':0,'scale':.5}
        if name in ('amber','blue'): material['emissiveFactor']=[v*.45 for v in color]
        doc['materials'].append(material)
    selected={part_name:parts[part_name]} if part_name else parts
    for key,part in selected.items():
        primitives=[]
        for mat,faces in part.faces.items():
            pos=accessor([p for tri in faces for p in tri])
            norm=accessor([n for tri in faces for n in [normal(*tri)]*3])
            attributes={'POSITION':pos,'NORMAL':norm}
            if mat in ('aluminium','titanium'):
                uv=[]
                for face in faces:
                    n=normal(*face)
                    along=sorted(range(3),key=lambda i:abs(n[i]))[:2]
                    uv.extend(tuple(p[i]/.032 for i in along) for p in face)
                attributes['TEXCOORD_0']=accessor(uv)
            primitives.append({'attributes':attributes,'material':list(FINISH).index(mat)})
        doc['meshes'].append({'name':key,'primitives':primitives})
    if part_name:
        doc['nodes']=[{'name':part_name,'mesh':0}]
    for name,info in ({} if part_name else nodes).items():
        node={'name':name}
        if info['visual']: node['mesh']=list(parts).index(info['visual'])
        if 'parent' in info:
            parent=doc['nodes'][1+list(nodes).index(info['parent'])]
            parent.setdefault('children',[]).append(len(doc['nodes']))
            node.update(translation=info['xyz'],rotation=quaternion(info['rpy']))
        doc['nodes'].append(node)
    doc['buffers']=[{'byteLength':len(buffer)}]
    meta=json.dumps(doc,separators=(',',':')).encode()
    meta+=b' '*(-len(meta)%4)
    blob=struct.pack('<I4s',len(meta),b'JSON')+meta+struct.pack('<I4s',len(buffer),b'BIN\0')+buffer
    path=ASSETS/'meshes'/(part_name+'.glb') if part_name else ASSETS/'visual/dume.glb'
    path.write_bytes(struct.pack('<4sII',b'glTF',2,len(blob)+12)+blob)

def plate():
    w,h=920,860
    bg=bytearray(v for y in range(h) for x in range(w) for v in (int(234-15*y/h),int(237-15*y/h),int(237-14*y/h)))
    for y in range(712,848):
        for x in range(155,765):
            shadow=.18*math.exp(-((x-454)/170)**2-((y-782)/28)**2)
            i=(y*w+x)*3
            for k in range(3): bg[i+k]=round(bg[i+k]*(1-shadow))
    depth=[-math.inf]*(w*h)
    eye=(.82,.47,.32)
    right=(-.497,.868,0)
    up=normal((0,0,0),eye,right)
    def dot(a,b): return sum(v*q for v,q in zip(a,b))
    def project(p):
        return (460+dot(right,p)*666,787-dot(up,p)*666,dot(eye,p))
    for name,info in nodes.items():
        if not info['visual']: continue
        chain=[]
        while 'parent' in info:
            chain.append((info['xyz'],info['rpy']))
            info=nodes[info['parent']]
        def world(p):
            for t,r in chain: p=placed(p,t,r)
            return p
        cache={}
        for mat,faces in parts[nodes[name]['visual']].faces.items():
            rgb,metal,rough=FINISH[mat]
            for face in faces:
                for p in face:
                    if p not in cache: cache[p]=world(p)
                pts=[cache[p] for p in face]
                n=normal(*pts)
                facing=dot(n,eye)
                if facing<.001: continue
                light=max(0,dot(n,(.45,-.35,.82)))
                highlight=max(0,dot(n,(.63,-.50,.60)))**(6+18*(1-rough))
                col=bytes(min(255,int(255*(v*(.57+.56*light)+metal*.22*highlight))) for v in rgb)
                a,b,c=map(project,pts)
                den=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
                if abs(den)<1e-9: continue
                for y in range(max(0,math.floor(min(a[1],b[1],c[1]))),min(h,math.ceil(max(a[1],b[1],c[1]))+1)):
                    for x in range(max(0,math.floor(min(a[0],b[0],c[0]))),min(w,math.ceil(max(a[0],b[0],c[0]))+1)):
                        u=((b[1]-c[1])*(x+.5-c[0])+(c[0]-b[0])*(y+.5-c[1]))/den
                        v=((c[1]-a[1])*(x+.5-c[0])+(a[0]-c[0])*(y+.5-c[1]))/den
                        if min(u,v,1-u-v)<0: continue
                        z=u*a[2]+v*b[2]+(1-u-v)*c[2]
                        i=y*w+x
                        if z>depth[i]: depth[i]=z; bg[i*3:i*3+3]=col
    png(ROOT/'docs/mechanical-preview.png',w,h,bg)

if __name__=='__main__':
    export()
    glb()
    for key in parts: glb(key)
    plate()
