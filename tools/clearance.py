"""Conservative oriented bounding-box overlap check on authored endpoint geometry."""
import itertools
import math
from mesh import placed

def dot(a,b): return sum(x*y for x,y in zip(a,b))
def minus(a,b): return [x-y for x,y in zip(a,b)]
def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])

def review(links,parents,angles,world_point):
    boxes=[]
    for name,link in links.items():
        for collision in link.findall('collision'):
            primitive=collision.find('geometry')[0]
            if primitive.tag=='box': size=list(map(float,primitive.get('size').split()))
            else: size=[2*float(primitive.get('radius'))]*2+[float(primitive.get('length'))]
            origin=collision.find('origin')
            t,r=[tuple(map(float,origin.get(key).split())) for key in ('xyz','rpy')]
            def transform(p): return world_point(name,placed(p,t,r),parents,angles)
            center=transform([0,0,0])
            axes=[minus(transform([int(i==j) for i in range(3)]),center) for j in range(3)]
            boxes.append((name,center,axes,[v/2 for v in size]))
    pairs={(j.find('parent').get('link'),child) for child,j in parents.items()}
    for (a,A,U,h),(b,B,V,k) in itertools.combinations(boxes,2):
        if a==b or (a,b) in pairs or (b,a) in pairs: continue
        axes=[*U,*V,*(cross(u,v) for u in U for v in V)]
        for axis in axes:
            length=math.hypot(*axis)
            if length<1e-7: continue
            left=sum(abs(dot(u,axis))*s for u,s in zip(U,h))
            right=sum(abs(dot(v,axis))*s for v,s in zip(V,k))
            if abs(dot(minus(A,B),axis))>=left+right-.0001*length: break
        else: raise ValueError(f'Endpoint envelope overlap between {a} and {b}')
