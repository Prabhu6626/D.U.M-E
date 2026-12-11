"""Original machined assemblies. Axial part profiles can be edited independently."""
import math
from mesh import Mesh, TAU

AXLE=(math.pi/2,0,0)
FRONT=(0,math.pi/2,0)

def chassis():
    m=Mesh()
    m.panel((.54,.378,.078),(0,0,.023),'graphite')
    for y in [-.175,.175]:
        m.panel((.544,.032,.122),(0,y,.067),'aluminium')
        for x in [-.20,.20]:
            m.disc(.052,.084,(x,y,0),'titanium',AXLE)
            m.rod((x-.047,y,.082),(x,y,0),.014,'graphite')
            m.rod((x+.047,y,.082),(x,y,0),.014,'graphite')
    m.panel((.54,.394,.068),(0,0,.117),'titanium')
    for x in [-.283,.283]:
        m.panel((.045,.383,.055),(x,0,.084),'rubber')
        for y in [-.126,.126]:
            m.panel((.009,.068,.010),(x+math.copysign(.023,x),y,.091),'amber')
    # Low slide-out pack, latch and external charger socket.
    m.panel((.014,.23,.072),(-.274,0,.026),'graphite')
    m.panel((.011,.082,.013),(-.284,0,.041),'aluminium')
    for rad,x,mat in [(.021,-.278,'titanium'),(.015,-.285,'rubber')]:
        m.disc(rad,.009,(x,-.145,.109),mat,FRONT)
    for y in [-.151,-.139]: m.disc(.0026,.005,(-.293,y,.109),'aluminium',FRONT,12)
    for x in [-.22,-.10,.10,.22]:
        for y in [-.176,.176]: m.disc(.005,.004,(x,y,.152),'graphite',sides=6)
    return m

def wheel():
    m=Mesh()
    m.turned([(-.035,.070),(-.033,.084),(-.025,.091),(.025,.091),(.033,.084),(.035,.070)],(0,0,0),'rubber',AXLE,64)
    for i in range(40):
        t=TAU*i/40
        for side in [-1,1]:
            u=t+side*.018
            m.panel((.009,.027,.005),(.0923*math.sin(u),side*.016,.0923*math.cos(u)),
                    'tread',(0,u,side*.16))
    for side in [-1,1]:
        m.disc(.065,.006,(0,side*.034,0),'titanium',AXLE)
        m.disc(.051,.006,(0,side*.037,0),'graphite',AXLE)
        for i in range(8):
            t=TAU*i/8
            m.panel((.013,.006,.040),(.036*math.sin(t),side*.041,.036*math.cos(t)),'aluminium',(0,t,0))
            m.disc(.0036,.006,(.055*math.sin(t),side*.039,.055*math.cos(t)),'rubber',AXLE,6)
        m.disc(.023,.012,(0,side*.040,0),'graphite',AXLE)
    return m

def body():
    m=Mesh()
    m.panel((.385,.312,.265),(-.013,0,.135))
    m.panel((.36,.292,.020),(-.012,0,.272),'aluminium')
    for side in [-1,1]:
        y=side*.158
        m.panel((.304,.012,.181),(-.020,y,.137),'titanium')
        m.panel((.153,.009,.068),(-.056,y+side*.008,.156),'rubber')
        for i in range(11):
            m.panel((.007,.012,.059),(-.124+i*.0135,y+side*.014,.156),'graphite',(0,-.19,0))
        for x in [-.155,.118]:
            for z in [.070,.205]: m.disc(.004,.006,(x,y+side*.008,z),'aluminium',AXLE,6)
    m.panel((.014,.214,.113),(.182,0,.134),'graphite')
    for y in [-.077,-.052,-.027]:
        m.panel((.008,.014,.005),(.192,y,.159),'blue')
    m.panel((.083,.079,.012),(-.104,-.089,.287),'amber')
    m.turned([(-.01,.013),(.003,.014),(.008,.023),(.021,.022)],(-.104,-.089,.301),'red')
    return m

def support():
    m=Mesh()
    m.panel((.143,.13,.014),(0,0,.007),'aluminium')
    for y in [-.049,.049]:
        m.rod((-.050,y,.012),(0,y,.100),.014,'titanium')
        m.rod((.050,y,.012),(0,y,.100),.014,'titanium')
    m.disc(.050,.090,(0,0,.056),'graphite')
    m.disc(.061,.014,(0,0,.107),'aluminium')
    return m

def head():
    m=Mesh()
    m.panel((.094,.206,.086),(0,0,0),'titanium')
    m.panel((.044,.197,.078),(.037,0,-.003),'graphite')
    m.panel((.009,.166,.053),(.061,0,.001),'rubber')
    for y,rad in [(-.060,.014),(0,.021),(.060,.014)]:
        for x,s,mat in [(.066,1.15,'titanium'),(.070,1,'graphite'),(.073,.76,'lens')]:
            m.disc(rad*s,.007,(x,y,.005),mat,FRONT)
    m.panel((.006,.024,.003),(.068,0,-.019),'blue')
    for y in [-.085,.085]:
        for z in [-.025,.026]: m.disc(.003,.004,(.059,y,z),'aluminium',FRONT,6)
    return m

def mast():
    m=Mesh()
    m.panel((.10,.10,.016),(0,0,.008),'titanium')
    m.panel((.056,.059,.374),(0,0,.195))
    for y in [-.029,.029]:
        m.rod((0,y,.024),(0,y,.376),.006,'aluminium')
    m.rod((-.027,0,.025),(-.027,0,.368),.006,'cable')
    return m

def gearbox(radius,length,axis):
    m=Mesh()
    m.disc(radius,length,(0,0,0),'graphite',axis)
    from mesh import rotate
    for side in [-1,1]:
        def at(x,y,z): return rotate((x,y,z*side),axis)
        m.disc(radius*.89,length*.12,at(0,0,length*.49),'titanium',axis)
        m.disc(radius*.57,length*.13,at(0,0,length*.55),'aluminium',axis)
        for i in range(6):
            t=TAU*i/6
            m.disc(radius*.074,length*.055,at(radius*.73*math.cos(t),radius*.73*math.sin(t),length*.56),'graphite',axis,6)
    return m

def boom(length,radius):
    m=gearbox(radius,radius*1.50,AXLE)
    for side in [-1,1]:
        m.panel((radius*.78,radius*.32,length*.83),(0,side*radius*.57,length*.52),'aluminium')
    m.panel((radius*1.4,radius*.89,length*.70),(-radius*.11,0,length*.49),'graphite')
    for z in [.23,.69]:
        m.panel((radius*1.53,radius*1.31,.013),(0,0,z*length),'titanium')
    for y in [-.010,.010]:
        m.rod((-radius*.70,y,.028),(-radius*.8,y,length*.78),.0038,'cable')
    m.panel((.004,.009,length*.28),(radius*.62,0,length*.48),'blue')
    return m

def palm():
    m=Mesh()
    m.panel((.038,.090,.088),(0,0,.044),'titanium')
    m.panel((.011,.079,.072),(-.019,0,.045),'graphite')
    m.rod((.012,.034,.031),(.033,.052,.037),.010,'titanium')
    m.panel((.008,.077,.058),(.018,0,.045),'rubber')
    for y in [-.033,-.011,.011,.033]:
        m.rod((-.022,y*.65,.010),(-.025,y,.077),.002,'cable')
        m.disc(.006,.018,(0,y,.086),'aluminium',AXLE)
    return m

def phalanx(length,width):
    m=gearbox(width*.51,width*.88,AXLE)
    m.panel((width*.73,width*.83,length*.84),(0,0,length*.48),'aluminium')
    m.panel((width*.27,width*.86,length*.60),(width*.36,0,length*.52),'rubber')
    m.rod((-width*.36,0,.001),(-width*.36,0,length*.91),width*.09,'cable')
    return m
