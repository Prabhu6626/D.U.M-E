"""Offline, bounded command grammar shared by text, keyboard and local transcript clients."""
from dataclasses import dataclass
import math
import re

@dataclass(frozen=True)
class Intent:
    kind: str
    target: str = ''
    destination: str = ''
    values: tuple = ()

def scalar(text):
    value=float(text)
    if not math.isfinite(value): raise ValueError('A finite numeric value is required')
    return value

def parse(text):
    s=' '.join(text.lower().strip(' .!').split())
    s=re.sub(r'^dum[.-]?e[, ]+', '', s)
    simple={'stop everything':'estop','emergency stop':'estop','wait':'pause','pause':'pause','resume':'resume',
            'stop':'cancel','cancel':'cancel','stop finger movement':'cancel','follow me':'follow','look at me':'look',
            'save this demonstration':'save','pause recording':'record_pause','continue recording':'record_continue'}
    if s in simple: return Intent(simple[s])
    if s in ('return home','go home'): return Intent('navigate',destination='home')
    if s in ('return to home position','return arm to home'): return Intent('arm','home')
    if s in ('open your hand','open hand'): return Intent('hand','open')
    if s in ('close your hand','close hand'): return Intent('hand','fist')
    if s in ('release it','release','open fingers'): return Intent('hand','release')
    if s in ('look at the table','look at the workbench'): return Intent('head','workbench',values=(0.,.77))
    if s=='look forward': return Intent('head','neutral',values=(0.,0.))
    if s=='reach forward': return Intent('arm','reach')
    if s.startswith('use ') and s.endswith(' grasp'): return Intent('hand',s[4:-6].replace('-','_').replace(' ','_'))
    match=re.fullmatch(r'(?:move to |move arm to |arm )([a-z_]+)(?: position)?',s)
    if match: return Intent('arm',match[1])
    match=re.fullmatch(r'(?:go to|navigate to) (?:the |your )?(.+)',s)
    if match: return Intent('navigate',destination=match[1])
    match=re.fullmatch(r'(?:pick up|pick|grip|hold) (?:the )?(.+)',s)
    if match: return Intent('pick' if s.startswith('pick') else 'grip',match[1].replace(' ','_'))
    match=re.fullmatch(r'(?:place|put|move) (?:the )?(.+?) (?:on|to|at) (?:the )?(.+)',s)
    if match: return Intent('place',match[1].replace(' ','_'),match[2])
    match=re.fullmatch(r'(?:bring me|deliver) (?:the )?(.+)',s)
    if match: return Intent('deliver',match[1].replace(' ','_'),'handover')
    if s.startswith('organize '): return Intent('organize',s[9:])
    match=re.fullmatch(r'(?:record|start teaching mode|record this task)(?: ([a-z0-9_-]{1,48}))?',s)
    if match: return Intent('record',match[1] or 'teaching')
    match=re.fullmatch(r'stop recording(?: (success|failure|unrated))?',s)
    if match: return Intent('record_stop',match[1] or 'unrated')
    match=re.fullmatch(r'replay (?:the )?([a-z0-9_-]{1,64})(?: task)?',s)
    if match: return Intent('replay',match[1])
    words=s.split()
    if len(words)==3 and words[0]=='drive':
        x,z=map(scalar,words[1:])
        if abs(x)>.24 or abs(z)>.65: raise ValueError('Drive limits exceeded')
        return Intent('drive',values=(x,z))
    if len(words)==3 and words[0] in ('joint','finger'): return Intent(words[0],words[1],values=(scalar(words[2]),))
    if len(words)==4 and words[0] in ('jog','xyz','place'):
        return Intent(words[0],values=tuple(map(scalar,words[1:])))
    if len(words)==8 and words[0]=='arm-joints': return Intent('arm_joints',values=tuple(map(scalar,words[1:])))
    directions={'up':(0,0,.025),'down':(0,0,-.025),'left':(0,.025,0),'right':(0,-.025,0)}
    if s.startswith('move arm ') and s[9:] in directions: return Intent('jog',values=directions[s[9:]])
    drive={'move forward':(.12,0.),'move backward':(-.12,0.),'turn left':(0.,.32),'turn right':(0.,-.32)}
    if s in drive: return Intent('drive',values=drive[s])
    raise ValueError('Unknown command. See COMMAND_REFERENCE.md')

def capability(kind):
    if kind in ('navigate','drive','follow'): return 'mobile base'
    if kind in ('head','look'): return 'pan/tilt'
    if kind in ('arm','joint','arm_joints','xyz','jog'): return 'arm planning'
    if kind in ('hand','finger','grip'): return 'hand planning'
    if kind in ('pick','place','deliver','organize'): return 'manipulation'
    if kind.startswith('record') or kind in ('replay','save'): return 'teaching'
    return 'supervisor'
