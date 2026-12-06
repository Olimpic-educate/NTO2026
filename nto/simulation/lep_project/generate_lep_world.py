#!/usr/bin/env python3
"""Deterministic geometry, randomized placements and colors; no ROS dependency."""
import argparse
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

MAP_HALF = 7.0
SUPPORT_LIMIT = 4.8
PLATE_HEIGHT = .6
PLATE_SURFACE = .235
COLORS = {'black': ((.025,.025,.025,1), 'Исправен'), 'brown': ((.48,.24,.075,1), 'Износ'), 'red': ((.85,.035,.035,1), 'Дефект')}
GRAY = (.48,.49,.51,1)
# Local +X follows line, front normal -X; front-view right = -Y.
OFFSETS = {1:(0,-.6,1.2), 2:(0,.6,1.2), 3:(0,.6,.9), 4:(0,-.6,.9)}

def fmt(v): return ' '.join(f'{x:.8f}' for x in v)
def add(p, tag, value=None, **attrs):
    n = ET.SubElement(p, tag, attrs)
    if value is not None: n.text = str(value)
    return n

def model(world, name, pose=(0,0,0,0,0,0)):
    m=add(world,'model',name=name); add(m,'static','true'); add(m,'pose',fmt(pose)); return add(m,'link',name='body')

def shape(link,name,pose,kind,dimensions,color=GRAY,collision=True):
    for tag in ('visual','collision') if collision else ('visual',):
        n=add(link,tag,name=name); add(n,'pose',fmt(pose)); g=add(add(n,'geometry'),kind)
        for k,v in dimensions.items(): add(g,k,v)
        if tag=='visual':
            mat=add(n,'material'); add(mat,'ambient',fmt(color)); add(mat,'diffuse',fmt(color)); add(mat,'specular','0.08 0.08 0.08 1')

def box(link,name,center,size,color=GRAY,collision=True):
    shape(link,name,(*center,0,0,0),'box',{'size':fmt(size)},color,collision)

def beam(link,name,a,b,width=.023,color=GRAY,collision=True):
    delta=[v-u for u,v in zip(a,b)]; length=math.sqrt(sum(v*v for v in delta))
    # Rz(yaw)*Ry(pitch) maps local Z to beam direction.
    yaw=math.atan2(delta[1],delta[0]); pitch=math.atan2(math.hypot(*delta[:2]),delta[2])
    pose=(*( (u+v)/2 for u,v in zip(a,b)),0,pitch,yaw)
    shape(link,name,pose,'cylinder',{'radius':width/2,'length':length},color,collision)

def half(z): return .3-.2*z/1.5

def tower(world,name,x,y,yaw):
    link=model(world,name,(x,y,0,0,0,yaw))
    corners=[(-1,-1),(1,-1),(1,1),(-1,1)]
    # Outer envelope approximately 0.6/0.2; foot plates stay above ground.
    def p(i,z):
        a,b=corners[i]; h=half(z)-.012; return (a*h,b*h,z)
    for i in range(4):
        beam(link,f'leg{i}',p(i,.012),p(i,1.488),.024)
        box(link,f'foot{i}',(*p(i,.012)[:2],.006),(.040,.040,.012))
    levels=[.06,.36,.60,.90,1.20,1.488]
    for k,z in enumerate(levels):
        for i in range(4):
            j=(i+1)%4; beam(link,f'h{k}_{i}',p(i,z),p(j,z),.018)
            if k:
                beam(link,f'd{k}_{i}',p(i,levels[k-1]),p(j,z),.016)
    for k,z in enumerate((1.2,.9)):
        h=half(z)-.012
        # Continuous crossarm and brace to both sides of tower.
        beam(link,f'arm{k}',(0,-.6,z),(0,.6,z),.025)
        # Cross member ties central arm to all four legs.
        for sign in (-1,1):
            beam(link,f'joint{k}_{sign}',(-h,sign*h,z),(h,sign*h,z),.025)
            beam(link,f'brace{k}_{sign}',(0,sign*h,z-.20),(0,sign*.59,z),.022)
            h2=half(z-.20)-.012
            beam(link,f'brace_mount{k}_{sign}',(-h2,sign*h2,z-.20),(h2,sign*h2,z-.20),.025)
            beam(link,f'brace_join{k}_{sign}',(0,sign*h2,z-.20),(0,sign*h,z-.20),.022)
            box(link,f'plate_joint{k}_{sign}',(0,sign*h,z),(.075,.035,.055))
    # Face at X=-0.235. Gray substrate 0.2 x 0.2, zero exposed blue edges.
    # At z=.6, corner centerline x=-.208; mounting beam connects to face.
    for sign in (-1,1):
        beam(link,f'panel_mount{sign}',(-.208,sign*.208,.60),(-.227,sign*.075,.60),.018)
    box(link,'panel_gray',(-.229,0,.60),(.012,.2,.2))
    # One single-sided surface, not a blue box visible from behind.
    # SDF plane normal -X; material is on the outside of opaque backing.
    shape(link,'panel_blue',(-PLATE_SURFACE-.0001,0,.60,0,0,0),'plane',{'normal':'-1 0 0','size':'0.2 0.2'},(.025,.16,.95,1),False)
    return link

def transform(p,x,y,yaw):
    a,b,z=p; c,s=math.cos(yaw),math.sin(yaw); return (x+a*c-b*s,y+a*s+b*c,z)

def insulator(world,name,attach,color):
    x,y,z=attach; link=model(world,name,(x,y,z,0,0,0)); rgba=COLORS[color][0]
    # Full height .15, max diameter .10; central rod and five shed discs.
    shape(link,'core',(0,0,-.075,0,0,0),'cylinder',{'radius':.022,'length':.15},rgba)
    for i in range(5):
        shape(link,f'shed{i}',(0,0,-.025-i*.025,0,0,0),'cylinder',{'radius':.05,'length':.014},rgba)
    return (x,y,z-.15)

def distance_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def layout(rng):
    for _ in range(20000):
        yaw=rng.uniform(-math.pi,math.pi); length=rng.uniform(5,10); gap=rng.uniform(2.5,length-2.5)
        mid=(rng.uniform(-3,3),rng.uniform(-3,3)); c,s=math.cos(yaw),math.sin(yaw)
        pts=[(mid[0]+t*c,mid[1]+t*s) for t in (-length/2,gap-length/2,length/2)]
        if all(abs(v)<=SUPPORT_LIMIT for p in pts for v in p) and distance_segment((0,0),pts[0],pts[-1])>=1.8: return pts,yaw
    raise RuntimeError('No valid layout')

def generate(world,seed=None):
    if seed is None: seed=random.SystemRandom().randrange(2**63)
    rng=random.Random(seed); pts,yaw=layout(rng)
    # Independent random draws conditioned on all three colours being present.
    while True:
        colors=[rng.choice(list(COLORS)) for _ in range(12)]
        if len(set(colors))==3: break
    desc={'frame_id':'aruco_map','seed':seed,'aruco_map':{'size':14,'bounds':[-7,7,-7,7]},'supports':[],'spans':[]}
    bottoms=[]
    for i,(x,y) in enumerate(pts):
        name=f'support_{i}'; tower(world,name,x,y,yaw); entries={}; ends={}
        for n,p in OFFSETS.items():
            color=colors[i*4+n-1]; attach=transform(p,x,y,yaw); ends[n]=insulator(world,f'insulator_{i}_{n}',attach,color)
            entries[str(n)]={'number':n,'color':color,'state':COLORS[color][1],'attach':attach,'bottom':ends[n]}
        bottoms.append(ends); desc['supports'].append({'id':name,'base_center':[x,y,0],'front_side_dir':[-math.cos(yaw),-math.sin(yaw)],'insulators':entries})
    for i in range(2):
        link=model(world,f'span_{i}'); wires=[]
        for n in OFFSETS:
            a,b=bottoms[i][n],bottoms[i+1][n]; beam(link,f'wire_{n}',a,b,.012,(.20,.20,.20,1),False); wires.append({'number':n,'from':a,'to':b})
        desc['spans'].append({'from':f'support_{i}','to':f'support_{i+1}','wires':wires})
    return desc

def write_world(path,desc_path,seed=None,base=None):
    if base: tree=ET.parse(base); world=tree.getroot().find('world')
    else:
        root=ET.Element('sdf',version='1.6'); tree=ET.ElementTree(root); world=add(root,'world',name='default')
        for uri in ('model://sun','model://ground_plane'): add(add(world,'include'),'uri',uri)
    if world is None: raise ValueError('Missing SDF world')
    if any(n.get('name','').startswith(('support_','insulator_','span_')) for n in world.findall('model')): raise ValueError('Use a clean base world')
    desc=generate(world,seed); tree.write(path,encoding='utf-8',xml_declaration=True); Path(desc_path).write_text(json.dumps(desc,ensure_ascii=False,indent=2),encoding='utf-8'); return desc

if __name__=='__main__':
    ap=argparse.ArgumentParser(); ap.add_argument('--seed',type=int); ap.add_argument('--out',default='lep_world.sdf'); ap.add_argument('--desc',default='world_description.json'); ap.add_argument('--base-world'); a=ap.parse_args(); write_world(a.out,a.desc,a.seed,a.base_world)
