#!/usr/bin/env python3
"""Configure Clover 4 / ROS Noetic; verify inputs and fail instead of silently skipping."""
import argparse, re, shutil, subprocess, tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
from lep_project.generate_lep_world import write_world

HERE=Path(__file__).resolve().parent
MAP='lep_map.txt'
CAMERA='''<xacro:rpi_cam name="forward_camera" parent="base_link" x="0.12" y="0" z="0.03" roll="0" pitch="0" yaw="0" width="960" height="720" rate="20"/>
  <joint name="forward_camera_optical_joint" type="fixed"><parent link="forward_camera_link"/><child link="forward_camera_optical"/><origin xyz="0 0 0" rpy="-1.57079632679 0 -1.57079632679"/></joint>
  <link name="forward_camera_optical"/>'''

def backup(path):
    dest=path.with_name(path.name+'.nto.bak')
    if not dest.exists(): shutil.copy2(path,dest)

def patch_arg(text,name,value):
    text,n=re.subn(r'(<arg\s+name="'+re.escape(name)+r'"\s+default=")[^"]*(")',lambda m:m[1]+value+m[2],text,count=1)
    if n!=1: raise RuntimeError('Missing launch arg '+name)
    return text

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--seed',type=int); ap.add_argument('--clover-root',type=Path,default=Path.home()/'catkin_ws/src/clover'); ap.add_argument('--desc',type=Path,default=HERE/'world_description.json'); a=ap.parse_args(); src=a.clover_root.resolve()
    aruco=src/'clover/launch/aruco.launch'; clover=src/'clover/launch/clover.launch'; sim=src/'clover_simulation/launch/simulator.launch'; cam=src/'clover_description/urdf/clover/clover4.xacro'; worlds=src/'clover_simulation/resources/worlds'; base=worlds/'clover.world'; dest=worlds/'lep_aruco.world'; map_path=src/'aruco_pose/map'/MAP
    for p in (aruco,clover,sim,cam,base):
        if not p.is_file(): raise FileNotFoundError(p)
    # 225 IDs < DICT_4X4_250 capacity; regular grid in [-7,7].
    lines=[]
    for i,x in enumerate(range(-7,8)):
        for j,y in enumerate(range(-7,8)): lines.append(f'{i*15+j} 0.40 {x} {y} 0 0 0 0')
    map_path.parent.mkdir(parents=True,exist_ok=True); map_path.write_text('\n'.join(lines)+'\n'); (HERE/MAP).write_text(map_path.read_text())
    # Replace parquet with standard Gazebo plane (unlimited collision, clean background).
    tree=ET.parse(base); w=tree.getroot().find('world')
    for inc in w.findall('include'):
        if inc.findtext('uri')=='model://parquet_plane':
            inc.find('uri').text='model://ground_plane'
            pose=inc.find('pose')
            if pose is not None: pose.text='0 0 0 0 0 0'
    with tempfile.TemporaryDirectory() as td:
        clean=Path(td)/'base.world'; tree.write(clean,encoding='utf-8',xml_declaration=True)
        result=subprocess.run(['rosrun','clover_simulation','aruco_gen','--single-model','--dictionary=2','--source-world',str(clean),str(map_path)],check=True,stdout=subprocess.PIPE,text=True)
        generated=Path(td)/'markers.world'; generated.write_text(result.stdout)
        wt=ET.parse(generated); includes=[i.findtext('uri','') for i in wt.findall('./world/include')]; marker=[s for s in includes if s.startswith('model://aruco_')]
        if len(marker)!=1: raise RuntimeError(f'Expected one marker map model: {includes}')
        model_dir=Path.home()/'.gazebo/models'/marker[0][len('model://'):]; config=ET.parse(model_dir/'model.config'); sdf=model_dir/config.getroot().findtext('sdf'); mt=ET.parse(sdf); visuals=mt.findall('.//visual'); expected={(float(x),float(y)) for x in range(-7,8) for y in range(-7,8)}; actual={tuple(map(float,v.findtext('pose').split()[:2])) for v in visuals}
        if len(visuals)!=225 or actual!=expected: raise RuntimeError('Generated map mismatch')
        write_world(dest,a.desc,a.seed,generated)
    changes={aruco:patch_arg(patch_arg(aruco.read_text(),'aruco_map','true'),'map',MAP),clover:patch_arg(clover.read_text(),'aruco','true')}
    st=sim.read_text(); st,n=re.subn(r'worlds/(?:clover(?:_aruco)?|lep_aruco)\.world','worlds/lep_aruco.world',st)
    if n!=1: raise RuntimeError('Cannot identify simulator world argument')
    # Some versions override aruco with default false, enforce for simulation.
    st=re.sub(r'(<arg\s+name="aruco"\s+)(?:value|default)="false"([^>]*)/>',r'\1value="true"\2/>',st)
    changes[sim]=st
    ct=cam.read_text(); ct=re.sub(r'<xacro:rpi_cam\b(?=[^>]*\bname="forward_camera")[^>]*/>','',ct)
    ct=re.sub(r'<joint\s+name="forward_camera_optical_joint"[^>]*>.*?</joint>\s*','',ct,flags=re.S); ct=re.sub(r'<link\s+name="forward_camera_optical"\s*/>','',ct)
    if '</robot>' not in ct: raise RuntimeError('Unexpected xacro structure')
    changes[cam]=ct.replace('</robot>',CAMERA+'\n</robot>')
    for path,text in changes.items():
        ET.fromstring(text); backup(path); path.write_text(text)
    print('World:',dest,'\nMap:',map_path,'\nReference (judge only):',a.desc)

if __name__=='__main__': main()
