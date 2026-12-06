#!/usr/bin/env python3
"""SITL-only inspection. No access to generator, seed, truth or Gazebo model states."""
import json, math, threading, time
from collections import Counter, deque
import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from clover import srv
from mavros_msgs.srv import CommandLong
from tf.transformations import quaternion_matrix
from lep_inspection.vision import quads, estimate, project_insulators, color_at, STATES

class Mission:
    def __init__(self):
        self.lock=threading.RLock(); self.command=threading.RLock(); self.stop=threading.Event(); self.kill=threading.Event(); self.thread=None
        self.bridge=CvBridge(); self.tf=tf2_ros.Buffer(cache_time=rospy.Duration(15)); self.listener=tf2_ros.TransformListener(self.tf)
        self.tracks={}; self.K=None; self.D=None; self.info_size=None; self.info_frame=None; self.last_image=0.; self.last_process=0.; self.status='IDLE'; self.active=False; self.home=None; self.next_id=1; self.inspect_id=None
        self.height=float(rospy.get_param('~search_height',2.2)); self.zinspect=float(rospy.get_param('~inspect_height',1.15)); self.step=float(rospy.get_param('~search_step',2.0)); self.speed=float(rospy.get_param('~speed',.55))
        self.pub=rospy.Publisher('/insulators',String,queue_size=1,latch=True)
        self.telemetry=rospy.ServiceProxy('/get_telemetry',srv.GetTelemetry); self.nav=rospy.ServiceProxy('/navigate',srv.Navigate); self.land=rospy.ServiceProxy('/land',Trigger)
        self.info_sub=rospy.Subscriber('/forward_camera/camera_info',CameraInfo,self.info,queue_size=1)
        self.image_sub=rospy.Subscriber('/forward_camera/image_raw',Image,self.image,queue_size=1,buff_size=2**24)
        self.services=[rospy.Service('/start_mission',Trigger,self.start),rospy.Service('/stop_mission',Trigger,self.halt),rospy.Service('/kill_switch',Trigger,self.emergency)]
        self.publish()
    def info(self,msg):
        with self.lock:
            K=np.array(msg.K).reshape(3,3)
            if K[0,0]>0 and K[1,1]>0: self.K=K; self.D=np.array(msg.D) if msg.D else np.zeros(5); self.info_size=(msg.width,msg.height); self.info_frame=msg.header.frame_id.lstrip('/')
    def image(self,msg):
        now=time.monotonic(); self.last_image=now
        if not self.active or self.stop.is_set() or self.kill.is_set() or now-self.last_process<.20: return
        self.last_process=now
        with self.lock:
            if self.K is None or self.info_size!=(msg.width,msg.height) or self.info_frame!=msg.header.frame_id.lstrip('/'): return
            K,D=self.K.copy(),self.D.copy()
        try:
            frame=msg.header.frame_id.lstrip('/')
            if not frame: return
            tf=self.tf.lookup_transform('aruco_map',frame,msg.header.stamp,rospy.Duration(.12)).transform
            t=np.array([tf.translation.x,tf.translation.y,tf.translation.z]); q=tf.rotation; R=quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]
            bgr=self.bridge.imgmsg_to_cv2(msg,'bgr8'); hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
        except Exception as e: rospy.logwarn_throttle(5,'Camera/TF: %s',e); return
        with self.lock:
            if not self.active or self.stop.is_set() or self.kill.is_set(): return
            for quad in quads(bgr):
                fit=estimate(quad,K,D,R,t)
                if fit is None: continue
                xy,n,err=fit
                if max(abs(xy))>5.3: continue
                near=[(np.linalg.norm(tr['xy']-xy),i) for i,tr in self.tracks.items()]
                if near and min(near)[0]<.65: i=min(near)[1]
                else:
                    i=f'P{self.next_id:02}'; self.next_id+=1; self.tracks[i]={'xy':xy,'front':n,'samples':deque(maxlen=25),'normals':deque(maxlen=25),'votes':{k:deque(maxlen=15) for k in range(1,5)},'colors':{}}
                tr=self.tracks[i]
                if np.dot(tr['front'],n)<.4: continue
                tr['samples'].append(xy); tr['normals'].append(n); tr['xy']=np.median(tr['samples'],axis=0); front=np.mean(tr['normals'],axis=0); tr['front']=front/np.linalg.norm(front)
            # Classify only the currently approached, repeatedly detected tower.
            # Its stored front vector defines numbers even on the opposite side.
            tr=self.tracks.get(self.inspect_id)
            if tr and len(tr['samples'])>=3:
                delta=t[:2]-tr['xy']; distance=np.linalg.norm(delta)
                if 1.0<distance<2.8 and abs(np.dot(delta,tr['front']))/distance>.32:
                    for n,uv,depth in project_insulators(tr['xy'],tr['front'],K,D,R,t):
                        result=color_at(hsv,uv,depth,K[0,0])
                        if result:
                            tr['votes'][n].append(result[0]); counts=Counter(tr['votes'][n]); c,count=counts.most_common(1)[0]
                            if count>=4 and count/len(tr['votes'][n])>=.70: tr['colors'][n]=c
        self.publish()
    def publish(self,status=None):
        with self.lock:
            if status is not None: self.status=status
            supports=[]; records=[]
            for i,tr in self.tracks.items():
                if len(tr['samples'])<3: continue
                x,y=map(float,tr['xy']); supports.append({'id':i,'x':x,'y':y,'front_direction':tr['front'].tolist()})
                for n,c in sorted(tr['colors'].items()): records.append({'support_id':i,'support_x':x,'support_y':y,'number':n,'color':c,'state':STATES[c]})
            payload={'frame_id':'aruco_map','schema_version':1,'mission_status':self.status,'active':self.active,'supports':supports,'insulators':records,'supports_detected':len(supports),'insulators_detected':len(records)}
            self.pub.publish(String(data=json.dumps(payload,ensure_ascii=False)))
    def start(self,_):
        with self.lock:
            if self.active or (self.thread and self.thread.is_alive()): return TriggerResponse(False,'Миссия уже выполняется')
            if self.status=='LANDING_FAILED' or self.status=='KILLED': return TriggerResponse(False,'Перезапустите SITL после аварии')
            self.tracks.clear(); self.next_id=1; self.home=None; self.inspect_id=None; self.stop.clear(); self.kill.clear(); self.active=True; self.publish('STARTING'); self.thread=threading.Thread(target=self.run,daemon=True); self.thread.start()
        return TriggerResponse(True,'Миссия запущена')
    def halt(self,_):
        if not self.active: return TriggerResponse(False,'Нет миссии')
        self.stop.set(); self.publish('STOP_REQUESTED'); return TriggerResponse(True,'Запрошен возврат и посадка')
    def emergency(self,_):
        if not rospy.get_param('~simulation_mode',False) or not rospy.get_param('/use_sim_time',False): return TriggerResponse(False,'Только SITL')
        if not self.active: return TriggerResponse(False,'Нет миссии')
        with self.command:
            self.stop.set(); self.kill.set()
            try:
                rospy.wait_for_service('/mavros/cmd/command',timeout=2)
                r=rospy.ServiceProxy('/mavros/cmd/command',CommandLong)(broadcast=False,command=400,confirmation=0,param1=0.,param2=21196.,param3=0.,param4=0.,param5=0.,param6=0.,param7=0.)
                if not r.success: raise RuntimeError('PX4 rejected disarm')
                self.publish('KILLED'); return TriggerResponse(True,'SITL: команда аварийного disarm принята')
            except Exception as e:
                self.kill.clear(); self.publish('STOP_REQUESTED'); return TriggerResponse(False,'Disarm failed; fallback landing: '+str(e))
    def check(self,ignore_stop=False):
        if rospy.is_shutdown() or self.kill.is_set() or (self.stop.is_set() and not ignore_stop): raise InterruptedError('Mission interrupted')
    def get(self,frame='aruco_map'):
        r=self.telemetry(frame_id=frame)
        if not all(math.isfinite(v) for v in (r.x,r.y,r.z)): raise RuntimeError('Invalid telemetry '+frame)
        return r
    def until(self,fn,timeout,ignore_stop=False):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            self.check(ignore_stop)
            try:
                value=fn()
                if value: return value
            except (rospy.ServiceException,RuntimeError): pass
            time.sleep(.15)
        raise RuntimeError('Timeout')
    def goto(self,x,y,z,yaw=float('nan'),speed=None,arm=False,ignore_stop=False):
        if max(abs(x),abs(y))>6.8: raise RuntimeError('Waypoint out of map')
        with self.command:
            self.check(ignore_stop); r=self.nav(x=x,y=y,z=z,yaw=yaw,speed=speed or self.speed,frame_id='aruco_map',auto_arm=arm)
            if not r.success: raise RuntimeError(r.message)
        def arrived():
            p=self.get(); angle=math.atan2(math.sin(p.yaw-yaw),math.cos(p.yaw-yaw)) if math.isfinite(yaw) else 0
            speed_ok=all(math.isfinite(v) for v in (p.vx,p.vy,p.vz)) and math.sqrt(p.vx**2+p.vy**2+p.vz**2)<.35
            return math.hypot(p.x-x,p.y-y)<.17 and abs(p.z-z)<.15 and abs(angle)<.14 and speed_ok
        self.until(arrived,40,ignore_stop)
    def dwell(self,sec):
        end=time.monotonic()+sec
        while time.monotonic()<end: self.check(); time.sleep(.1)
    def confirmed(self):
        with self.lock: return [(i,tr['xy'].copy(),tr['front'].copy()) for i,tr in self.tracks.items() if len(tr['samples'])>=3]
    def search(self):
        rows=np.arange(-6,6.01,self.step)
        for k,y in enumerate(rows):
            for x in (rows if k%2==0 else rows[::-1]):
                self.goto(float(x),float(y),self.height)
                for yaw in np.linspace(-math.pi,math.pi,4,endpoint=False):
                    self.goto(float(x),float(y),self.height,float(yaw)); self.dwell(.8)
                    if len(self.confirmed())>=3: return
    def inspect(self):
        targets=self.confirmed()
        if not targets: return
        # Front direction points toward first tower; sort from first to last.
        axis=-np.mean([n for _,_,n in targets],axis=0); targets.sort(key=lambda t:np.dot(t[1],axis))
        for i,xy,n in targets:
            self.publish('INSPECT '+i); side=np.array([-n[1],n[0]])
            for forward,side_sign in [(1,1),(1,-1),(-1,1)]:
                p=xy+forward*1.25*n+side_sign*1.35*side; yaw=math.atan2(xy[1]-p[1],xy[0]-p[0]); self.goto(*p,self.height,yaw)
                self.goto(*p,self.zinspect,yaw,speed=.3)
                with self.lock: self.inspect_id=i
                self.dwell(5.)
                with self.lock:
                    self.inspect_id=None; complete=len(self.tracks[i]['colors'])==4
                self.goto(*p,self.height,yaw,speed=.35)
                if complete: break
    def run(self):
        airborne=False; final='FAILED'; error=''
        try:
            if not rospy.get_param('~simulation_mode',False) or not rospy.get_param('/use_sim_time',False): raise RuntimeError('SITL only')
            for service in ('/get_telemetry','/navigate','/land'): rospy.wait_for_service(service,timeout=20)
            self.until(lambda:self.K is not None and time.monotonic()-self.last_image<2,20)
            # The floor markers may not be visible on the ground. Prefer measured map home;
            # otherwise take off vertically using body frame, then acquire map at altitude.
            try: initial=self.get(); self.home=(initial.x,initial.y)
            except Exception: initial=None
            self.publish('TAKEOFF'); airborne=True
            if initial is not None: self.goto(*self.home,self.height,arm=True)
            else:
                local0=self.get('map')
                with self.command:
                    self.check(); r=self.nav(x=0.,y=0.,z=self.height,yaw=float('nan'),speed=.4,frame_id='body',auto_arm=True)
                    if not r.success: raise RuntimeError(r.message)
                self.until(lambda: self.get('map').z>=local0.z+self.height-.20,30)
                p=self.until(lambda:self.get(),25); self.home=(p.x,p.y)
            self.publish('SEARCH'); self.search(); self.inspect(); final='FINISHED' if len(self.confirmed())==3 and sum(len(self.tracks[i]['colors']) for i,_,_ in self.confirmed())==12 else 'FINISHED_PARTIAL'
        except InterruptedError: final='STOPPED'
        except Exception as e: error=str(e); rospy.logerr('Mission: %s',e)
        finally:
            with self.lock: self.inspect_id=None
            # Wait for the emergency service outcome before deciding whether to land.
            with self.command: killed=self.kill.is_set()
            if airborne and not killed:
                try:
                    self.publish('RETURNING'); p=self.get(); self.goto(p.x,p.y,self.height,ignore_stop=True)
                    if self.home is not None: self.goto(*self.home,self.height,ignore_stop=True)
                except Exception as e: rospy.logerr('Return failed, landing here: %s',e); final='FAILED_RETURN'
                try:
                    with self.command:
                        if not self.kill.is_set():
                            self.publish('LANDING'); response=self.land()
                            if not response.success: raise RuntimeError(response.message)
                    if not self.kill.is_set(): self.until(lambda:not self.telemetry(frame_id='map').armed,40,True)
                except InterruptedError: pass
                except Exception as e: rospy.logerr('Landing: %s',e); final='LANDING_FAILED'
            with self.lock:
                self.active=False; self.publish('KILLED' if self.kill.is_set() else final)

def main():
    rospy.init_node('lep_inspection_node'); Mission(); rospy.spin()
if __name__=='__main__': main()
