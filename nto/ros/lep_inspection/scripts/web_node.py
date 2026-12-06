#!/usr/bin/env python3
"""Local-only UI. Results come exclusively from /insulators."""
import json, threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger

class Dashboard:
    def __init__(self):
        self.lock=threading.Lock(); self.state={'mission_status':'WAITING','active':False,'supports':[],'insulators':[]}; self.index=Path(rospy.get_param('~index')).read_bytes(); self.sub=rospy.Subscriber('/insulators',String,self.update,queue_size=1)
    def update(self,msg):
        try: d=json.loads(msg.data)
        except ValueError: return
        if not isinstance(d,dict) or d.get('frame_id')!='aruco_map': return
        with self.lock: self.state=d

def main():
    rospy.init_node('lep_web'); d=Dashboard(); port=int(rospy.get_param('~port',8088))
    class Handler(BaseHTTPRequestHandler):
        def send_data(self,code,content,kind='application/json; charset=utf-8'):
            self.send_response(code); self.send_header('Content-Type',kind); self.send_header('Content-Length',str(len(content))); self.send_header('Cache-Control','no-store'); self.send_header('X-Content-Type-Options','nosniff'); self.end_headers(); self.wfile.write(content)
        def do_GET(self):
            if self.path=='/': self.send_data(200,d.index,'text/html; charset=utf-8')
            elif self.path=='/api/state':
                with d.lock: data=json.dumps(d.state,ensure_ascii=False).encode()
                self.send_data(200,data)
            else: self.send_data(404,b'{}')
        def do_POST(self):
            # Local UI only; JSON content-type and same-origin check limit cross-site requests.
            if self.headers.get('Content-Type')!='application/json' or self.headers.get('Origin') not in (None,f'http://127.0.0.1:{port}',f'http://localhost:{port}'):
                self.send_data(403,b'{}'); return
            services={'/api/start':'/start_mission','/api/stop':'/stop_mission','/api/kill':'/kill_switch'}; name=services.get(self.path)
            if not name: self.send_data(404,b'{}'); return
            try:
                rospy.wait_for_service(name,timeout=2); response=rospy.ServiceProxy(name,Trigger)(); result={'success':response.success,'message':response.message}
            except Exception as e: result={'success':False,'message':str(e)}
            self.send_data(200,json.dumps(result,ensure_ascii=False).encode())
        def log_message(self,*args): pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler); threading.Thread(target=server.serve_forever,daemon=True).start(); rospy.loginfo('UI: http://127.0.0.1:%d',port)
    try: rospy.spin()
    finally: server.shutdown(); server.server_close()
if __name__=='__main__': main()
