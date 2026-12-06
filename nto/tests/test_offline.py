import json, math, sys, tempfile, unittest, random
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'simulation'),str(ROOT/'ros/lep_inspection/src')]
from lep_project.generate_lep_world import generate, write_world, distance_segment, OFFSETS
from lep_inspection.vision import basis, estimate, OBJECT, project_insulators, color_at, PLATE_OFFSET

class TestGeometry(unittest.TestCase):
    def test_many_seeds(self):
        for seed in range(150):
            w=ET.Element('world'); desc=generate(w,seed); supports=desc['supports']; pts=[p['base_center'] for p in supports]; self.assertEqual(len(supports),3); self.assertEqual(len(w.findall('model')),17)
            self.assertTrue(5-1e-8<=math.dist(pts[0],pts[2])<=10+1e-8)
            self.assertGreaterEqual(min(math.dist(pts[0],pts[1]),math.dist(pts[1],pts[2])),2.5-1e-8)
            self.assertGreaterEqual(distance_segment((0,0),pts[0],pts[2]),1.8-1e-8)
            self.assertEqual({i['color'] for s in supports for i in s['insulators'].values()},{'red','brown','black'})
            for i,s in enumerate(supports):
                front=np.array(s['front_side_dir']); right=np.array([-front[1],front[0]]); self.assertAlmostEqual(np.linalg.norm(front),1)
                for n,record in s['insulators'].items():
                    attach=np.array(record['attach']); bottom=np.array(record['bottom']); self.assertAlmostEqual(attach[2]-bottom[2],.15); self.assertAlmostEqual(np.dot(attach[:2]-pts[i][:2],right),.6 if int(n) in (1,4) else -.6); self.assertAlmostEqual(attach[2],1.2 if int(n)<=2 else .9); self.assertTrue(max(abs(attach[:2]))<7)
            for i,span in enumerate(desc['spans']):
                self.assertEqual(len(span['wires']),4)
                for wire in span['wires']:
                    n=str(wire['number']); self.assertEqual(wire['from'],supports[i]['insulators'][n]['bottom']); self.assertEqual(wire['to'],supports[i+1]['insulators'][n]['bottom'])
    def test_reproducibility_and_merge(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp); base=p/'base.world'; base.write_text('<sdf version="1.6"><world name="default"><include><uri>model://aruco_test</uri></include><physics name="original" type="ode"/></world></sdf>'); a=write_world(p/'a.world',p/'a.json',42,base); b=write_world(p/'b.world',p/'b.json',42,base); self.assertEqual(a,b); self.assertEqual((p/'a.world').read_bytes(),(p/'b.world').read_bytes()); self.assertIsNotNone(ET.parse(p/'a.world').find('./world/physics')); self.assertEqual(ET.parse(p/'a.world').findtext('./world/include/uri'),'model://aruco_test')

class TestVision(unittest.TestCase):
    def camera(self,t,look):
        forward=look-t;forward/=np.linalg.norm(forward);right=np.cross(forward,[0,0,1.]);right/=np.linalg.norm(right);down=np.cross(forward,right);return np.column_stack((right,down,forward))
    def test_pose(self):
        K=np.array([[300.,0,480],[0,300,360],[0,0,1.]]); D=np.zeros(5); xy=np.array([.7,-.3]); base=np.array([*xy,0.])
        for yaw in np.linspace(-math.pi,math.pi,13):
            front=np.array([math.cos(yaw),math.sin(yaw)]); B=basis(front); center=base+np.array([0,0,.6])+B[:,2]*PLATE_OFFSET
            for height,side in [(2.2,.7),(1.15,1.0),(1.15,-1.0)]:
                t=base+B[:,2]*2+B[:,0]*side+np.array([0,0,height]);R=self.camera(t,center); pts=(R.T@((center+OBJECT@B.T)-t).T).T; quad=cv2.projectPoints(pts,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
                result=estimate(quad,K,D,R,t); self.assertIsNotNone(result); self.assertLess(np.linalg.norm(result[0]-xy),.02); self.assertGreater(np.dot(result[1],front),.99)
    def test_numbering_back_view(self):
        K=np.array([[300.,0,480],[0,300,360],[0,0,1.]]); D=np.zeros(5); xy=np.array([0.,0.]); front=np.array([-1.,0.])
        for x in (-2.,2.):
            t=np.array([x,0.,1.]);R=self.camera(t,np.array([0.,0.,1.]));uv={n:p for n,p,z in project_insulators(xy,front,K,D,R,t)};self.assertEqual(uv[1][0]>uv[2][0],x<0);self.assertLess(uv[1][1],uv[4][1])
    def test_colors(self):
        for color,bgr in [('red',(15,15,230)),('brown',(25,85,150)),('black',(15,15,15))]:
            image=np.zeros((100,100,3),np.uint8);image[:]=bgr; hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV);self.assertEqual(color_at(hsv,np.array([50,50]),2.,300)[0],color)
if __name__=='__main__': unittest.main()
