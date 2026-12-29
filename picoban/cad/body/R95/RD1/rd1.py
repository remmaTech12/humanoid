"""Run in this directory with Frame.step from the adjacent R95 directory."""
from pathlib import Path
import cadquery as cq
import numpy as np
from scipy.spatial import ConvexHull
def box(x,y,z,l,w,h):
 return cq.Workplane().box(l,w,h).translate((x,y,z))
def rounded(x,y,z,l,w,h,r):
 return box(x,y,z,l,w,h).edges('|X').fillet(r)
def rod(x,y,z,r,h):
 return cq.Workplane('YZ',origin=(x,y,z)).circle(r).extrude(h)
# X forward, Z up. Support face X38, screw seat X30, shoulder clearance X28.4.
panel=rounded(36.25,0,26,3.5,35.4,55,3)
rim=rounded(30.5,0,26,9,35.4,55,3).cut(rounded(30,0,26,14,31.8,51.4,2))
panel=panel.union(rim).cut(rod(33,0,22.5,6.075,7).intersect(box(36,0,22.5,8,16,11.05)))
for s in [-1,1]:
 for z in [4,48]:
  panel=panel.union(rod(26,s*14,z,3.15,10)).cut(rod(25,s*14,z,1.15,14)).cut(rod(30,s*14,z,2.35,10))
 panel=panel.cut(box(26.7,17*s,53.25,3.4,3.2,4.7))
 rail=box(47.5,s*13.85,24,21,4.7,33).edges('|Y and >X').fillet(4).edges('|Z and >X').fillet(.9)
 panel=panel.union(rail)
# simplified rocker in the two end positions. Flat pair along Z.
def rocker(sign):
 vec=[(48,-12),(48,12),(54,9),(50,-10)]
 key=cq.Workplane('XZ').polyline([(x,22.5+sign*z) for x,z in vec]).close().extrude(7.7,both=True).edges('|Y').fillet(.5)
 return key
case=rounded(43,0,22.5,10,19.5,30.5,9.65)
neck=rod(29,0,22.5,6,9).intersect(box(34,0,22.5,12,14,10.9))
nut=rod(30.5,0,22.5,8.7,4).cut(rod(30,0,22.5,6,6))
tabs=[box(19.65,0,22.5,18.7,6.3,.8),box(24.15,0,19.2,9.7,6.3,.8)]
# Rectangular clearance allowances for two insulated right-angle terminals. Not part CAD.
keep=[box(10.75,0,24.25,17.5,9,5),box(19.75,0,17.45,17.5,9,5)]
def overlap(a,b):
 return sum(t.Volume() for t in a.intersect(b).solids().vals())
def vertices(obj):
 return np.array([v.toTuple() for v in obj.val().tessellate(.02,.08)[0]])
if __name__=='__main__':
 frame=cq.importers.importStep('Frame.step' if Path('Frame.step').exists() else '../Frame.step')
 assert panel.val().isValid() and len(panel.solids().vals())==1
 for part in [frame,case,neck,nut,*tabs,*keep,rocker(1),rocker(-1)]:
  assert overlap(panel,part)<1e-5
 for part in [case,neck,nut,*tabs,*keep,rocker(1),rocker(-1)]:
  assert overlap(frame,part)<1e-5
 print('Frame, panel and switch fit checks passed. Panel cm3',panel.val().Volume()/1000)
 K=ConvexHull(vertices(panel)).equations
 import itertools
 # reference actuator envelope includes both ends and dimensional allowances
 pts=np.array(list(itertools.product([48,54.8],[-8.5,8.5],[9,36])))
 r=-(pts@K[:,:3].T+K[:,3]).max(0)
 print('Rigid-plane min clearance to assumed envelope (mm)',min(r))
 assert min(r)>0
 panel.val().exportStep('Belly_RD1.step')
 panel.val().exportStl('Belly_RD1.stl',tolerance=.01,angularTolerance=.14)
 ass=cq.Assembly()
 for n,o,c in [('Panel',panel,'lightgray'),('Case',case,'black'),('Nut',nut,'gray'),('M12',neck,'black'),('Rocker',rocker(1),'black'),('Tab_A',tabs[0],'gold'),('Tab_B',tabs[1],'gold'),('Space_A',keep[0],'tomato'),('Space_B',keep[1],'orange')]:
  ass.add(o,name=n,color=cq.Color(c))
 ass.save('RD1_fit.step')
