import cadquery as cq,numpy as np,pickle,os
from pathlib import Path
D=Path('R95');D.mkdir(exist_ok=True)
def b(x,y,z,l,w,h,r=0):
 a=cq.Workplane().box(l,w,h)
 if r:a=a.edges('|Z').fillet(r)
 return a.translate((x,y,z))
def cyl(x,y,z,r,h):return cq.Workplane(origin=(x,y,z)).circle(r).extrude(h)
def rod(x,y,z,r,h):return cq.Workplane('YZ',origin=(x,y,z)).circle(r).extrude(h)
def across(x,y,z,r,h):return cq.Workplane('XZ',origin=(x,y,z)).circle(r).extrude(h)
def front(x,y,z,l,w,h,r):return b(x,y,z,l,w,h).edges("|X").fillet(r) if r else b(x,y,z,l,w,h)
def mesh(k,obj,c):
 a,f=obj.val().tessellate(.03,.13);return k,np.array([v.toTuple()for v in a]),np.array(f,'i'),c
body=b(-1,0,-1,54,35.4,2)
door=front(-29,0,29.5,2,35.4,63,0)
# Rear-open corner notch for battery leads. Stop at the inside face of the sidewall.
shelf=b(-18.5,0,12.8,19,32.4,1.6)
notch=b(-21,-12,12.8,16,12,5).edges('|Z and >X and >Y').fillet(2)
shelf=shelf.cut(notch)
body=body.union(shelf).union(b(23.5,0,57.25,5,35.4,7.5)).union(b(18.5,0,60,10,35.4,2)).union(b(-18.1,0,60,19.8,35.4,2))
L=[]
for s in [-1,1]:
 wall=b(-1,s*16.9,30.5,54,1.6,61)
 for x,z,w,h in [(4,27.6,20,8)]:
  wall=wall.cut(b(x,s*17,z,w,6,h).edges('|Y').fillet(2))
 body=body.union(wall)
 body=body.union(b(-5.8,13.1*s,7,4.4,6.4,5.6).cut(rod(-9,12*s,7,.85,7)))
 for z in [4,48]:body=body.union(b(22,14*s,z,8,7,7,1)).cut(rod(17.8,14*s,z,.85,10))
 for z in [3,55]:
  body=body.union(b(-24,15.25*s,z,8,4.9,4.9)).cut(rod(-30,15.25*s,z,.85,9))
  door=door.cut(rod(-31,15.25*s,z,1.15,4))
  L.append(mesh('doorbolt',rod(-31.2,15.25*s,z,1.9,1.2).union(rod(-30,15.25*s,z,.95,6)),'526a7a'))
 # top rail and side web
 top=b(9.5,31.25*s,52.75,36.6,30.3,2.5)
 side=b(9.5,45.45*s,41.65,36.6,1.9,24.7)
 side=side.cut(across(2,48*s,41,8.55,6*s))
 for x in [-5.5,24.5]:
  for z in [33,49]:
   side=side.cut(across(x,48*s,z,1.12,6*s))
   L.append(mesh('bolt',across(x,s*47.3,z,1.8,.9*s).union(across(x,s*46.4,z,.91,5*s)).cut(b(x,47.3*s,z,2.5,.75,.45)).cut(b(x,47.3*s,z,.45,.75,2.5)),'e87c25'))
 body=body.union(top).union(side)
 # sole
 base=b(7.5,28.2*s,2.05,36.6,24.2,1.9,1.4).cut(cyl(0,28*s,0,8.55,5))
 for x in [-7.5,22.5]:
  for y in [20,36]:
   base=base.cut(cyl(x,y*s,0,1.12,5))
   L.append(mesh('bolt',cyl(x,y*s,.2,1.8,.9).union(cyl(x,y*s,1.1,.91,5)),'e87c25'))
 body=body.union(base)
wall93=b(-9.8,0,36.3,1.6,32.4,47.4)
body=body.union(wall93)
# head posts continue from rear bridge
support=front(-11.5,0,79,7,35.4,36,3).cut(b(-8,0,79,11,31.8,32))
for s in [-1,1]:
 support=support.union(b(-9,13.95*s,82,10.8,3.7,5).cut(across(-6,20*s,82,.81,8*s)))
 support=support.union(b(-5.8,13.1*s,91,4.4,6.4,5.6).cut(rod(-9,12*s,91,.85,7)))
 support=support.union(b(-11.5,16.9*s,61,6,1.6,8))
body=body.union(support)
for k,obj,c in [('Frame',body,'adc2cf'),('Door',door,'659fae')]:
 print(k,len(obj.solids().vals()),obj.val().isValid(),obj.val().Volume(),flush=True)
 assert len(obj.solids().vals())==1 and obj.val().isValid()
 obj.val().exportStep(str(D/(k+'.step')))
 obj.val().exportStl(str(D/(k+'.stl')),tolerance=.02,angularTolerance=.09)
 L.append(mesh(k,obj,c))
print('overlap door',body.intersect(door).val().Volume() if body.intersect(door).solids().vals() else 0,flush=True)
pickle.dump(L,open('r95parts','wb'))
