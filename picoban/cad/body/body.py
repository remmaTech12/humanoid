import cadquery as cq,numpy as np,pickle,os,json,struct
from pathlib import Path
D=Path(__file__).resolve().parent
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
def export_glb(assembly,path):
 # CadQuery writes raw mm. Match picoban.glb: metres, Y up, robot front on +Z.
 assembly.export(str(path),tolerance=.02,angularTolerance=.14)
 data=path.read_bytes()
 n=struct.unpack_from('<I',data,12)[0]
 doc=json.loads(data[20:20+n])
 for i in doc['scenes'][doc.get('scene',0)]['nodes']:
  doc['nodes'][i].update(rotation=[-.5,-.5,-.5,.5],scale=[.001]*3)
 text=json.dumps(doc,separators=(',',':')).encode()
 text+=b' '*(-len(text)%4)
 rest=data[20+n:]
 path.write_bytes(struct.pack('<4sII',b'glTF',2,20+len(text)+len(rest))+struct.pack('<I4s',len(text),b'JSON')+text+rest)
body=b(-1,0,-1,54,35.4,2)
# Front battery bay. Cable exit below wall and at the front of the ledge.
body=body.union(b(23.5,0,57.25,5,35.4,7.5)).union(b(18.5,0,60,10,35.4,2)).union(b(-18.1,0,60,19.8,35.4,2))
body=body.union(b(15.4,0,34.75,1.6,32.4,48.5)).union(b(20.3,0,9.8,11.4,32.4,1.6))
L=[]
for s in [-1,1]:
 wall=b(-1,s*16.9,30.5,54,1.6,61)
 for x,z,w,h in [(4,27.6,20,8)]:
  wall=wall.cut(b(x,s*17,z,w,6,h).edges('|Y').fillet(2))
 body=body.union(wall)
 body=body.union(b(-5.8,13.1*s,7,4.4,6.4,5.6).cut(rod(-9,12*s,7,.85,7)))
 for z in [4,57]:body=body.union(b(22,14*s,z,8,6,6,1)).cut(rod(17.8,14*s,z,.85,10))
 for z in [3,55]:
  body=body.union(b(-24,15.25*s,z,8,4.9,4.9)).cut(rod(-30,15.25*s,z,.85,9))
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
# head posts continue from rear bridge
support=front(-11.5,0,79,7,35.4,36,3).cut(b(-8,0,79,11,31.8,32))
for s in [-1,1]:
 support=support.union(b(-9,13.95*s,82,10.8,3.7,5).cut(across(-6,20*s,82,.81,8*s)))
 support=support.union(b(-5.8,13.1*s,91,4.4,6.4,5.6).cut(rod(-9,12*s,91,.85,7)))
 support=support.union(b(-11.5,16.9*s,61,6,1.6,8))
body=body.union(support)

# Slide-on front cap. Battery is removable towards +X.
door=front(30.75,0,29.5,9.5,35.4,63,2.7).cut(front(28.5,0,29.5,10,31.8,59.4,1.3))
for sign in [-1,1]:
 door=door.cut(b(26.8,17*sign,52.75,3,2.8,3.4))
 for z in (4,57):
  door=door.union(rod(26,14*sign,z,2.94,8.2)).cut(rod(25,14*sign,z,1.15,12)).cut(rod(29.5,14*sign,z,2.22,8))
  L.append(mesh('front_screw',rod(29.5,14*sign,z,1.9,1.1).union(rod(21.5,14*sign,z,.95,8)),'61788b'))
# Rear panel, RD1 cutout and one continuous rounded elliptical lip.
cap=front(-32.75,0,29.5,9.5,35.4,63,2.2).cut(front(-30,0,29.5,8,32,59.6,1.0))
cap=cap.cut(rod(-40,0,29,6.075,8).intersect(b(-37,0,29,12,16,11.05)))
for sign in [-1,1]:
 for z in (3,55):
  cap=cap.union(rod(-36,15.25*sign,z,2.45,8)).cut(rod(-47,15.25*sign,z,1.15,20)).cut(rod(-47,15.25*sign,z,2.1,17))
  L.append(mesh('rear_screw',rod(-31.2,15.25*sign,z,1.9,1.2).union(rod(-30,15.25*sign,z,.95,6)),'61788b'))
def oval(start,l,w,h):
 return cq.Workplane('YZ',origin=(start,0,29)).ellipse(w/2,h/2).extrude(l)
guard=oval(-56.5,19.5,34,50).cut(oval(-58,22,26,42)).edges('<X').fillet(1.7)
cap=cap.union(guard)
def flip(part):return part.rotate((0,0,0),(0,0,1),180).translate((.5,0,6.5))
box=b
rounded=front
def rocker(sign):
 vec=[(48,-12),(48,12),(54,9),(50,-10)]
 key=cq.Workplane('XZ').polyline([(x,22.5+sign*z) for x,z in vec]).close().extrude(7.7,both=True).edges('|Y').fillet(.5)
 return key
case=rounded(43,0,22.5,10,19.5,30.5,9.65)
neck=rod(29,0,22.5,6,9).intersect(box(34,0,22.5,12,14,10.9))
nut=rod(30.5,0,22.5,8.7,4).cut(rod(30,0,22.5,6,6))
tabs=[box(19.65,0,22.5,18.7,6.3,.8),box(24.15,0,19.2,9.7,6.3,.8)]
# Rectangular clearance allowances for two insulated right-angle terminals. Not part CAD.
keep=[box(13.5,0,24.25,12,9,5),box(22.5,0,17.45,12,9,5)]
def overlap(a,b):
 return sum(t.Volume() for t in a.intersect(b).solids().vals())
def vertices(obj):
 return np.array([v.toTuple() for v in obj.val().tessellate(.02,.08)[0]])

cell=b(24.5,0,31.9,15,25,42,.9)
plug=b(15.4,0,4.6,18.2,10.5,7.5,.6)
face=front(3,0,79,36,35.4,36,3).cut(b(0,0,78,35,31.8,34)).cut(front(20,0,80,10,20,20,2))
face=face.cut(b(-14.9,0,79,14,42,42))
for sign in (-1,1):
 # Clear the two upper PCB bosses by 0.2 mm on each side.
 face=face.cut(b(-5.8,15.5*sign,91,5.2,2,6.2))
 face=face.cut(across(-6,20*sign,82,1.1,8*sign))
parts={'face_guard':face,'frame':body,'battery_door':door,'rd1_guard':cap}
R={'RD1':flip(case),'rocker':flip(rocker(1)),'nut':flip(nut),'thread':flip(neck),'bladeA':flip(tabs[0]),'bladeB':flip(tabs[1]),'battery':cell,'plug':plug}
space={'terminalA':flip(keep[0]),'terminalB':flip(keep[1])}
if __name__=='__main__':
 from itertools import combinations,product
 from scipy.spatial import ConvexHull
 assembly=cq.Assembly(name='body')
 for n,obj in parts.items():
  assembly.add(obj,name=n,color=cq.Color(0.68,0.76,0.81))
  print(n,obj.val().isValid(),len(obj.solids().vals()),round(obj.val().Volume()/1000,2),flush=True)
  assert obj.val().isValid() and len(obj.solids().vals())==1
  obj.val().exportStl(str(D/(n+'.stl')),tolerance=.02,angularTolerance=.14)
  L.append(mesh(n,obj,'adc2cf'))
 export_glb(assembly,D/'body_assembly.glb')
 for k,obj in R.items():
  color={'RD1':'252d34','rocker':'151a21','battery':'344961','plug':'ed9331','nut':'76899b','thread':'334455'}.get(k,'dca341')
  L.append(mesh(k,obj,color))
 pickle.dump(L,open(D/'geometry.tmp','wb'))
 for (na,a),(nb,o) in combinations(parts.items(),2):
  volume=overlap(a,o)
  print(na,nb,volume,flush=True)
  assert volume<1e-6
 for name,o in {**R,**space,'rockerOff':flip(rocker(-1))}.items():
  for n,obj in parts.items():
   v=overlap(obj,o)
   if v>1e-6:print('CHECK',name,n,v,flush=True)
 for i in range(0,51,5):
  assert overlap(body,cell.translate((i,0,0)))<1e-6
 print('Battery extraction +X: 11 samples passed')
 K=ConvexHull(vertices(guard)).equations
 pts=np.array(list(product([-54.3,-47.5],[-8.5,8.5],[15.5,42.5])))
 # Use whole panel hull for the back of the actuator envelope.
 K=ConvexHull(np.vstack((vertices(guard),vertices(cap)))).equations
 print('min plane clearance',-(pts@K[:,:3].T+K[:,3]).max())
