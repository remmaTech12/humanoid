import numpy as np,collections
for k in ['Frame','Door']:
 a=np.fromfile('R95/'+k+'.stl',offset=84,dtype='3f4,(3,3)f4,u2')['f1']
 p,i=np.unique(a.reshape(-1,3),axis=0,return_inverse=True);i=i.reshape(-1,3)
 ct=collections.Counter(tuple(sorted((x,y))) for t in i for x,y in zip(t,np.roll(t,1)))
 print(k,len(a),'edges',collections.Counter(ct.values()),'extents',np.ptp(p,axis=0),flush=True)
exec(open('r95.py').read().split('body=b(')[0])
v=cq.importers.importStep('R95/Frame.step')
def check(k,q):
 vol=sum(o.Volume() for o in v.intersect(q).solids().vals());print(k,round(vol,6),flush=True)
for s in [-1,1]:
 check('shoulder rear slide',b(-15,31.1*s,41,83,26,20))
 check('shoulder seat',b(9.5,31.3*s,41,34,26.4,20).union(across(2,41*s,41,8,-6.5*s)))
 check('hip slide',b(-16,28*s,16.5,81,20,26))
 check('hip seat',b(7.5,28*s,14.75,34,20,23.5).union(cyl(0,28*s,0,8,4)))
check('battery slide',b(-37,0,35,51,25,42))

check('plug insertion before PCB',b(-19,0,6,53,18.2,7.5))
check('cable space',b(-7.25,0,6,2.4,8,5))
# Test the two leads together with the removable half of the battery connector.
from scipy.interpolate import PchipInterpolator
for sign in (-1,1):
 pts=[[-18+1.6*sign,y,z] for y,z in [(-9,6),(-12,7),(-12,11),(-9,14)]]
 a=PchipInterpolator(np.arange(4),pts)(np.linspace(0,3,155))
 mins=[]
 for x,y,z in a:
  # Distances to the lower door boss, outer wall, shelf cut and case floor.
  boss=np.hypot(max(0,y+12.8),max(0,z-5.45))
  mins.append(min(boss,16.1+y,-13-x,-6-y,z)-1.2)
 print('lead',sign,'estimated rear insertion clearance mm (155 samples, straight withdrawal)',round(min(mins),3))
