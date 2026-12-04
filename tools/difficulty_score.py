import json,math,sys
from pathlib import Path
repo=Path('/mnt/d/3dprint/packing-tools/box-packer')
d=json.loads((repo/'runs/seti-scad-direct-20261128-221805/full/input.json').read_text())
L,W,H=d['box']['inner_size_mm']; zmax=H+d['box']['max_lid_mm']
def area_ring(r):
 return abs(sum(r[i][0]*r[(i+1)%len(r)][1]-r[(i+1)%len(r)][0]*r[i][1] for i in range(len(r))))/2
def hull(points):
 pts=sorted(set((round(x,9),round(y,9)) for x,y in points))
 if len(pts)<=1:return pts
 def cross(o,a,b): return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lower=[]
 for p in pts:
  while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=1e-12: lower.pop()
  lower.append(p)
 upper=[]
 for p in reversed(pts):
  while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=1e-12: upper.pop()
  upper.append(p)
 return lower[:-1]+upper[:-1]
def min_width(h):
 if len(h)<3:return 0
 best=1e300
 for i in range(len(h)):
  a=h[i]; b=h[(i+1)%len(h)]; dx=b[0]-a[0]; dy=b[1]-a[1]; l=math.hypot(dx,dy)
  if l<1e-12: continue
  nx=-dy/l; ny=dx/l
  vals=[nx*x+ny*y for x,y in h]
  best=min(best,max(vals)-min(vals))
 return best
def max_diam(h):
 best=0
 for i in range(len(h)):
  for j in range(i+1,len(h)):
   best=max(best,math.dist(h[i],h[j]))
 return best
rows=[]
for p in d['parts']:
 g=p['geometry']
 if g['type']=='box':
  x,y,h=g['size_mm']; poly_area=x*y; hull_area=x*y; conc=0; minw=min(x,y); diam=math.hypot(x,y); height=h
 else:
  outer=[tuple(v) for v in g['outer']]
  holes=[[tuple(v) for v in ring] for ring in g.get('holes',[])]
  poly_area=area_ring(outer)-sum(area_ring(r) for r in holes)
  hh=hull(outer); hull_area=area_ring(hh); conc=max(0,1-poly_area/hull_area) if hull_area>0 else 0
  minw=min_width(hh); diam=max_diam(hh); height=g['height_mm']
 S=poly_area/(L*W); E=1-minw/diam if diam>0 else 0; Hr=height/zmax
 score=.5*S+.2*conc+.2*E+.1*Hr
 rows.append((score,p['id'],p.get('quantity',1),S,conc,E,Hr,minw,diam,height))
rows.sort(reverse=True)
print(f"{'score':>7} {'id':30s} {'q':>2} {'S':>6} {'C':>6} {'E':>6} {'H':>6} {'minW':>7} {'diam':>7} {'h':>6}")
for r in rows:
 print(f"{r[0]:7.3f} {r[1]:30s} {r[2]:2d} {r[3]:6.3f} {r[4]:6.3f} {r[5]:6.3f} {r[6]:6.3f} {r[7]:7.2f} {r[8]:7.2f} {r[9]:6.2f}")
