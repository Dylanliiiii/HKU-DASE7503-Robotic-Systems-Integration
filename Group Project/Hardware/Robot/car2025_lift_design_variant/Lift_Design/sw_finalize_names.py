from sw_direct_shaft import *

a=load_assembly()
d=cast('IModelDoc2',a.comp['rack'].GetModelDoc2())
path=PARTS/'L04_Captured_Rack_140.SLDPRT'
code=d.SaveAs3(str(path),0,1)
if code!=0 or not path.exists():raise RuntimeError(('Rack rename',code))
p=cast('IPartDoc',a.comp['pinion'].GetModelDoc2())
f=cast('IFeature',p.FeatureByName('Gear_face_width_6'))
if f:f.Name='Gear_face_width_8'
cast('IModelDoc2',p).Save3(1,0,0)
savekeys(a);activate(a.d);a.d.ForceRebuild3(False);a.save()
checks=[]
for path in sorted({c.GetPathName() for c in a.comp.values()}):
 d=cast('IModelDoc2',SW.GetOpenDocumentByName(path))
 if Path(path).parent!=PARTS:continue
 bodies=cast('IPartDoc',d).GetBodies2(0,False) or []
 row={'part':Path(path).name,'solid_bodies':len(bodies),'feature_errors':feature_errors(d)}
 checks.append(row)
 if len(bodies)!=1 or row['feature_errors']:raise RuntimeError(str(row))
(OUT/'native_part_checks.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
# Read the final deck-hole centres from cylindrical faces, rather than a stale sketch list.
d=cast('IPartDoc',a.comp['deck'].GetModelDoc2());holes={}
for b0 in d.GetBodies2(0,False):
 for f0 in cast('IBody2',b0).GetFaces():
  f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
  if not s.IsCylinder():continue
  v=s.CylinderParams
  if abs(v[5])>.99 and f.GetArea()>2*math.pi*v[6]*.0039:
   x,z,r=round(v[0]*1000,4),round(-v[1]*1000,4),round(v[6]*1000,4)
   holes[(x,z,r)]={'x_mm':x,'z_mm':z,'diameter_mm':2*r}
(OUT/'deck_holes.json').write_text(json.dumps(list(holes.values()),indent=2),encoding='utf-8')
print('Native parts verified',len(checks),'deck circular holes',len(holes),flush=True)
