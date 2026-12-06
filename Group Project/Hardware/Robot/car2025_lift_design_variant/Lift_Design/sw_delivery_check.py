from sw_car import *
import hashlib,zipfile

a=load_car();a.d.ShowConfiguration2('01_Folded');a.d.EditRebuild3()
rows=[];seen=set()
for c0 in a.a.GetComponents(False):
 c=cast('IComponent2',c0);path=Path(c.GetPathName())
 if path.parent!=PARTS or str(path) in seen:continue
 seen.add(str(path));d=cast('IModelDoc2',c.GetModelDoc2())
 bodies=cast('IPartDoc',d).GetBodies2(0,False) or []
 row={'part':path.name,'solid_bodies':len(bodies),'feature_errors':feature_errors(d)}
 assert len(bodies)==1 and not row['feature_errors'],row
 rows.append(row)
(OUT/'native_part_checks.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
old=json.loads((OUT/'original_file_hashes.json').read_text(encoding='utf-8'))
assert all(hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in old.items())
with zipfile.ZipFile(OUT/'Car_Lift_Editable_PackAndGo.zip') as z:
 assert z.testzip() is None
 files=set(z.namelist())
 for c0 in a.a.GetComponents(False):
  c=cast('IComponent2',c0)
  if c.IsSuppressed():continue
  assert Path(c.GetPathName()).name in files,c.GetPathName()
 assert 'car.SLDASM' in files
activate(a.d);a.d.ClearSelection2(True);a.d.ShowNamedView2('*等轴测',C.swIsometricView);a.d.ViewZoomtofit2();a.d.GraphicsRedraw2()
saved=a.d.Save3(1,0,0);assert saved[0] and saved[1]==0,saved
print('FINAL',len(rows),'native parts; originals unchanged; all referenced files packaged; save',saved,flush=True)
