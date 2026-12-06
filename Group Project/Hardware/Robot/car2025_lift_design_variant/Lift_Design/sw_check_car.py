from sw_car import *
import hashlib

def true_bbox(a):
 lo=[1e9]*3;hi=[-1e9]*3;items=[]
 for c0 in a.a.GetComponents(False):
  c=cast('IComponent2',c0);d=cast('IModelDoc2',c.GetModelDoc2())
  if d is None or d.GetType()!=C.swDocPART or c.IsSuppressed():continue
  bodies=cast('IPartDoc',d).GetBodies2(0,False) or [];m=list(cast('IMathTransform',c.Transform2).ArrayData)
  cl=[1e9]*3;ch=[-1e9]*3
  for b0 in bodies:
   b=cast('IBody2',b0)
   for axis in range(3):
    direction=[m[axis],m[3+axis],m[6+axis]]
    for sign in (-1,1):
     result=b.GetExtremePoint(*(sign*v for v in direction));ok,*pt=result
     if not ok:raise RuntimeError('Extreme point failed')
     v=(sum(m[j*3+axis]*pt[j] for j in range(3))+m[9+axis])*1000
     cl[axis]=min(cl[axis],v);ch[axis]=max(ch[axis],v)
  lo=[min(lo[j],cl[j]) for j in range(3)];hi=[max(hi[j],ch[j]) for j in range(3)]
  items.append({'component':c.Name2,'min':cl,'max':ch})
 return {'min':lo,'max':hi,'size':[hi[j]-lo[j] for j in range(3)],'items':items}

def check_car():
 a=load_car();original=json.loads((OUT/'original_components.json').read_text(encoding='utf-8'))
 current={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(False)}
 removed={'classic2ND-1','housing-1','gear_links2-2','lifting_base-1','gear_links2-1','lifting_base_upper-1','gear_links-1','gear_links_input-2','new plate-2','MG996R舵机-1','MG995_flange-1'}
 missing=[r['name'] for r in original if r['name'] not in removed and r['name'] not in current]
 if missing:raise RuntimeError('Missing preserved components '+str(missing))
 if removed & set(current):raise RuntimeError('Old upper parts still present '+str(removed & set(current)))
 preserved=[]
 for r in original:
  c=current.get(r['name'])
  if c is None:continue
  m=list(cast('IMathTransform',c.Transform2).ArrayData)
  err=max(abs(m[i]-r['transform'][i]) for i in range(16))
  preserved.append({'component':r['name'],'max_transform_difference':err})
 if any(r['max_transform_difference']>1e-8 for r in preserved):raise RuntimeError('Original positions changed '+str(preserved))
 old=json.loads((OUT/'original_file_hashes.json').read_text(encoding='utf-8'))
 changed=[name for name,sha in old.items() if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=sha]
 if changed:raise RuntimeError('Original part files changed '+str(changed))
 results=[]
 for name in ('01_Folded','02_Shelf_Contact','03_Lift_15mm','04_Maximum_Travel'):
  a.d.ShowConfiguration2(name);a.d.EditRebuild3();show(a.d,'Checking complete car '+name,2)
  a.comp={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(True)}
  row={'configuration':name,'feature_errors':feature_errors(a.d),'interferences':interference(a),'bbox':true_bbox(a)}
  print(json.dumps({k:v if k!='bbox' else {k2:v2 for k2,v2 in v.items() if k2!='items'} for k,v in row.items()},ensure_ascii=False),flush=True);results.append(row)
 a.d.ShowConfiguration2('01_Folded');a.d.SaveAs3(str(ROOT/'car.SLDASM'),0,1)
 (OUT/'verification_car.json').write_text(json.dumps({'preserved_components':preserved,'original_file_hash_changes':changed,'positions':results},ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__':check_car()
