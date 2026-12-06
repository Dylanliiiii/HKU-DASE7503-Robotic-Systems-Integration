from sw_enable_drag import *

def relative(h,o):
 rh=h[:9];ro=o[:9];v=[h[9+i]-o[9+i] for i in range(3)]
 return [sum(rh[i*3+k]*ro[j*3+k] for k in range(3)) for i in range(3) for j in range(3)]+[sum(v[k]*ro[j*3+k] for k in range(3)) for j in range(3)]

def capture(a):
 pairs={};namekeys={c.Name2:k for k,c in a.comp.items()}
 for k in a.comp:
  f=cast('IFeature',a.a.FeatureByName(k+'_attached'))
  if not f:continue
  m=cast('IMate2',f.GetSpecificFeature2())
  owners=[namekeys[cast('IComponent2',cast('IMateEntity2',m.MateEntity(i)).ReferenceComponent).Name2] for i in range(m.GetMateEntityCount())]
  pairs[k]=next(o for o in owners if o!=k)
 ts={k:list(cast('IMathTransform',a.comp[k].Transform2).ArrayData) for k in set(pairs)|set(pairs.values())}
 result={'owners':pairs,'relative':{k:relative(ts[k],ts[o]) for k,o in pairs.items()}}
 (OUT/'fastener_attachment_baseline.json').write_text(json.dumps(result,indent=2),encoding='utf8')
 print('BASELINE',len(pairs),flush=True)
 return result

def validate(a,data=None):
 data=data or json.loads((OUT/'fastener_attachment_baseline.json').read_text(encoding='utf8'))
 pairs=data['owners'];ts={k:list(cast('IMathTransform',a.comp[k].Transform2).ArrayData) for k in set(pairs)|set(pairs.values())}
 errs={k:max(abs(x-y) for x,y in zip(relative(ts[k],ts[o]),data['relative'][k])) for k,o in pairs.items()}
 worst=sorted(errs.items(),key=lambda x:-x[1])[:5]
 print('ATTACHMENT_ERRORS',worst,flush=True)
 return max(errs.values())

def position(a):
 return [round(cast('IMathTransform',a.comp[k].Transform2).ArrayData[i]*1000,5) for k,i in [('rack',9),('drive_shaft',9),('platform',10)]]

def drag(a,delta,steps=28):
 before=position(a)
 dr=cast('IDragOperator',a.a.GetDragOperator());assert dr.AddComponent(a.comp['rack'],False)
 dr.ApplyToThisConfiguration=True;dr.TransformType=0;dr.DragMode=2;dr.UseAbsoluteTransform=False;dr.GraphicsRedrawEnabled=True;dr.IsDragSpecific=False;dr.IsRelaxationEval=True;dr.IsDragByRay=False;dr.CollisionDetectionEnabled=False
 begin=dr.BeginDrag();print('DRAG START',before,begin,flush=True);assert begin
 try:
  for i in range(steps):
   ok=dr.DragAsUI(tf((delta,0,0)))
   if i in (0,steps-1):print('STEP',i,ok,position(a),flush=True)
   time.sleep(.08)
 finally:
  dr.EndDrag()
  SW.CommandInProgress=False
 a.d.ForceRebuild3(False);a.d.GraphicsRedraw2()
 after=position(a);print('DRAG END',after,flush=True)
 return before,after

if __name__=='__main__':
 a=load_assembly()
 if sys.argv[1]=='baseline':
  a.d.ShowConfiguration2('01_Folded');refresh(a);a.d.ForceRebuild3(False);capture(a)
 elif sys.argv[1]=='drag':
  a.d.ShowConfiguration2(DRAG);refresh(a);a.d.ForceRebuild3(False)
  for delta in [-1,1]:
   before,after=drag(a,delta,20)
   assert abs(after[2]-before[2])>.05,(before,after)
   assert validate(a)<1e-6
  print('SAVE',a.d.Save3(1,0,0),flush=True)
 elif sys.argv[1]=='check':
  assert validate(a)<1e-6
