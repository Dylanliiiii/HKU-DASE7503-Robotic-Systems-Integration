from sw_enable_drag import *
a=load_assembly();a.d.ShowConfiguration2(DRAG);refresh(a);a.d.ClearSelection2(True)
def statep():
 mats={k:list(cast('IMathTransform',a.comp[k].Transform2).ArrayData) for k in ['rack','drive_shaft','platform','pinion','R1a','R2a','L1a','L2a']}
 return {'rack_x':mats['rack'][9]*1000,'shaft_x':mats['drive_shaft'][9]*1000,'platform_y':mats['platform'][10]*1000,'angles':[math.degrees(math.atan2(mats[k][1],mats[k][0])) for k in ['R1a','R2a','L1a','L2a']],'gear_angle':math.degrees(math.atan2(mats['pinion'][1],mats['pinion'][0]))}
res=[]
for target in [55,35,10,35,55,30]:
 dr=cast('IDragOperator',a.a.GetDragOperator());dr.AddComponent(a.comp['rack'],False)
 dr.ApplyToThisConfiguration=True;dr.TransformType=2;dr.DragMode=0;dr.UseAbsoluteTransform=True;dr.GraphicsRedrawEnabled=True;dr.IsDragSpecific=False;dr.IsRelaxationEval=True;dr.IsDragByRay=False
 print('TARGET',target,'START',statep(),flush=True);dr.BeginDrag()
 for i in range(55):
  ok=dr.Drag(tf((target,0,-9)))
  if i in [1,20,54]:print(i,ok,statep(),flush=True)
  time.sleep(.06)
 dr.EndDrag();a.d.EditRebuild3();s=statep();res.append({'target':target,**s});print('END',s,flush=True)
 assert 47.99<=s['platform_y']<=148.01,s
 assert all(0<x<90 for x in s['angles']),s
 assert abs(s['rack_x']-s['shaft_x'])<.01,s
show(a.d,'Both travel endpoints and reverse movement tested',1)
(OUT/'drag_endpoint_checks.json').write_text(json.dumps(res,indent=2))
print('SAVE',a.d.Save3(1,0,0),flush=True)
