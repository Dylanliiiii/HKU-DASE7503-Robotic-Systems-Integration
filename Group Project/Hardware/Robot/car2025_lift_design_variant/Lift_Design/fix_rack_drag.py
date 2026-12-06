from sw_enable_drag import *
SW.CloseDoc('Lift_Assembly.SLDASM');a=load_assembly();a.d.ShowConfiguration2('02_Shelf_Contact');refresh(a)
a.d.AddConfiguration3(DRAG,'Drag red rack; 100 mm platform stroke','',0);a.d.ShowConfiguration2(DRAG);refresh(a)
old=['Drive_slide_position','Rack_on_direct_shaft','Direct_shaft_height_14','drive_shaft_Z_plane','RackPinion_pitch_diameter_30']
for n in old:assert cast('IFeature',a.a.FeatureByName(n)).SetSuppression2(0,1,None)
a.d.EditRebuild3()
a.mate('Drag_rack_on_deck',C.swMateCOINCIDENT,a.plane('rack','上视基准面'),a.plane(None,'上视基准面'))
a.zplane('rack',-9)
a.hinge('Drag_rack_shaft_axis','rack',(0,14,2.1),'drive_shaft',(0,0,2))
a.mate('Drag_shaft_axial_position',C.swMateDISTANCE,a.plane('drive_shaft'),a.plane('rack'),41,flip=False)
# Re-enable the existing correct tooth phase after replacing the rigid rack connection.
assert cast('IFeature',a.a.FeatureByName('RackPinion_pitch_diameter_30')).SetSuppression2(1,1,None)
a.d.EditRebuild3()
a.d.ClearSelection2(True);a.select(a.plane('rack','右视基准面'),False);a.select(a.plane(None,'右视基准面'),True)
hi=(math.sqrt(82**2-17**2)-30)/1000;lo=(math.sqrt(82**2-67**2)-30)/1000;now=cast('IMathTransform',a.comp['rack'].Transform2).ArrayData[9]
m,err=a.a.AddMate5(C.swMateDISTANCE,C.swMateAlignCLOSEST,True,now,hi,lo,1,1,0,0,0,False,False,0);print('LIMIT',err,flush=True);assert m is not None and err==1
f=cast('IFeature',a.ext.GetLastFeatureAdded());f.Name=LIMIT
new=['Drag_rack_on_deck','rack_Z_plane','Drag_rack_shaft_axis','Drag_shaft_axial_position',LIMIT]
for conf in a.d.GetConfigurationNames():
 if conf==DRAG:continue
 a.d.ShowConfiguration2(conf)
 for n in new:cast('IFeature',a.a.FeatureByName(n)).SetSuppression2(0,1,None)
a.d.ShowConfiguration2(DRAG);refresh(a);a.d.ClearSelection2(True);a.d.EditRebuild3();show(a.d,'Rack slider with native stroke limit',1)
def p():return [round(cast('IMathTransform',a.comp[k].Transform2).ArrayData[i]*1000,5) for k,i in [('rack',9),('drive_shaft',9),('platform',10)]]
for delta in [-1,1]:
 dr=cast('IDragOperator',a.a.GetDragOperator());dr.AddComponent(a.comp['rack'],False)
 dr.ApplyToThisConfiguration=True;dr.TransformType=2;dr.DragMode=0;dr.UseAbsoluteTransform=False;dr.GraphicsRedrawEnabled=True;dr.IsDragSpecific=False;dr.IsRelaxationEval=True;dr.IsDragByRay=False
 print('BEFORE',delta,p(),'BEGIN',dr.BeginDrag(),flush=True)
 for i in range(28):
  ret=dr.Drag(tf((delta,0,0)))
  if i in [0,1,9,19,27]:print(i,ret,p(),flush=True)
  time.sleep(.12)
 dr.EndDrag();a.d.EditRebuild3();print('AFTER',p(),flush=True)
show(a.d,'Rack drag forward and reverse verification',1)
