from sw_enable_drag import *
a=load_assembly();a.d.ShowConfiguration2('02_Shelf_Contact');refresh(a)
trans={k:tuple(cast('IMathTransform',c.Transform2).ArrayData) for k,c in a.comp.items()}
a.d.ShowConfiguration2(DRAG);refresh(a)
for n in [LIMIT,'Platform_stays_horizontal']:cast('IFeature',a.a.FeatureByName(n)).SetSuppression2(0,1,None)
# Restore one valid, above-deck branch before installing the height guard.
for k,c in a.comp.items():
 if not c.IsFixed():c.Transform2=MU.CreateTransform(array(trans[k]))
a.d.EditRebuild3()
a.d.ClearSelection2(True);a.select(a.plane('platform','上视基准面'),False);a.select(a.plane(None,'上视基准面'),True)
mo,err=a.a.AddMate5(C.swMateDISTANCE,C.swMateAlignALIGNED,True,.10425,.148,.048,1,1,0,0,0,False,False,0)
print('HEIGHT LIMIT',mo is not None,err,flush=True);assert mo is not None and err==1
f=cast('IFeature',a.ext.GetLastFeatureAdded());f.Name='Drag_platform_height_48_to_148'
for conf in a.d.GetConfigurationNames():
 if conf==DRAG:continue
 a.d.ShowConfiguration2(conf);cast('IFeature',a.a.FeatureByName(f.Name)).SetSuppression2(0,1,None)
a.d.ShowConfiguration2(DRAG);refresh(a);a.d.ClearSelection2(True);a.d.EditRebuild3()
show(a.d,'Platform height guard prevents inverted folding',2)
print({k:cast('IMathTransform',a.comp[k].Transform2).ArrayData[9:12] for k in ['rack','drive_shaft','platform']},flush=True)
print('SAVE',a.d.Save3(1,0,0),flush=True)
