from sw_car import *

DRAG='05_Drag_Lift'
LIMIT='Drag_travel_limits_17p276_to_50p218'
def refresh(a):
 keys=json.loads((OUT/'assembly_keys.json').read_text(encoding='utf-8'))
 cs={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(False)}
 a.comp={k:cs[n] for k,n in keys.items()}

def child_config():
 a=load_assembly();a.d.ShowConfiguration2('01_Folded')
 if DRAG not in a.d.GetConfigurationNames():a.d.AddConfiguration3(DRAG,'Drag platform or rack; travel is limited','',0)
 a.d.ShowConfiguration2(DRAG);refresh(a);set_pose(a,17)
 driver=cast('IFeature',a.a.FeatureByName('Drive_slide_position'))
 assert driver.SetSuppression2(C.swSuppressFeature,C.swThisConfiguration,None)
 a.d.EditRebuild3()
 if a.a.FeatureByName(LIMIT) is None:
  a.d.ClearSelection2(True);a.select(a.plane('drive_shaft','右视基准面'),False,1);a.select(a.plane(None,'右视基准面'),True,1)
  hi=(math.sqrt(82**2-17**2)-30)/1000;lo=(math.sqrt(82**2-67**2)-30)/1000
  mate,err=a.a.AddMate5(C.swMateDISTANCE,C.swMateAlignCLOSEST,True,hi,hi,lo,1,1,0,0,0,False,False,0)
  print('LIMIT ADD',mate is not None,err,flush=True);assert mate is not None and err==1
  f=cast('IFeature',a.ext.GetLastFeatureAdded());f.Name=LIMIT
  data=cast('IDistanceMateFeatureData',f.GetDefinition())
  print('LIMIT DEFINITION',data.IsAdvancedMate,data.MinimumDistance,data.MaximumDistance,flush=True)
  assert data.IsAdvancedMate
 for conf in a.d.GetConfigurationNames():
  a.d.ShowConfiguration2(conf)
  f=cast('IFeature',a.a.FeatureByName(LIMIT))
  assert f.SetSuppression2(C.swUnSuppressFeature if conf==DRAG else C.swSuppressFeature,C.swThisConfiguration,None)
  f=cast('IFeature',a.a.FeatureByName('Drive_slide_position'))
  assert f.SetSuppression2(C.swSuppressFeature if conf==DRAG else C.swUnSuppressFeature,C.swThisConfiguration,None)
 a.d.ShowConfiguration2(DRAG);refresh(a);a.d.EditRebuild3()
 print('CHILD ERRORS',feature_errors(a.d),flush=True)
 for q in (30,45.125,67,17):
  c=a.comp['platform'];m=list(cast('IMathTransform',c.Transform2).ArrayData);m[10]=(14+2*q)/1000
  ok=c.SetTransformAndSolve2(MU.CreateTransform(array(m)));a.d.EditRebuild3()
  print('MOVE',q,ok,'PLATFORM Y',cast('IMathTransform',c.Transform2).ArrayData[10]*1000,flush=True)
  show(a.d,'Testing direct movement '+str(q),1)
 a.save()

def car_config():
 a=load_car();a.d.ShowConfiguration2('01_Folded')
 if DRAG not in a.d.GetConfigurationNames():a.d.AddConfiguration3(DRAG,'Flexible lift: drag the top platform or rack','',0)
 a.d.ShowConfiguration2(DRAG)
 child=next(cast('IComponent2',c) for c in a.a.GetComponents(True) if Path(cast('IComponent2',c).GetPathName()).name=='Lift_Assembly.SLDASM')
 a.d.ClearSelection2(True);assert child.Select4(False,None,False)
 ok=a.a.CompConfigProperties5(C.swComponentFullyResolved,C.swComponentFlexibleSolving,True,True,DRAG,False,False)
 print('SET FLEXIBLE',ok,flush=True);assert ok
 a.d.ClearSelection2(True);a.d.ForceRebuild3(False)
 child=next(cast('IComponent2',c) for c in a.a.GetComponents(True) if Path(cast('IComponent2',c).GetPathName()).name=='Lift_Assembly.SLDASM')
 print('CAR CHILD',child.ReferencedConfiguration,child.Solving,child.IsFixed(),flush=True)
 print('CAR ERRORS',feature_errors(a.d),flush=True)
 saved=a.d.Save3(1,0,0);print('CAR SAVE',saved,flush=True);assert saved[0]
 show(a.d,'Mouse drag lift enabled',2)

if __name__=='__main__':
 if sys.argv[1]=='child':child_config()
 elif sys.argv[1]=='car':car_config()
