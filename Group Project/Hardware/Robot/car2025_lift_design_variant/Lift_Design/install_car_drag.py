from sw_enable_drag import *

def install_car_drag():
 a=load_car();a.d.ShowConfiguration2('02_Shelf_Contact')
 if DRAG not in a.d.GetConfigurationNames():a.d.AddConfiguration3(DRAG,'Drag the red rack; flexible lift with limited travel','',0)
 a.d.ShowConfiguration2(DRAG)
 def child():return next(cast('IComponent2',c) for c in a.a.GetComponents(True) if Path(cast('IComponent2',c).GetPathName()).name=='Lift_Assembly.SLDASM')
 c=child();a.d.ClearSelection2(True);assert c.Select4(False,None,False)
 assert a.a.CompConfigProperties5(C.swComponentFullyResolved,C.swComponentFlexibleSolving,True,True,DRAG,False,False)
 c=child();a.d.ClearSelection2(True);assert c.Select4(False,None,False);a.a.UnfixComponent();a.d.ClearSelection2(True)
 a.comp['lift']=c
 anchor=[('Lift_mount_Z','前视基准面',0),('Lift_mount_X','右视基准面',0),('Lift_mount_height_58','上视基准面',58)]
 for name,plane,dist in anchor:
  a.mate(name,C.swMateDISTANCE if dist else C.swMateCOINCIDENT,a.plane('lift',plane),a.plane(None,plane),dist,flip=bool(dist))
 for conf in a.d.GetConfigurationNames():
  if conf==DRAG:continue
  a.d.ShowConfiguration2(conf)
  for name,_,_ in anchor:cast('IFeature',a.a.FeatureByName(name)).SetSuppression2(0,1,None)
 a.d.ShowConfiguration2(DRAG);a.d.ClearSelection2(True);a.d.ForceRebuild3(False)
 print('CAR CHILD',child().ReferencedConfiguration,child().Solving,child().IsFixed(),flush=True)
 a.d.ShowNamedView2('*等轴测',C.swIsometricView);show(a.d,'Flexible lift mounted on car',2)
 print('CAR SAVE',a.d.Save3(1,0,0),flush=True)
 return a

if __name__=='__main__':install_car_drag()
