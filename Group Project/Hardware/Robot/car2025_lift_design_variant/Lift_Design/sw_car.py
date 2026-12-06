from sw_direct_shaft import *
from sw_export import pack

def load_car():
 d=cast('IModelDoc2',SW.GetOpenDocumentByName(str(ROOT/'car.SLDASM')))
 if d is None:
  spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(ROOT/'car.SLDASM')));spec.Silent=True;d=cast('IModelDoc2',SW.OpenDoc7(spec))
 a=Assembly('car',d);activate(d);a.comp={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(True)}
 return a

def integrate():
 a=load_car();original=json.loads((OUT/'original_components.json').read_text(encoding='utf-8'))
 remove={'classic2ND-1','housing-1','gear_links2-2','lifting_base-1','gear_links2-1','lifting_base_upper-1','gear_links-1','gear_links_input-2','new plate-2','MG996R舵机-1','MG995_flange-1'}
 kept=[r for r in original if r['name'] in a.comp and r['name'] not in remove]
 # Preserve each original retained component exactly while replacing only the upper assembly.
 for r in kept:
  c=a.comp[r['name']];a.d.ClearSelection2(True);c.Select4(False,None,False);a.a.FixComponent()
 for name in remove:
  c=a.comp.get(name)
  if c:
   a.d.ClearSelection2(True);c.Select4(False,None,False)
   if not a.ext.DeleteSelection2(0):raise RuntimeError('Remove original upper '+name)
   del a.comp[name];show(a.d,'Removed old lift component '+name,.7)
 for r in kept:
  c=a.comp[r['name']];c.Transform2=MU.CreateTransform(array(r['transform']))
 path=OUT/'Lift_Assembly.SLDASM';activate(a.d)
 c=cast('IComponent2',a.a.AddComponent5(str(path),0,'',False,'',0,.058,0))
 if not c:raise RuntimeError('Insert replacement lift failed')
 a.d.ClearSelection2(True);c.Select4(False,None,False);a.a.UnfixComponent();c.Transform2=tf((0,58,0));a.d.ClearSelection2(True);c.Select4(False,None,False);a.a.FixComponent();c.ReferencedConfiguration='01_Folded'
 a.comp['new_lift']=c;a.d.ClearSelection2(True);a.d.EditRebuild3();show(a.d,'New lift installed on preserved chassis',3)
 # Camera foot fasteners keep the existing two hole positions.
 from sw_hardware import orient
 for i,z in enumerate((-10,10)):
  seat=(93,61.3,z);nut=(93,53.7,z)
  add_car_bolt(a,'camera_foot_'+str(i),2,10,seat,(0,-1,0),nut)
 # Four original camera mounting holes: y=99.5 and112; z=+-10.5.
 for i,(y,z) in enumerate((y,z) for y in (99.5,112) for z in (-10.5,10.5)):
  add_car_bolt(a,'camera_mount_'+str(i),2,8,(99.2,y,z),(1,0,0),(103.8,y,z))
 a.d.ClearSelection2(True);a.d.ForceRebuild3(False);a.d.SaveAs3(str(ROOT/'car.SLDASM'),0,1)
 (OUT/'car_keys.json').write_text(json.dumps({k:c.Name2 for k,c in a.comp.items()},ensure_ascii=False,indent=2),encoding='utf-8')
 show(a.d,'Saved updated car assembly',2)

def add_car_bolt(a,key,d,L,seat,axis,nut):
 from sw_hardware import offset,orient
 if axis==(1,0,0):rot=[0,0,-1,0,1,0,1,0,0]
 else:rot=orient(axis)
 for suffix,name,pos in [('screw',f'H_M{d}x{L}_Socket_Screw',offset(seat,axis,-d)),('head_washer',f'H_M{d}_Washer_OD5',seat),('nut_washer',f'H_M{d}_Washer_OD5',offset(nut,axis,-.3)),('nut',f'H_M{d}_Hex_Nut',nut)]:
  a.add(key+'_'+suffix,name,pos,rot,True)

def car_configs():
 a=load_car();child=next(c for c in a.comp.values() if Path(c.GetPathName()).name=='Lift_Assembly.SLDASM')
 for name in ('01_Folded','02_Shelf_Contact','03_Lift_15mm','04_Maximum_Travel'):
  if name not in a.d.GetConfigurationNames():a.d.AddConfiguration3(name,'Coursework lift position','',0)
  a.d.ShowConfiguration2(name)
  child=next(cast('IComponent2',c) for c in a.a.GetComponents(True) if Path(cast('IComponent2',c).GetPathName()).name=='Lift_Assembly.SLDASM')
  child.ReferencedConfiguration=name;a.d.EditRebuild3();show(a.d,name,3)
 a.d.ShowConfiguration2('01_Folded');a.d.SaveAs3(str(ROOT/'car.SLDASM'),0,1)

if __name__=='__main__':
 {'integrate':integrate,'configs':car_configs}[sys.argv[1]]()
