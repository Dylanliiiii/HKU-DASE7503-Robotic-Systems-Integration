from repair_motion_checks import *

def get_main():
 a=load_car()
 child=next(cast('IComponent2',c) for c in a.a.GetComponents(True) if Path(cast('IComponent2',c).GetPathName()).name=='Lift_Assembly.SLDASM')
 keys=json.loads((OUT/'assembly_keys.json').read_text(encoding='utf8'))
 cs={cast('IComponent2',c).Name2.split('/')[-1]:cast('IComponent2',c) for c in child.GetChildren()}
 a.comp={k:cs[n] for k,n in keys.items()}
 a.child=child
 return a

def geometry(a):
 d={k:list(cast('IMathTransform',a.comp[k].Transform2).ArrayData) for k in ['R1a','R1b','R2a','R2b','L1a','L1b','L2a','L2b','platform','deck','rack','drive_shaft']}
 for k in ['R1a','R1b','R2a','R2b','platform','deck']:
  print(k,[round(v*1000,5) for v in d[k][9:12]],round(math.degrees(math.atan2(d[k][1],d[k][0])),4),flush=True)
 q=82*d['R1a'][1];s=82*d['R1a'][0]
 y0=d['R1a'][10]*1000
 checks=[abs(d['platform'][10]*1000-y0-2*q),abs(d['platform'][9]*1000),abs(d['rack'][9]*1000-(s-30)),abs(d['R2a'][10]*1000-y0-q),max(abs(d['R1a'][i]-d['R2a'][i]) for i in range(9))]
 print('GEOMETRY_ERRORS',checks,'MOUNT',list(cast('IMathTransform',a.child.Transform2).ArrayData),flush=True)
 assert max(checks)<.001,checks
 return {'platform_origin_y_mm':d['platform'][10]*1000,'rack_x_mm':d['rack'][9]*1000,'q_mm':q,'errors':checks}

if __name__=='__main__':
 a=get_main();a.d.ClearSelection2(True);a.d.ForceRebuild3(False)
 report={'configuration':cast('IConfiguration',a.d.GetActiveConfiguration()).Name,'flexible':a.child.Solving,'child_fixed':a.child.IsFixed(),'before':geometry(a),'verification_method':'SolidWorks native drag operator, translation with relaxation solver','ordinary_mouse_drag':'Not confirmed; awaiting user test'}
 assert validate(a)<1e-6
 if len(sys.argv)>1 and sys.argv[1]=='drag':
  report['drags']=[]
  for delta in [-.25,.25]:
   before,after=drag(a,delta,24)
   assert abs(after[2]-before[2])>.1,(before,after)
   assert validate(a)<1e-6
   report['drags'].append({'direction':delta,'before':before,'after':after,'geometry':geometry(a)})
  print('SAVE',a.d.Save3(1,0,0),flush=True)
 (OUT/'main_drag_repair_verification.json').write_text(json.dumps(report,indent=2),encoding='utf8')
