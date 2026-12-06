from repair_motion_checks import *

FACE_CACHE={}
PLANES=['右视基准面','上视基准面','前视基准面']

def dot(a,b):return sum(x*y for x,y in zip(a,b))
def vec(v,t):return [sum(v[i]*t[i*3+j] for i in range(3)) for j in range(3)]
def point(v,t):return [x+y for x,y in zip(vec(v,t),t[9:12])]
def transform(c):return list(cast('IMathTransform',c.Transform2).ArrayData)

def cylinders(c):
 path=c.GetPathName()
 if path not in FACE_CACHE:
  items=[]
  for b in cast('IPartDoc',c.GetModelDoc2()).GetBodies2(0,False):
   for f0 in cast('IBody2',b).GetFaces():
    f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
    if s.IsCylinder():items.append((f,list(s.CylinderParams)))
  FACE_CACHE[path]=items
 return FACE_CACHE[path]

def line_distance(p,q,axis):
 v=[x-y for x,y in zip(p,q)];along=dot(v,axis)
 return math.sqrt(max(0,dot(v,v)-along*along))

def matching_axes(h,o,th,to):
 candidates=[]
 for hf,hp in cylinders(h):
  ha=vec(hp[3:6],th);hc=point(hp[:3],th)
  for of,op in cylinders(o):
   oa=vec(op[3:6],to);oc=point(op[:3],to)
   if abs(dot(ha,oa))>1-1e-8 and line_distance(hc,oc,ha)<1e-7:
    candidates.append((hp[6]+op[6],hf,of,hp,op,ha))
 if not candidates:raise RuntimeError('No matching cylindrical axis: '+h.Name2+' -> '+o.Name2)
 _,hf,of,hp,op,ha=min(candidates,key=lambda e:e[0])
 hi=max(range(3),key=lambda i:abs(hp[3+i]));oi=max(range(3),key=lambda i:abs(op[3+i]))
 assert abs(hp[3+hi])>1-1e-8 and abs(op[3+oi])>1-1e-8
 return cast('IEntity',h.GetCorrespondingEntity(hf)),cast('IEntity',o.GetCorrespondingEntity(of)),hi,oi

def delete(a,name):
 f=cast('IFeature',a.a.FeatureByName(name))
 if f:
  a.d.ClearSelection2(True);assert f.Select2(False,0);assert a.ext.DeleteSelection2(0)

def add(a,name,typ,e1,e2,dist=0,flip=False,lock=False):
 a.d.ClearSelection2(True);assert a.select(e1,False);assert a.select(e2,True)
 m,err=a.a.AddMate5(typ,C.swMateAlignCLOSEST,flip,dist,0,0,1,1,0,0,0,False,lock,0)
 assert m is not None and err==1,(name,err)
 f=cast('IFeature',a.ext.GetLastFeatureAdded());f.Name=name
 a.d.ClearSelection2(True)
 return f

def replace_one(a,key,owner,old_name=None):
 h=a.comp[key];o=a.comp[owner]
 # Repair an interrupted, not-yet-complete pair before continuing the batch.
 if a.a.FeatureByName('Geo_'+key+'_Axis') and not a.a.FeatureByName('Geo_'+key+'_Seat'):
  delete(a,'Geo_'+key+'_Axis')
 th=transform(h);to=transform(o)
 hf,of,hi,oi=matching_axes(h,o,th,to)
 own_axis=to[oi*3:oi*3+3]
 signed=dot([th[9+j]-to[9+j] for j in range(3)],own_axis)
 delete(a,old_name or key+'_attached')
 add(a,'Geo_'+key+'_Axis',C.swMateCONCENTRIC,hf,of,lock=True)
 assert max(abs(x-y) for x,y in zip(transform(h),th))<1e-6,('axis displaced',key)
 name='Geo_'+key+'_Seat'
 first_flip=signed*dot(th[hi*3:hi*3+3],own_axis)>0
 for flip in [first_flip,not first_flip]:
  if a.a.FeatureByName(name):delete(a,name)
  add(a,name,C.swMateDISTANCE if abs(signed)>1e-9 else C.swMateCOINCIDENT,
      a.plane(key,PLANES[hi]),a.plane(owner,PLANES[oi]),abs(signed),flip)
  a.d.EditRebuild3()
  now=transform(h)
  err=max(abs(x-y) for x,y in zip(now,th))
  if err<1e-7:break
 else:raise RuntimeError('Seat moved hardware '+key+' '+str(err))
 print('GEOMETRIC',key,'owner',owner,'offset_mm',round(signed*1000,5),'flip',flip,flush=True)

def enable_all_geometric(a):
 # Select and unsuppress as one group per configuration; avoid rebuilding
 # every configuration separately for each individual mating feature.
 names=[];f=cast('IFeature',a.d.FirstFeature())
 while f:
  if f.GetTypeName2()=='MateGroup':
   sf=cast('IFeature',f.GetFirstSubFeature())
   while sf:
    if sf.Name.startswith('Geo_'):names.append(sf.Name)
    sf=cast('IFeature',sf.GetNextSubFeature())
  f=cast('IFeature',f.GetNextFeature())
 for conf in a.d.GetConfigurationNames():
  a.d.ShowConfiguration2(conf);a.d.ClearSelection2(True)
  selected=False
  for name in names:
   f=cast('IFeature',a.a.FeatureByName(name))
   if f.IsSuppressed2(1,None)[0]:assert f.Select2(selected,0);selected=True
  if selected:a.d.EditUnsuppress2()
  a.d.ClearSelection2(True);a.d.ForceRebuild3(False)
  print('GEOMETRIC CONFIG',conf,len(names),flush=True)
 a.d.ShowConfiguration2('01_Folded');refresh(a)

if __name__=='__main__':
 a=load_assembly();a.d.ShowConfiguration2('01_Folded');refresh(a);a.d.ForceRebuild3(False)
 data=json.loads((OUT/'fastener_attachment_baseline.json').read_text(encoding='utf8'))
 pairs=dict(data['owners'])
 for key,owner in data['owners'].items():
  h=a.comp[key];o=a.comp[owner];th=transform(h);to=transform(o);rel=data['relative'][key]
  if max(abs(x-y) for x,y in zip(relative(th,to),rel))>1e-7:
   assert a.a.FeatureByName('Geo_'+key+'_Axis') or a.a.FeatureByName('Geo_'+key+'_Seat'),key
   delete(a,'Geo_'+key+'_Seat');delete(a,'Geo_'+key+'_Axis');delete(a,key+'_attached')
   rot=[sum(rel[i*3+k]*to[k*3+j] for k in range(3)) for i in range(3) for j in range(3)]
   pos=point(rel[9:12],to)
   h.Transform2=MU.CreateTransform(array(rot+pos+[1,0,0,0]))
   print('RECOVERED INCOMPLETE PAIR',key,flush=True)
 pairs['R_collar_grub']='R_shaft_collar';pairs['L_collar_grub']='L_shaft_collar'
 if len(sys.argv)>1:pairs={k:pairs[k] for k in sys.argv[1:]}
 for i,(key,owner) in enumerate(pairs.items()):
  if a.a.FeatureByName('Geo_'+key+'_Seat'):continue
  replace_one(a,key,owner)
  if i%6==5:
   a.d.GraphicsRedraw2();print('PROGRESS',i+1,len(pairs),flush=True);time.sleep(.5)
  if i%18==17:print('CHECKPOINT',a.d.Save3(1,0,0),flush=True)
 enable_all_geometric(a);a.d.ForceRebuild3(False)
 print('VALIDATION',validate(a),flush=True)
 print('SAVE',a.d.Save3(1,0,0),flush=True)
