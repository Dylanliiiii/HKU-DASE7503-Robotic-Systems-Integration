from sw_assemble import *
car=cast('IModelDoc2',SW.GetOpenDocumentByName(str(ROOT/'car.SLDASM')))
a=cast('IAssemblyDoc',car)
for c0 in a.GetComponents(False):
 c=cast('IComponent2',c0)
 if c.Name2 not in ('adapter-1','camera-1','housing-1'):continue
 d=cast('IModelDoc2',c.GetModelDoc2());print('PART',c.Name2,d.GetPathName(),list(cast('IMathTransform',c.Transform2).ArrayData),flush=True)
 for b0 in cast('IPartDoc',d).GetBodies2(0,False):
  b=cast('IBody2',b0);print('BODY',list(b.GetBodyBox()),flush=True)
  for f0 in b.GetFaces():
   f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
   if s.IsCylinder():print('CYL',list(s.CylinderParams),'box',list(f.GetBox()),flush=True)
