from sw_direct_shaft import *
a=load_assembly();set_pose(a,17)
c=a.comp['horn'];d=cast('IPartDoc',c.GetModelDoc2())
print('HORN TRANSFORM',cast('IMathTransform',c.Transform2).ArrayData,flush=True)
for b0 in d.GetBodies2(0,False):
 b=cast('IBody2',b0);print('HORN LOCAL BOX',b.GetBodyBox(),flush=True)
 for f0 in b.GetFaces():
  f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
  if s.IsCylinder():print('CYL',s.CylinderParams,'BOX',f.GetBox(),flush=True)
remove_mate(a,'Horn_bolted_to_pinion')
cast('IDimension',a.d.Parameter('D1@pinion_Z_plane')).SetSystemValue3(.005,1,None);a.d.EditRebuild3()
a.mate('Horn_bolted_to_pinion',C.swMateLOCK,a.comp['horn'],a.comp['pinion'])
a.save()
