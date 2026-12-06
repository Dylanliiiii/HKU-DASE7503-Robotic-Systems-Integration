from sw_adjust import move_circles
from sw_validate import *

def sketch_points(p,name,move):
 f=cast('IFeature',cast('IPartDoc',p.d).FeatureByName(name));p.d.ClearSelection2(True);f.Select2(False,0);p.d.EditSketch()
 sk=cast('ISketch',p.sm.ActiveSketch)
 for pt0 in sk.GetSketchPoints2() or []:
  pt=cast('ISketchPoint',pt0);v=move(pt.X*1000,pt.Y*1000)
  if v:pt.SetCoords(v[0]/1000,v[1]/1000,0)
 show(p.d,'Editing '+name,1);p.sm.InsertSketch(True);p.d.ClearSelection2(True);p.d.EditRebuild3()

def remove_mate(a,name):
 f=cast('IFeature',a.a.FeatureByName(name))
 if f:
  a.d.ClearSelection2(True);f.Select2(False,0)
  assert a.ext.DeleteSelection2(0)

def translate_component(a,key,delta):
 c=a.comp[key];data=list(cast('IMathTransform',c.Transform2).ArrayData)
 for i in range(3):data[9+i]+=delta[i]/1000
 c.Transform2=MU.CreateTransform(array(data))

def fixes():
 a=load_assembly();set_pose(a,17)
 # Correct the pinion/horn axial stack against the actual native horn faces.
 remove_mate(a,'Horn_bolted_to_pinion')
 cast('IDimension',a.d.Parameter('D1@pinion_Z_plane')).SetSystemValue3(.007,1,None);a.d.EditRebuild3()
 angle=math.radians(7.5)
 a.comp['horn'].Transform2=tf((-60,23,3),[math.cos(angle),math.sin(angle),0,0,0,1,math.sin(angle),-math.cos(angle),0])
 a.mate('Horn_bolted_to_pinion',C.swMateLOCK,a.comp['horn'],a.comp['pinion'])
 remove_mate(a,'servo_original_retaining_screw_attached');translate_component(a,'servo_original_retaining_screw',(0,0,1))
 a.mate('servo_original_retaining_screw_attached',C.swMateLOCK,a.comp['servo_original_retaining_screw'],a.comp['pinion'])
 # Raise the detachable pin by 3 mm to clear the crossbar with OD7 washers.
 p=Part.existing('L04_Captured_Rack_125')
 sketch_points(p,'Crosshead_connection_lug',lambda x,y:(x,14) if abs(y-11)<.01 else None)
 move_circles(p,'Transverse_M3_connection',lambda x,y:(x,11));p.save((.9,.22,.16))
 p=Part.existing('L08_Sliding_Crosshead')
 sketch_points(p,'Lug_clearance',lambda x,y:(x,14.2) if abs(y-11.2)<.01 else None)
 for side in ('Left','Right'):
  sketch_points(p,side+'_rack_lug_ear',lambda x,y:(x,15) if abs(y-12)<.01 else None)
  move_circles(p,side+'_rack_M3',lambda x,y:(x,11))
 p.save((.22,.7,.42))
 activate(a.d)
 for key in ('rack_cross_pin_screw','rack_cross_pin_head_washer','rack_cross_pin_nut_washer','rack_cross_pin_nut','rack_lug_gap_-1','rack_lug_gap_1'):
  remove_mate(a,key+'_attached');translate_component(a,key,(0,3,0));a.mate(key+'_attached',C.swMateLOCK,a.comp[key],a.comp['crosshead'])
 # Local relief at the upper center-bolt swept envelope when fully folded.
 p=Part.existing('L09_Lift_Platform')
 for z,side in ((5.75,'Left'),(98.25,'Right')):
  p.sketch(side+'_folded_bolt_head_relief');p.rect(6,-7.1,14.5,-5.35);p.cut(side+'_center_bolt_clearance',4,z)
 p.save((.9,.66,.25));activate(a.d);a.d.ForceRebuild3(False);a.save()
 print('FIXES COMPLETE',flush=True)

if __name__=='__main__':fixes()
