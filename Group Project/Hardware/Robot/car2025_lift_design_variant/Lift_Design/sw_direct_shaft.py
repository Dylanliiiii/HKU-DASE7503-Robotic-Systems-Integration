from sw_clearance_fix import *
from sw_hardware import tube,install,bolt
import shutil

def savekeys(a):
 (OUT/'assembly_keys.json').write_text(json.dumps({k:c.Name2 for k,c in a.comp.items()},indent=2),encoding='utf-8')

def remove_components(a,keys):
 for key in keys:
  if key not in a.comp:continue
  a.d.ClearSelection2(True);a.comp[key].Select4(False,None,False)
  if not a.ext.DeleteSelection2(0):raise RuntimeError('Delete component '+key)
  del a.comp[key];print('Removed '+key,flush=True)
 savekeys(a)

def replace(a,key,name):
 old=a.comp[key].Name2;before={cast('IComponent2',c).Name2 for c in a.a.GetComponents(True)}
 a.d.ClearSelection2(True);a.comp[key].Select4(False,None,False)
 assert a.a.ReplaceComponents(str(PARTS/(name+'.SLDPRT')),'',False,True)
 cs=[cast('IComponent2',c) for c in a.a.GetComponents(True)]
 new=[c for c in cs if c.Name2 not in before]
 if len(new)!=1:raise RuntimeError('Replacement identification '+str([(c.Name2,c.GetPathName()) for c in new]))
 a.comp[key]=new[0];savekeys(a);show(a.d,'Replaced '+key)

def build_new():
 # Preserve native feature history for the two driven links.
 name='L14_Driven_Link_82_D4'
 shutil.copy2(PARTS/'L01_Link_82.SLDPRT',PARTS/(name+'.SLDPRT'))
 sp=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(PARTS/(name+'.SLDPRT'))));sp.Silent=True;SW.OpenDoc7(sp)
 p=Part.existing(name);p.sketch('Direct_4mm_shaft');p.circle(0,0,2.1);p.cut('Driven_pivot_D4p2',6);p.save()
 tube('H_Direct_Steel_Shaft_D4_L100',4,0,100,'钢')
 tube('H_Inner_Slide_Bush_OD5_ID4p1_L4p5',5,4.1,4.5)
 tube('L16_Shaft_Spacer_L12p75',6,4.2,12.75,'PLA')
 tube('L17_Shaft_Spacer_L14p5',6,4.2,14.5,'PLA')
 p=Part('H_Shaft_Collar_ID4_OD9_L5');p.sketch('Collar_ring');p.circle(0,0,4.5);p.circle(0,0,2.05);p.extrude('Collar_width',5)
 p.top_holes('M3_radial_grub_screw',[(0,2.5,1.55)],5);p.props({'规格':'采购 Ø4轴用紧定环，外径9，宽5，M3紧定螺钉'});p.save((.55,.56,.58))
 p=Part('H_M3x3_Grub_Screw');p.sketch('Grub_screw');p.circle(0,0,1.5);p.extrude('Length_3',3)
 from sw_hardware import hexagon
 p.sketch('Hex_socket');hexagon(p,1.5);p.cut('Socket',1);p.props({'规格':'M3×3 内六角平端紧定螺钉'});p.save((.35,.36,.38))
 p=Part('L15_Rack_Forward_Stop');p.sketch('Stop_base');p.rounded_rect(55.4,0,69.4,4,1);p.extrude('Base_width_22',22)
 p.sketch('Stop_contact_face');p.rounded_rect(55.4,3,59.4,19,1);p.extrude('Contact_width_12',12,5)
 p.top_holes('Stop_M3_mount',[(65,3.5,1.65),(65,18.5,1.65)],4);p.props({'功能':'齿条前进机械止挡；正常收起保留约0.18 mm间隙'});p.save((.22,.7,.42))

def revise_parts():
 p=Part.existing('L04_Captured_Rack_125')
 for sk in ('Anti_lift_flange','Rack_web'):
  sketch_points(p,sk,lambda x,y:(-140,y) if abs(x+125)<.01 else None)
 sketch_points(p,'Crosshead_connection_lug',lambda x,y:((5 if abs(x)<.01 else x),(18 if abs(y-11)<.01 else y)))
 move_circles(p,'Transverse_M3_connection',lambda x,y:(0,14))
 p.sketch('Long_shaft_clearance');p.circle(0,14,2.1);p.cut('Direct_shaft_D4p2',12,3)
 p.props({'长度_mm':140,'后端无齿冗余_mm':15,'连接':'一根Ø4×100钢轴直连两侧连杆'});p.save((.9,.22,.16))
 p=Part.existing('L07_Bottom_Slide_Rail')
 for x0,x1,label in ((-.1,4.3,'Rear'),(63.7,68.1,'Front')):
  p.sketch(label+'_guide_clearance');p.rect(x0,-.1,x1,3.1);p.cut(label+'_foot_corner_relief',6.3)
 p.props({'位置':'剪叉内侧，导轨壁距中心19…23 mm'});p.save((.22,.7,.42))
 p=Part.existing('L02_Deck_200x110x4')
 move_circles(p,'Mounting_holes',lambda x,y:(x,math.copysign(15.7,y)) if abs(abs(y)-45.7)<.01 and (abs(x-7)<.01 or abs(x-61)<.01) else None)
 p.sketch('Forward_stop_mounting_holes')
 for y in (-7.5,7.5):p.circle(65,y,1.65)
 p.cut('Forward_stop_M3',4)
 p.sketch('Cable_passages');p.rounded_rect(-74,-46,-57,-34,2);p.rounded_rect(77,-6,87,6,2);p.cut('Rounded_wiring_windows',4)
 p.sketch('Camera_cable_tie_slots');p.rounded_rect(77,-15,87,-12,1);p.rounded_rect(77,12,87,15,1);p.cut('Cable_tie_slots',4);p.save((.35,.65,.9))
 p=Part.existing('L10_MG996R_Mount')
 p.sketch('Remove_small_side_fences');p.rect(-100.1,4,-97.4,12.1);p.rect(-43.1,4,-40.4,12.1);p.cut('Remove_unneeded_side_fences',32,4)
 p.sketch('Servo_wire_passage','上视基准面');p.rounded_rect(-74,-30.8,-57,-18.8,2);p.cut('Wiring_window_through_foot',4);p.save((.85,.87,.9))
 p=Part.existing('L09_Lift_Platform')
 for z,side in ((5.75,'Left'),(98.25,'Right')):
  p.sketch(side+'_folded_bolt_head_relief');p.rect(6,-7.1,14.5,-5.35);p.cut(side+'_center_bolt_clearance',4,z)
 # Radius in plan only: preserve flat print bed and all contact faces.
 p.sketch('Platform_corner_rounding','上视基准面')
 for x,sx in ((-70,1),(60,-1)):
  for z,sz in ((0,1),(108,-1)):
   c=(x+sx*3,-z-sz*3);a0=(x,-z-sz*3);b0=(x+sx*3,-z)
   p.line((x,-z),a0);p.arc(c,a0,b0,-1 if sx*sz>0 else 1);p.line(b0,(x,-z))
 p.cut('Platform_plan_R3_corners',4,8);p.save((.9,.66,.25))

def revise_assembly():
 a=load_assembly();set_pose(a,17)
 for n in ('Rack_attached_to_crosshead','R_lower_slider','L_lower_slider','Drive_slide_position','crosshead_Z_plane','Crosshead_horizontal_slide'):remove_mate(a,n)
 delete=[k for k in a.comp if k=='crosshead' or k=='crossbar_steel_rod' or k.startswith('rack_cross_pin') or k.startswith('rack_lug_gap') or k.startswith(('R_base_B_','L_base_B_','R_base_slide_','L_base_slide_'))]
 remove_components(a,delete)
 for k in ('R1b','L1b'):replace(a,k,'L14_Driven_Link_82_D4')
 for k,delta in [('rail_right',(0,0,-30)),('rail_left',(0,0,30))]:
  a.d.ClearSelection2(True);a.comp[k].Select4(False,None,False);a.a.UnfixComponent();translate_component(a,k,delta);a.d.ClearSelection2(True);a.comp[k].Select4(False,None,False);a.a.FixComponent()
 for i in range(9,13):
  for suffix in ('screw','head_washer','nut_washer','nut'):
   k=f'foot_{i}_{suffix}';c=a.comp[k];z=cast('IMathTransform',c.Transform2).ArrayData[11]
   a.d.ClearSelection2(True);c.Select4(False,None,False);a.a.UnfixComponent();translate_component(a,k,(0,0,-30 if z>0 else 30));a.d.ClearSelection2(True);c.Select4(False,None,False);a.a.FixComponent()
 xp=math.sqrt(82**2-17**2)-30
 a.add('drive_shaft','H_Direct_Steel_Shaft_D4_L100',(xp,14,-50));savekeys(a)
 a.zplane('drive_shaft',-50)
 a.mate('Direct_shaft_height_14',C.swMateDISTANCE,a.plane('drive_shaft','上视基准面'),a.plane(None,'上视基准面'),14,flip=True)
 a.mate('Drive_slide_position',C.swMateDISTANCE,a.plane('drive_shaft','右视基准面'),a.plane(None,'右视基准面'),xp,flip=True)
 a.mate('Rack_on_direct_shaft',C.swMateLOCK,a.comp['rack'],a.comp['drive_shaft'])
 for side in ('R','L'):a.mate(side+'_lower_slider',C.swMateCONCENTRIC,a.cyl('drive_shaft',0,0,2),a.cyl(side+'1b',0,0,2.1))
 # Put the pinion fully in front of the native horn face.
 remove_mate(a,'Horn_bolted_to_pinion')
 cast('IDimension',a.d.Parameter('D1@pinion_Z_plane')).SetSystemValue3(.007,1,None);a.d.EditRebuild3()
 angle=math.radians(7.5);a.comp['horn'].Transform2=tf((-60,23,3),[math.cos(angle),math.sin(angle),0,0,0,1,math.sin(angle),-math.cos(angle),0])
 a.mate('Horn_bolted_to_pinion',C.swMateLOCK,a.comp['horn'],a.comp['pinion'])
 remove_mate(a,'servo_original_retaining_screw_attached');translate_component(a,'servo_original_retaining_screw',(0,0,1));a.mate('servo_original_retaining_screw_attached',C.swMateLOCK,a.comp['servo_original_retaining_screw'],a.comp['pinion'])
 savekeys(a);a.save()

def install_new():
 a=load_assembly();set_pose(a,17);xp=math.sqrt(82**2-17**2)-30
 for side,sign in [('R',1),('L',-1)]:
  axis=(0,0,sign)
  for label,name,z in [('inner_spacer','L16_Shaft_Spacer_L12p75',6),('slide_bush','H_Inner_Slide_Bush_OD5_ID4p1_L4p5',18.75),('outer_spacer','L17_Shaft_Spacer_L14p5',23.25),('end_washer','H_M4_Washer_OD9',43.75)]:
   install(a,side+'_'+label,name,(xp,14,sign*z),axis,'drive_shaft')
  key=side+'_shaft_collar';rot=[0,-sign,0,1,0,0,0,0,sign]
  a.add(key,'H_Shaft_Collar_ID4_OD9_L5',(xp,14,sign*44.75),rot);savekeys(a);a.mate(key+'_attached',C.swMateLOCK,a.comp[key],a.comp['drive_shaft'])
  key=side+'_collar_grub';a.add(key,'H_M3x3_Grub_Screw',(xp+5.01,14,sign*47.25),[0,0,1,0,1,0,-1,0,0]);savekeys(a);a.mate(key+'_attached',C.swMateLOCK,a.comp[key],a.comp['drive_shaft'])
 install(a,'rack_forward_stop','L15_Rack_Forward_Stop',(0,0,-11))
 for i,z in enumerate((-7.5,7.5)):bolt(a,'stop_'+str(i),3,16,(65,4.5,z),(0,-1,0),(65,-4.5,z),washer_od=6)
 a.save();savekeys(a)

if __name__=='__main__':
 {'parts':build_new,'revise_parts':revise_parts,'assembly':revise_assembly,'hardware':install_new}[sys.argv[1]]()
