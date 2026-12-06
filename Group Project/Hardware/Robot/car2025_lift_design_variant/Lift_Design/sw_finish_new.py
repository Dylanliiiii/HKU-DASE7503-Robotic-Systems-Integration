from sw_build import *
SW.CloseDoc('H_M3x3_Grub_Screw')
for d0 in SW.GetDocuments():
 d=cast('IModelDoc2',d0);title=d.GetTitle()
 if title.startswith('H_') and d.GetPathName():
  d.Save3(1,0,0);SW.CloseDoc(title);print('Closed saved hardware view',title,flush=True)
from sw_hardware import hexagon
p=Part('H_M3x3_Grub_Screw');p.sketch('Grub_screw');p.circle(0,0,1.5);p.extrude('Length_3',3)
p.sketch('Hex_socket');hexagon(p,1.5);p.cut('Socket',1);p.props({'规格':'M3×3 内六角平端紧定螺钉'});p.save((.35,.36,.38))
p=Part('L15_Rack_Forward_Stop');p.sketch('Stop_base');p.rounded_rect(55.4,0,69.4,4,1);p.extrude('Base_width_22',22)
p.sketch('Stop_contact_face');p.rounded_rect(55.4,3,59.4,19,1);p.extrude('Contact_width_12',12,5)
p.top_holes('Stop_M3_mount',[(65,3.5,1.65),(65,18.5,1.65)],4);p.props({'功能':'齿条前进机械止挡；正常收起保留约0.18 mm间隙'});p.save((.22,.7,.42))
