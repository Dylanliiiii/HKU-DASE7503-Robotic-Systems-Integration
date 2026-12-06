from main_motion_repair_verify import *
from sw_validate import feature_errors
a=get_main();report={}
for conf in ['01_Folded','02_Shelf_Contact','03_Lift_15mm','04_Maximum_Travel',DRAG]:
 a.d.ShowConfiguration2(conf);a=get_main();a.d.ForceRebuild3(False)
 print('CONFIG',conf,'CHILD',a.child.ReferencedConfiguration,a.child.Solving,a.child.IsFixed(),flush=True)
 assert a.child.ReferencedConfiguration==conf
 assert a.child.Solving==(1 if conf==DRAG else 0)
 err=validate(a);assert err<1e-6
 g=geometry(a)
 report[conf]={'geometry':g,'max_attachment_error':err,'child_fixed':a.child.IsFixed(),'flexible':a.child.Solving}
 show(a.d,'Checking complete car - '+conf,.6)
print('FEATURE ERRORS',feature_errors(a.d),flush=True)
print('SAVE CAR',a.d.Save3(1,0,0),flush=True)
(OUT/'main_config_fastener_verification.json').write_text(json.dumps(report,indent=2),encoding='utf8')
SW.CloseDoc('car.SLDASM');SW.CloseDoc('Lift_Assembly.SLDASM')
a=get_main();print('REOPEN CONFIG',cast('IConfiguration',a.d.GetActiveConfiguration()).Name,a.child.ReferencedConfiguration,a.child.Solving,a.child.IsFixed(),flush=True)
a.d.ForceRebuild3(False)
assert validate(a)<1e-6
geometry(a)
a.d.ShowNamedView2('*前视',C.swFrontView);a.d.ViewZoomtofit2();a.d.GraphicsRedraw2()
print('REOPEN VERIFIED',flush=True)
