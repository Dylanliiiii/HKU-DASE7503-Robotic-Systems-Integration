"""Native SolidWorks feature construction; keeps the application visible."""
import site, time, math, json, sys
from pathlib import Path
site.addsitedir(r'C:\Users\pc\AppData\Local\Temp\codex_dase_cad_deps')
import pythoncom, win32com.client

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'Lift_Design'
PARTS = OUT / 'Parts'
PARTS.mkdir(exist_ok=True)
M = win32com.client.gencache.GetModuleForTypelib('{83A33D31-27C5-11CE-BFD4-00400513BB57}',0,33,0)
C = win32com.client.gencache.GetModuleForTypelib('{4687F359-55D0-4CD3-B6CF-2EB42C11F989}',0,33,0).constants
def cast(n,o): return getattr(M,n)(getattr(o,'_oleobj_',o)) if o is not None else None
def connect(): return cast('ISldWorks',win32com.client.GetActiveObject('SldWorks.Application'))
SW=connect()
NULL=None
def array(v):return win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,v)

def show(d,label,delay=1.5):
    d.GraphicsRedraw2(); d.ViewZoomtofit2()
    print(label,flush=True)
    time.sleep(delay)

class Part:
    @classmethod
    def existing(cls,name):
        p=cls.__new__(cls);p.name=name
        p.d=cast('IModelDoc2',SW.GetOpenDocumentByName(str(PARTS/(name+'.SLDPRT'))))
        if p.d is None:
            spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(PARTS/(name+'.SLDPRT'))));spec.Silent=True;p.d=cast('IModelDoc2',SW.OpenDoc7(spec))
        if p.d is None:raise RuntimeError('Cannot open part '+name)
        SW.ActivateDoc3(p.d.GetTitle(),False,C.swDontRebuildActiveDoc,0)
        p.sm=cast('ISketchManager',p.d.SketchManager);p.fm=cast('IFeatureManager',p.d.FeatureManager);p.ext=cast('IModelDocExtension',p.d.Extension)
        return p

    def __init__(self,name):
        self.name=name
        self.d=cast('IModelDoc2',SW.NewDocument(SW.GetUserPreferenceStringValue(C.swDefaultTemplatePart),0,0,0))
        if self.d is None: raise RuntimeError('No part document')
        self.sm=cast('ISketchManager',self.d.SketchManager)
        self.fm=cast('IFeatureManager',self.d.FeatureManager)
        self.ext=cast('IModelDocExtension',self.d.Extension)
        self.d.SetTitle2(name)
        self.d.ShowNamedView2('*前视',C.swFrontView)

    def sketch(self,label,plane='前视基准面'):
        self.d.ClearSelection2(True)
        assert self.ext.SelectByID2(plane,'PLANE',0,0,0,False,0,NULL,0),plane
        self.sm.InsertSketch(True)
        self.sk=cast('ISketch',self.sm.ActiveSketch)
        self.sf=cast('IFeature',self.d.FeatureByPositionReverse(0)); self.sf.Name=label
        self.sm.AddToDB=True
        return self

    def line(self,a,b):
        return self.sm.CreateLine(a[0]/1000,a[1]/1000,0,b[0]/1000,b[1]/1000,0)
    def poly(self,pts):
        for a,b in zip(pts,pts[1:]+pts[:1]):self.line(a,b)
    def rect(self,x0,y0,x1,y1):self.poly([(x0,y0),(x1,y0),(x1,y1),(x0,y1)])
    def circle(self,x,y,r):return self.sm.CreateCircleByRadius(x/1000,y/1000,0,r/1000)
    def arc(self,c,a,b,ccw=1):
        return self.sm.CreateArc(c[0]/1000,c[1]/1000,0,a[0]/1000,a[1]/1000,0,b[0]/1000,b[1]/1000,0,ccw)
    def capsule(self,x0,x1,y,r):
        self.line((x0,y-r),(x1,y-r));self.arc((x1,y),(x1,y-r),(x1,y+r),1)
        self.line((x1,y+r),(x0,y+r));self.arc((x0,y),(x0,y+r),(x0,y-r),1)
    def rounded_rect(self,x0,y0,x1,y1,r):
        self.line((x0+r,y0),(x1-r,y0));self.arc((x1-r,y0+r),(x1-r,y0),(x1,y0+r),1)
        self.line((x1,y0+r),(x1,y1-r));self.arc((x1-r,y1-r),(x1,y1-r),(x1-r,y1),1)
        self.line((x1-r,y1),(x0+r,y1));self.arc((x0+r,y1-r),(x0+r,y1),(x0,y1-r),1)
        self.line((x0,y1-r),(x0,y0+r));self.arc((x0+r,y0+r),(x0,y0+r),(x0+r,y0),1)
    def end(self):
        self.sm.AddToDB=False
        show(self.d,self.name+' / '+self.sf.Name,1.0)
        self.sm.InsertSketch(True)
        self.d.ClearSelection2(True);self.sf.Select2(False,0)
    def extrude(self,label,depth,start=0,merge=True):
        self.end()
        f=self.fm.FeatureExtrusion2(True,False,False,0,0,depth/1000,0,False,False,False,False,0,0,False,False,False,False,merge,True,True,3 if start else 0,start/1000,False)
        if f is None:raise RuntimeError('Extrusion failed: '+label)
        f=cast('IFeature',f);f.Name=label
        self.d.ShowNamedView2('*等轴测',C.swIsometricView);show(self.d,self.name+' / '+label)
        return f
    def cut(self,label,depth=0.1,start=0):
        self.end()
        f=self.fm.FeatureCut3(True,False,True,0,0,depth/1000,0,False,False,False,False,0,0,False,False,False,False,False,True,True,False,False,False,3 if start else 0,start/1000,False)
        if f is None:raise RuntimeError('Cut failed: '+label)
        f=cast('IFeature',f);f.Name=label;show(self.d,self.name+' / '+label)
        return f
    def save(self,color=(0.25,0.55,0.85)):
        self.d.ClearSelection2(True)
        self.d.MaterialPropertyValues=array([*color,0.3,0.7,0.2,0.2,0,0])
        self.d.EditRebuild3()
        path=PARTS/(self.name+'.SLDPRT')
        code=self.d.SaveAs3(str(path),0,1)
        if not path.exists() or not self.d.GetPathName():raise RuntimeError(f'Save failed {code}')
        bodies=cast('IPartDoc',self.d).GetBodies2(0,False)
        if not bodies or len(bodies)!=1:raise RuntimeError(f'{self.name}: expected one solid, got {len(bodies or [])}')
        show(self.d,'Saved '+str(path))
        return path

    def top_holes(self,label,holes,depth):
        self.sketch(label,'上视基准面')
        for x,z,r in holes:self.circle(x,-z,r)
        return self.cut(label+'_cut',depth)

    def props(self,values):
        mgr=cast('ICustomPropertyManager',self.ext.CustomPropertyManager(''))
        for key,value in values.items():mgr.Add3(key,30,str(value),1)

def build_deck():
    p=Part('L02_Deck_200x110x4')
    p.sketch('Deck_outline_200x110');p.rounded_rect(-100,-55,100,55,5);p.extrude('Deck_thickness_4',4)
    p.sketch('Mounting_holes')
    for x in (-82,82):
        for z in (-40,40):p.circle(x,-z,2.25)
    for z in (-10,10):p.circle(93,-z,1.1)
    # Servo mount, fixed pivot feet, captured rack guides and side rails.
    for x in (-95,-47):
        for z in (24,46):p.circle(x,-z,1.65)
    for x in (-35,-25):
        for z in (-23,23):p.circle(x,-z,1.65)
    for x in (-80,-5):
        for z in (-15,15):p.circle(x,-z,1.65)
    for x in (7,61):
        for z in (-46,46):p.circle(x,-z,1.65)
    p.cut('All_mounting_holes',4)
    p.props({'用途':'替换第二层板，摄像头孔位保留','材料':'PLA / PLA+','板厚_mm':4})
    return p.save((.35,.65,.9))

def build_pinion():
    p=Part('L03_Pinion_m1p25_z24')
    m=1.25;n=24;rp=m*n/2;rb=rp*math.cos(math.radians(20));ra=rp+m;rf=rp-1.25*m
    invp=math.tan(math.radians(20))-math.radians(20)
    half=math.pi/(2*n)-.07/rp  # 0.14 mm tooth thinning at pitch circle
    def polar(r,a):return(r*math.cos(a),r*math.sin(a))
    def inv(r):t=math.sqrt(max(0,(r/rb)**2-1));return t-math.atan(t)
    p.sketch('Involute_m1p25_24T_PA20_backlash0p14')
    for i in range(n):
        c=i*2*math.pi/n;ab=half+invp;at=half+invp-inv(ra)
        p.line(polar(rf,c-ab),polar(rb,c-ab))
        radii=[rb+(ra-rb)*j/8 for j in range(9)]
        pts=[polar(r,c-half-invp+inv(r)) for r in radii]
        for a,b in zip(pts,pts[1:]):p.line(a,b)
        p.arc((0,0),polar(ra,c-at),polar(ra,c+at),1)
        pts=[polar(r,c+half+invp-inv(r)) for r in radii[::-1]]
        for a,b in zip(pts,pts[1:]):p.line(a,b)
        p.line(polar(rb,c+ab),polar(rf,c+ab))
        p.arc((0,0),polar(rf,c+ab),polar(rf,c+2*math.pi/n-ab),1)
    p.extrude('Gear_face_width_6',6)
    p.sketch('Servo_horn_bolt_circle_14')
    p.circle(0,0,1.65)
    for x,y in ((7,0),(-7,0),(0,7),(0,-7)):p.circle(x,y,1.1)
    p.cut('Horn_M2_clearance',6)
    p.props({'模数':1.25,'齿数':24,'压力角_deg':20,'接口':'原舵盘，14 mm孔距圆，4×M2；实物复核','齿形':'渐开线折线逼近，径向8段/齿面'})
    return p.save((.9,.2,.16))

def build_rack():
    p=Part('L04_Captured_Rack_125')
    p.sketch('Anti_lift_flange');p.rect(-125,1,0,3);p.extrude('Flange_width_18',18)
    p.sketch('Rack_web');p.rect(-125,3,-10,6.4375);p.extrude('Web_width_12',12,3)
    p.sketch('Rack_teeth_m1p25_PA20')
    pitch=math.pi*1.25;half=pitch/4-.07
    b=half+1.5625*math.tan(math.radians(20));t=half-1.25*math.tan(math.radians(20))
    for k in range(28):
        x=-122+k*pitch
        p.poly([(x-b,6.40),(x+b,6.40),(x+t,9.25),(x-t,9.25)])
    p.extrude('Rack_teeth_width_12',12,3)
    p.sketch('Crosshead_connection_lug');p.rect(-10,3,0,11);p.extrude('Lug_width_12',12,3)
    p.sketch('Transverse_M3_connection');p.circle(-3,8,1.65);p.cut('Crosshead_pin_hole',12,3)
    p.props({'长度_mm':125,'材料':'PLA / PLA+','滑动间隙_mm':'侧边0.3；压边顶部0.3','装配基准':'X=0为滑动铰中心；Z=0为凸缘一侧'})
    return p.save((.9,.22,.16))

def build_guide():
    p=Part('L05_Rack_HoldDown_Guide')
    p.sketch('Captured_flange_section')
    p.poly([(6.3,0),(19,0),(19,3),(12,3),(12,7),(6.3,7),(6.3,3.3),(9.3,3.3),(9.3,1),(6.3,1)])
    p.extrude('Guide_length_18',18)
    p.top_holes('Deck_M3_mount',[(15,9,1.65)],3)
    return p.save((.22,.7,.42))

def build_fixed():
    p=Part('L06_Fixed_Pivot_Bracket')
    p.sketch('Foot');p.rect(-10,0,10,4);p.extrude('Foot_depth_12',12)
    p.sketch('Upright');p.rounded_rect(-8,0,8,21,3);p.extrude('Upright_4',4,8)
    p.sketch('M3_pivot_height_14');p.circle(0,14,1.65);p.cut('Pivot',4,8)
    p.top_holes('Foot_M3',[(-5,4.25,1.65),(5,4.25,1.65)],4)
    return p.save((.22,.7,.42))

def build_bottom_rail():
    p=Part('L07_Bottom_Slide_Rail')
    p.sketch('Rail_foot');p.rect(0,0,68,4);p.extrude('Foot_10',10)
    p.sketch('Rail_wall');p.rounded_rect(0,0,68,21,3);p.extrude('Wall_4',4,6)
    p.sketch('M3_slide_slot_14_to_53');p.capsule(14,53,14,1.8);p.cut('Travel_slot',4,6)
    p.top_holes('Rail_mount_M3',[(7,3,1.65),(61,3,1.65)],4)
    return p.save((.22,.7,.42))

def build_crosshead():
    p=Part('L08_Sliding_Crosshead')
    p.sketch('Crossbar');p.rect(-6,1,6,6);p.extrude('Crossbar_span_96p5',96.5)
    for z,label in ((0,'Left'),(92.5,'Right')):
        p.sketch(label+'_ear');p.rounded_rect(-6,1,6,20,3);p.extrude(label+'_ear_4',4,z)
        p.sketch(label+'_M3_pivot');p.circle(0,14,1.65);p.cut(label+'_pivot',4,z)
    p.sketch('Reinforcement_4mm_rod');p.circle(3.5,3.5,2.05);p.cut('Metal_rod_bore',96.5)
    # Clear underneath the rack flange, leaving 0.2 mm assembly gap.
    p.sketch('Rack_tongue_recess');p.rect(-6,1,.2,3.2);p.cut('Tongue_seat',18.4,39.05)
    p.sketch('Lug_clearance');p.rect(-6,3.2,.2,11.2);p.cut('Lug_slot',12.4,42.05)
    for z,label in ((37.75,'Left'),(54.75,'Right')):
        p.sketch(label+'_rack_lug_ear');p.rect(-6,3.3,1,12);p.extrude(label+'_rack_ear_4',4,z)
        p.sketch(label+'_rack_M3');p.circle(-3,8,1.65);p.cut(label+'_rack_pin',4,z)
    return p.save((.22,.7,.42))

def build_platform():
    p=Part('L09_Lift_Platform')
    p.sketch('Platform_top_130x108');p.rect(-70,8,60,12);p.extrude('Plate_4mm',108)
    for z,label in ((5.75,'Left'),(98.25,'Right')):
        p.sketch(label+'_side_rail');p.rounded_rect(-40,-7,60,9,3);p.extrude(label+'_rail_4',4,z)
        p.sketch(label+'_fixed_and_sliding_pivots');p.circle(-30,0,1.65);p.capsule(14,53,0,1.8);p.cut(label+'_pivots',4,z)
    p.props({'顶面尺寸_mm':'130×108','顶面高于上铰_mm':12,'材料':'PLA / PLA+'})
    return p.save((.9,.66,.25))

def build_servo_mount():
    p=Part('L10_MG996R_Mount')
    p.sketch('Mounting_foot');p.rect(-100,0,-40.5,4);p.extrude('Foot_depth_37',37)
    p.sketch('Servo_front_wall');p.rounded_rect(-100,0,-40.5,38,3);p.extrude('Wall_4',4)
    p.sketch('MG996R_case_window');p.rect(-91,12.5,-48.5,33.5);p.cut('Case_clearance',4)
    p.sketch('MG996R_ear_holes')
    for x in (-94.2,-45.7):
        for y in (18,28):p.circle(x,y,1.65)
    p.cut('Four_M3_mount_holes',4)
    p.sketch('Side_reinforcing_ribs')
    p.rect(-100,4,-97.5,30);p.rect(-43,4,-40.5,30);p.extrude('Side_ribs',32,4)
    p.top_holes('Foot_mount_M3',[(x,z,1.65) for x in (-95,-47) for z in (8.8,30.8)],4)
    return p.save((.85,.87,.9))

def build_spacer():
    p=Part('L11_Pivot_Spacer_6p5')
    p.sketch('Spacer_OD6_ID3p3');p.circle(0,0,3);p.circle(0,0,1.65);p.extrude('Spacer_length_6p5',6.5)
    return p.save((.7,.7,.7))

BUILDERS=[build_deck,build_pinion,build_rack,build_guide,build_fixed,build_bottom_rail,build_crosshead,build_platform,build_servo_mount,build_spacer]

def build_link():
    p=Part('L01_Link_82')
    p.sketch('82mm_link_outline');p.capsule(0,82,0,7)
    p.extrude('Link_6mm',6)
    p.sketch('M3_pivots_0_41_82')
    for x in (0,41,82):p.circle(x,0,1.65)
    p.cut('Three_M3_clearance_holes',6)
    return p.save()

if __name__=='__main__':
    if sys.argv[1]=='link':build_link()
    elif sys.argv[1]=='all':
        for build in BUILDERS:build()
