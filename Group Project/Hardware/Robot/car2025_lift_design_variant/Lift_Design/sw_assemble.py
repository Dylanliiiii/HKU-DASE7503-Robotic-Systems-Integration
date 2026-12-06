"""Native editable assembly, with mechanical joints in SolidWorks."""
from sw_build import *
MU=cast('IMathUtility',SW.GetMathUtility())
I=[1,0,0,0,1,0,0,0,1]
RY180=[-1,0,0,0,1,0,0,0,-1]
def rz(a):return [math.cos(a),math.sin(a),0,-math.sin(a),math.cos(a),0,0,0,1]
def tf(pos,rot=I):return MU.CreateTransform(array(rot+[v/1000 for v in pos]+[1,0,0,0]))
def activate(d):
    return SW.ActivateDoc3(d.GetTitle(),False,C.swDontRebuildActiveDoc,0)

class Assembly:
    def __init__(self,name,existing=None):
        self.name=name
        self.d=cast('IModelDoc2',existing or SW.NewDocument(SW.GetUserPreferenceStringValue(C.swDefaultTemplateAssembly),0,0,0))
        self.a=cast('IAssemblyDoc',self.d);self.ext=cast('IModelDocExtension',self.d.Extension)
        self.d.SetTitle2(name);self.comp={};self.mates=[]
    def add(self,key,filename,pos,rot=I,fixed=False,original=False):
        path=(ROOT if original else PARTS)/(filename+'.SLDPRT')
        pd=SW.GetOpenDocumentByName(str(path))
        if pd is None:
            spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(path)));spec.Silent=True;pd=SW.OpenDoc7(spec)
        if pd is None:raise RuntimeError('Open failed '+str(path))
        activate(self.d)
        c=cast('IComponent2',self.a.AddComponent5(str(path),0,'',False,'',0,0,0))
        if c is None:raise RuntimeError('Add failed '+filename)
        self.d.ClearSelection2(True);c.Select4(False,None,False);self.a.UnfixComponent()
        c.Transform2=tf(pos,rot)
        if fixed:
            self.d.ClearSelection2(True);c.Select4(False,None,False);self.a.FixComponent()
        self.d.ClearSelection2(True);self.comp[key]=c
        self.d.ShowNamedView2('*等轴测',C.swIsometricView);show(self.d,'Assembled '+key,1.0)
        return c
    def plane(self,key,name='前视基准面'):
        if key is None:return cast('IFeature',self.a.FeatureByName(name))
        return cast('IFeature',self.comp[key].FeatureByName(name))
    def cyl(self,key,x,y,r=1.65,z=None):
        c=self.comp[key];pd=cast('IPartDoc',c.GetModelDoc2())
        for b in pd.GetBodies2(0,False):
            for f0 in cast('IBody2',b).GetFaces():
                f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
                if not s.IsCylinder():continue
                a=s.CylinderParams
                if abs(a[0]*1000-x)<.01 and abs(a[1]*1000-y)<.01 and abs(a[6]*1000-r)<.01 and abs(a[5])>.99:
                    if z is not None:
                        box=f.GetBox()
                        if not (box[2]*1000-.1<=z<=box[5]*1000+.1):continue
                    return cast('IEntity',c.GetCorrespondingEntity(f))
        raise RuntimeError(f'Cylinder not found {key} {x} {y} {r} {z}')
    def select(self,e,append=True,mark=1):
        try:return e.Select2(append,mark)
        except Exception:
            sd=cast('ISelectData',cast('ISelectionMgr',self.d.SelectionManager).CreateSelectData());sd.Mark=mark
            return cast('IEntity',e).Select4(append,sd)
    def mate(self,name,typ,e1,e2,distance=0,angle=0,flip=False):
        self.d.ClearSelection2(True)
        assert self.select(e1,False);assert self.select(e2,True)
        result=self.a.AddMate5(typ,C.swMateAlignCLOSEST,flip,distance/1000,0,0,1,1,angle,0,0,False,False,0)
        # COM returns mate and out error.
        obj,err=result if isinstance(result,tuple) else (result,0)
        if obj is None or err != C.swAddMateError_NoError:raise RuntimeError(f'Mate {name} failed {err}')
        feat=cast('IFeature',self.ext.GetLastFeatureAdded())
        try:feat.Name=name
        except Exception:pass
        self.mates.append(name);self.d.ClearSelection2(True);self.d.EditRebuild3()
        print('Mate '+name,flush=True)
        return feat
    def zplane(self,key,z):return self.mate(key+'_Z_plane',C.swMateDISTANCE,self.plane(key),self.plane(None),abs(z),flip=(z>0))
    def hinge(self,name,a,axy,b,bxy):return self.mate(name,C.swMateCONCENTRIC,self.cyl(a,*axy),self.cyl(b,*bxy))
    def save(self):
        self.d.ClearSelection2(True);self.d.EditRebuild3();path=OUT/(self.name+'.SLDASM')
        code=self.d.SaveAs3(str(path),0,1)
        if not path.exists():raise RuntimeError(f'Assembly save failed {code}')
        show(self.d,'Saved '+str(path));return path

def build_initial():
    a=Assembly('Lift_Assembly')
    a.add('deck','L02_Deck_200x110x4',(0,-4,0),[1,0,0,0,0,-1,0,1,0],True)
    a.add('fixed_right','L06_Fixed_Pivot_Bracket',(-30,0,18.75),fixed=True)
    a.add('fixed_left','L06_Fixed_Pivot_Bracket',(-30,0,-18.75),RY180,True)
    a.add('rail_right','L07_Bottom_Slide_Rail',(0,0,43),fixed=True)
    a.add('rail_left','L07_Bottom_Slide_Rail',(68,0,-43),RY180,True)
    for x in (-80,-5):
        a.add(f'guide_{x}_R','L05_Rack_HoldDown_Guide',(x+9,0,0),[0,0,1,0,1,0,-1,0,0],True)
        a.add(f'guide_{x}_L','L05_Rack_HoldDown_Guide',(x-9,0,0),[0,0,-1,0,1,0,1,0,0],True)
    a.add('servo_mount','L10_MG996R_Mount',(0,0,15.2),fixed=True)
    a.add('servo','MG996R舵机',(-90.2,13,50.2),[1,0,0,0,0,-1,0,1,0],True,True)
    q=17;s=math.sqrt(82**2-q*q);ang=math.asin(q/82);xp=-30+s
    a.add('crosshead','L08_Sliding_Crosshead',(xp,0,-48.25))
    a.add('rack','L04_Captured_Rack_125',(xp,0,-9))
    a.add('pinion','L03_Pinion_m1p25_z24',(-60,23,-3),rz(math.radians(7.5)))
    a.add('horn','MG995_flange',(-60,23,3),[1,0,0,0,0,1,0,-1,0],False,True)
    for side,zi,zo in [('R',31.25,37.75),('L',-37.25,-43.75)]:
        a.add(side+'1a','L01_Link_82',(-30,14,zi),rz(ang))
        a.add(side+'1b','L01_Link_82',(xp,14,zo),rz(math.pi-ang))
        a.add(side+'2a','L01_Link_82',(-30,14+q,zi),rz(ang))
        a.add(side+'2b','L01_Link_82',(xp,14+q,zo),rz(math.pi-ang))
    a.add('platform','L09_Lift_Platform',(0,14+2*q,-54))
    a.save()
    (OUT/'assembly_keys.json').write_text(json.dumps({k:c.Name2 for k,c in a.comp.items()},indent=2),encoding='utf-8')
    return a

def load_assembly():
    d=cast('IModelDoc2',SW.GetOpenDocumentByName(str(OUT/'Lift_Assembly.SLDASM')))
    if d is None:
        spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(OUT/'Lift_Assembly.SLDASM')));spec.Silent=True;d=cast('IModelDoc2',SW.OpenDoc7(spec))
    a=Assembly('Lift_Assembly',d);activate(d)
    keys=json.loads((OUT/'assembly_keys.json').read_text(encoding='utf-8'))
    cs={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(False)}
    a.comp={k:cs[n] for k,n in keys.items()}
    return a

def add_joints(a):
    a.zplane('crosshead',-48.25)
    a.mate('Crosshead_horizontal_slide',C.swMateCOINCIDENT,a.plane('crosshead','上视基准面'),a.plane(None,'上视基准面'))
    a.mate('Rack_attached_to_crosshead',C.swMateLOCK,a.comp['rack'],a.comp['crosshead'])
    for side,zi,zo,bracket,earz in [('R',31.25,37.75,'fixed_right',94),('L',-37.25,-43.75,'fixed_left',2)]:
        for part,z in [('1a',zi),('1b',zo),('2a',zi),('2b',zo)]:
            if side+part!='R1a':a.zplane(side+part,z)
        if side=='L':a.hinge('L_lower_fixed',bracket,(0,14),side+'1a',(0,0))
        a.hinge(side+'_lower_slider','crosshead',(0,14,1.65,earz),side+'1b',(0,0))
        a.hinge(side+'_lower_center',side+'1a',(41,0),side+'1b',(41,0))
        a.hinge(side+'_middle_left',side+'1b',(82,0),side+'2a',(0,0))
        a.hinge(side+'_middle_right',side+'1a',(82,0),side+'2b',(0,0))
        a.hinge(side+'_upper_center',side+'2a',(41,0),side+'2b',(41,0))
    a.zplane('platform',-54)
    a.mate('Platform_stays_horizontal',C.swMatePARALLEL,a.plane('platform','上视基准面'),a.plane(None,'上视基准面'))
    a.hinge('Platform_fixed_pivot_R','platform',(-30,0,1.65,100),'R2b',(82,0))
    a.hinge('Platform_fixed_pivot_L','platform',(-30,0,1.65,7),'L2b',(82,0))
    a.save()

def servo_axis(a):
    c=a.comp['servo'];pd=cast('IPartDoc',c.GetModelDoc2())
    for b in pd.GetBodies2(0,False):
        for f0 in cast('IBody2',b).GetFaces():
            f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
            if not s.IsCylinder():continue
            v=s.CylinderParams
            if abs(v[0]*1000-30.2)<.02 and abs(v[2]*1000-10)<.02 and abs(v[6]*1000-2.925)<.02:
                return cast('IEntity',c.GetCorrespondingEntity(f))
    raise RuntimeError('Servo output axis not found')

def add_drive(a):
    a.zplane('pinion',-3)
    a.mate('Pinion_on_servo_axis',C.swMateCONCENTRIC,a.cyl('pinion',0,0),servo_axis(a))
    angle=math.radians(7.5)
    a.comp['horn'].Transform2=tf((-60,23,3),[math.cos(angle),math.sin(angle),0,0,0,1,math.sin(angle),-math.cos(angle),0])
    a.mate('Horn_bolted_to_pinion',C.swMateLOCK,a.comp['horn'],a.comp['pinion'])
    # Mechanical rack-pinion mate: linear rack edge and pinion cylinder.
    c=a.comp['rack'];edge=None
    for b in cast('IPartDoc',c.GetModelDoc2()).GetBodies2(0,False):
        for e0 in cast('IBody2',b).GetEdges():
            e=cast('IEdge',e0);v1=cast('IVertex',e.GetStartVertex());v2=cast('IVertex',e.GetEndVertex())
            if not v1 or not v2:continue
            p1=v1.GetPoint();p2=v2.GetPoint()
            if abs(p1[0]-p2[0])>.12 and abs(p1[1]-p2[1])<1e-6 and abs(p1[2]-p2[2])<1e-6:
                edge=cast('IEntity',c.GetCorrespondingEntity(e));break
        if edge:break
    if edge is None:raise RuntimeError('Rack axis edge missing')
    a.d.ClearSelection2(True);a.select(edge,False,64);a.select(a.cyl('pinion',0,0),True,128)
    data=cast('IRackPinionMateFeatureData',a.a.CreateMateData(C.swMateRACKPINION))
    data.DiameterType=0;data.DiameterVal=.030;data.Reverse=False
    f=cast('IFeature',a.a.CreateMate(data))
    if not f:raise RuntimeError('Rack pinion mechanical mate failed')
    f.Name='RackPinion_pitch_diameter_30';a.d.ClearSelection2(True);a.d.EditRebuild3()
    a.mate('Drive_slide_position',C.swMateDISTANCE,a.plane('crosshead','右视基准面'),a.plane(None,'右视基准面'),math.sqrt(82**2-17**2)-30,flip=True)
    a.save()

if __name__=='__main__':build_initial()
