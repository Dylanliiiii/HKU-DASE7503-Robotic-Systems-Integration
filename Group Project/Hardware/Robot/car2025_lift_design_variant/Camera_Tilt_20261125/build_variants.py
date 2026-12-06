"""Visible native SolidWorks construction of independently editable camera brackets."""
import sys, math, json, hashlib, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'Lift_Design'))
from sw_build import Part, SW, C, cast, array
sys.stdout.reconfigure(encoding='utf-8')
MU = cast('IMathUtility', SW.GetMathUtility())

def redraw(d, label, view=None):
    if view is not None: d.ShowNamedView2('',view)
    d.ClearSelection2(True); d.GraphicsRedraw2(); d.ViewZoomtofit2()
    print(label, flush=True); time.sleep(1.5)

class Bracket(Part):
    def end(self):
        self.sm.AddToDB=False
        self.d.ClearSelection2(True)
        datum=cast('ISketchPoint',self.sm.CreatePoint(0,0,0))
        datum.Select4(False,None);self.d.SketchAddConstraints('sgFIXED')
        self.d.ClearSelection2(True)
        code=self.sm.FullyDefineSketch(True,True,512|2|4|8,True,1,datum,1,datum,0,0)
        self.d.EditRebuild3()
        print('Sketch definition',self.sf.Name,code,self.sk.GetConstrainedStatus(),flush=True)
        redraw(self.d,'Sketch: '+self.sf.Name)
        self.sm.InsertSketch(True)
        self.d.ClearSelection2(True);self.sf.Select2(False,0)

    def through(self,label):
        self.end()
        f=self.fm.FeatureCut3(False,False,False,1,1,.1,.1,False,False,False,False,0,0,False,False,False,False,False,True,True,False,False,False,0,0,False)
        if f is None: raise RuntimeError('Through cut failed '+label)
        f=cast('IFeature',f);f.Name=label
        redraw(self.d,label,C.swIsometricView)
        return f

    def body(self):
        bs=cast('IPartDoc',self.d).GetBodies2(0,False)
        assert len(bs or [])==1
        return cast('IBody2',bs[0])

    def fillet_at(self, points, radius, label):
        self.d.ClearSelection2(True)
        n=0
        for e0 in self.body().GetEdges():
            e=cast('IEdge',e0)
            a=cast('IVertex',e.GetStartVertex());b=cast('IVertex',e.GetEndVertex())
            if a is None or b is None:continue
            a=list(a.GetPoint());b=list(b.GetPoint())
            if abs(a[0]-b[0])<.0299:continue
            if any(abs(a[1]+h/1000)<1e-7 and abs(a[2]-z/1000)<1e-7 for z,h in points):
                assert cast('IEntity',e).Select4(True,None);n+=1
        assert n==len(points),(label,n,points)
        f=self.fm.FeatureFillet3(2,radius/1000,0,0,0,0,0,None,None,None,None,None,None,None)
        if f is None:raise RuntimeError('Fillet failed '+label)
        f=cast('IFeature',f);f.Name=label;redraw(self.d,label)

    def face_sketch(self,face,label):
        self.d.ClearSelection2(True);assert cast('IEntity',face).Select4(False,None)
        self.sm.InsertSketch(True)
        self.sk=cast('ISketch',self.sm.ActiveSketch)
        self.sf=cast('IFeature',self.d.FeatureByPositionReverse(0));self.sf.Name=label
        self.sm.AddToDB=True

def record_sources():
    names=['adapter.SLDPRT','adapter_15degree.SLDPRT','car.SLDASM','Lift_Design/Lift_Assembly_Compact50.SLDASM']
    data={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names if (ROOT/n).exists()}
    path=HERE/'original_hashes.json'
    if not path.exists():path.write_text(json.dumps(data,indent=2),encoding='utf-8')
    else:assert data==json.loads(path.read_text()),'Source has changed since initial snapshot'

def build(angle, drop=0):
    name=f'adapter {angle} degree'+(f' lowered {drop}mm' if drop else '')
    path=ROOT/(name+'.SLDPRT')
    assert not path.exists(),'Refusing to overwrite '+str(path)
    p=Bracket(name)
    t=math.radians(angle);tan=math.tan(t);sec=1/math.cos(t)
    H=58.-drop; hm=28.-drop;zo=15.;wall=3.;W=30.
    zm=zo+(H-hm)*tan;k=(zm-zo)/hm;q=math.sqrt(1+k*k)
    hi=(H*tan-wall*sec+wall*q)/(k+tan)
    zi=zo+k*hi-wall*q
    zfoot=zo+k*3-wall*q
    profile=[(0,0),(zo,0),(zm,hm),(zo,H),(zo-wall*sec,H),(zi,hi),(zfoot,3),(0,3)]
    p.sketch(f'Side_profile_{angle}deg_H{H:g}_T3','右视基准面')
    p.poly([(-z,-h) for z,h in profile])
    p.extrude('Frame_width_30mm',W)
    # Concave fillets add material at the foot and central knee.
    p.fillet_at([(zfoot,3)],3,'Base_inside_reinforcement_R3')
    p.fillet_at([(zi,hi)],3,'Knee_inside_reinforcement_R3')
    p.fillet_at([(zm,hm)],1,'Knee_outside_round_R1')
    p.sketch('Openings_keep_8mm_rails_and_10mm_crossbar')
    p.rounded_rect(8,-23+drop,22,-5,3)
    # Upper opening runs out of the top; lower corners retain source R3.
    p.rounded_rect(8,-65+drop,22,-33+drop,3)
    p.through('Frame_openings_and_middle_crossbar')
    p.sketch('Original_base_holes_D2p6_P20','上视基准面')
    p.circle(5,-4.5,1.3);p.circle(25,-4.5,1.3)
    p.through('Base_2x_D2p6')
    # Select actual upper outward planar face, then put holes in its own local plane.
    faces=[]
    for f0 in p.body().GetFaces():
        f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
        if not s.IsPlane():continue
        box=list(f.GetBox());normal=list(f.Normal)
        if box[1]<(-H+1)/1000 and abs(normal[0])<1e-5 and normal[2]>.8 and normal[1]<-.01:
            faces.append(f)
    assert faces,'Upper mounting face not found'
    p.face_sketch(max(faces,key=lambda f:f.GetArea()),'Camera_4x_D2p2_P21x12p5')
    transform=cast('IMathTransform',p.sk.ModelToSketchTransform)
    hole_world=[]
    for x in (4.5,25.5):
        for along in (4,16.5):
            h=H-along*math.cos(t);z=zo+along*math.sin(t)
            world=[x/1000,-h/1000,z/1000]
            pt=cast('IMathPoint',MU.CreatePoint(array(world)))
            loc=list(cast('IMathPoint',pt.MultiplyTransform(transform)).ArrayData)
            assert abs(loc[2])<1e-6,loc
            p.circle(loc[0]*1000,loc[1]*1000,1.1);hole_world.append(world)
    p.through('Camera_holes_normal_to_tilted_face')
    p.props({'Source_part':'adapter 15 degree.SLDPRT' if drop else 'adapter.SLDPRT','Camera_tilt_from_vertical_deg':str(angle),
             'Vertical_camera_lowering_mm':str(drop),'Nominal_upper_segment_length_mm':f'{30/math.cos(t):.8f}',
             'Overall_vertical_height_mm':f'{H:g}','Width_mm':'30','Normal_wall_thickness_mm':'3',
             'Camera_holes':'4 x diameter 2.2; pitch 21 x 12.5 mm in mounting plane',
             'Base_holes':'2 x diameter 2.6; pitch 20 mm; original positions',
             'Middle_crossbar':'Nominal 10 mm vertical band, retaining original 8 mm side rails',
             'Corner_reinforcement':'Base and knee concave R3; outer knee R1',
             'Tilt_direction':'Optical axis has upward (-Y) component on outer (+Z) face'})
    p.d.MaterialPropertyValues=array([.12,.42,.25,.3,.7,.2,.2,0,0])
    p.d.ClearSelection2(True);p.d.ForceRebuild3(False)
    code=p.d.SaveAs3(str(path),0,1)
    assert path.exists() and p.d.GetPathName()==str(path),(code,path)
    redraw(p.d,'Saved '+path.name,C.swRightView)
    return {'angle':angle,'lowering_mm':drop,'file':str(path),'profile_zh_mm':profile,'holes_world_m':hole_world}

if __name__=='__main__':
    record_sources()
    values=[int(x) for x in sys.argv[1:]] or [15,10,5]
    for angle in values:
        result=build(angle)
        (HERE/f'build_{angle}.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    record_sources()
