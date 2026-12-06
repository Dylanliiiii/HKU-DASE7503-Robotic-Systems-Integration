import sys,math,json,hashlib,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parent
sys.path.insert(0,str(ROOT/'Lift_Design'))
from sw_build import *
sys.stdout.reconfigure(encoding='utf-8')
MU=cast('IMathUtility',SW.GetMathUtility())

def dot(a,b):return sum(x*y for x,y in zip(a,b))
def near(a,b,tol=1e-7):assert abs(a-b)<tol,(a,b)
def orient(d,side=False):
    view=cast('IModelView',d.ActiveView)
    if side:
        rot=[0,0,-1,0,-1,0,-1,0,0]
    else:
        d.ShowNamedView2('',C.swIsometricView)
        rot=list(cast('IMathTransform',view.Orientation3).ArrayData)[:9]
        rot[3:9]=[-x for x in rot[3:9]]
    view.Orientation3=MU.CreateTransform(array(rot+[0,0,0,1,0,0,0]))
    d.ViewZoomtofit2();d.GraphicsRedraw2()

def verify(angle,drop=0):
    suffix=f' lowered {drop}mm' if drop else ''
    path=ROOT/f'adapter {angle} degree{suffix}.SLDPRT'
    existing=cast('IModelDoc2',SW.GetOpenDocumentByName(str(path)))
    if existing:
        assert not existing.GetSaveFlag(),'Unexpected unsaved output edits'
        SW.CloseDoc(existing.GetTitle())
    spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(str(path)));spec.Silent=True
    d=cast('IModelDoc2',SW.OpenDoc7(spec));assert d
    SW.ActivateDoc3(d.GetTitle(),False,C.swDontRebuildActiveDoc,0)
    assert d.ForceRebuild3(False)
    bs=cast('IPartDoc',d).GetBodies2(0,False);assert len(bs)==1
    b=cast('IBody2',bs[0]);extent=[]
    for a in range(3):
        v=[0,0,0];v[a]=1;p=b.GetExtremePoint(*v)
        v[a]=-1;q=b.GetExtremePoint(*v);extent.append((p[a+1]-q[a+1])*1000)
    near(extent[0],30,1e-5);near(extent[1],58-drop,1e-5)
    theta=math.radians(angle);n=[0,-math.sin(theta),math.cos(theta)]
    front_point=[0,(-58+drop)/1000,.015];upperplanes=[];camera=[];base=[]
    for f0 in b.GetFaces():
        f=cast('IFace2',f0);s=cast('ISurface',f.GetSurface())
        if s.IsPlane():
            normal=list(f.Normal);sp=list(s.PlaneParams)
            if abs(abs(dot(normal,n))-1)<1e-7:
                upperplanes.append(dot(sp[3:6],n))
        if s.IsCylinder():
            cp=list(s.CylinderParams);r=cp[6];ax=cp[3:6]
            if abs(r-.0011)<1e-8:
                near(abs(dot(ax,n)),1)
                signed=dot([front_point[i]-cp[i] for i in range(3)],n)/dot(ax,n)
                camera.append([cp[i]+signed*ax[i] for i in range(3)])
            elif abs(r-.0013)<1e-8:
                near(abs(ax[1]),1);base.append([cp[0],cp[2]])
    assert len(camera)==4,len(camera)
    assert len(base)==2,len(base)
    offsets=sorted(set(round(v,10) for v in upperplanes))
    assert len(offsets)==2,offsets
    near((offsets[1]-offsets[0])*1000,3,1e-5)
    camera.sort(key=lambda v:(round(v[0],6),v[1]))
    for i in (0,2):near(math.dist(camera[i],camera[i+1])*1000,12.5,1e-5)
    near(math.dist(camera[0],camera[2])*1000,21,1e-5)
    near(math.dist(camera[1],camera[3])*1000,21,1e-5)
    base.sort()
    for actual,expected in zip(base,[[.005,.0045],[.025,.0045]]):
        for x,y in zip(actual,expected):near(x,y)
    sketches=[];errors=[]
    f=cast('IFeature',d.FirstFeature())
    while f:
        err=f.GetErrorCode2()
        if isinstance(err,tuple) and err[0]:errors.append((f.Name,err))
        if f.GetTypeName2()=='ProfileFeature':
            sk=cast('ISketch',f.GetSpecificFeature2());status=sk.GetConstrainedStatus()
            sketches.append([f.Name,status]);assert status==3,(f.Name,status)
        f=cast('IFeature',f.GetNextFeature())
    assert not errors,errors
    orient(d,True);d.NameView('01_Side_upright_angle');time.sleep(1.5)
    orient(d,False);d.NameView('02_Isometric_upright');time.sleep(1.5)
    assert d.SaveAs3(str(path),0,1)==0
    return {'file':str(path),'lowering_mm':drop,'solid_count':1,'size_xyz_mm':extent,'vertical_height_mm':extent[1],
            'tilt_from_vertical_deg':angle,'normal_wall_thickness_mm':(offsets[1]-offsets[0])*1000,
            'camera_holes_D2p2_centres_m':camera,'camera_pitch_mm':[21,12.5],
            'base_holes_xz_m':base,'sketches':sketches,'feature_errors':errors,
            'saved_file_bytes':path.stat().st_size}

if __name__=='__main__':
    results=[verify(a) for a in (15,10,5)]
    for name,digest in json.loads((HERE/'original_hashes.json').read_text()).items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,name+' was modified'
    (HERE/'verification.json').write_text(json.dumps({'parts':results,'originals_unchanged':True},indent=2),encoding='utf-8')
    print(json.dumps(results,ensure_ascii=False,indent=2),flush=True)
    d=cast('IModelDoc2',SW.GetOpenDocumentByName(str(ROOT/'adapter 15 degree.SLDPRT')))
    SW.ActivateDoc3(d.GetTitle(),False,C.swDontRebuildActiveDoc,0)
    orient(d,False)
