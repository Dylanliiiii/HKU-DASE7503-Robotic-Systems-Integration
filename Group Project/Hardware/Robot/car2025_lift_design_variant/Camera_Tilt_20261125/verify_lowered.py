from verify_variants import *
from build_lowered import snapshot

def source_geometry(d,drop=0):
    b=cast('IBody2',cast('IPartDoc',d).GetBodies2(0,False)[0])
    n=[0,-math.sin(math.radians(15)),math.cos(math.radians(15))]
    plane=[0,(-58+drop)/1000,.015];holes=[]
    for face in b.GetFaces():
        s=cast('ISurface',cast('IFace2',face).GetSurface())
        if not s.IsCylinder():continue
        cp=list(s.CylinderParams)
        if abs(cp[6]-.0011)>1e-8:continue
        v=dot([plane[i]-cp[i] for i in range(3)],n)/dot(cp[3:6],n)
        holes.append([cp[i]+v*cp[i+3] for i in range(3)])
    holes.sort(key=lambda v:(round(v[0],6),v[1]))
    assert len(holes)==4
    f=cast('IFeature',d.FirstFeature());upper=None
    while f:
        if f.GetTypeName2()=='ProfileFeature' and f.Name.startswith('Side_profile'):
            sk=cast('ISketch',f.GetSpecificFeature2())
            for seg in sk.GetSketchSegments():
                seg=cast('ISketchSegment',seg)
                if seg.GetType()!=0:continue
                line=cast('ISketchLine',seg)
                a=cast('ISketchPoint',line.GetStartPoint2());b=cast('ISketchPoint',line.GetEndPoint2())
                a=[a.X,a.Y];b=[b.X,b.Y];ends=sorted([a,b],key=lambda v:v[1])
                if abs(ends[0][0]+.015)<1e-8 and abs(ends[0][1]-(-58+drop)/1000)<1e-8 and ends[1][0]<-.02:
                    upper=ends
        f=cast('IFeature',f.GetNextFeature())
    assert upper
    return holes,upper

if __name__=='__main__':
    original=cast('IModelDoc2',SW.GetOpenDocumentByName(str(ROOT/'adapter 15 degree.SLDPRT')))
    assert original and not original.GetSaveFlag()
    source_holes,source_upper=source_geometry(original)
    results=[]
    for drop in (5,10):
        result=verify(15,drop)
        d=cast('IModelDoc2',SW.GetOpenDocumentByName(result['file']))
        holes,upper=source_geometry(d,drop)
        for before,after in zip(source_holes,holes):
            near(before[0],after[0]);near(before[2],after[2]);near(after[1]-before[1],drop/1000)
        for before,after in zip(source_upper,upper):
            near(before[0],after[0]);near(after[1]-before[1],drop/1000)
        near(math.dist(*upper),math.dist(*source_upper))
        result.update({'upper_segment_length_mm':math.dist(*upper)*1000,
                       'upper_segment_vertical_translation_mm':drop,
                       'four_camera_holes_pure_vertical_translation_verified':True})
        view=cast('IModelView',d.ActiveView)
        view.Orientation3=MU.CreateTransform(array([0,0,1,0,-1,0,1,0,0,0,0,0,1,0,0,0]))
        d.ViewZoomtofit2();d.GraphicsRedraw2();d.NameView('03_Side_matching_reference')
        d.SaveAs3(d.GetPathName(),0,1)
        results.append(result)
        print(f'PASS: lowered {drop} mm, H={result["vertical_height_mm"]} mm; upper segment and all four holes translated exactly, no rebuild errors.',flush=True)
    assert snapshot()==json.loads((HERE/'lowered_original_hashes.json').read_text())
    (HERE/'lowered_verification.json').write_text(json.dumps({'parts':results,'originals_unchanged':True},indent=2),encoding='utf-8')
    d=cast('IModelDoc2',SW.GetOpenDocumentByName(str(ROOT/'adapter 15 degree lowered 10mm.SLDPRT')))
    SW.ActivateDoc3(d.GetTitle(),False,C.swDontRebuildActiveDoc,0)
    d.ShowNamedView2('03_Side_matching_reference',-1);d.ViewZoomtofit2();d.GraphicsRedraw2()
