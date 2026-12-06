from sw_assemble import *

def feature_errors(d):
    out=[];seen=set()
    def walk(f):
        while f:
            name=f.Name
            if name not in seen:
                seen.add(name)
                try:
                    code,warning=f.GetErrorCode2()
                    if code:out.append({'feature':name,'code':code,'warning':warning})
                except Exception:pass
                if f.GetTypeName2() not in ('Reference','ReferencePattern'):
                    child=cast('IFeature',f.GetFirstSubFeature())
                    if child:walk(child)
            f=cast('IFeature',f.GetNextSubFeature())
    f=cast('IFeature',d.FirstFeature())
    while f:
        walk(f);f=cast('IFeature',f.GetNextFeature())
    return out

def interference(a):
    a.d.ClearSelection2(True)
    mgr=cast('IInterferenceDetectionMgr',a.a.InterferenceDetectionManager)
    mgr.TreatCoincidenceAsInterference=False;mgr.TreatSubAssembliesAsComponents=False;mgr.IgnoreHiddenBodies=True
    out=[];reverse={c.Name2:k for k,c in a.comp.items()}
    for it in mgr.GetInterferences() or []:
        i=cast('IInterference',it);names=[cast('IComponent2',c).Name2 for c in i.Components]
        if i.Volume*1e9<.001:continue
        out.append({'components':[reverse.get(n,n) for n in names],'volume_mm3':i.Volume*1e9,'box_mm':[v*1000 for v in cast('IBody2',i.GetInterferenceBody()).GetBodyBox()]})
    mgr.Done();return out

def set_pose(a,q):
    value=(math.sqrt(82*82-q*q)-30)/1000
    dim=cast('IDimension',a.d.Parameter('D1@Drive_slide_position'))
    code=dim.SetSystemValue3(value,1,None);a.d.EditRebuild3()
    m=cast('IMathTransform',a.comp['platform'].Transform2).ArrayData
    p=cast('IMathTransform',a.comp['pinion'].Transform2).ArrayData
    expected=14+2*q
    if abs(m[10]*1000-expected)>.01:raise RuntimeError('Lift position did not solve')
    if max(abs(m[i]-I[i]) for i in range(9))>1e-6:raise RuntimeError('Platform is not level')
    return {'q_mm':q,'slider_x_mm':value*1000,'platform_height_ground_mm':m[10]*1000+12+110.25,'gear_angle_deg':math.degrees(math.atan2(p[1],p[0])),'dimension_status':code}

def test_poses(a,qs=(17,30,45.125,52.625,60,67)):
    results=[]
    for q in qs:
        row=set_pose(a,q);show(a.d,'Checking position '+str(q),1)
        row['feature_errors']=feature_errors(a.d);row['interferences']=interference(a)
        results.append(row);print(json.dumps(row,ensure_ascii=False),flush=True)
    set_pose(a,17);a.save()
    (OUT/'verification_lift.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
    return results

def configurations(a):
    options=[('01_Folded',17),('02_Shelf_Contact',45.125),('03_Lift_15mm',52.625),('04_Maximum_Travel',67)]
    existing=list(a.d.GetConfigurationNames())
    for name,q in options:
        if name not in existing:a.d.AddConfiguration3(name,'Native mechanical mates; adjust Drive_slide_position','',0)
        a.d.ShowConfiguration2(name)
        keys=json.loads((OUT/'assembly_keys.json').read_text(encoding='utf-8'))
        cs={cast('IComponent2',c).Name2:cast('IComponent2',c) for c in a.a.GetComponents(False)}
        a.comp={k:cs[n] for k,n in keys.items()}
        print(name,set_pose(a,q),flush=True);show(a.d,name,2)
    a.d.ShowConfiguration2('01_Folded');a.save()

if __name__=='__main__':
    a=load_assembly()
    if sys.argv[1]=='poses':test_poses(a)
    elif sys.argv[1]=='configs':configurations(a)
