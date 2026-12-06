from sw_assemble import *
import csv,struct,collections,zipfile,hashlib,re

CN={
'L01_Link_82':'剪叉连杆 82 mm孔距',
'L02_Deck_200x110x4':'第二层安装板 200×110×4',
'L03_Pinion_m1p25_z24':'渐开线小齿轮 m1.25 / 24齿 / 齿宽8',
'L04_Captured_Rack_125':'140 mm齿条，后端增加15 mm无齿导向余量',
'L04_Captured_Rack_140':'140 mm齿条，后端增加15 mm无齿导向余量',
'L05_Rack_HoldDown_Guide':'齿条导向压块',
'L06_Fixed_Pivot_Bracket':'下固定铰支座',
'L07_Bottom_Slide_Rail':'下滑槽导轨',
'L08_Sliding_Crosshead':'带钢横杆的移动横梁',
'L09_Lift_Platform':'升降平台 130×108',
'L10_MG996R_Mount':'MG996R舵机支架',
'L12_Upper_Slider_Spacer_L6':'上滑动端间隔套 6 mm',
'L13_Camera_Bracket':'摄像头支架，保留原安装孔位',
'L14_Driven_Link_82_D4':'下滑动连杆，轴孔Ø4.2，其余孔Ø3.3',
'L15_Rack_Forward_Stop':'齿条前进机械止挡',
'L16_Shaft_Spacer_L12p75':'轴上内隔套 OD6/ID4.2×12.75，可改用金属管',
'L17_Shaft_Spacer_L14p5':'轴上外隔套 OD6/ID4.2×14.5，可改用金属管',
'H_Direct_Steel_Shaft_D4_L100':'直通钢圆轴 Ø4×100',
'H_Inner_Slide_Bush_OD5_ID4p1_L4p5':'下滑槽金属衬套 OD5/ID4.1×4.5',
'H_Shaft_Collar_ID4_OD9_L5':'Ø4轴紧定环 OD9×5，带M3径向孔',
'H_M3x3_Grub_Screw':'M3×3平端内六角紧定螺钉',
'H_Slide_Bush_OD5_ID3p2_L5':'滑槽金属衬套 Ø5/Ø3.2×5',
'H_Steel_Cross_Rod_D4_L96':'钢圆杆 Ø4×96',
'MG996R舵机':'沿用 MG996R 舵机',
'MG995_flange':'沿用舵盘/法兰，接口须与实物核对'}

def orient_stl(path,name):
    raw=path.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
    if len(raw)!=84+50*n:raise RuntimeError('Expected binary STL '+name)
    if name.startswith(('L04','L08','L15')):rot=lambda p:(p[0],-p[2],p[1])
    elif name.startswith(('L06','L07')):rot=lambda p:(p[0],-p[1],-p[2])
    elif name.startswith('L09'):rot=lambda p:(p[0],p[2],-p[1])
    else:rot=lambda p:p
    tris=[];lo=[float('inf')]*3;hi=[-float('inf')]*3
    for i in range(n):
        a=struct.unpack_from('<12fH',raw,84+50*i);norm=rot(a[:3]);pts=[rot(a[j:j+3]) for j in (3,6,9)]
        for pt in pts:
            for j in range(3):lo[j]=min(lo[j],pt[j]);hi[j]=max(hi[j],pt[j])
        tris.append((norm,pts))
    result=bytearray(b'SolidWorks native export; oriented for printing; units millimetres'.ljust(80,b' ')+struct.pack('<I',n))
    edges=collections.Counter();volume=0
    for norm,pts in tris:
        pts=[tuple(pt[j]-lo[j] for j in range(3)) for pt in pts]
        a,b,c=pts;volume+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6
        for u,v in [(a,b),(b,c),(c,a)]:edges[tuple(sorted((tuple(round(x,5) for x in u),tuple(round(x,5) for x in v))))]+=1
        result+=struct.pack('<12fH',*norm,*a,*b,*c,0)
    path.write_bytes(result)
    return {'triangles':n,'print_bbox_mm':[hi[j]-lo[j] for j in range(3)],'mesh_volume_mm3':abs(volume),'nonmanifold_edges':sum(1 for n in edges.values() if n!=2)}

def bom_and_stl(a):
    byfile=collections.Counter(c.GetPathName() for c in a.comp.values());rows=[];checks=[]
    for name,qty in [('H_M2x10_Socket_Screw',2),('H_M2x8_Socket_Screw',4),('H_M2_Washer_OD5',12),('H_M2_Hex_Nut',6)]:byfile[str(PARTS/(name+'.SLDPRT'))]+=qty
    folder=OUT/'Print_STL_mm';folder.mkdir(exist_ok=True)
    oldi={k:SW.GetUserPreferenceIntegerValue(k) for k in (C.swExportStlUnits,C.swSTLQuality)}
    oldt={k:SW.GetUserPreferenceToggle(k) for k in (C.swSTLBinaryFormat,C.swSTLShowInfoOnSave)}
    SW.SetUserPreferenceIntegerValue(C.swExportStlUnits,C.swMM);SW.SetUserPreferenceIntegerValue(C.swSTLQuality,C.swSTLQuality_Fine)
    SW.SetUserPreferenceToggle(C.swSTLBinaryFormat,True);SW.SetUserPreferenceToggle(C.swSTLShowInfoOnSave,False)
    try:
        for path,qty in sorted(byfile.items()):
            name=Path(path).stem;kind='打印' if name.startswith('L') else ('采购' if name.startswith('H_') else '沿用')
            d=cast('IModelDoc2',SW.GetOpenDocumentByName(path))
            if d is None:
                spec=cast('IDocumentSpecification',SW.GetOpenDocSpec(path));spec.Silent=True;d=cast('IModelDoc2',SW.OpenDoc7(spec))
            pd=cast('IPartDoc',d)
            volume=sum(cast('IBody2',b).GetMassProperties(1)[3] for b in pd.GetBodies2(0,False))
            rho=1240 if kind=='打印' else 7850
            label=CN.get(name,name)
            match=re.fullmatch(r'H_M(\d+)x(\d+)_Socket_Screw',name)
            if match:label=f'M{match[1]}×{match[2]} 内六角圆柱头螺丝'
            match=re.fullmatch(r'H_M(\d+)_(Nyloc|Hex)_Nut',name)
            if match:label=f'M{match[1]} '+('防松螺母' if match[2]=='Nyloc' else '六角螺母')
            match=re.fullmatch(r'H_M(\d+)_Washer_OD(\d+)',name)
            if match:label=f'M{match[1]} 垫圈，外径{match[2]} mm'
            row={'文件':Path(path).name,'名称':label,'类别':kind,'数量':qty,'单件体积_cm3':round(volume*1e6,3),'按实体估算质量_g':round(volume*rho*1000,2) if kind!='沿用' else ''}
            rows.append(row)
            if kind=='打印':
                activate(d);d.ClearSelection2(True);d.ShowNamedView2('*等轴测',C.swIsometricView);d.ViewZoomtofit2()
                out=folder/(name+'.stl');status=d.SaveAs3(str(out),0,1)
                if status!=0 or not out.exists():raise RuntimeError(f'STL export failed {name}: {status}')
                check=orient_stl(out,name);check.update({'part':name,'native_volume_mm3':volume*1e9});checks.append(check)
                print('STL',name,check,flush=True)
    finally:
        for k,v in oldi.items():SW.SetUserPreferenceIntegerValue(k,v)
        for k,v in oldt.items():SW.SetUserPreferenceToggle(k,v)
    with (OUT/'打印与采购清单.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (OUT/'bom.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    (OUT/'stl_checks.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
    activate(a.d)

def pack(d):
    activate(d);d.ClearSelection2(True);d.Save3(1,0,0)
    ext=cast('IModelDocExtension',d.Extension);pg=cast('IPackAndGo',ext.GetPackAndGo())
    pg.FlattenToSingleFolder=True;pg.IncludeDrawings=False;pg.IncludeSimulationResults=False;pg.IncludeSuppressed=False
    target=OUT/'Car_Lift_Editable_PackAndGo.zip';pg.SetSaveToName(True,str(target))
    status=ext.SavePackAndGo(pg);print('PackAndGo',status,flush=True)
    with zipfile.ZipFile(target) as z:print('Pack files',len(z.namelist()));assert any(n.lower().endswith('car.sldasm') for n in z.namelist())

if __name__=='__main__':bom_and_stl(load_assembly())
