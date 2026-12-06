from sw_assemble import *

def hexagon(p,across_flats):
    r=across_flats/math.sqrt(3)
    p.poly([(r*math.cos(i*math.pi/3),r*math.sin(i*math.pi/3)) for i in range(6)])

def screw(dia,length):
    name=f'H_M{dia}x{length}_Socket_Screw'
    if (PARTS/(name+'.SLDPRT')).exists():return
    p=Part(name);head_d={2:3.8,3:5.5,4:7}[dia];head_h=dia
    p.sketch('Socket_cap_head');p.circle(0,0,head_d/2);p.extrude('Head_height',head_h)
    p.sketch('Nominal_shank');p.circle(0,0,dia/2);p.extrude('Underhead_length',length,head_h)
    p.sketch('Hex_socket');hexagon(p,{2:1.5,3:2.5,4:3}[dia]);p.cut('Socket_recess',dia/2)
    p.props({'类型':'采购件，简化无螺纹外形','规格':f'M{dia}×{length} 内六角圆柱头','材料':'钢'})
    p.save((.55,.56,.58))

def nut(dia,nyloc=True):
    kind='Nyloc' if nyloc else 'Hex';name=f'H_M{dia}_{kind}_Nut'
    if (PARTS/(name+'.SLDPRT')).exists():return
    p=Part(name);af={2:4,3:5.5,4:7}[dia];height={2:1.6,3:4 if nyloc else 2.4,4:3.2}[dia]
    p.sketch('Hex_nut_envelope');hexagon(p,af);p.circle(0,0,dia/2+.05);p.extrude('Nut_height',height)
    p.props({'类型':'采购件，螺母外廓检查模型','规格':f'M{dia} '+kind,'对边_mm':af,'高度_mm':height})
    p.save((.55,.56,.58))

def washer(dia,od,thick):
    name=f'H_M{dia}_Washer_OD{str(od).replace(".","p")}'
    if (PARTS/(name+'.SLDPRT')).exists():return
    p=Part(name);p.sketch('Washer_section');p.circle(0,0,od/2);p.circle(0,0,dia/2+.1);p.extrude('Washer_thickness',thick)
    p.props({'类型':'采购件','规格':f'M{dia} 垫圈 OD{od} 厚{thick} mm'});p.save((.65,.66,.68))

def tube(name,od,inside,length,material='黄铜或钢'):
    if (PARTS/(name+'.SLDPRT')).exists():return
    p=Part(name);p.sketch('Round_section');p.circle(0,0,od/2)
    if inside:p.circle(0,0,inside/2)
    p.extrude('Length',length);p.props({'类型':'采购件' if material!='PLA' else '打印件','规格':f'OD{od} ID{inside} L{length} mm','材料':material});p.save((.65,.64,.55))

def build_hardware():
    for d,L in [(3,16),(3,20),(3,25),(3,30),(4,65),(2,8),(2,10)]:screw(d,L)
    for d,n in [(3,True),(4,False),(2,False)]:nut(d,n)
    for d,od,t in [(3,6,.5),(3,7,.5),(4,9,.8),(2,5,.3)]:washer(d,od,t)
    tube('H_Slide_Bush_OD5_ID3p2_L5',5,3.2,5)
    tube('H_Steel_Cross_Rod_D4_L96',4,0,96,'钢')
    tube('L12_Upper_Slider_Spacer_L6',6,3.3,6,'PLA')

def orient(axis):
    if axis==(0,0,1):return I
    if axis==(0,0,-1):return RY180
    if axis==(0,1,0):return [1,0,0,0,0,-1,0,1,0]
    if axis==(0,-1,0):return [1,0,0,0,0,1,0,-1,0]
    raise ValueError(axis)
def offset(p,axis,v):return tuple(p[i]+axis[i]*v for i in range(3))

def install(a,key,name,pos,axis=(0,0,1),owner=None):
    if key not in a.comp:a.add(key,name,pos,orient(axis),fixed=owner is None)
    names=json.loads((OUT/'assembly_keys.json').read_text(encoding='utf-8'))
    if key not in names:
        names[key]=a.comp[key].Name2
        (OUT/'assembly_keys.json').write_text(json.dumps(names,indent=2),encoding='utf-8')
    if owner and a.a.FeatureByName(key+'_attached') is None:
        a.mate(key+'_attached',C.swMateLOCK,a.comp[key],a.comp[owner])

def bolt(a,key,d,L,seat,axis,nut_seat,owner=None,nyloc=True,washer_od=None):
    od=washer_od or {2:5,3:7,4:9}[d];wt={2:.3,3:.5,4:.8}[d]
    install(a,key+'_screw',f'H_M{d}x{L}_Socket_Screw',offset(seat,axis,-d),axis,owner)
    install(a,key+'_head_washer',f'H_M{d}_Washer_OD{od}',seat,axis,owner)
    # seat is under head; head washer extends along shaft axis.
    install(a,key+'_nut_washer',f'H_M{d}_Washer_OD{od}',offset(nut_seat,axis,-wt),axis,owner)
    install(a,key+'_nut',f'H_M{d}_{"Nyloc" if nyloc else "Hex"}_Nut',nut_seat,axis,owner)

def install_hardware(a):
    # Fixing screws point down through both the new deck and the printed feet.
    mounts=[]
    for x in (-35,-25):
        for z in (-23,23):mounts.append((x,z,4))
    for x in (-80,-5):
        for z in (-15.5,15.5):mounts.append((x,z,3))
    for x in (7,61):
        for z in (-45.7,45.7):mounts.append((x,z,4))
    for x in (-94,-47):
        for z in (24,46):mounts.append((x,z,4))
    for i,(x,z,h) in enumerate(mounts):bolt(a,f'foot_{i+1}',3,16,(x,h+.5,z),(0,-1,0),(x,-4.5,z),washer_od=6)
    for i,(x,y) in enumerate((x,y) for x in (-94.2,-45.7) for y in (18,28)):
        bolt(a,f'servo_ear_{i+1}',3,16,(x,y,14.7),(0,0,1),(x,y,24.7),washer_od=6)
    # Each moving bolt is rigidly grouped with the local rotating member.
    q=17;s=math.sqrt(82**2-q*q);xp=s-30
    for side,sign in [('R',1),('L',-1)]:
        axis=(0,0,-sign)
        def joint(k,x,y,head,nut,L,owner):bolt(a,k,3,L,(x,y,sign*head),axis,(x,y,sign*nut),owner)
        joint(side+'_base_A',-30,14,37.75,26.25,20,side+'1a')
        joint(side+'_base_B',xp,14,53.75,37.25,25,'crosshead')
        install(a,side+'_base_slide_bush','H_Slide_Bush_OD5_ID3p2_L5',(xp,14,sign*48.25),(0,0,sign),'crosshead')
        for stage,y in [(1,14+q/2),(2,14+1.5*q)]:joint(side+f'_center_{stage}',-30+s/2,y,44.25,30.75,20,side+str(stage)+'a')
        joint(side+'_middle_A',-30,14+q,44.25,30.75,20,side+'2a')
        joint(side+'_middle_B',xp,14+q,44.25,30.75,20,side+'1a')
        joint(side+'_top_A',-30,14+2*q,48.75,37.25,20,side+'2b')
        joint(side+'_top_B',xp,14+2*q,49.25,30.75,25,side+'2a')
        install(a,side+'_top_spacer','L12_Upper_Slider_Spacer_L6',(xp,14+2*q,sign*37.75),(0,0,sign),side+'2a')
        install(a,side+'_top_slide_bush','H_Slide_Bush_OD5_ID3p2_L5',(xp,14+2*q,sign*43.75),(0,0,sign),side+'2a')
        # Separating washers between link layers and mounting ears.
        for k,x,y,z,owner in [
          ('base_A_gap',-30,14,30.75,side+'1a'),('base_B_gap',xp,14,43.75,'crosshead'),
          ('center_1_gap',-30+s/2,14+q/2,37.25,side+'1a'),('center_2_gap',-30+s/2,14+1.5*q,37.25,side+'2a'),
          ('middle_A_gap',-30,14+q,37.25,side+'2a'),('middle_B_gap',xp,14+q,37.25,side+'1a'),
          ('top_A_gap',-30,14+2*q,43.75,side+'2b'),('top_B_gap',xp,14+2*q,37.25,side+'2a')]:
            install(a,side+'_'+k,'H_M3_Washer_OD7',(x,y,sign*z),(0,0,sign),owner)
    # A detachable transverse M3 pin connects the rack lug to the crosshead.
    bolt(a,'rack_cross_pin',3,30,(xp-3,8,11),(0,0,-1),(xp-3,8,-11),'crosshead')
    install(a,'crossbar_steel_rod','H_Steel_Cross_Rod_D4_L96',(xp+3.5,3.5,-48),(0,0,1),'crosshead')
    for sign in (-1,1):install(a,'rack_lug_gap_'+str(sign),'H_M3_Washer_OD7',(xp-3,8,sign*6),(0,0,sign),'crosshead')
    # Four full-length standoff bolts. Existing chassis geometry is untouched.
    for i,(x,z) in enumerate((x,z) for x in (-82,82) for z in (-40,40)):
        bolt(a,f'standoff_{i+1}',4,65,(x,.8,z),(0,-1,0),(x,-58.8,z),nyloc=False)
    angle=math.radians(7.5)
    for i in range(4):
        t=angle+i*math.pi/2;x=-60+7*math.cos(t);y=23+7*math.sin(t)
        install(a,f'horn_M2_{i+1}','H_M2x12_Socket_Screw',(x,y,-7.3),(0,0,1),'pinion')
        install(a,f'horn_washer_{i+1}','H_M2_Washer_OD5',(x,y,-5.3),(0,0,1),'pinion')
    install(a,'servo_original_retaining_screw','H_M3x8_Socket_Screw',(-60,23,0),(0,0,1),'pinion')
    a.save()
    keys={k:c.Name2 for k,c in a.comp.items()}
    (OUT/'assembly_keys.json').write_text(json.dumps(keys,indent=2),encoding='utf-8')

if __name__=='__main__':
    if sys.argv[1]=='build':build_hardware()
    elif sys.argv[1]=='install':install_hardware(load_assembly())
