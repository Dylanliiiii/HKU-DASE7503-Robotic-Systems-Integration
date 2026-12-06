from sw_assemble import *

def move_circles(p,sketch_name,transform):
    feat=cast('IFeature',cast('IPartDoc',p.d).FeatureByName(sketch_name));p.d.ClearSelection2(True);feat.Select2(False,0);p.d.EditSketch()
    sk=cast('ISketch',p.sm.ActiveSketch)
    for seg0 in sk.GetSketchSegments():
        seg=cast('ISketchSegment',seg0)
        if seg.GetType()!=1:continue
        arc=cast('ISketchArc',seg);pt=cast('ISketchPoint',arc.GetCenterPoint2())
        x,y=pt.X*1000,pt.Y*1000;new=transform(x,y)
        if new and new!=(x,y):
            assert pt.SetCoords(new[0]/1000,new[1]/1000,0)
    p.sm.InsertSketch(True);p.d.ClearSelection2(True);p.d.EditRebuild3()

def adjust_mounts():
    p=Part.existing('L10_MG996R_Mount')
    # Trim tall ribs below the servo ears to make space for nuts and washers.
    p.sketch('Servo_ear_nut_clearance')
    p.rect(-100.1,12,-97.4,30.1);p.rect(-43.1,12,-40.4,30.1);p.cut('Shorten_ribs_for_M3_hardware',32,4)
    p.sketch('Rear_rack_guide_clearance');p.rect(-89.5,-.1,-70.5,7.5);p.cut('Rack_guide_relief',4.3)
    p.top_holes('Standoff_M4_head_access',[(-82,24.8,5)],4)
    move_circles(p,'Foot_mount_M3',lambda x,y:(-94,y) if abs(x+95)<.01 else None)
    p.save((.85,.87,.9))
    p=Part.existing('L07_Bottom_Slide_Rail')
    p.sketch('Crosshead_ear_travel_clearance');p.rect(10.5,-.1,57.5,4.1);p.cut('Foot_relief_for_sliding_ear',5.5)
    p.sketch('Metal_bush_slide_slot_5p4');p.capsule(14,53,14,2.7);p.cut('Bush_clearance_slot',4,6)
    move_circles(p,'Rail_mount_M3',lambda x,y:(x,-2.7))
    p.save((.22,.7,.42))
    p=Part.existing('L05_Rack_HoldDown_Guide')
    move_circles(p,'Deck_M3_mount',lambda x,y:(15.5,y));p.save((.22,.7,.42))
    p=Part.existing('L02_Deck_200x110x4')
    def deck_holes(x,y):
        if abs(x+95)<.01:return(-94,y)
        if x in (7,61) and abs(abs(y)-46)<.01:return(x,math.copysign(45.7,y))
        if x in (-80,-5) and abs(abs(y)-15)<.01:return(x,math.copysign(15.5,y))
    move_circles(p,'Mounting_holes',deck_holes);p.save((.35,.65,.9))
    p=Part.existing('L09_Lift_Platform')
    for z,label in ((5.75,'Left'),(98.25,'Right')):
        p.sketch(label+'_metal_bush_slot');p.capsule(14,53,0,2.7);p.cut(label+'_bush_clearance',4,z)
    p.save((.9,.66,.25))
    a=load_assembly();a.d.ForceRebuild3(False);a.save()

if __name__=='__main__':adjust_mounts()
