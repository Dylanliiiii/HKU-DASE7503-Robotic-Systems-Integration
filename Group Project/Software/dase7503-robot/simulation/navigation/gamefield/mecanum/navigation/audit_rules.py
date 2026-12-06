"""Pure contact classification; the recorder supplies actual Gazebo contacts."""
def classify_contact(a,b,cargo,moving):
    names=(a,b)
    if any('field::' in n and any('collision_'+side in n for side in
               ('west','east','south','north')) for n in names):
        return 'wall'
    if any('collision_floor' in n for n in names):
        if cargo and moving and any('rack_'+cargo+'::' in n for n in names):
            return 'cargo_floor'
        return 'normal_floor'
    racks=[n for n in names if 'rack_' in n]
    robots=[n for n in names if 'mycar::' in n]
    if len(racks)==2:
        return 'rack_rack'
    if racks and robots:
        own=cargo and 'rack_'+cargo+'::' in racks[0]
        top=any(k in racks[0] for k in ('collision_deck','collision_top_rail'))
        platform='lift_platform' in robots[0]
        if own and top and platform:
            return 'lift_support'
        return 'robot_rack'
    return 'unclassified'
