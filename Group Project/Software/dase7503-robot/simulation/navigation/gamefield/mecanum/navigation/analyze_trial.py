"""Validate a fully recorded run without issuing robot commands."""
import argparse,json,math
from pathlib import Path
from audit_rules import classify_contact

def summarize(folder):
    d=json.loads((folder/'audit.json').read_text())
    events=d['events']
    start=next(e for e in events if e['state']=='SIMULATED_QR_DECODED' and e.get('value')=='START')
    prestart=next(e for e in events if e['state']=='PRESTART_BEGIN')
    # Reclassify raw physics contacts by simulator time, not wall-time log polling.
    raw_pairs={}
    raw_count=0
    with (folder/'contacts.jsonl').open() as raw:
        for line in raw:
            c=json.loads(line);t=c['t']
            if not prestart['simulation_seconds']<=t<=events[-1]['simulation_seconds']:continue
            raw_count+=1
            prior=[e for e in events if e['simulation_seconds']<=t]
            target=next((e['rack'] for e in reversed(prior) if e['state']=='NAVIGATE_TO_RACK'),'')
            lift=next((e for e in reversed(prior) if e['state'] in ('LIFTED','LOWERING')),None)
            moving=bool(lift and lift['state']=='LIFTED')
            category=classify_contact(c['a'],c['b'],target,moving)
            if category in ('normal_floor','lift_support'):continue
            key=' | '.join(sorted((c['a'],c['b'])))
            r=raw_pairs.setdefault(key,{'category':category,'first_t':t,'last_t':t,'samples':0,'max_depth':0})
            r['last_t']=t;r['samples']+=1;r['max_depth']=max(r['max_depth'],c['depth'])
    completed=events[-1]['state']=='MISSION_COMPLETE'
    elapsed={e['rack']:round(e['simulation_seconds']-start['simulation_seconds'],3)
             for e in events if e['state']=='DROPPED'}
    checks={}
    for name,p in d['final_poses'].items():
        if not name.startswith('rack_'):continue
        x,y,z,yaw,floor=p
        corners=[(x+math.cos(yaw)*dx-math.sin(yaw)*dy,y+math.sin(yaw)*dx+math.cos(yaw)*dy)
                 for dx in [-.0825,.0825] for dy in [-.1865,.1865]]
        checks[name]={'entire_rack_in_green':all(0<=a<=.8 and .3<=b<=1.7 for a,b in corners),
                      'on_floor':abs(z)<.005,'pose':p}
    received=all(d['contact_messages'].get(k,0)>100 for k in ('field','rack_A','rack_B','rack_C','rack_D'))
    # Include the retreat immediately after lifting, before TRANSPORT_BEGIN.
    # Evaluate by simulator timestamps so delayed log reads cannot hide contact.
    windows={e['rack']:[e['simulation_seconds'],None] for e in events if e['state']=='LIFTED'}
    for e in events:
        if e['state']=='LOWERING' and e['rack'] in windows:
            windows[e['rack']][1]=e['simulation_seconds']
    clearances={}
    for line in (folder/'trajectory.jsonl').read_text().splitlines():
        sample=json.loads(line)
        for rack,(begin,end) in windows.items():
            if end is not None and begin<=sample['t']<end:
                floor=sample['racks']['rack_'+rack][4]
                clearances[rack]=min(clearances.get(rack,float('inf')),floor)
    all_clear=set(clearances)==set('ABCD') and min(clearances.values())>.025
    all_delivered=completed and set(elapsed)==set('ABCD') and len(checks)==4 and all(
        c['entire_rack_in_green'] and c['on_floor'] for c in checks.values())
    collision_free=received and not d['unexpected_contact_pairs'] and not raw_pairs and d['carried_wall_bounds_violations']==0
    pickup_order=[e['rack'] for e in events if e['state']=='LIFTED']
    drop_order=[e['rack'] for e in events if e['state']=='DROPPED']
    ordered=pickup_order==drop_order==list('ABCD')
    result={'trial':folder.name,'implementation':prestart.get('implementation','synchronous_preview'),'passed':all_delivered and collision_free and all_clear and ordered,
            'required_rack_order':list('ABCD'),'pickup_order':pickup_order,'drop_order':drop_order,'rack_order_passed':ordered,
            'all_four_delivered':all_delivered,'contact_detection_received_all_models':received,
            'no_unexpected_contact_observed':collision_free,'transport_clearance_passed':all_clear,
            'elapsed_sim_s':round(events[-1]['simulation_seconds']-start['simulation_seconds'],3),
            'prestart_sim_s':round(start['simulation_seconds']-prestart['simulation_seconds'],3),
            'total_motion_sim_s':round(events[-1]['simulation_seconds']-prestart['simulation_seconds'],3),
            'elapsed_wall_s':round(events[-1]['wall_time']-start['wall_time'],3),
            'drops_elapsed_sim_s':elapsed,'path_m':round(d['distance_m']-d['distance_by_phase_m'].get('prestart',0),4),
            'total_path_m':round(d['distance_m'],4),
            'rotation_deg':round(math.degrees(d['rotation_rad']-d['rotation_by_phase_rad'].get('prestart',0)),2),
            'distance_by_phase_m':d['distance_by_phase_m'],
            'rotation_by_phase_deg':{k:round(math.degrees(v),2) for k,v in d['rotation_by_phase_rad'].items()},
            'minimum_transport_clearance_m':clearances,'unexpected_contact_pairs':d['unexpected_contact_pairs'],
            'raw_contacts_checked':raw_count,'timestamped_unexpected_contacts':raw_pairs,
            'final_racks':checks,'contact_messages':d['contact_messages'],
            'limits':'Current simulation collision geometry only. QR/alignment use simulated inputs; rack rides the driven platform via Gazebo contact. No hardware performance guarantee.'}
    (folder/'summary.json').write_text(json.dumps(result,indent=2))
    return result

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);args=parser.parse_args()
    result=summarize(args.folder);print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['passed'] else 1)
