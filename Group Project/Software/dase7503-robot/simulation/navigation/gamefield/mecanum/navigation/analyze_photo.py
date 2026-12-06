"""Audit both faces and START/END using timestamped evidence, not event claims alone."""
import json,math,sys
from pathlib import Path
from photo_policy import visible
from drive_policy import wheel_speeds,CAPS,WHEEL_LIMIT,YAW_LIMIT

def scan_precedes_docking(events):
    for rack in 'ABCD':
        scan=next((i for i,e in enumerate(events) if e['state']=='SIMULATED_QR_DECODED' and e.get('value')=='RACK'+rack+'_SIMULATION'),None)
        dock=next((i for i,e in enumerate(events) if e['state']=='DOCK_BEGIN' and e.get('rack')==rack),None)
        if scan is None or dock is None or scan>=dock:return False
        if events[scan]['simulation_seconds']>events[dock]['simulation_seconds']:return False
    return True

def audit(folder):
    raw=json.loads((folder/'audit.json').read_text());events=raw['events']
    summary=json.loads((folder/'summary.json').read_text())
    rows=[json.loads(s) for s in (folder/'trajectory.jsonl').read_text().splitlines()]
    cmds=[json.loads(s) for s in (folder/'commands.jsonl').read_text().splitlines()]
    decoded=[e for e in events if e['state']=='SIMULATED_QR_DECODED'];scans={}
    for e in decoded:
        begin=next(b for b in events if b['state']=='SCAN_BEGIN' and b['value']==e['value'])
        lo,hi=begin['simulation_seconds'],e['simulation_seconds']
        poses=[r for r in rows if lo<=r['t']<=hi];commands=[c for c in cmds if lo<=c['t']<=hi]
        displacement=max((math.dist(p['robot'][:2],poses[0]['robot'][:2]) for p in poses),default=float('inf'))
        turn=max((abs(math.atan2(math.sin(p['robot'][3]-poses[0]['robot'][3]),math.cos(p['robot'][3]-poses[0]['robot'][3]))) for p in poses),default=float('inf'))
        seen=bool(poses) and all(visible((p['robot'][0],p['robot'][1],p['robot'][3]),e['marker'],e['width'],e['normal_yaw'],e['height']) for p in poses)
        stopped=bool(commands) and max(math.hypot(c['vx'],c['vy'])+abs(c['wz']) for c in commands)<.005
        scans[e['value']]={'passed':len(poses)>=3 and hi-lo>=.49 and displacement<.003 and turn<.01 and seen and stopped,'samples':len(poses),'visible_3d':seen,'displacement_m':displacement,'rotation_rad':turn,'duration_sim_s':hi-lo}
    expected={'START','END'}|{'RACK'+r+'_SIMULATION' for r in 'ABCD'}
    start=next(e for e in decoded if e['value']=='START');end=next(e for e in decoded if e['value']=='END')
    delivered=[e for e in events if e['state']=='DELIVERED'];last=max(e['simulation_seconds'] for e in delivered)
    wheels=max((max(map(abs,wheel_speeds(c['vx'],c['vy'],c['wz']))) for c in cmds),default=float('inf'))
    peak_linear=max((math.hypot(c['vx'],c['vy']) for c in cmds),default=float('inf'))
    peak_yaw=max((abs(c['wz']) for c in cmds),default=float('inf'))
    modes=[e for e in events if e['state']=='DRIVE_MODE'];violations=0
    for c in cmds:
        mode=next((e['mode'] for e in reversed(modes) if e['simulation_seconds']<=c['t']),'dock')
        if min((abs(e['simulation_seconds']-c['t']) for e in modes),default=0)>.15 and math.hypot(c['vx'],c['vy'])>CAPS[mode]+.002:violations+=1
    choices=[e for e in events if e['state']=='APPROACH_CHOICE']
    choices_ok=len(choices)==4 and all(e['estimated_seconds'][e['selected']]<=min(v for v in e['estimated_seconds'].values() if v is not None)+1e-9 for e in choices)
    order=scan_precedes_docking(events)
    pre=next(e for e in events if e['state']=='PRESTART_BEGIN');pre_rows=[p for p in rows if pre['simulation_seconds']<=p['t']<=start['simulation_seconds']]
    drift=max(math.dist(p['robot'][:2],pre['initial_pose'][:2]) for p in pre_rows)
    initial_x,initial_y,initial_yaw=pre['initial_pose']
    target_yaw=math.atan2(pre['marker'][1]-initial_y,pre['marker'][0]-initial_x)
    max_turn=max(abs(math.remainder(p['robot'][3]-initial_yaw,2*math.pi)) for p in pre_rows)
    initial_ok=math.hypot(initial_x-2.7,initial_y-1.)<.012 and abs(math.remainder(initial_yaw-target_yaw,2*math.pi))<.025
    checks=dict(delivery_and_collision=summary['passed'],six_stationary_scans=set(scans)==expected and len(decoded)==6 and all(s['passed'] for s in scans.values()),end_after_delivery=end['simulation_seconds']>last,scan_before_dock=order,choice_matches_cost=choices_ok,wheel_limits=wheels<=WHEEL_LIMIT+1e-4,mode_limits=violations==0,start_center_and_forward=initial_ok and .035<drift<.075 and max_turn<.055)
    result={'passed':all(checks.values()),'checks':checks,'scans':scans,'chosen_faces':{e['rack']:e['selected'] for e in choices},'start_max_displacement_m':drift,'command_peak_wheel_rad_s':wheels,'mode_limit_violations':violations,'delivery_sim_s':last-start['simulation_seconds'],'start_to_end_sim_s':end['simulation_seconds']-start['simulation_seconds'],'under_180_sim_s':end['simulation_seconds']-start['simulation_seconds']<=180,'timing_note':'Simulation only; END stop-clock rule unconfirmed; 100s is not an acceptance condition.'}
    result['start_max_rotation_deg']=math.degrees(max_turn)
    checks['yaw_limits']=peak_yaw<=YAW_LIMIT+1e-4
    result['command_peak_linear_m_s']=peak_linear
    result['command_peak_yaw_rad_s']=peak_yaw
    result['within_110_including_prestart']=summary['total_motion_sim_s']<=110
    result['within_180_including_prestart']=summary['total_motion_sim_s']<=180
    result['timing_note']='Course task limit is 180 s; 110 s is a historical optimization target, reported separately. Simulation timing is not a hardware guarantee.'
    result['wheel_limit_rad_s']=WHEEL_LIMIT
    result['passed']=all(checks.values()) and result['within_180_including_prestart']
    (folder/'photo_summary.json').write_text(json.dumps(result,indent=2));return result
if __name__=='__main__':
    result=audit(Path(sys.argv[1]));print(json.dumps(result,indent=2));sys.exit(0 if result['passed'] else 1)
