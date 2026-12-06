"""Check recorded motion, scan order and timing."""
import argparse,json,math
from pathlib import Path
from scan_policy import marker_visible

def angle(x):return math.atan2(math.sin(x),math.cos(x))

def analyze(folder):
    audit=json.loads((folder/'audit.json').read_text());s=json.loads((folder/'summary.json').read_text())
    events=audit['events'];poses=[json.loads(x) for x in (folder/'trajectory.jsonl').read_text().splitlines()]
    commands=[json.loads(x) for x in (folder/'commands.jsonl').read_text().splitlines()]
    modes=[e for e in events if e['state']=='DRIVE_MODE'];peaks=dict(empty=0.,loaded=0.,dock=0.)
    wheels=0.;violations=[]
    for c in commands:
        mode=next((e['mode'] for e in reversed(modes) if e['simulation_seconds']<=c['t']),'dock')
        speed=math.hypot(c['vx'],c['vy']);peaks[mode]=max(peaks[mode],speed)
        wheels=max(wheels,max(abs(c['vx']+a*c['vy']+b*.1615*c['wz'])/.0325 for a in [-1,1] for b in [-1,1]))
        transition=min((abs(e['simulation_seconds']-c['t']) for e in modes),default=100)
        if transition>.15 and speed>{'empty':.30,'loaded':.28,'dock':.20}[mode]+.002:violations.append(c)
    def event(state,rack):return next(e for e in events if e['state']==state and e.get('rack')==rack)
    scans={};reverse={};forward={};direct={}
    adaptive=s.get('implementation')=='front_qr_adaptive_v2'
    for e in (e for e in events if e['state']=='SIMULATED_QR_DECODED'):
        b=next(b for b in events if b['state']=='SCAN_BEGIN' and b['value']==e['value'])
        rows=[p for p in poses if b['simulation_seconds']<=p['t']<=e['simulation_seconds']]
        assert len(rows)>=3,'Insufficient stationary scan evidence'
        displacement=max(math.hypot(p['robot'][0]-rows[0]['robot'][0],p['robot'][1]-rows[0]['robot'][1]) for p in rows)
        turn=sum(abs(angle(y['robot'][3]-x['robot'][3])) for x,y in zip(rows,rows[1:]))
        cmd=[c for c in commands if b['simulation_seconds']<=c['t']<=e['simulation_seconds']]
        scans[e['value']]={'duration_sim_s':e['simulation_seconds']-b['simulation_seconds'],
            'rotation_rad':turn,'max_cmd_translation':max((math.hypot(c['vx'],c['vy']) for c in cmd),default=0.),
            'max_cmd_rotation':max((abs(c['wz']) for c in cmd),default=0.),
            'max_displacement_m':displacement,'front_face_visible':all(marker_visible((p['robot'][0],p['robot'][1],p['robot'][3]),e['marker'],e['width']) for p in rows)}
    for rack in 'ABCD':
        begin=event('DOCK_BEGIN',rack)['simulation_seconds'];end=event('DOCK_END',rack)['simulation_seconds']
        rows=[p for p in poses if begin<=p['t']<=end]
        qr=next(e for e in events if e.get('value')=='RACK'+rack+'_SIMULATION' and e['state']=='SIMULATED_QR_DECODED')
        forward[rack]={'x_change_m':rows[-1]['robot'][0]-rows[0]['robot'][0],'scan_before_dock':qr['simulation_seconds']<=begin}
        start=event('TRANSPORT_BEGIN',rack)['simulation_seconds'];finish=event('LOWERING',rack)['simulation_seconds']
        goals=[e['world_goal'] for e in events if e['state']=='ARRIVED' and start<=e['simulation_seconds']<=finish]
        lifted=event('LIFTED',rack)['simulation_seconds']
        rows=[p for p in poses if lifted<=p['t']<=finish]
        early=[p for p in poses if lifted<=p['t']<=start+.1]
        early_distance=sum(math.hypot(b['robot'][0]-a['robot'][0],b['robot'][1]-a['robot'][1]) for a,b in zip(early,early[1:]))
        direct[rack]={'nav_goal_count':len(goals),'goals':goals,'lift_to_transport_delay':start-lifted,
            'movement_before_transport_m':early_distance,'largest_eastward_excursion_m':max(p['robot'][0] for p in rows)-rows[0]['robot'][0]}
        if rack in 'AC':
            choice=next((e for e in events if e['state']=='APPROACH_CHOICE' and e['rack']==rack),None)
            if choice and choice['selected']=='direct':
                costs=choice['estimated_seconds']
                reverse[rack]={'strategy':'direct','candidate_estimated_s':costs,
                    'no_reverse_transit':not any(e['state'] in ('SCAN_TRANSIT_BEGIN','SCAN_TRANSIT_END') and e.get('rack')==rack for e in events),
                    'choice_matches_estimate':costs['direct'] is not None and (costs['reverse'] is None or costs['direct']<=costs['reverse']+.25),
                    'approach_rotation_deg':s['rotation_by_phase_deg'][rack+'_approach']}
                continue
            b=event('SCAN_TRANSIT_BEGIN',rack)['simulation_seconds'];f=event('SCAN_TRANSIT_END',rack)['simulation_seconds']
            rows=[p for p in poses if b<=p['t']<=f];cmd=[c for c in commands if b<=c['t']<=f]
            reverse[rack]={'strategy':'reverse','min_body_vx':min(c['vx'] for c in cmd),'x_increase_m':rows[-1]['robot'][0]-rows[0]['robot'][0],
                'choice_matches_estimate':(choice is None and not adaptive) or (choice is not None and choice['selected']=='reverse' and choice['estimated_seconds']['reverse'] is not None and (choice['estimated_seconds']['direct'] is None or choice['estimated_seconds']['direct']>choice['estimated_seconds']['reverse']+.25)),
                'rotation_deg':math.degrees(sum(abs(angle(y['robot'][3]-x['robot'][3])) for x,y in zip(rows,rows[1:]))),
                'scan_after_crossing':qr['simulation_seconds']>=f,'approach_rotation_deg':s['rotation_by_phase_deg'][rack+'_approach']}
    scan_ok=len(scans)==5 and all(v['duration_sim_s']>=.5 and v['max_displacement_m']<.01 and v['rotation_rad']<.02 and v['max_cmd_translation']<.01 and v['max_cmd_rotation']<.02 and v['front_face_visible'] for v in scans.values())
    reverse_ok=all((v['no_reverse_transit'] and v['choice_matches_estimate'] and v['approach_rotation_deg']<30) if v['strategy']=='direct' else (v['choice_matches_estimate'] and v['min_body_vx']<-.05 and v['x_increase_m']>.55 and v['rotation_deg']<10 and v['scan_after_crossing'] and v['approach_rotation_deg']<30) for v in reverse.values())
    forward_ok=all(v['x_change_m']<-.20 and v['scan_before_dock'] for v in forward.values())
    direct_ok=all(v['nav_goal_count']==1 and v['lift_to_transport_delay']<.2 and v['movement_before_transport_m']<.02 and v['largest_eastward_excursion_m']<.08 for v in direct.values())
    safety=s['passed'] and scan_ok and reverse_ok and forward_ok and direct_ok and not violations and wheels<=9.50001
    result={'passed':safety and s['elapsed_sim_s']<=100,'motion_scan_audit_passed':safety,
        'within_100_sim_s':s['elapsed_sim_s']<=100,'elapsed_sim_s':s['elapsed_sim_s'],
        'scans_passed':scan_ok,'scans':scans,'approach_strategy_passed':reverse_ok,'approach_strategy':reverse,
        'forward_docking_passed':forward_ok,'forward_docking':forward,'direct_transport_passed':direct_ok,'direct_transport':direct,
        'command_peak_m_s_by_mode':peaks,'command_peak_wheel_rad_s':wheels,'steady_mode_limit_violations':len(violations),
        'observed_command_messages':len(commands),'overall_audit_passed':s['passed']}
    (folder/'speed_summary.json').write_text(json.dumps(result,indent=2));return result

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);args=parser.parse_args()
    result=analyze(args.folder);print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)
