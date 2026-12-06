"""Read-only Gazebo contact and pose audit, synchronized with mission events."""
import argparse,collections,json,math,signal,threading,time
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from audit_rules import classify_contact

def angle(a):return math.atan2(math.sin(a),math.cos(a))

class Recorder:
    def __init__(self,out):
        self.out=out;out.mkdir(parents=True,exist_ok=True)
        self.lock=threading.RLock();self.active=False;self.complete=False;self.closed=False
        self.events=[];self.target='';self.cargo='';self.transport=False
        self.models={};self.previous=None;self.speed=0;self.last_sample=-1
        self.distance=0;self.rotation=0;self.phase_distance=collections.defaultdict(float)
        self.phase_rotation=collections.defaultdict(float);self.phase='idle'
        self.minimum={};self.wall_bounds=0;self.topics=collections.Counter()
        self.classes=collections.Counter();self.pairs={};self.examples=[]
        self.traj=(out/'trajectory.jsonl').open('w')
        self.commands=(out/'commands.jsonl').open('w')
        self.raw_contacts=(out/'contacts.jsonl').open('w')
        self.gz=Node()
        self.callbacks=[];self.subscriptions=[]
        for name in ('field','rack_A','rack_B','rack_C','rack_D'):
            callback=lambda msg,source=name:self.contacts(source,msg)
            self.callbacks.append(callback)
            topic='/world/game_field/model/'+name+'/link/body/sensor/audit_contacts/contact'
            assert self.gz.subscribe(Contacts,topic,callback)
            self.subscriptions.append(topic)
        topic='/world/game_field/dynamic_pose/info'
        assert self.gz.subscribe(Pose_V,topic,self.poses)
        self.subscriptions.append(topic)

        topic='/cmd_vel'
        assert self.gz.subscribe(Twist,topic,self.command)
        self.subscriptions.append(topic)

    def command(self,msg):
        with self.lock:
            if self.closed or not self.active or self.previous is None:return
            self.commands.write(json.dumps({'t':self.previous[0],
                'vx':msg.linear.x,'vy':msg.linear.y,'wz':msg.angular.z})+'\n')

    def update_events(self):
        path=self.out/'mission.log'
        if not path.exists():return
        events=[]
        for line in path.read_text(errors='replace').splitlines():
            if line.startswith('{"state":'):
                try:events.append(json.loads(line))
                except json.JSONDecodeError:pass
        with self.lock:
            for e in events[len(self.events):]:
                state=e['state']
                if state=='PRESTART_BEGIN':self.active=True;self.phase='prestart'
                if state=='SIMULATED_QR_DECODED' and e.get('value')=='START':self.active=True;self.phase='start_ready'
                if state=='NAVIGATE_TO_RACK':self.target=e['rack'];self.phase=self.target+'_approach'
                if state=='LIFTED':self.cargo=e['rack'];self.phase=self.target+'_loaded'
                if state=='TRANSPORT_BEGIN':self.transport=True
                if state=='NAVIGATE_TO_END':self.phase='end_scan'
                if state=='LOWERING':self.transport=False
                if state=='DROPPED':self.cargo='';self.phase=self.target+'_exit'
                if state in ('MISSION_COMPLETE','MISSION_STOPPED'):
                    self.complete=True;self.active=False
            self.events=events

    def poses(self,msg):
        t=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
        with self.lock:
            if self.closed:return
            for p in msg.pose:
                if p.name!='mycar' and not p.name.startswith('rack_'):continue
                q=p.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                floor=min(p.position.z+2*(q.x*q.z-q.w*q.y)*x+2*(q.y*q.z+q.w*q.x)*y
                          for x in [-.0825,.0825] for y in [-.1865,.1865])
                self.models[p.name]=[p.position.x,p.position.y,p.position.z,yaw,floor]
            if 'mycar' not in self.models:return
            p=self.models['mycar'];previous=self.previous
            if previous and t>previous[0]:
                distance=math.hypot(p[0]-previous[1],p[1]-previous[2])
                rotation=abs(angle(p[3]-previous[3]))
                self.speed=distance/(t-previous[0])
                if self.active:
                    self.distance+=distance;self.rotation+=rotation
                    self.phase_distance[self.phase]+=distance;self.phase_rotation[self.phase]+=rotation
            self.previous=(t,p[0],p[1],p[3])
            if self.active and self.cargo and self.transport and 'rack_'+self.cargo in self.models:
                c=self.models['rack_'+self.cargo]
                self.minimum[self.cargo]=min(self.minimum.get(self.cargo,float('inf')),c[4])
                corners=[(c[0]+math.cos(c[3])*x-math.sin(c[3])*y,
                          c[1]+math.sin(c[3])*x+math.cos(c[3])*y)
                         for x in [-.0825,.0825] for y in [-.1865,.1865]]
                if not all(0<=x<=3 and 0<=y<=2 for x,y in corners):self.wall_bounds+=1
            if self.active and t-self.last_sample>=.1:
                self.traj.write(json.dumps({'t':t,'robot':p,'cargo':self.cargo,'phase':self.phase,
                                            'racks':{k:v for k,v in self.models.items() if k.startswith('rack_')}})+'\n')
                self.last_sample=t

    def contacts(self,source,msg):
        with self.lock:
            if self.closed:return
            self.topics[source]+=1
            # Keep timestamped rack/obstacle contacts even before the log poll
            # notices a phase change. Wheel-floor support needs no raw record.
            for c in msg.contact:
                a,b=c.collision1.name,c.collision2.name
                if 'collision_floor' in (a+b) and 'rack_' not in (a+b):continue
                self.raw_contacts.write(json.dumps({'t':c.header.stamp.sec+c.header.stamp.nsec*1e-9,
                    'a':a,'b':b,'depth':max(c.depth,default=0)})+'\n')
            if len(self.examples)<5 and msg.contact:
                self.examples.append({'source':source,'a':msg.contact[0].collision1.name,'b':msg.contact[0].collision2.name})
            if not self.active:return
            for c in msg.contact:
                a,b=c.collision1.name,c.collision2.name
                category=classify_contact(a,b,self.cargo or self.target,self.transport)
                self.classes[category]+=1
                if category not in ('normal_floor','lift_support'):
                    key=' | '.join(sorted((a,b)))
                    t=c.header.stamp.sec+c.header.stamp.nsec*1e-9
                    record=self.pairs.setdefault(key,{'category':category,'first_t':t,'last_t':t,'samples':0,'max_depth':0})
                    record['last_t']=t;record['samples']+=1
                    record['max_depth']=max(record['max_depth'],max(c.depth,default=0))

    def save(self):
        with self.lock:
            result={'events':self.events,'contact_messages':dict(self.topics),'contact_classes':dict(self.classes),
                    'unexpected_contact_pairs':self.pairs,'contact_examples':self.examples,
                    'distance_m':self.distance,'rotation_rad':self.rotation,
                    'distance_by_phase_m':dict(self.phase_distance),'rotation_by_phase_rad':dict(self.phase_rotation),
                    'minimum_transport_clearance_m':self.minimum,'carried_wall_bounds_violations':self.wall_bounds,
                    'final_poses':dict(self.models),'complete':self.complete}
            temp=self.out/'audit.partial.json'
            temp.write_text(json.dumps(result,indent=2))
            temp.replace(self.out/'audit.json');self.traj.flush();self.raw_contacts.flush()

    def close(self):
        # Disconnect native Gazebo callbacks before Python tears down objects.
        # Closing the file while callbacks remain subscribed can race shutdown.
        with self.lock:self.closed=True
        for topic in self.subscriptions:self.gz.unsubscribe(topic)
        self.callbacks.clear()
        self.gz=None
        self.save()
        self.traj.close();self.commands.close();self.raw_contacts.close()

def main():
    parser=argparse.ArgumentParser();parser.add_argument('output',type=Path);args=parser.parse_args()
    r=Recorder(args.output);running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    (args.output/'recorder.ready').write_text('subscribed')
    last=0;completed_at=None
    while running:
        r.update_events()
        if r.complete and completed_at is None:completed_at=time.monotonic()
        if time.monotonic()-last>1:r.save();last=time.monotonic()
        if completed_at and time.monotonic()-completed_at>3:break
        time.sleep(.05)
    r.close()
    print('RECORDER_CLOSED_CLEANLY',flush=True)
if __name__=='__main__':
    main()
    # main explicitly unsubscribes, saves the audit, closes all streams and
    # flushes its completion message. Avoid gz.transport native worker teardown
    # during Python interpreter finalization (observed abort after clean close).
    # Exceptions before main returns retain the normal nonzero failure path.
    import os
    os._exit(0)
