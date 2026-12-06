"""The handed-off v2 wire contract, expressed independently of ROS and serial I/O."""
from dataclasses import dataclass
import math

IDENTITY='DASE7503-PI-KEYS-2 READY'
AXIS_LIMIT=0.120
YAW_LIMIT=0.700
YAW_LIMITS={2:0.700,4:0.700,5:1.600}
WHEEL_LIMIT_MM_S=125.0
TURN_ARM_M=0.165


def wheels_mm_s(command):
    x,y,w=command
    t=TURN_ARM_M*w
    return (x-y-t,x+y-t,x+y+t,x-y+t)  # M1, M2, M3, M4; verified physical ports: FL, RL, FR, RR


def identity_for(version):
    if version not in (2,4,5):raise ValueError("supported firmware versions: 2, 4, 5")
    return f"DASE7503-PI-KEYS-{version} READY"


def encode_velocity(vx,vy,wz,firmware_version=2):
    identity_for(firmware_version)
    axis_limit={4: .250, 5: .700}.get(firmware_version, AXIS_LIMIT)
    yaw_limit=YAW_LIMITS[firmware_version]
    wheel_limit={4:366.,5:1000.}.get(firmware_version, WHEEL_LIMIT_MM_S)
    if not all(math.isfinite(v) for v in (vx,vy,wz)):
        raise ValueError('nonfinite_velocity')
    if abs(vx)>axis_limit or abs(vy)>axis_limit or abs(wz)>yaw_limit:
        raise ValueError('outside_firmware_input_range')
    if firmware_version in (4,5) and math.hypot(vx,vy)>axis_limit+1e-12:
        raise ValueError('outside_firmware_vector_range')
    requested=(vx*1000.,vy*1000.,wz*1000.)
    peak=max(map(abs,wheels_mm_s(requested)))
    scale=min(1.,wheel_limit/max(peak,1e-12))
    # Truncate each magnitude so integer quantization cannot exceed the wheel envelope.
    wire=tuple(int(v*scale) for v in requested)
    return wire,scale


@dataclass(frozen=True)
class BoardState:
    battery_mv:int
    active:bool
    fault:bool
    command:tuple
    target_mm_s:tuple
    speed_mm_s:tuple
    s1_gpio_level:int
    encoder_counts:tuple | None = None
    boot_id:int | None = None
    drive_fault:bool | None = None

    @property
    def idle(self):
        return (not self.active and not any(self.command) and
                not any(self.target_mm_s) and max(map(abs,self.speed_mm_s))<=10.)


def parse_state(line,firmware_version=2):
    identity_for(firmware_version)
    words=line.split()
    if not words or words[0]!='STATE':raise ValueError('not_state')
    pairs=[part.split('=',1) for part in words[1:]]
    if any(len(p)!=2 for p in pairs):raise ValueError('malformed_state')
    fields=dict(pairs)
    required={'mv','active','fault','cmd','t','speed','s1'}
    expected = required | {'enc','boot'} if firmware_version==5 and 'enc' in fields else required
    if firmware_version==5 and 'enc' in fields and 'drive_fault' in fields:expected |= {'drive_fault'}
    if set(fields)!=expected or len(pairs)!=len(expected):raise ValueError('state_fields_mismatch')
    def vector(name,size,kind):
        values=tuple(kind(v) for v in fields[name].split(','))
        if len(values)!=size or not all(math.isfinite(v) for v in values):
            raise ValueError('invalid_state_vector_'+name)
        return values
    mv=int(fields['mv']);active=int(fields['active']);fault=int(fields['fault']);s1=int(fields['s1'])
    if not 0<=mv<=20000 or any(v not in (0,1) for v in (active,fault,s1)):
        raise ValueError('invalid_state_flags')
    command=vector('cmd',3,int)
    limit={4: 250, 5: 700}.get(firmware_version, 120)
    yaw_limit={4: 700, 5: 1600}.get(firmware_version, 700)
    if (abs(command[0])>limit or abs(command[1])>limit or abs(command[2])>yaw_limit
            or (firmware_version in (4,5) and math.hypot(*command[:2])>limit+1e-9)):
        raise ValueError('unexpected_v2_command_feedback')
    counts = vector('enc',4,int) if 'enc' in fields else None
    boot = int(fields['boot']) if counts is not None else None
    drive = int(fields['drive_fault']) if 'drive_fault' in fields else None
    if drive is not None and (drive not in (0,1) or drive > fault):raise ValueError('invalid_drive_fault')
    if counts is not None and (not 0<=boot<=0xffffffff or any(not -(1<<63)<=n<(1<<63) for n in counts)):
        raise ValueError('invalid_encoder_state')
    return BoardState(mv,bool(active),bool(fault),command,vector('t',4,float),vector('speed',4,float),s1,counts,boot,None if drive is None else bool(drive))
