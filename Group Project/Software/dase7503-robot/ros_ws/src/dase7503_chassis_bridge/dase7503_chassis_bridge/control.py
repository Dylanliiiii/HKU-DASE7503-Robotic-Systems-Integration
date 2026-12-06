"""Deterministic connection, freshness and fault policy; time is monotonic seconds."""
from .lift import LiftController
from .protocol import IDENTITY,identity_for,encode_velocity,parse_state


class Controller:
    def __init__(self,command_timeout=.22,feedback_timeout=.6,start_enabled=False,firmware_version=2,status_period=.5,operator_control=False):
        if not .05<=command_timeout<=.22:raise ValueError('command_timeout must be 0.05..0.22 s')
        if not .25<=feedback_timeout<=1.:raise ValueError('feedback_timeout must be 0.25..1.0 s')
        self.operator_control=bool(operator_control)
        self.identity=identity_for(firmware_version);self.firmware_version=firmware_version
        if not .02<=status_period<=.5:raise ValueError("status_period must be .02..0.5")
        if firmware_version==5 and status_period<.1:
            raise ValueError('v5 status_period must be >= 0.1 s for the expanded UART feedback')
        self.lift=LiftController(feedback_timeout, operator_control=self.operator_control) if firmware_version==5 else None
        self.status_period=status_period
        self.command_timeout=command_timeout;self.feedback_timeout=feedback_timeout
        self.start_enabled=bool(start_enabled)
        self.phase='DISCONNECTED';self.enabled=False;self.identified=False
        self.latched_fault='';self.reason='disconnected';self.state=None;self.state_time=None
        self.target=None;self.target_time=None;self.outbox=[];self.last_control=None
        self.last_id=-100.;self.last_status=-100.;self.connected_at=0.
        self.rejected_commands=0;self.last_scale=1.;self.fault_events=0

    def begin(self,now):
        if self.lift:self.lift.begin()
        self.phase='IDENTIFYING';self.identified=False;self.enabled=False
        self.state=None;self.state_time=None;self.target=None;self.target_time=None
        self.outbox=[];self.last_control=None;self.connected_at=now
        self.last_id=self.last_status=-100.;self.reason='waiting_identity'

    def queue_stop(self,force=False):
        self.target=None;self.target_time=None
        self.outbox=[line for line in self.outbox if not line.startswith('V ')]
        if self.lift and self.lift.busy:self.lift.abort('stopped')
        if self.identified and (force or self.last_control!='STOP'):
            self.outbox.append('STOP');self.last_control='STOP'

    def fault(self,reason):
        if self.lift:self.lift.abort(reason)
        if not self.latched_fault:self.latched_fault=reason;self.fault_events+=1
        self.enabled=False;self.start_enabled=False;self.reason=self.latched_fault
        self.queue_stop(force=True)

    def disconnected(self,reason):
        self.fault(reason)
        if self.lift:self.lift.disconnected(reason)
        self.phase='DISCONNECTED';self.identified=False;self.state=None;self.state_time=None
        self.outbox=[];self.last_control=None

    def receive(self,line,now):
        if line==self.identity:
            if self.phase=='IDENTIFYING':
                self.identified=True;self.phase='WAIT_STATE'
                self.outbox.append('STATUS');self.last_status=now
            return None
        if line.startswith('DASE7503-PI-KEYS-') and not self.identified:
            self.fault('firmware_identity_mismatch');self.phase='REJECTED'
            return None
        if not self.identified:return None
        if self.lift and line.startswith('LIFT '):
            reason=self.lift.receive(line,now)
            if reason:self.fault(reason)
            return None
        if line.startswith('FAULT '):
            self.fault(line);return None
        if not line.startswith('STATE '):return None  # PLAN/boot chatter is not a heartbeat
        try:state=parse_state(line,self.firmware_version)
        except (ValueError,OverflowError):
            self.fault('malformed_state');return None
        self.state=state;self.state_time=now
        resetting_lift = self.lift and self.lift.pending and self.lift.pending['operation']=='RESET'
        if state.fault and not resetting_lift:self.fault('board_fault')
        # Battery voltage remains in feedback for display/logging only.
        if self.phase=='WAIT_STATE':
            # Observe fault state before STOP clears the board's fault bit.
            self.queue_stop(force=True);self.outbox.append('STATUS')
            self.phase='WAIT_IDLE';self.reason='confirming_idle'
        elif self.phase=='WAIT_IDLE' and (self.operator_control or state.idle):
            self.phase='READY';self.reason=self.latched_fault or 'ready_disabled'
            requested=self.start_enabled;self.start_enabled=False
            if requested and not self.latched_fault:self.set_enabled(True,now)
        # disable queues STOP, but already sampled UART feedback can still say
        # active before that command is applied. Keep the observation for settle
        # and lift sequencing; it is not a new board fault. Disabled command()
        # still cannot enqueue velocity, and explicit board faults still latch.
        return state

    def fresh_state(self,now):
        return self.state_time is not None and 0<=now-self.state_time<=self.feedback_timeout

    def state_available(self,now):
        return self.state is not None and (self.operator_control or self.fresh_state(now))

    def set_enabled(self,enable,now):
        if not enable:
            self.enabled=False;self.start_enabled=False;self.queue_stop(force=True)
            self.reason=self.latched_fault or 'disabled';return True,'disabled'
        if self.phase!='READY' or not self.state_available(now):return False,'fresh_ready_state_required'
        if self.latched_fault or self.state.fault:return False,'reset_latched_fault_first'
        if not self.operator_control and not self.state.idle:return False,'idle_feedback_required'
        if self.lift and (self.lift.busy or not self.lift.state_available(now)):
            return False,'fresh_idle_lift_required'
        self.enabled=True;self.target=None;self.target_time=None;self.reason='waiting_fresh_command'
        return True,'enabled; a new velocity message is required'

    def reset_fault(self,now):
        if self.enabled:return False,'disable_before_reset'
        if self.phase!='READY' or not self.state_available(now):return False,'fresh_ready_state_required'
        if (not self.operator_control and not self.state.idle) or self.state.fault:return False,'idle_and_cleared_board_fault_required'
        self.latched_fault='';self.queue_stop(force=True);self.reason='fault_reset_disabled'
        return True,'fault reset; motion remains disabled'

    def request_lift(self,operation,now):
        if not self.lift:return False,{'reason':'v5_firmware_required'}
        if self.phase!='READY' or not self.state_available(now):
            return False,{'reason':'fresh_ready_chassis_required'}
        if operation != 'RESET' and (self.latched_fault or self.state.fault):
            return False,{'reason':'reset_latched_fault_first'}
        if not self.operator_control and not self.state.idle:return False,{'reason':'stop_chassis_before_lift'}
        if self.lift.busy:return False,{'reason':'lift_busy'}
        # Clear queued velocity and place STOP before the lift command on the
        # same UART. Do not wait for a later idle telemetry frame here; the
        # paired firmware owns execution/refusal of the requested operation.
        self.enabled=False;self.start_enabled=False
        if operation == 'RESET':
            # Leave the shared chassis fault latched for its explicit reset service.
            self.target=None;self.target_time=None
            self.outbox=[line for line in self.outbox if not line.startswith('V ')]
        else:self.queue_stop(force=True)
        accepted,details=self.lift.request(operation,now)
        self.reason='lift_request' if accepted else details['reason']
        return accepted,details

    def stop_lift(self):
        if not self.lift:return False
        self.enabled=False;self.start_enabled=False
        self.lift.abort('cancelled', stop_output=True);self.queue_stop(force=True)
        return True

    def reject(self,reason):
        self.rejected_commands+=1;self.queue_stop(force=True);self.reason=reason

    def command(self,vx,vy,wz,now):
        try:wire,scale=encode_velocity(vx,vy,wz,self.firmware_version)
        except ValueError as error:self.reject(str(error));return False
        if self.phase!='READY' or not self.enabled or self.latched_fault:
            self.target=None;self.target_time=None;return False
        if not self.operator_control and not self.fresh_state(now):self.fault('feedback_timeout');return False
        self.last_scale=scale
        if not any(wire):self.queue_stop();self.reason='zero_command';return True
        self.target=wire;self.target_time=now;self.reason='command_received'
        return True

    def tick(self,now):
        if self.phase in ('DISCONNECTED','REJECTED'):return
        if self.phase=='IDENTIFYING':
            if not self.operator_control and now-self.connected_at>5.:
                self.fault('identity_timeout');self.phase='REJECTED'
            elif now-self.last_id>=.2:
                self.outbox.append('ID');self.last_id=now
            return
        if now-self.last_status>=self.status_period:
            self.outbox.append('STATUS');self.last_status=now
        if self.phase in ('WAIT_STATE','WAIT_IDLE'):
            if not self.operator_control and now-self.connected_at>5.:
                self.fault('startup_feedback_or_idle_timeout');self.phase='REJECTED'
            return
        if not self.operator_control and not self.fresh_state(now):
            if not self.latched_fault:self.fault('feedback_timeout')
            else:self.queue_stop()
            return
        if self.lift:
            self.lift.tick(now)
            if not self.operator_control and not self.lift.fresh(now):
                if not self.latched_fault:self.fault('lift_feedback_timeout')
                return
            if self.lift.busy:return
        if not self.enabled or self.latched_fault:return
        if self.target is None:return
        if not 0<=now-self.target_time<self.command_timeout:
            self.queue_stop();self.reason='command_timeout';return
        command='V %d %d %d'%self.target
        self.outbox.append(command);self.last_control=command;self.reason='command_sent'

    def take_output(self):
        out,self.outbox=self.outbox,[]
        if self.lift:
            lift_output=self.lift.take_output()
            if lift_output!=['STOP'] or 'STOP' not in out:
                out+=lift_output
        return out
