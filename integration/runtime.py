"""Run one OpenVINS estimator and one FC link. Never arm or change flight modes."""
import csv
import json
import os
import signal
import subprocess
import time
from pathlib import Path
os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil
from odometry import encode_vio
from integration.sensors import FCStreams, CsvTail
from integration.navigation import Navigation


class Processes:
    """Own only processes started by this session; terminate them on Ctrl-C/error."""
    def __init__(self, run, runtime):
        self.run, self.settings = Path(run), runtime
        self.children, self.handles, self.cleanups = [], [], []

    def start(self, name, command):
        log = (self.run/(name+'.log')).open('x')
        self.handles.append(log)
        child = subprocess.Popen(command, cwd=self.run, stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append((name, child))
        return child

    def service(self, service):
        child = self.start(service['name'], service['command'])
        if 'ready_command' in service:
            deadline = time.monotonic()+self.settings['process_start_timeout_s']
            while time.monotonic() < deadline:
                if child.poll() is not None:
                    raise RuntimeError(f"{service['name']} exited; inspect its log")
                ready = subprocess.run(service['ready_command'],capture_output=True,text=True,
                                       timeout=self.settings['process_start_timeout_s'])
                if ready.returncode == 0 and ready.stdout.strip() == service['ready_output']:
                    break
                time.sleep(self.settings['process_poll_s'])
            else:
                raise RuntimeError(f"{service['name']} did not become ready")
        if service.get('cleanup'):
            self.cleanups.append(service['cleanup'])

    def check(self):
        for name, child in self.children:
            if child.poll() is not None:
                raise RuntimeError(f'{name} exited with {child.returncode}; inspect {self.run/name}.log')

    def close(self):
        for _, child in reversed(self.children):
            if child.poll() is None:
                try:os.killpg(child.pid,signal.SIGTERM)
                except ProcessLookupError:pass
        deadline=time.monotonic()+self.settings['shutdown_timeout_s']
        for _, child in reversed(self.children):
            try:
                child.wait(timeout=max(.01,deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                try:os.killpg(child.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                child.wait()
        for command in reversed(self.cleanups):
            subprocess.run(command,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
                           timeout=self.settings['process_start_timeout_s'])
        for log in self.handles:
            log.close()


def run_session(run, resolved):
    run=Path(run);project=resolved['project'];bridge=resolved['bridge']
    connection=bridge['connection'];sensors=bridge['sensors'];policy=bridge['navigation']
    owned=Processes(run,project['runtime'])
    streams=None;link=None;trajectory=None
    events=(run/'events.jsonl').open('x')
    def event(kind,**values):
        events.write(json.dumps(dict(event=kind,wall_ns=time.time_ns(),**values))+'\n');events.flush()
    try:
        for service in project['services']:
            owned.service(service)
        streams=FCStreams(run,bridge,project['camera'])
        nav=Navigation(bridge)
        link=mavutil.mavlink_connection(connection['endpoint'],baud=connection['baud'],
            source_system=connection['source_system'],source_component=connection['source_component'])
        binary=project['openvins']['binary'];settings=run/'resolved'
        command=[binary,str(settings/'estimator_config.yaml'),str(streams.root/'mav0'),str(run/'vio.csv'),
                 '--follow','--runtime-config',str(settings/'runtime.yaml')]
        if resolved['aiding']['barometer_enabled'] or resolved['aiding']['magnetometer_enabled']:
            command+=['--aiding-config',str(settings/'fc_aiding.yaml'),'--aux-dir',str(streams.root/'aux'),
                      '--aiding-log',str(run/'aiding.csv')]
        owned.start('openvins',command)
        trajectory=CsvTail(run/'vio.csv')
        target=(connection['target_system'],connection['target_component'])
        requested=False;started=time.monotonic();last_heartbeat=0;last_output=0;last_params=0
        header=None;last_row=None;last_considered=None;last_reason=None
        pending=dict(resolved['required_parameters']) if bridge['parameters']['verify_required_on_connect'] else {}
        firmware_verified=not bridge['parameters']['verify_firmware_on_connect']
        actual={};parameter_start=None
        event('configuration',resolved=str(settings/'configuration.json'))
        print(f'Running {run}\nNo automatic arming, source switching or flight pattern. Ctrl-C stops this session.',flush=True)
        while time.monotonic()-started < project['runtime']['session_limit_s']:
            if Path(project['camera']['done']).exists():
                if 'failed' in Path(project['camera']['done']).read_text():
                    raise RuntimeError('camera adapter reported failure')
                event('camera_completed');break
            owned.check()
            now=time.monotonic()
            for _ in range(int(connection['max_messages_per_cycle'])):
                message=link.recv_match(blocking=False)
                if message is None:
                    break
                if (message.get_srcSystem(),message.get_srcComponent()) != target:
                    continue
                kind=message.get_type()
                streams.accept(message,time.monotonic_ns())
                nav.observe(message)
                if kind=='COMMAND_ACK':
                    event('command_ack',**message.to_dict())
                if kind=='AUTOPILOT_VERSION' and not firmware_verified:
                    packed=message.flight_sw_version
                    version='.'.join(str((packed>>shift)&255) for shift in (24,16,8))
                    if 'Copter-'+version != project['ardupilot']['firmware']:
                        raise RuntimeError(f'FC reports version {version}; expected {project["ardupilot"]["firmware"]}')
                    firmware_verified=True
                    event('firmware_version',version=version)
                if kind=='PARAM_VALUE':
                    name=message.param_id
                    if isinstance(name,bytes):name=name.decode().rstrip('\x00')
                    actual[name]=message.param_value
                    if name in pending and abs(message.param_value-pending[name])<=bridge['parameters']['tolerance']:
                        del pending[name]
                if kind=='HEARTBEAT' and not requested:
                    if message.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                        raise RuntimeError('configured target is not ArduPilot')
                    rates={105:sensors['imu_rate_hz'],31:policy['telemetry_rate_hz'],32:policy['telemetry_rate_hz']}
                    if resolved['aiding']['barometer_enabled']:rates[29]=sensors['barometer_rate_hz']
                    if resolved['aiding']['magnetometer_enabled']:rates[27]=sensors['compass_rate_hz']
                    for msgid,hz in rates.items():
                        link.mav.command_long_send(*target,511,0,msgid,round(1e6/hz),0,0,0,0,0)
                    requested=True;parameter_start=now
                    event('stream_requests',rates=rates)
            if not requested and now-started>connection['heartbeat_timeout_s']:
                raise RuntimeError('no heartbeat from configured FC')
            if requested and now-last_heartbeat>=1/connection['heartbeat_rate_hz']:
                link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                       mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
                last_heartbeat=now
            if requested and (pending or not firmware_verified):
                if now-last_params>=bridge['parameters']['retry_interval_s']:
                    if not firmware_verified:
                        link.mav.command_long_send(*target,512,0,148,0,0,0,0,0,0)
                    for name in pending:
                        link.mav.param_request_read_send(*target,name.encode(),-1)
                    last_params=now
                if now-parameter_start>bridge['parameters']['timeout_s']:
                    mismatch={k:dict(expected=v,received=actual.get(k)) for k,v in pending.items()}
                    event('configuration_mismatch',parameters=mismatch,firmware_verified=firmware_verified)
                    raise RuntimeError('FC version/parameter readback incomplete or different; see events.jsonl')
            streams.forward_camera()
            nav.input_progress(streams.watermark,now)
            for row in trajectory.rows():
                if header is None:
                    header=row
                else:
                    if len(row)!=len(header):raise RuntimeError('malformed OpenVINS output')
                    last_row=dict(zip(header,row))
            if last_row is not None and streams.watermark is not None and not pending and firmware_verified:
                if last_row['t_camera']!=last_considered and now-last_output>=1/policy['output_rate_hz']:
                    try:
                        estimate=nav.convert(last_row)
                        if not (run/'alignment.json').exists():
                            (run/'alignment.json').write_text(json.dumps(nav.alignment,indent=2)+'\n')
                            event('frame_alignment',**nav.alignment)
                        if policy['output_enabled']:
                            link.mav.send(encode_vio(link.mav,estimate))
                        last_output=now;last_considered=last_row['t_camera'];last_reason=None
                        event('odometry' if policy['output_enabled'] else 'observe_only',measurement_us=estimate['time_us'])
                    except ValueError as error:
                        # Keep trying a new frame's registration until FC telemetry
                        # brackets it. Log a changed reason once, not every poll.
                        reason=str(error)
                        if reason!=last_reason:event('waiting_or_rejected',reason=reason)
                        last_reason=reason
            time.sleep(connection['poll_interval_s'])
    except KeyboardInterrupt:
        event('stopped_by_user')
    finally:
        if streams:streams.close()
        if trajectory:trajectory.close()
        if link:link.close()
        owned.close();events.close()
