#!/usr/bin/env python3
"""UT27 on the vehicle: target tracking from the shore with the controllers built into PX4.

  language model (optional)  reads the operator sentence and returns one mission goal from a closed list
  rule table                 battery, estimator health and target visibility decide the behavior
  guidance + setpoint gate   velocity and yaw-rate setpoints at 10 Hz (ut27track/pilot.py, the classes of the simulation)
  PX4                        velocity, attitude, rate control and motor allocation (unchanged firmware and gains)

No learned controller. The program never arms. With --send it selects OFFBOARD by itself after the safety pilot has
armed (--manual-offboard leaves that to the pilot too) and gives up control for good when the pilot changes the mode.
Without --send nothing leaves for PX4: the decisions are computed and logged while the pilot flies.

Inputs: PX4 through px4_hub.py (udpin 14602), MS5837 depth and battery from vehicle_bridge.py and detections from
stereo_detector.py on the datagram port --listen. A datagram {"type": "instruction", "text": "..."} changes the instruction.
"""
import os
os.environ.setdefault('MAVLINK20', '1')
import argparse, dataclasses, json, math, signal, socket, sys, threading, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from ut27track.pilot import Pilot, PilotConfig, Senses, DT            # noqa: E402
from ut27track.safety import Limits                                   # noqa: E402
from ut27track.supervisor import LanguageModel, parse, GOALS          # noqa: E402

ENU_NED = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
FLU_FRD = np.diag([1., -1., -1.])
VELOCITY_YAWRATE_MASK = 0b010111000111
G = 9.80665


def matrix(w, x, y, z):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class Link:
    """MAVLink to PX4. Reads the estimate, sends setpoints, the OFFBOARD request and the motor stop. It cannot arm."""
    STREAMS = {32: 50., 31: 50., 147: 2., 230: 10., 105: 100., 245: 5.}

    def __init__(self, url, send, system=1, pace=None):
        from pymavlink import mavutil
        self.connection = mavutil.mavlink_connection(url, source_system=system, source_component=191)
        self.send, self.target, self.t0 = send, (system, 1), time.monotonic()
        self.position = self.velocity = self.r = self.rates = None
        self.armed = self.offboard = False
        self.heartbeat_at = self.updated_at = None
        self.battery_pct, self.flags, self.acc, self.withheld, self.counts, self.boot_ms = None, None, [], 0, {}, 0
        self.texts = []

    def wait(self, timeout=60.):
        end = time.monotonic()+timeout
        while self.heartbeat_at is None:
            if time.monotonic() > end: raise TimeoutError('no PX4 heartbeat')
            self.poll(); time.sleep(.01)
        self.request_streams()
        return self

    def request_streams(self):
        for message, hz in self.STREAMS.items():
            self.connection.mav.command_long_send(*self.target, 511, 0, message, 1e6/hz, 0, 0, 0, 0, 0)

    def poll(self):
        while (m := self.connection.recv_match(blocking=False)) is not None:
            if m.get_srcSystem() != self.target[0] or m.get_srcComponent() != 1: continue
            kind = m.get_type(); self.counts[kind] = self.counts.get(kind, 0)+1
            if kind == 'HEARTBEAT':
                self.heartbeat_at = time.monotonic()
                self.armed, self.offboard = bool(m.base_mode & 128), ((m.custom_mode >> 16) & 255) == 6
            elif kind == 'LOCAL_POSITION_NED':
                self.position, self.velocity = ENU_NED@[m.x, m.y, m.z], ENU_NED@[m.vx, m.vy, m.vz]
                self.updated_at, self.boot_ms = time.monotonic(), m.time_boot_ms
            elif kind == 'ATTITUDE_QUATERNION':
                self.r = ENU_NED@matrix(m.q1, m.q2, m.q3, m.q4)@FLU_FRD
                self.rates = FLU_FRD@[m.rollspeed, m.pitchspeed, m.yawspeed]
            elif kind == 'HIGHRES_IMU' and self.r is not None:
                self.acc.append(self.r@FLU_FRD@[m.xacc, m.yacc, m.zacc]-[0., 0., G])
            elif kind == 'ESTIMATOR_STATUS': self.flags = m.flags
            elif kind == 'BATTERY_STATUS' and m.battery_remaining >= 0: self.battery_pct = float(m.battery_remaining)
            elif kind == 'STATUSTEXT': self.texts.append([round(time.time(), 2), m.text])

    def ready(self): return self.position is not None and self.r is not None and self.flags is not None

    def acceleration(self):
        a = np.mean(self.acc, 0) if self.acc else np.zeros(3)
        self.acc = []
        return a

    def heartbeat(self): self.connection.mav.heartbeat_send(18, 8, 0, 0, 4)

    def setpoint(self, v_enu, yaw_rate_up):
        if not self.send: self.withheld += 1; return
        n = ENU_NED@v_enu
        self.connection.mav.set_position_target_local_ned_send(int(1000*(time.monotonic()-self.t0)) & 0xFFFFFFFF, *self.target, 1,
            VELOCITY_YAWRATE_MASK, 0., 0., 0., *map(float, n), 0., 0., 0., 0., float(-yaw_rate_up))

    def idle(self):
        """Zero body rate and zero thrust. PX4 stays armed and in OFFBOARD, which needs no position estimate in this mode."""
        if not self.send: self.withheld += 1; return
        self.connection.mav.set_attitude_target_send(int(1000*(time.monotonic()-self.t0)) & 0xFFFFFFFF, *self.target, 128, [1., 0., 0., 0.], 0., 0., 0., 0.)

    def request_offboard(self):
        if self.send: self.connection.mav.command_long_send(*self.target, 176, 0, 1, 6, 0, 0, 0, 0, 0)

    def motor_stop(self):
        if self.send: self.connection.mav.command_long_send(*self.target, 400, 0, 0., 21196., 0, 0, 0, 0, 0)


class Goal:
    """The mission goal: a menu choice, or the language model's reading of the operator sentence (its own thread)."""

    def __init__(self, menu, instruction, model, log):
        self.goal, self.model, self.log, self.busy = menu, model, log, False
        self.ready = instruction is None or model is None
        if not self.ready: self.read(instruction)

    def read(self, text):
        if self.model is None or self.busy: return
        self.busy = True
        threading.Thread(target=self._run, args=(text,), daemon=True).start()

    def _run(self, text):
        t, raw, error = time.monotonic(), None, None
        try: raw = self.model('INSTRUCTION: '+text)
        except Exception as e: error = f'{type(e).__name__}: {e}'
        goal = parse(raw) if raw else None
        self.goal = goal if goal in GOALS else 'HOLD'           # no valid answer: hold, the field time limit then lands
        self.log(dict(type='language model', instruction=text, raw=raw, error=error, goal=self.goal, latency_s=round(time.monotonic()-t, 3)))
        print(f'[ut27] instruction "{text}" -> {self.goal} in {time.monotonic()-t:.2f} s'+(f' ({error})' if error else ''), flush=True)
        self.ready, self.busy = True, False


class Thrusters:
    """Adapter to the water-thruster allocation; without it under-water requests are only logged."""

    def __init__(self, path, link, send, log):
        self.inner = None
        if path and path != 'none':
            from water_thrusters import WaterThrusters
            self.inner = WaterThrusters(path, link, send, log); self.inner.warm_up()
            print(f'[ut27] water thrusters {self.inner.backend}, commands {"on" if self.inner.active else "off"}'
                  + (f'; {self.inner.problem}' if self.inner.problem else ''), flush=True)

    def step(self, link, height, wet, action, t, stale):
        if self.inner is None: return
        from scipy.spatial.transform import Rotation
        s = np.zeros(22)
        s[:3], s[3:6], s[21] = link.position, link.r.T@link.velocity, float(wet)
        s[2] = height
        s[6:10] = Rotation.from_matrix(link.r).as_quat()[[3, 0, 1, 2]]
        s[10:13] = link.rates
        self.inner.step(s, np.zeros(4) if action is None else action, t, stale or action is None)

    def close(self):
        if self.inner is not None: self.inner.close()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--config', default=str(HERE.parent/'configs/ut27.json'))
    p.add_argument('--mavlink', default='udpin:127.0.0.1:14602'); p.add_argument('--system', type=int, default=1)
    p.add_argument('--listen', default='127.0.0.1:47001'); p.add_argument('--bridge', default='127.0.0.1:47000')
    p.add_argument('--send', action='store_true'); p.add_argument('--manual-offboard', action='store_true')
    p.add_argument('--goal', choices=GOALS); p.add_argument('--instruction'); p.add_argument('--model', default=None)
    p.add_argument('--launch-height', type=float, help='vehicle centre over the water at the start, metres')
    p.add_argument('--endpoint', default='http://127.0.0.1:11434')
    p.add_argument('--thrusters', default=str(HERE.parent/'configs/water_thrusters.json'))
    p.add_argument('--px4-clock', action='store_true', help='pace the loop by the PX4 clock (simulation in lockstep)')
    p.add_argument('--air-s', type=float, choices=[20., 30., 45.], help='time limit in air from OFFBOARD on; the field rule is 20 s')
    p.add_argument('--run-dir', type=Path, required=True)
    a = p.parse_args()
    a.run_dir.mkdir(parents=True, exist_ok=True)
    raw = json.loads(Path(a.config).read_text())
    rules = dict(lost_hold_s=4.); rules.update(raw.get('limits', {}))
    if a.air_s: rules.update(air_end_s=a.air_s, air_land_s=a.air_s-6.)
    limits = Limits(**rules)
    fields = {f.name for f in dataclasses.fields(PilotConfig)}
    values = {k: v for k, v in raw.items() if k in fields and k != 'limits'}
    if a.goal: values['goal'] = a.goal
    if a.launch_height is not None: values['launch_height_m'] = a.launch_height
    if not .1 <= values.get('launch_height_m', .6) <= 2.: raise SystemExit('launch height outside .1 to 2 m')
    if a.manual_offboard: values['auto_offboard'] = False
    config = PilotConfig(**values, limits=limits)
    pilot = Pilot(config)
    log_file = open(a.run_dir/'ut27.jsonl', 'a', buffering=1)
    log = lambda row: log_file.write(json.dumps({'wall': round(time.time(), 3), **row})+'\n')
    log(dict(type='config', **{k: v for k, v in dataclasses.asdict(config).items()}, send=a.send, model=a.model, runtime=os.environ.get('UT27_LLM_RUNTIME') or 'ollama', instruction=a.instruction))
    stops = []
    for s in (signal.SIGTERM, signal.SIGINT): signal.signal(s, lambda *_: stops.append(1))
    host, port = a.listen.split(':'); peer = a.bridge.split(':'); peer = (peer[0], int(peer[1]))
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); udp.bind((host, int(port))); udp.setblocking(False)
    link = Link(a.mavlink, a.send, a.system).wait()
    while not link.ready():
        link.poll(); time.sleep(.01)
        if stops: return
    model = LanguageModel(a.endpoint, a.model, timeout_s=20., goal_only=True) if a.model else None
    goal = Goal(config.goal, a.instruction, model, log)
    while not goal.ready and not stops: link.poll(); time.sleep(.02)          # the goal is known before anything can fly
    thrusters = Thrusters(a.thrusters, link, a.send, a.run_dir/'thrusters.jsonl')
    udp.sendto(json.dumps({'type': 'ready'}).encode(), peer)
    print(f'[ut27] running: goal {goal.goal}, law {config.law}, range {config.ranging}, height {config.height}, setpoints '
          f'{"ON" if a.send else "OFF (log only)"}, OFFBOARD by {"this program after arming" if config.auto_offboard and a.send else "the pilot"}, '
          f'ceiling {limits.ceiling_m} m, fence {limits.fence_m} m, {limits.air_end_s:.0f} s in air', flush=True)
    depth, battery, detections, ended, k, events = None, None, [], False, 0, 0
    depth_at, next_t, boot_next, overruns = -1e9, time.monotonic(), None, 0
    done_at = None
    while True:
        if a.px4_clock:
            boot_next = link.boot_ms+100 if boot_next is None else boot_next+100
            limit = time.monotonic()+3.
            while link.boot_ms < boot_next and time.monotonic() < limit: link.poll(); time.sleep(.0005)
            now = link.boot_ms*1e-3
        else:
            next_t += DT
            delay = next_t-time.monotonic()
            if delay > 0: time.sleep(delay)
            elif delay < -DT: overruns += 1; next_t = time.monotonic()
            now = time.monotonic()
        link.poll()
        while True:
            try: m = json.loads(udp.recvfrom(65536)[0])
            except BlockingIOError: break
            except ValueError: continue
            if m.get('type') == 'vehicle':
                if m.get('depth_m') is not None: depth, depth_at = float(m['depth_m']), time.monotonic()
                battery = m.get('battery_pct', battery)
            elif m.get('type') == 'camera': detections.append((float(m['lag']), m['detections']))
            elif m.get('type') == 'instruction': goal.read(str(m['text'])[:300])
            elif m.get('type') == 'end': ended = True
        pilot.goal = goal.goal
        pilot.stop = bool(stops) or ended
        stale = time.monotonic()-link.updated_at
        heart = time.monotonic()-link.heartbeat_at
        s = Senses(now, link.armed, link.offboard if a.send else link.armed, link.position, link.velocity, link.r, link.acceleration(),
                   bool(link.flags & 2 and link.flags & 4) or pilot.wet, max(stale, heart-1.5), depth if time.monotonic()-depth_at < 1. else None,
                   battery if battery is not None else link.battery_pct if link.battery_pct is not None else 100., detections)
        detections = []
        o = pilot.step(s)
        if k % 5 == 0: link.heartbeat()
        if o.rotors_idle: link.idle()
        elif o.velocity is not None: link.setpoint(o.velocity, o.yaw_rate)
        if o.request_offboard: link.request_offboard(); print('[ut27] '+o.note, flush=True)
        if o.motor_stop: link.motor_stop()
        thrusters.step(link, pilot.height.h, pilot.wet and o.water_action is not None, o.water_action, now, stale > .5)
        for e in pilot.events[events:]:
            print(f"[ut27] {e['phase']}: {e['note']} (height {e['height']} m)", flush=True); log(dict(type='event', **e)); events += 1
        x = pilot.kf.x
        row = dict(type='step', t=round(now, 3), phase=o.phase, behavior=o.behavior, goal=pilot.goal, armed=s.armed, offboard=s.offboard, height=round(pilot.height.h, 3),
                   px4=[round(float(q), 3) for q in (*s.position, *s.velocity)], yaw=round(math.atan2(s.rotation[1, 0], s.rotation[0, 0]), 3), depth=s.depth,
                   target=[round(float(q), 3) for q in x] if pilot.kf.ok else None, target_age=round(float(pilot.kf.age), 2) if pilot.kf.ok else None,
                   command=None if o.velocity is None else [round(float(q), 3) for q in (*o.velocity, o.yaw_rate)],
                   water=None if o.water_action is None else [round(float(q), 3) for q in o.water_action], rotors_idle=o.rotors_idle, motor_stop=o.motor_stop, note=o.note)
        log(row)
        if k % 10 == 0: udp.sendto(json.dumps({'type': 'request', **row}).encode(), peer)
        k += 1
        if o.phase == 'RELEASED':
            done_at = done_at or time.monotonic()
            if time.monotonic()-done_at > 1.: break
    thrusters.close()
    summary = dict(send=a.send, steps=k, overruns=overruns, events=pilot.events, offboard_requests=pilot.requests, withheld=link.withheld, messages=link.counts, px4_texts=link.texts[-30:])
    (a.run_dir/'ut27_summary.json').write_text(json.dumps(summary, indent=1))
    udp.sendto(json.dumps({'type': 'summary', 'events': pilot.events}).encode(), peer)
    print('[ut27] finished', flush=True)


if __name__ == '__main__':
    main()
