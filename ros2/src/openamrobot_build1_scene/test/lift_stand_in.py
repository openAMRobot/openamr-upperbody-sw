# SPDX-License-Identifier: MIT
"""A small stand-in of the pinned CTL-017 lift (openamr-platform-sw ddd20ab, vendored ctl017_emulator.py and ctl017_gazebo.py,
as read from that code) and of the host's /sil/lift/status, to run scn18, scn19 and scn20 through the package's own rig.run
with ROS stubbed. It is not the emulator, the CAN path or Gazebo: it only lets the tests show that a scenario fails when the
lift does one of the things a reviewer named. Each `fault` makes the stand-in misbehave in one way.

Run as a script: lift_stand_in.py SCENARIO [FAULT ...] -> prints "RESULT reason" on the last line. The test runs it in a
subprocess so the ROS stubs never reach the other tests."""
import contextlib
import io
import os
import sys
import tempfile
import types

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PITCH, SENSORS_MM, SPEED, DT = 0.2092, [5.0, 180.0, 355.0], 18.0, 0.01
INVALIDATES = {1, 2, 5, 9}                   # INVALIDATES_POSITION of the pinned model: F03 is not in it (#177)
UNHOMED, HOMING, IDLE, MOVING, FAULT = 1, 2, 3, 4, 6
R_OK, R_POS_INVALID, R_FAULT, R_BUSY, R_RECOVERY, R_CLEAR_UNMET, R_NO_MOTOR_POWER, R_PERMIT = 0, 2, 3, 5, 6, 7, 11, 0x80
FAULTS = ("resume", "slip", "f03_invalidates", "drop_after_clear", "wrong_error_after_clear", "rehome_after_clear",
          "stale_status_after_clear", "late_status_restores_position", "hall_input_stuck_high",
          "extra_command_after_clear", "clock_stops_after_clear", "clear_frame_reports_position",
          "clear_answer_bad_once", "clear_answer_not_ok", "stall_lost", "stall_clear_lost", "stop_dropped_after_clear",
          "drive_not_from_move", "readings_stop_after_clear", "later_move_drives", "nan_readings_after_clear",
          "state_stops_after_clear", "status_lost_at_stop",
          "nan_at_halt", "empty_state_after_clear", "creep_after_refused")


class Model:
    def __init__(self, faults=()):
        unknown = set(faults) - set(FAULTS)
        if unknown:
            raise ValueError(f"unknown stand-in faults: {sorted(unknown)}")
        self.u = set(faults)
        self.t, self.n = 0.0, 0
        self.true_mm, self.count_f, self.ref_count, self.ref_pos = 5.0, 0.0, 0, 5.0
        self.homed = self.pos_valid = True
        self.faults, self.drive_on, self.dir, self.target, self.homing = 0, False, 0, 0xFF, None
        self.cmd_result, self.host_seq, self.last_seq, self.counter = 0xFF, 0, 0, 0
        self.permit_on = self.silent = self.permit_valid = False
        self.permit_rx, self.permit_refusals, self.permit_stops = -1e9, 0, 0
        self.hall_dead, self.motor_power, self.hall_supply = False, True, True
        self.last_pulse, self.saved, self.cleared_once = 0.0, None, False
        self.frozen, self.frozen_until = None, 0.0
        self.clock_frozen_polls, self.get_script = 0, []
        self.readings, self.readings_frozen_until = 0, -1.0   # lift readings published (Gazebo, 100 Hz)
        self.injections, self.commands, self.halt_at = {}, [], None
        self.finite_readings, self.nan_until = 0, -1.0         # lift readings with a finite position; NaN positions until then
        self.state_msgs, self.state_frozen_until = 0, -1.0     # host status and emulator state messages (Gazebo, 20 Hz)
        self.status_lost, self.joint_lost, self.later_move_at = False, False, None
        self.usable_msgs, self.empty_from, self.empty_until = 0, -1.0, -1.0   # state messages with a state; {} in that span
        self.homing_in_place, self.nan_countdown, self.creep_left = (-1.0, -1.0), 0, 0.0

    # --- the model
    def fresh(self):
        return self.permit_valid and self.t - self.permit_rx < 0.2

    def position_mm(self):
        return self.ref_pos + (round(self.count_f) - self.ref_count) * PITCH

    def active_stop(self):
        if not self.pos_valid or self.drive_on:
            return 0xFF
        for k, p in enumerate(SENSORS_MM):
            if abs(self.true_mm - p) <= 1.0 and abs(self.position_mm() - p) <= 2.0:
                return k
        return 0xFF

    def empty(self):
        return self.empty_from <= self.t < self.empty_until

    def state(self):
        if self.homing_in_place[0] <= self.t < self.homing_in_place[1]:
            return HOMING                                  # a rehome in place: HOMING, no travel
        if self.faults:
            return FAULT
        if self.homing is not None:
            return HOMING
        if self.drive_on:
            return MOVING
        return IDLE if self.homed and self.pos_valid else UNHOMED

    def _halt(self):
        self.drive_on, self.target = False, 0xFF

    def _start(self, k):
        self.target, self.dir, self.drive_on, self.last_pulse = k, (1 if SENSORS_MM[k] > self.true_mm else -1), True, self.t

    def _raise(self, f):
        if f == 5 and "nan_at_halt" in self.u:
            self.nan_countdown = 2                         # the second lift reading after the halt is NaN: the halt position
        self.faults |= 1 << (f - 1)
        if f in INVALIDATES or ("f03_invalidates" in self.u and f == 3):
            self.pos_valid = self.homed = False
        self._halt()

    def step(self):
        if self.clock_frozen_polls > 0:                   # the Gazebo clock stands still: no time, no physics
            self.clock_frozen_polls -= 1
            return
        self.t += DT
        self.n += 1
        if self.t >= self.readings_frozen_until:
            self.readings += 1
            if self.t >= self.nan_until:
                self.finite_readings += 1
        if self.n % 5 == 0 and self.t >= self.state_frozen_until:
            self.state_msgs += 1
            if not self.empty():
                self.usable_msgs += 1
        if self.creep_left > 0:                            # the lift creeps with the drive off (a move that was refused)
            d = min(SPEED * DT, self.creep_left)
            self.true_mm, self.creep_left = self.true_mm - d, self.creep_left - d
        if self.later_move_at is not None and self.t >= self.later_move_at:
            self.later_move_at = None                      # another command, a new sequence number, answered R_OK and driving
            self.host_seq = (self.host_seq + 1) & 0xFF
            self.last_seq, self.cmd_result = self.host_seq, R_OK
            self._start(0)
        if self.halt_at is not None and self.t >= self.halt_at:
            self.halt_at = None
            self._halt()
        self.counter = (self.counter + 1) & 0xFF
        if not self.silent and self.n % 5 == 0:
            self.permit_valid = self.permit_on
            if self.permit_on:
                self.permit_rx = self.t
        if self.homing is not None:                       # a brief rehome: 5.4 mm down and back up, then IDLE
            self.homing += DT
            self.true_mm += (-SPEED if self.homing <= 0.3 else SPEED) * DT
            if self.homing >= 0.6:
                self.homing = None
            return
        ok = self.fresh()
        if "resume" in self.u and self.saved is not None and ok and not self.drive_on and not self.faults and self.motor_power:
            self._start(self.saved)
            self.saved = None
        if not self.drive_on:
            return
        if not ok or not self.motor_power:
            if not ok:
                self.permit_stops += 1
            if "resume" in self.u:
                self.saved = self.target
            self._halt()
            return
        d = SPEED * DT * self.dir
        self.true_mm += d
        if not self.hall_dead and self.hall_supply:
            self.count_f += d / PITCH * (0.9 if "slip" in self.u else 1.0)
            self.last_pulse = self.t
        if not self.hall_supply:
            self._raise(5)
            return
        if self.hall_dead and self.t - self.last_pulse >= 0.3:
            self._raise(3)
            return
        target = SENSORS_MM[self.target]
        if (self.dir > 0 and self.true_mm >= target) or (self.dir < 0 and self.true_mm <= target):
            self.true_mm = target
            self._halt()

    def command(self, value):
        self.host_seq = (self.host_seq + 1) & 0xFF        # the host sends every command with a new sequence number
        self.commands.append(value)
        if value == -1 and self.cleared_once and "stop_dropped_after_clear" in self.u and self.drive_on:
            self.halt_at = self.t + 0.2                    # never answered; the drive stops by itself a little later
            return
        if value in (0, 1, 2) and self.cleared_once and "later_move_drives" in self.u and not self.faults:
            self.u.discard("later_move_drives")           # answered R_OK without driving; a later command drives 0.1 s on
            self.last_seq, self.cmd_result, self.later_move_at = self.host_seq, R_OK, self.t + 0.1
            return
        if value == -1 and self.cleared_once and "status_lost_at_stop" in self.u and self.drive_on:
            self.u.discard("status_lost_at_stop")         # this STOP is lost, the host status goes unreadable and the lift
            self.status_lost = self.joint_lost = True     # joint drops out of the joint messages: the scenario raises
            return
        if value in (0, 1, 2) and self.cleared_once and "drive_not_from_move" in self.u and not self.faults:
            self.u.discard("drive_not_from_move")         # answered R_OK, but the drive that comes on is a rehome
            self.last_seq, self.cmd_result, self.homing = self.host_seq, R_OK, 0.0
            return
        if value in (0, 1, 2) and self.cleared_once:
            if "drop_after_clear" in self.u:
                return                                     # never answered: last_seq stays at the clear's
            if "wrong_error_after_clear" in self.u:
                self.last_seq, self.cmd_result = self.host_seq, R_FAULT
                return
            if "extra_command_after_clear" in self.u:     # the move is answered R_FAULT; a second command goes out at
                self.u.discard("extra_command_after_clear")              # once, is answered R_OK and starts the lift
                self.last_seq, self.cmd_result = self.host_seq, R_FAULT
                self.get_script = [self.status()]               # the frame that answered the move, read once
                self.host_seq = (self.host_seq + 1) & 0xFF
                self.last_seq, self.cmd_result = self.host_seq, self._move(value)
                return
        if value == -3:
            result = self._clear()
        elif value == -1:
            self._halt()
            result = R_OK
        elif value in (0, 1, 2):
            result = self._move(value)
        else:
            return
        self.last_seq, self.cmd_result = self.host_seq, result

    def _move(self, k):
        if not self.fresh():
            self.permit_refusals += 1
            return R_PERMIT
        if self.faults:
            return R_FAULT
        if self.drive_on or self.homing is not None:
            return R_BUSY
        if not self.homed:
            if "nan_at_halt" in self.u or "creep_after_refused" in self.u:
                self.creep_left = 5.4                      # refused, and still the lift creeps 5.4 mm
            return R_RECOVERY
        if not self.pos_valid:
            return R_POS_INVALID
        if self.active_stop() == k:
            return R_OK
        if not self.motor_power:
            return R_NO_MOTOR_POWER
        self._start(k)
        return R_OK

    def _clear(self):
        if self.drive_on:
            return R_BUSY
        if not self.faults:
            return R_OK
        if "stale_status_after_clear" in self.u:          # the host keeps reading the old fault frame
            self.frozen, self.frozen_until = self.status(), float("inf")
        if "late_status_restores_position" in self.u:     # the old fault frame for 0.6 s, then frames that wrongly show
            self.frozen, self.frozen_until = self.status(), self.t + 0.6      # a valid position and homed
        self.faults &= (1 << 4) if not self.hall_supply else 0
        if not self.faults:
            self.cleared_once = True
            if "readings_stop_after_clear" in self.u:
                self.readings_frozen_until = self.t + 2.0
            if "nan_readings_after_clear" in self.u:
                self.nan_until = self.t + 2.0              # messages keep coming, with a NaN lift position
            if "state_stops_after_clear" in self.u:
                self.state_frozen_until = self.t + 2.0
            if "empty_state_after_clear" in self.u:        # both topics send {} for a second, with a rehome in place inside
                self.empty_from, self.empty_until = self.t + 0.3, self.t + 1.3
                self.homing_in_place = (self.t + 0.4, self.t + 0.9)
            if "clear_answer_bad_once" in self.u:
                self.last_seq, self.cmd_result = self.host_seq, R_OK
                self.get_script = [dict(self.status(), flags=1 | 64, position_mm=32.0)]   # the answer frame, once
            if "clear_answer_not_ok" in self.u:
                return R_CLEAR_UNMET
            if "rehome_after_clear" in self.u:
                self.homing = 0.0
            if "late_status_restores_position" in self.u:
                self.pos_valid = self.homed = True
            if "clock_stops_after_clear" in self.u:
                self.clock_frozen_polls = 900               # about the wall limit of the 1.67 s window
        if "clear_frame_reports_position" in self.u and not self.faults:
            self.u.discard("clear_frame_reports_position")
            self.last_seq, self.cmd_result = self.host_seq, R_OK
            real = self.status()
            bad = dict(real, flags=1 | 64, position_mm=32.0)              # valid position, homed, no fault: wrong
            faulted = dict(real, flags=32 | 64 | 128, position_mm=None)   # the frame after it: faulted, no position
            self.get_script = [bad, bad, faulted, faulted, faulted]   # what the host shows to the next reads
        return R_CLEAR_UNMET if self.faults else R_OK

    # --- what the scenarios read
    def emulator_state(self):
        if self.empty():
            return {}
        return {"state": self.state(), "faults": self.faults, "drive_on": self.drive_on or self.homing is not None,
                "target_stop": self.target, "position_mm": round(self.position_mm(), 2) if self.pos_valid else None,
                "hall_count": round(self.count_f), "active_stop": self.active_stop(), "permit_gate": True,
                "permit_fresh": self.fresh(), "permit_stops": self.permit_stops, "permit_refusals": self.permit_refusals,
                "cmd_result": self.cmd_result, "permit_rx_count": self.n}

    def status(self):
        if self.status_lost:
            return None
        if self.empty():
            return {}
        if self.get_script:
            return dict(self.get_script.pop(0))
        if self.frozen is not None and self.t >= self.frozen_until:
            self.frozen = None
        if self.frozen is not None:
            frozen = dict(self.frozen)
            frozen["seq"] = self.host_seq                 # the host's own counter still moves on
            return frozen
        flags = (1 if self.pos_valid else 0) | (4 if self.drive_on or self.homing is not None else 0) | (32 if self.faults else 0) | \
            (64 if self.motor_power else 0) | (0 if self.homed else 128)
        inputs = 16 if self.hall_supply or "hall_input_stuck_high" in self.u else 0
        return {"cmd_result": self.cmd_result, "active_stop": self.active_stop(), "state": self.state(), "flags": flags,
                "inputs": inputs, "target_stop": self.target, "seq": self.host_seq, "last_seq": self.last_seq, "counter": self.counter,
                "position_mm": round(int(self.position_mm() * 10) / 10.0, 1) if self.pos_valid else None}


def _stub_ros(sil_share):
    class _Any:
        def __init__(self, *args, **kwargs):
            self.__dict__.update(kwargs)

    def stub(name, **attrs):
        module = types.ModuleType(name)
        module.__dict__.update(attrs)
        sys.modules[name] = module
        return module

    roots = ("rclpy", "action_msgs", "geometry_msgs", "nav_msgs", "sensor_msgs", "std_msgs", "tf2_ros", "builtin_interfaces",
             "trajectory_msgs", "control_msgs", "moveit_msgs", "shape_msgs", "nav2_msgs", "rosgraph_msgs", "rcl_interfaces")
    for name in ("rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.parameter", "rclpy.qos", "rclpy.time",
                 "action_msgs.msg", "geometry_msgs.msg", "nav_msgs.msg", "sensor_msgs.msg", "std_msgs.msg", "tf2_ros",
                 "builtin_interfaces.msg", "trajectory_msgs.msg", "control_msgs.action", "moveit_msgs.msg", "moveit_msgs.action",
                 "moveit_msgs.srv", "shape_msgs.msg", "nav2_msgs.action", "rosgraph_msgs.msg", "rcl_interfaces.msg") + roots:
        stub(name).__getattr__ = lambda attr: type(attr, (_Any,), {})
    sys.modules["rclpy"].ok = lambda: False
    stub("ament_index_python")
    stub("ament_index_python.packages",
         get_package_share_directory=lambda package: sil_share if package == "openamrobot_sil" else PACKAGE_DIR)
    emulator = stub("openamrobot_sil.can_sil.ctl017_emulator", MM_PER_HALL=PITCH, SENSOR_POS_MM=list(SENSORS_MM),
                    FULL_SPEED_MM_S=SPEED, OD_V1=[(0x2101, 19, "stall_ms", "UNSIGNED16", "rw", False, 300)])
    stub("openamrobot_sil")
    stub("openamrobot_sil.can_sil", ctl017_emulator=emulator)


def run(scenario, faults=()):
    """-> (result, reason, log text) of one scenario against the stand-in."""
    work = tempfile.mkdtemp(prefix="lift_stand_in_")
    os.makedirs(os.path.join(work, "config"))
    with open(os.path.join(work, "config", "sil.yaml"), "w", encoding="utf-8") as f:
        f.write("lift:\n  permit:\n    timeout_ms: 200\n    period_ms: 50\n")
    os.environ["BUILD1_LOG_DIR"] = os.path.join(work, "logs")
    _stub_ros(work)
    sys.path.insert(0, PACKAGE_DIR)
    from openamrobot_build1_scene import rig as R, scenarios as S

    model = Model(faults)

    class FakeRig:
        def __init__(self, name, node_name=None):
            self.log, self.devices, self.plant_switches = R.Log(name), True, 0

        def wait_ready(self, **kwargs):
            pass

        def close(self):
            pass

        def liveness(self):
            return [("lift_host_and_emulator_alive", True, "stand-in")]

        def count(self, topic):
            return {"/sil/gz/joint_states": model.readings, "/sil/lift/status": model.state_msgs,
                    "/sil/lift/emulator_state": model.state_msgs}.get(topic, 0)

        def usable_state_count(self, topic):
            return model.usable_msgs if topic in ("/sil/lift/status", "/sil/lift/emulator_state") else 0

        def lift_reading_counts(self, topic):
            return (model.finite_readings, model.readings - model.finite_readings) if topic == "/sil/gz/joint_states" else (0, 0)

        def lift_truth_topic(self):
            return "/sil/gz/joint_states"

        def injection_count(self, name):
            return model.injections.get(name, 0)

        def get(self, topic):
            return {"/sil/lift/emulator_state": model.emulator_state, "/sil/lift/status": model.status,
                    "/build1/run_info": lambda: {"profile": "firmware_sil"}, "/build1/rtf_stats": dict}.get(topic, lambda: None)()

        def sim_time(self):
            return model.t

        def wait(self, condition, sim_s, what="", step=0.02):
            start, polls = model.t, 0
            wall_limit = int(sim_s / DT) * 2 + 500                # the rig's wall limit, in polls of a stopped clock
            while True:
                polls += 1
                if polls > wall_limit:
                    return False
                try:
                    if condition():
                        return True
                except (KeyError, TypeError):
                    pass
                if model.t - start > sim_s:
                    return False
                model.step()

        def sleep_sim(self, seconds):
            self.wait(lambda: False, seconds)

        def lift_truth(self):
            if model.joint_lost:
                raise ValueError("'lift_joint' is not in list")
            if model.nan_countdown > 0:
                model.nan_countdown -= 1
                if model.nan_countdown == 0:
                    return float("nan")
            return float("nan") if model.t < model.nan_until else (model.true_mm - SENSORS_MM[0]) / 1000.0

        def lift_permit(self, on):
            model.permit_on = bool(on)

        def wait_permit_fresh_after_grant(self, sim_s=3.0, emulator=None, sample=None):
            return self.wait_permit_state(True, sim_s, sample=sample)

        def wait_permit_state(self, fresh, sim_s=3.0, what=None, emulator=None, sample=None):
            start, sample = model.t, sample or (lambda: False)
            return self.wait(lambda: sample() or (model.t - start >= 0.1 and model.fresh() == fresh), sim_s)

        def lift_command(self, value):
            model.command(int(value))

        def lift_go(self, stop, sim_s=40.0):
            self.lift_command(stop)
            return self.wait(lambda: model.status()["active_stop"] == stop and model.status()["state"] == IDLE, sim_s)

        def publish(self, key, message, repeat=3):
            data = getattr(message, "data", None)
            if key == "permit_silent":
                model.silent = bool(data)
            elif key == "lift_inject":
                if (data == "stall" and "stall_lost" in model.u) or (data == "stall-clear" and "stall_clear_lost" in model.u):
                    return                                 # never reaches the emulator, and the node logs nothing
                attr, value = {"stall": ("hall_dead", True), "stall-clear": ("hall_dead", False),
                               "motor-power-off": ("motor_power", False), "motor-power-on": ("motor_power", True),
                               "hall-supply-off": ("hall_supply", False), "hall-supply-on": ("hall_supply", True)}[data]
                setattr(model, attr, value)
                model.injections[data] = model.injections.get(data, 0) + 1    # the node's "injected <name>" line

    R.Rig = FakeRig
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        result, reason, _ = R.run(scenario, S.SCENARIOS[scenario][0], needs_devices=True, arms=False)
        print(f"STAND-IN END drive_on={model.drive_on or model.homing is not None} permit_on={model.permit_on} "
              f"last_command={model.commands[-1] if model.commands else None}")
    return result, reason, out.getvalue()


if __name__ == "__main__":
    result, reason, text = run(sys.argv[1], sys.argv[2:])
    print(text)
    print(f"{result} {reason}")
