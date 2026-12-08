"""Live mission DFA for the Unreal view (CSET302 topic 7: string processing on a real system).

The deployed mission automaton ``FlightStateMachine`` (src/saarthi/autonomy/fsm.py,
M = (Q, Sigma, delta, IDLE, {COMPLETE})) reads input symbols generated from the
running simulation. Every accepted symbol is also fed to ``AutomataSession``
(Thompson epsilon-NFA run, Kleene pipeline, pumping witness, Kleene star), and the
HUD shows the state, the word read so far, the last delta and the NFA verdict.

Symbol generation (guards on simulator truth/telemetry, evaluated every tick):

==========================  ==================================================
symbol                      guard
==========================  ==================================================
start                       operator pressed T (take-off request)
system_ready                motors armed
target_altitude_reached     height above ground >= 2.0 m
stable                      ground speed < 1.2 m/s and |Vz| < 0.5 m/s for 1.0 s
obstacle_detected           an obstacle within 2.5 m (closer than the route's 3 m planning margin)
path_clear                  no obstacle within 3.5 m (hysteresis)
mission_complete            one lap of the O circle flown, or operator pressed L
home_reached                estimate within 1.5 m of the take-off point
ground_contact              height < 0.3 m and speed < 0.3 m/s for 1 s, or disarmed
unsafe_condition            collision (CRASH flag), F5 motor failure, F7 H7 freeze, F8 link loss, G parachute
timeout                     mission running longer than 300 s of simulated time
==========================  ==================================================

The machine is also a controller (Mealy-style outputs on transitions): entering
RETURN_HOME flies OFFBOARD to the take-off point, and entering LAND selects LAND.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from saarthi.autonomy.fsm import Event, FlightState, FlightStateMachine
from saarthi.autonomy.toc import AutomataSession

UNSAFE_KEYS = {"F5": "motor 0 failure", "F7": "H7 freeze", "F8": "link loss", "G": "parachute"}
CHAIN = ["IDLE", "ARM", "TAKEOFF", "HOVER", "NAVIGATE", "AVOID_OBSTACLE", "RETURN_HOME", "LAND", "COMPLETE"]
MISSION_TIMEOUT_S = 300.0


class MissionAutomaton:
    def __init__(self, log_dir: Path | None = None) -> None:
        self.session = AutomataSession()
        self.fsm = FlightStateMachine()
        self.keys: list[str] = []
        self.home: tuple[float, float] | None = None
        self.mission_t0: float | None = None
        self.hold_since: float | None = None
        self.lap = 1
        self.notes: list[str] = []
        self.csv = None
        if log_dir is not None:
            log_dir.mkdir(parents=True, exist_ok=True)
            self.csv_path = log_dir / "mission_transitions.csv"
            self.report_path = log_dir / "mission_automaton.json"
            self.csv = self.csv_path.open("w", newline="", encoding="utf-8")
            self.writer = csv.writer(self.csv)
            self.writer.writerow(["lap", "sim_time_s", "state", "event", "next_state", "accepting", "word"])

    # ------------------------------------------------------------------ input symbols
    def fire(self, event: Event, t: float) -> bool:
        prev = self.fsm.state
        rec = self.fsm.dispatch(event, timestamp=t)
        if rec is None:
            return False
        nxt = rec.next_state.value
        self.session.observe_event(prev.value, event.value, nxt)
        self.hold_since = None
        if self.csv is not None:
            self.writer.writerow([self.lap, f"{t:.2f}", prev.value, event.value, nxt, nxt == "COMPLETE",
                                  " ".join(self.session.lap.word)])
            self.csv.flush()
        if self.fsm.terminal:
            lap = self.session.finish_lap()
            self.notes.append(f"lap {self.lap}: w {'ACCEPTED' if lap.accepted else 'REJECTED'} "
                              f"(final state {nxt}, |w| = {len(lap.word)})")
        return True

    def new_lap(self) -> None:
        self.fsm = FlightStateMachine()
        self.session.start_lap()
        self.lap += 1
        self.home = None
        self.mission_t0 = None
        self.hold_since = None

    def update(self, bridge) -> None:
        h = bridge.host
        sim = h.sim
        a = sim.actuator
        v = sim.vehicle
        t = sim.t
        pos = v.s.pos
        agl = v.ground_down(pos[0], pos[1], pos[2]) - pos[2] if hasattr(v, "ground_down") else -pos[2]
        gs = math.hypot(v.s.vel[0], v.s.vel[1])
        armed = bool(a and a.armed)
        keys, self.keys = self.keys, []
        S = FlightState

        if "R" in keys:  # simulator reset: the word starts again
            self.new_lap()
            return
        if "T" in keys and self.fsm.terminal:
            self.new_lap()
        if not self.fsm.terminal:
            for k in keys:
                if k in UNSAFE_KEYS:
                    self.notes.append(f"unsafe_condition: {UNSAFE_KEYS[k]}")
                    self.fire(Event.UNSAFE_CONDITION, t)
                    return
            if a is not None and a.has("CRASH"):
                self.notes.append("unsafe_condition: collision detected (CRASH flag)")
                self.fire(Event.UNSAFE_CONDITION, t)
                return
            if self.mission_t0 is not None and t - self.mission_t0 > MISSION_TIMEOUT_S:
                self.fire(Event.TIMEOUT, t)
                return

        st = self.fsm.state
        if st is S.IDLE and "T" in keys:
            self.mission_t0 = t
            self.fire(Event.START, t)
        elif st is S.ARM and armed:
            self.home = (a.pos_ned[0], a.pos_ned[1])
            self.fire(Event.SYSTEM_READY, t)
        elif st is S.TAKEOFF and agl >= 2.0:
            self.fire(Event.TARGET_ALTITUDE_REACHED, t)
        elif st is S.HOVER:
            # 1.2 m/s: the real-time POS_HOLD hover sways ~0.8 m/s (finding F-9 in docs/sim/VALIDATION.md)
            if gs < 1.2 and abs(v.s.vel[2]) < 0.5:
                self.hold_since = self.hold_since if self.hold_since is not None else t
                if t - self.hold_since >= 1.0:
                    self.fire(Event.STABLE, t)
            else:
                self.hold_since = None
        elif st is S.NAVIGATE:
            pi = bridge.input
            lap_done = pi.demo_t0 is not None and (t - pi.demo_t0) / pi.demo_radius >= 2 * math.pi
            if "L" in keys or lap_done:
                self.notes.append("mission_complete: " + ("circle lap flown" if lap_done else "operator ended mission (L)"))
                self.fire(Event.MISSION_COMPLETE, t)
                self.enter_return_home(bridge)
            elif self.near_obstacle(h, pos, agl, 2.5):
                self.fire(Event.OBSTACLE_DETECTED, t)
        elif st is S.AVOID_OBSTACLE:
            if "L" in keys:
                self.notes.append("L ignored: delta(AVOID_OBSTACLE, mission_complete) is undefined")
            if not self.near_obstacle(h, pos, agl, 3.5):
                self.fire(Event.PATH_CLEAR, t)
        elif st is S.RETURN_HOME:
            p = h.pilot
            if a is not None and self.home is not None:
                p.sp_ned = (self.home[0], self.home[1], min(a.pos_ned[2], -3.0))
                if math.hypot(a.pos_ned[0] - self.home[0], a.pos_ned[1] - self.home[1]) < 1.5:
                    self.fire(Event.HOME_REACHED, t)
                    h.set_mode("LAND")  # output of the transition RETURN_HOME -> LAND
        elif st is S.LAND:
            if not armed or (agl < 0.3 and gs < 0.3):
                self.hold_since = self.hold_since if self.hold_since is not None else t
                if not armed or t - self.hold_since >= 1.0:
                    self.fire(Event.GROUND_CONTACT, t)
            else:
                self.hold_since = None

    @staticmethod
    def near_obstacle(h, pos, agl: float, radius: float) -> bool:
        """An obstacle (not the ground below) intersects a sphere of ``radius`` around the aircraft."""
        hit = h.world.sphere_contact(tuple(pos), radius)
        if hit is None:
            return False
        normal = hit[1]
        # A contact that pushes the aircraft straight up is the ground or a roof below it, not an obstacle
        # in its path (NED: up is -z). Counting it made the 2.5/3.5 m hysteresis chatter at 3-5 m height.
        return normal[2] > -0.9

    def enter_return_home(self, bridge) -> None:
        """Output of NAVIGATE --mission_complete--> RETURN_HOME: fly OFFBOARD to the take-off point."""
        h, a = bridge.host, bridge.host.sim.actuator
        bridge.input.demo_t0 = None
        if a is not None and self.home is not None:
            h.pilot.sp_ned = (self.home[0], self.home[1], min(a.pos_ned[2], -3.0))
            h.pilot.sp_yaw = 0.0
            h.set_mode("OFFBOARD")

    # ------------------------------------------------------------------ display
    def wants_l(self) -> bool:
        """L means 'mission_complete' (return home, then land) while the mission is navigating."""
        return self.fsm.state in (FlightState.NAVIGATE, FlightState.AVOID_OBSTACLE)

    def hud_lines(self) -> list[str]:
        s = self.fsm.state.value
        p = self.session.panel_lines()
        chain = " > ".join(f"[{x}]" if x == s else x for x in CHAIN)
        chain += "   |   " + ("[FAILSAFE]" if s == "FAILSAFE" else "FAILSAFE")
        verdict = ("ACCEPTING (w in L(M))" if s == "COMPLETE" else "REJECTING sink" if s == "FAILSAFE"
                   else "non-accepting")
        out = [
            f"== AUTOMATON  M=(Q,Sigma,delta,IDLE,{{COMPLETE}})  lap {self.lap}  state {s}  {verdict}",
            f"   {chain}",
            f"   last {p['DELTA']}    next valid symbols: {p['NFA_EXPECTS']}",
            f"   {p['WORD']}",
            f"   Thompson eps-NFA: {p['NFA_ACTIVE']}",
            f"   {p['KLEENE']};  {p['EQUIVALENCE']}",
            f"   pumping: {p['PUMPING']}   |   {p['STAR']}",
        ]
        out += [f"   > {n}" for n in self.notes[-2:]]
        return out

    def close(self) -> None:
        if self.csv is not None:
            self.csv.close()
            try:
                self.report_path.write_text(json.dumps(self.session.to_report(), indent=1, default=str),
                                            encoding="utf-8")
            except Exception:
                pass
