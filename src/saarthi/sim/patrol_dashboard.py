"""PRAHARI factory-patrol operator panel and live Theory-of-Computation panel."""

from __future__ import annotations

from collections.abc import Callable

import carb.input
import omni.appwindow
import omni.ui as ui

from saarthi.autonomy.fsm import FlightState
from saarthi.autonomy.patrol import HELD_KEY_VELOCITY, normalize_key
from saarthi.control import FlightCommand, button_command, keyboard_command


CYAN = 0xFFF5C931
GOLD = 0xFF31C9F5
GREEN = 0xFF48E080
RED = 0xFF4E65FF
ORANGE = 0xFF31A7FF
GREY = 0xFF7A808A
TEXT = 0xFFF0F4FA
MUTED = 0xFF9FA9B8

# Actions handled by the runner rather than the command authority.
TAKE_CONTROL, CAMERA, STOP_AFTER_LAP = "TAKE_CONTROL", "CAMERA", "STOP_AFTER_LAP"


class PatrolDashboard:
    """Two Kit windows. Buttons and keys only enqueue requests; they never fly the drone."""

    BUTTONS = (
        ("TAKE CONTROL", TAKE_CONTROL), ("RESUME AUTO", "AUTO"),
        ("HOLD", "HOLD"), ("MANUAL", "MANUAL"),
        ("RETURN HOME", "RETURN HOME"), ("LAND", "LAND"),
        ("CAMERA", CAMERA), ("STOP AFTER LAP", STOP_AFTER_LAP),
    )

    def __init__(self, enqueue: Callable[[FlightCommand | str], None]) -> None:
        self._enqueue = enqueue
        self.held_keys: set[str] = set()
        self._labels: dict[str, ui.Label] = {}
        self._state_labels: dict[str, ui.Label] = {}
        self._flight = ui.Window("PRAHARI | Factory Patrol", width=420, height=720, visible=True,
                                 dockPreference=ui.DockPreference.RIGHT_TOP)
        self._toc = ui.Window("PRAHARI | Theory of Computation", width=560, height=760, visible=True,
                              dockPreference=ui.DockPreference.LEFT_BOTTOM)
        self._build_flight()
        self._build_toc()
        self._input = carb.input.acquire_input_interface()
        self._keyboard = omni.appwindow.get_default_app_window().get_keyboard()
        self._subscription = self._input.subscribe_to_keyboard_events(self._keyboard, self._on_keyboard)

    # layout ------------------------------------------------------------------
    @staticmethod
    def _section(text: str) -> None:
        ui.Spacer(height=6)
        ui.Label(text, height=22, style={"color": GOLD, "font_size": 16})

    def _value(self, key: str, initial: str, *, width: int = 120, height: int = 20) -> None:
        with ui.HStack(height=height):
            ui.Label(key, width=width, style={"color": MUTED})
            self._labels[key] = ui.Label(initial, word_wrap=height > 20, style={"color": TEXT})

    def _line(self, key: str, initial: str, height: int = 20, color: int = TEXT) -> None:
        self._labels[key] = ui.Label(initial, word_wrap=True, height=height, style={"color": color})

    def _build_flight(self) -> None:
        with self._flight.frame:
            with ui.ScrollingFrame(vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED):
                with ui.VStack(spacing=3, height=0, style={"margin": 8}):
                    ui.Label("PRAHARI", height=34, style={"font_size": 26, "color": CYAN})
                    ui.Label("Old factory continuous patrol · operator takeover", height=22, style={"color": MUTED})
                    ui.Label("ORIGINAL FACTORY · APPROXIMATE STATIC COLLISIONS", height=20, style={"color": GOLD})
                    self._section("PATROL")
                    for key, value in (("LAP", "1"), ("FSM", "IDLE"), ("MODE", "DISARMED"), ("ARMED", "NO"),
                                       ("WAYPOINTS", "0 / 3"), ("AVOIDANCES", "0")):
                        self._value(key, value)
                    self._section("VEHICLE")
                    for key, value in (("POSITION", "0, 0, 0 m"), ("TARGET", "0, 0, 0 m"),
                                       ("SPEED", "0.00 m/s"), ("OBSTACLE", "-"), ("ENVELOPE", "PASS"),
                                       ("CAMERA", "OVERVIEW")):
                        self._value(key, value)
                    self._section("OPERATOR")
                    self._value("KEYS", "-")
                    self._value("STATUS", "Starting", height=40)
                    for first, second in zip(self.BUTTONS[::2], self.BUTTONS[1::2], strict=True):
                        with ui.HStack(height=32, spacing=4):
                            for label, request in (first, second):
                                ui.Button(label, clicked_fn=lambda request=request: self._request(request))
                    ui.Label(
                        "M take control (HOLD then MANUAL) · WASD move · X/Z climb/descend · "
                        "3 resume AUTO · 2/H hold · 1 MANUAL (rejected from AUTO: try it) · "
                        "R return home · L land · Space emergency hold · C camera",
                        word_wrap=True, height=72, style={"color": GREY},
                    )

    def _build_toc(self) -> None:
        with self._toc.frame:
            with ui.ScrollingFrame(vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED):
                with ui.VStack(spacing=3, height=0, style={"margin": 8}):
                    ui.Label("THEORY OF COMPUTATION · LIVE", height=30, style={"font_size": 21, "color": CYAN})
                    ui.Label("Computed from the deployed automata on every event; no illustrations.",
                             height=20, style={"color": MUTED})
                    self._section("DFA  M = (Q, Sigma, delta, q0=IDLE, F={COMPLETE})")
                    states = [state.value for state in FlightState]
                    for row in (states[:5], states[5:]):
                        with ui.HStack(height=22, spacing=6):
                            for name in row:
                                self._state_labels[name] = ui.Label(name, style={"color": GREY, "font_size": 13})
                    self._line("DELTA", "(no input yet)", color=CYAN)
                    self._line("WORD", "w = (empty word, epsilon)", height=40)
                    self._section("REGULAR EXPRESSION  ->  epsilon-NFA (live run)")
                    self._line("NFA_REGEX", "", height=40, color=TEXT)
                    self._line("NFA_ACTIVE", "")
                    self._value("expects next", "", width=110)
                    self._labels["NFA_EXPECTS"] = self._labels.pop("expects next")
                    self._section("KLEENE'S THEOREM  (regex = NFA = DFA)")
                    self._line("KLEENE", "", height=40)
                    self._line("EQUIVALENCE", "", color=GREEN)
                    self._section("PUMPING LEMMA  (x y^i z)")
                    self._line("PUMPING", "", height=40)
                    self._section("KLEENE STAR  (the patrol is L(M)*)")
                    self._line("STAR", "", height=40)
                    self._section("MEALY MACHINE  (command authority, output lambda)")
                    self._value("state", "DISARMED", width=110)
                    self._labels["MEALY_STATE"] = self._labels.pop("state")
                    self._line("MEALY_LAST", "(no command yet)", color=CYAN)
                    self._line("MEALY_STATS", "", height=40)
                    self._section("CHOMSKY HIERARCHY")
                    ui.Label("Type-3 (regular): L(M), and L(M)* by closure under star. "
                             "Finite memory suffices: no stack (PDA) or tape (TM) is needed to monitor this flight.",
                             word_wrap=True, height=40, style={"color": MUTED})

    # input -------------------------------------------------------------------
    def _request(self, request: str) -> None:
        if request in {TAKE_CONTROL, CAMERA, STOP_AFTER_LAP}:
            self._enqueue(request)
        else:
            self._enqueue(button_command(request))

    def _on_keyboard(self, event: object) -> bool:
        key = normalize_key(event.input.name)
        if event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            self.held_keys.discard(key)
            return True
        if event.type != carb.input.KeyboardEventType.KEY_PRESS:
            return True
        if key in HELD_KEY_VELOCITY:
            self.held_keys.add(key)
        if key == "M":
            self._enqueue(TAKE_CONTROL)
        elif key == "C":
            self._enqueue(CAMERA)
        else:
            try:
                self._enqueue(keyboard_command(key))
            except ValueError:
                pass
        return True

    # output ------------------------------------------------------------------
    def update(self, flight: dict[str, str], toc: dict[str, str], *, visited: set[str], current: str) -> None:
        for key, text in {**flight, **toc}.items():
            label = self._labels.get(key)
            if label is not None:
                label.text = text
        for name, label in self._state_labels.items():
            if name == current:
                color = RED if name == FlightState.FAILSAFE.value else CYAN
            elif name in visited:
                color = GREEN
            else:
                color = GREY
            label.style = {"color": color, "font_size": 13}
        equivalence = toc.get("EQUIVALENCE", "")
        self._labels["EQUIVALENCE"].style = {"color": GREEN if "PROVED" in equivalence else RED}
        envelope = flight.get("ENVELOPE", "PASS")
        self._labels["ENVELOPE"].style = {"color": GREEN if envelope == "PASS" else ORANGE}

    def close(self) -> None:
        if self._subscription is not None:
            self._input.unsubscribe_to_keyboard_events(self._keyboard, self._subscription)
            self._subscription = None
        self._flight.visible = False
        self._toc.visible = False
