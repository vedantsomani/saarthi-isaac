"""Isaac/Kit UI and keyboard adapter for the shared PRAHARI command API."""

from __future__ import annotations

from collections.abc import Callable

import carb.input
import omni.appwindow
import omni.ui as ui

from saarthi.autonomy.fsm import FlightState
from saarthi.autonomy.patrol import normalize_key
from saarthi.control import FlightCommand, button_command, keyboard_command
from saarthi.demo import DashboardSnapshot
from saarthi.demo.visual_model import NodeStatus, automaton_rows, node_status, transition_text


# omni.ui colors are 0xAABBGGRR.
_NODE_FILL = {
    NodeStatus.CURRENT: 0xFF60C830, NodeStatus.VISITED: 0xFF405518,
    NodeStatus.PENDING: 0xFF382F2A, NodeStatus.FAULT: 0xFF3030E0,
}
_NODE_TEXT = {
    NodeStatus.CURRENT: 0xFF101418, NodeStatus.VISITED: 0xFFE8EEF8,
    NodeStatus.PENDING: 0xFF8F99A8, NodeStatus.FAULT: 0xFFFFFFFF,
}


class PrahariDashboard:
    """Visible command panel; it never mutates flight state directly."""

    BUTTONS = (
        "ARM", "TAKEOFF", "MANUAL", "HOLD", "AUTO",
        "TRIGGER GNSS DENIAL", "RESTORE GNSS", "INJECT GUST",
        "RETURN HOME", "LAND",
    )

    def __init__(
        self,
        enqueue: Callable[[FlightCommand], None],
        *,
        interactive_controls: bool,
    ) -> None:
        self._enqueue = enqueue
        self._interactive_controls = bool(interactive_controls)
        self._labels: dict[str, ui.Label] = {}
        self._automaton_rows = automaton_rows()
        self._node_widgets: dict[FlightState, tuple[ui.Rectangle, ui.Label]] = {}
        self._fsm_state = FlightState.IDLE
        self._visited: set[FlightState] = {FlightState.IDLE}
        self._window = ui.Window(
            "PRAHARI | Bennett Flight Operations",
            width=410,
            height=760,
            visible=True,
            dockPreference=ui.DockPreference.RIGHT_TOP,
        )
        self._build()
        self._input = None
        self._keyboard = None
        self._keyboard_subscription = None
        if self._interactive_controls:
            self._input = carb.input.acquire_input_interface()
            self._keyboard = omni.appwindow.get_default_app_window().get_keyboard()
            self._keyboard_subscription = self._input.subscribe_to_keyboard_events(
                self._keyboard,
                self._on_keyboard,
            )

    @staticmethod
    def _section(text: str) -> None:
        ui.Spacer(height=5)
        ui.Label(
            text,
            height=24,
            style={"color": 0xFF7FE6FF, "font_size": 17},
        )

    def _value(self, key: str, initial: str) -> None:
        with ui.HStack(height=22):
            ui.Label(key, width=155, style={"color": 0xFF9FA9B8})
            self._labels[key] = ui.Label(initial, style={"color": 0xFFF0F4FA})

    def _build(self) -> None:
        with self._window.frame:
            with ui.ScrollingFrame(
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
            ):
                with ui.VStack(spacing=4, height=0, style={"margin": 8}):
                    ui.Label(
                        "PRAHARI",
                        height=36,
                        style={"font_size": 27, "color": 0xFF31C9F5},
                    )
                    ui.Label(
                        "Provably Robust Autonomous Hybrid Aerial Resilience Interface",
                        word_wrap=True,
                        height=42,
                        style={"color": 0xFFB9C3D2},
                    )
                    ui.Label(
                        "BENNETT UNIVERSITY · OSM BOUNDARY + APPROXIMATE MASSES",
                        word_wrap=True,
                        height=32,
                        style={"color": 0xFFFFC45A},
                    )
                    ui.Label(
                        (
                            "OPERATOR CONTROLS ENABLED"
                            if self._interactive_controls
                            else "DETERMINISTIC AUTO-STORY · CONTROLS LOCKED"
                        ),
                        word_wrap=True,
                        height=28,
                        style={"color": 0xFF7FE6FF},
                    )
                    self._section("FLIGHT AUTOMATON  delta(q, a)")
                    self._build_automaton()
                    self._section("FLIGHT")
                    for key, value in (
                        ("FSM", "IDLE"), ("MODE", "DISARMED"),
                        ("ARMED", "NO"), ("POSITION", "0, 0, 0 m"),
                        ("TARGET", "0, 0, 0 m"), ("ROUTE", "0 / 5"),
                        ("SHIELD", "PASS"), ("INTERVENTIONS", "0"),
                    ):
                        self._value(key, value)
                    self._section("BELIEF & SAFETY")
                    for key, value in (
                        ("GNSS", "AVAILABLE"), ("COVARIANCE", "0.000 m²"),
                        ("ESTIMATOR", "GOOD"), ("FLOW QUALITY", "0.00"),
                    ):
                        self._value(key, value)
                    self._section("WEATHER & INSPECTION")
                    for key, value in (
                        ("WEATHER", "LOADING"), ("WIND", "0.0 m/s"),
                        ("GUST", "0.0 m/s"), ("FINDINGS", "0"),
                        ("STATUS", "Ready"),
                    ):
                        self._value(key, value)
                    self._section("COMMANDS")
                    for first, second in zip(self.BUTTONS[::2], self.BUTTONS[1::2], strict=True):
                        with ui.HStack(height=32, spacing=4):
                            ui.Button(
                                first,
                                enabled=self._interactive_controls,
                                clicked_fn=lambda label=first: self._enqueue(button_command(label)),
                            )
                            ui.Button(
                                second,
                                enabled=self._interactive_controls,
                                clicked_fn=lambda label=second: self._enqueue(button_command(label)),
                            )
                    ui.Label(
                        "Keys: T takeoff · 1 manual · 2/H hold · 3 auto · WASD/XZ motion · R RTL · L land · Space emergency hold",
                        word_wrap=True,
                        height=52,
                        style={"color": 0xFF8F99A8},
                    )

    def _build_automaton(self) -> None:
        """One row per FSM state, taken from the transition table; colored by status."""

        for row in self._automaton_rows:
            with ui.ZStack(height=20):
                fill = ui.Rectangle(style={
                    "background_color": _NODE_FILL[NodeStatus.PENDING], "border_radius": 3,
                })
                with ui.HStack():
                    ui.Spacer(width=8 + 22 * row.indent)
                    name = ui.Label(
                        row.state.value, width=128,
                        style={"color": _NODE_TEXT[NodeStatus.PENDING]},
                    )
                    ui.Label(
                        f"<- {row.entry}",
                        style={"color": 0xFFB9C3D2, "font_size": 13},
                    )
            self._node_widgets[row.state] = (fill, name)
        self._labels["LAST DELTA"] = ui.Label(
            "no transition yet", word_wrap=True, height=34, style={"color": 0xFF7FE6FF},
        )

    def _update_automaton(self, state: FlightState) -> None:
        if state is not self._fsm_state:
            self._labels["LAST DELTA"].text = transition_text(self._fsm_state, state)
            self._fsm_state = state
            self._visited.add(state)
        visited = frozenset(self._visited)
        for row in self._automaton_rows:
            status = node_status(row.state, state, visited)
            fill, name = self._node_widgets[row.state]
            fill.style = {"background_color": _NODE_FILL[status], "border_radius": 3}
            name.style = {"color": _NODE_TEXT[status]}

    def _on_keyboard(self, event: object) -> bool:
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            # carb names digits KEY_1..KEY_3; the shared table uses 1..3.
            name = normalize_key(event.input.name)
            try:
                self._enqueue(keyboard_command(name))
            except ValueError:
                pass
        return True

    def update(self, snapshot: DashboardSnapshot) -> None:
        p, target = snapshot.position_enu_m, snapshot.target_enu_m
        values = {
            "FSM": snapshot.fsm_state.value,
            "MODE": snapshot.control_mode.value,
            "ARMED": "YES" if snapshot.armed else "NO",
            "POSITION": f"{p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f} m",
            "TARGET": f"{target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f} m",
            "ROUTE": f"{snapshot.route_points_reached} / {snapshot.route_point_count}",
            "GNSS": snapshot.gnss_state.value,
            "COVARIANCE": f"{snapshot.covariance_trace_m2:.3f} m²",
            "ESTIMATOR": snapshot.estimator_health.value,
            "FLOW QUALITY": f"{snapshot.flow_quality:.2f}",
            "SHIELD": snapshot.shield_decision.value,
            "INTERVENTIONS": str(snapshot.shield_interventions),
            "WEATHER": snapshot.weather_source,
            "WIND": f"{snapshot.wind_speed_mps:.1f} m/s",
            "GUST": f"{snapshot.gust_mps:.1f} m/s",
            "FINDINGS": str(snapshot.findings),
            "STATUS": snapshot.status,
        }
        for key, text in values.items():
            self._labels[key].text = text
        self._update_automaton(snapshot.fsm_state)
        gnss_color = 0xFF48E080 if snapshot.gnss_state.value == "AVAILABLE" else 0xFF4E65FF
        self._labels["GNSS"].style = {"color": gnss_color}
        shield_color = 0xFF48E080 if snapshot.shield_decision.value == "PASS" else 0xFF31A7FF
        self._labels["SHIELD"].style = {"color": shield_color}

    def close(self) -> None:
        if self._keyboard_subscription is not None:
            assert self._input is not None
            assert self._keyboard is not None
            self._input.unsubscribe_to_keyboard_events(
                self._keyboard,
                self._keyboard_subscription,
            )
            self._keyboard_subscription = None
        self._window.visible = False
