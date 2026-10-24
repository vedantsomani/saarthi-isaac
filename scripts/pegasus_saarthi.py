#!/usr/bin/env python
"""Pegasus Simulator app: Iris driven by the Saarthi flight core instead of PX4.

Run with the Python of an Isaac Sim 5.1 install that has the Pegasus extension:

    <isaac-sim-5.1>/python.bat scripts/pegasus_saarthi.py --link inprocess --mission
    <isaac-sim-5.1>/python.bat scripts/pegasus_saarthi.py --link udp            # firmware/build/fc_sitl
    <isaac-sim-5.1>/python.bat scripts/pegasus_saarthi.py --link serial --serial-port COM5   # your board (HIL)

--environment accepts a Pegasus environment name or a USD path (e.g. the factory
logs/old_factory_isaac/factory_physics.usda). Requires firmware/build (run
scripts/build_firmware.py first). Structure follows Pegasus' examples/1_px4_single_vehicle.py.
"""

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--link", choices=("inprocess", "udp", "serial"), default="inprocess")
parser.add_argument("--serial-port", default="COM5")
parser.add_argument("--baudrate", type=int, default=2_000_000)
parser.add_argument("--environment", default="Default Environment")
parser.add_argument("--robot", default="Iris", help="Pegasus ROBOTS key; airframe.yaml must describe it")
parser.add_argument("--mission", action="store_true", help="fly the PRAHARI FSM companion mission")
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless})

import carb  # noqa: E402
import omni.timeline  # noqa: E402
from omni.isaac.core.world import World  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from saarthi.fcsim.pegasus_backend import (  # noqa: E402
    SaarthiFirmwareBackend, SaarthiFirmwareBackendConfig, mission_companion,
)


def main() -> None:
    timeline = omni.timeline.get_timeline_interface()
    pg = PegasusInterface()
    pg._world = World(**pg._world_settings)
    world = pg.world
    environment = SIMULATION_ENVIRONMENTS.get(args.environment, args.environment)
    pg.load_environment(str(environment))

    companion = mission_companion() if args.mission else None
    backend = SaarthiFirmwareBackend(SaarthiFirmwareBackendConfig({
        "link": args.link, "serial_port": args.serial_port, "baudrate": args.baudrate, "companion": companion,
    }))
    config = MultirotorConfig()
    config.backends = [backend]
    Multirotor("/World/quadrotor", ROBOTS[args.robot], 0, [0.0, 0.0, 0.07],
               Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=config)
    world.reset()
    timeline.play()
    while simulation_app.is_running():
        world.step(render=not args.headless)
        if companion is not None and companion.fsm.terminal and backend.time - companion.entered > 2.0:
            carb.log_warn(f"Saarthi mission finished: {companion.fsm.state.value} {companion.summary(backend.view)['word']}")
            break
    timeline.stop()
    backend.stop()
    simulation_app.close()


if __name__ == "__main__":
    main()
