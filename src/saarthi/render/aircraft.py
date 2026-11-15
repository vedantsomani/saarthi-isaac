"""Procedural Tarot Iron Man 650-style quadcopter model (VISUAL APPROXIMATION).

Dimensions follow the provisional airframe config (arm radius, prop diameter, hub height,
gear contact points), so what you see matches what the physics simulates. Component shapes
(plates, motors, battery, FC enclosure, camera gimbal, parachute pod) are generic: the
FC box does not represent the real Saarthi PCB layout. Replace with a CAD-derived mesh when
available (see docs/sim/ASSETS.md).

Model axes: +Y forward, +X right, +Z up (Panda). Body FRD (x,y,z) -> model (y=x, x=y, z=-z).
"""
from __future__ import annotations

import math

from panda3d.core import NodePath, TransparencyAttrib

from saarthi.simcore.vehicle import AircraftParams

from .geometry import MeshBuilder, box, cylinder, ellipsoid
from .textures import texture


def frd_to_model(p):
    return (p[1], p[0], -p[2])


class AircraftView:
    def __init__(self, parent: NodePath, params: AircraftParams, *, parachute: bool = True) -> None:
        self.params = params
        self.root = parent.attachNewNode("aircraft")
        body = self.root.attachNewNode("body")
        carbon = MeshBuilder("carbon")
        # Centre plates and standoffs.
        box(carbon, (0, 0, 0.035), (0.20, 0.20, 0.004))
        box(carbon, (0, 0, -0.005), (0.20, 0.20, 0.004))
        # Arms: carbon tubes from the hub to each motor (approximated by square tubes).
        self.rotor_nodes = []
        for rot in params.rotors:
            mx, my, mz = frd_to_model((rot.x, rot.y, rot.z))
            angle = math.degrees(math.atan2(my, mx))
            length = math.hypot(mx, my)
            arm = MeshBuilder("arm")
            box(arm, (length / 2, 0, 0.015), (length, 0.025, 0.025))
            arm_np = arm.node()
            arm_np.setTexture(texture("carbon"), 1)
            arm_np.reparentTo(body)
            arm_np.setH(angle)
        carbon_np = carbon.node()
        carbon_np.setTexture(texture("carbon"), 1)
        carbon_np.reparentTo(body)
        metal = MeshBuilder("metal")
        red = MeshBuilder("anodised")
        for rot in params.rotors:
            mx, my, mz = frd_to_model((rot.x, rot.y, rot.z))
            cylinder(metal, mx, my, 0.024, 0.028, mz - 0.012, segments=18, color=(0.7, 0.7, 0.72, 1))   # stator can
            cylinder(red, mx, my, 0.026, mz - 0.012, mz - 0.002, segments=18, color=(0.75, 0.12, 0.10, 1))  # bell
        # Landing gear (skids under the contact points).
        gear = MeshBuilder("gear")
        pts = [frd_to_model(p) for p in params.contact_points]
        for x, y, z in pts:
            cylinder(gear, x, y, 0.008, z, 0.0, segments=10, color=(0.15, 0.15, 0.16, 1))
        for side in (-1, 1):
            xs = [p for p in pts if math.copysign(1, p[0]) == side]
            if len(xs) == 2:
                (x0, y0, z0), (x1, y1, _) = xs
                box(gear, (x0, (y0 + y1) / 2, z0 + 0.006), (0.016, abs(y1 - y0) + 0.06, 0.012), color=(0.15, 0.15, 0.16, 1))
        # Battery (6S 10 Ah block) under the plates, FC enclosure on top, camera gimbal at the front.
        box(metal, (0, 0, -0.045), (0.07, 0.17, 0.065), color=(0.20, 0.30, 0.55, 1))
        box(metal, (0, -0.01, 0.060), (0.10, 0.12, 0.045), color=(0.18, 0.18, 0.2, 1))
        box(metal, (0, 0.13, -0.035), (0.05, 0.035, 0.04), color=(0.08, 0.08, 0.09, 1))
        ellipsoid(metal, (0, 0.152, -0.035), (0.012, 0.004, 0.012), color=(0.05, 0.1, 0.2, 1))
        if parachute:
            cylinder(red, 0, -0.07, 0.045, 0.085, 0.175, segments=20, color=(0.95, 0.55, 0.08, 1))
        for mb in (metal, red, gear):
            mb.node().reparentTo(body)
        # Propellers: blades + motion-blur disc, spun from rotor speed each frame.
        prop_r = params.prop_radius
        for i, rot in enumerate(params.rotors):
            mx, my, mz = frd_to_model((rot.x, rot.y, rot.z))
            hub = self.root.attachNewNode(f"rotor{i}")
            hub.setPos(mx, my, mz)
            blades = MeshBuilder("blades")
            box(blades, (0, 0, 0.004), (2 * prop_r, 0.032, 0.004), color=(0.1, 0.1, 0.11, 1))
            blades_np = blades.node()
            blades_np.setTexture(texture("carbon"), 1)
            blades_np.reparentTo(hub)
            disc = MeshBuilder("disc")
            cylinder(disc, 0, 0, prop_r, 0.003, 0.005, segments=40, caps=True, color=(0.12, 0.12, 0.13, 0.22))
            disc_np = disc.node()
            disc_np.setTransparency(TransparencyAttrib.MAlpha)
            disc_np.setDepthWrite(False)
            disc_np.reparentTo(hub)
            disc_np.hide()
            self.rotor_nodes.append((hub, blades_np, disc_np, rot.direction))
        self.angles = [0.0] * 4
        self.body = body

    def update(self, pos_enu, hpr, rotor_omega, dt: float) -> None:
        self.root.setPos(*pos_enu)
        self.root.setHpr(*hpr)
        for i, (hub, blades, disc, direction) in enumerate(self.rotor_nodes):
            w = rotor_omega[i]
            # CCW seen from above (+1) is +heading in Panda.
            self.angles[i] = (self.angles[i] + math.degrees(w * dt) * direction) % 360.0
            hub.setH(self.angles[i])
            fast = w > 150.0  # above ~1400 rpm a display frame cannot resolve the blades
            if fast:
                blades.hide(); disc.show()
            else:
                blades.show(); disc.hide()
