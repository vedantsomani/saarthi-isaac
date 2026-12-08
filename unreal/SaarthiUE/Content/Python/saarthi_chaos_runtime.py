"""Unreal-owned rigid body. Only initial placement/reset may write the transform."""
import math

import unreal


def finite_vector(value, size=3):
    return (isinstance(value, (list, tuple)) and len(value) == size
            and all(type(x) in (int, float) and math.isfinite(x) for x in value))


def inertia_scale(current, target, previous):
    """Invert UE 5.8 ScaleInertia for our axis-aligned, unwelded collision box.

    InertiaTensorScale scales equivalent shape dimensions, not tensor entries.
    Engine/Private/PhysicsEngine/BodyUtils.cpp uses bInertiaScaleIncludeMass=False.
    For diagonal I, the second moment about coordinate i is sum(I)/2 - I[i].
    """
    if not all(finite_vector(v) and min(v) > 0 for v in (current, target, previous)):
        raise ValueError("invalid Chaos inertia or scale")
    source = [sum(current) / 2 - x for x in current]
    desired = [sum(target) / 2 - x for x in target]
    if min(source + desired) <= 0:
        raise ValueError("Chaos inertia must describe a non-degenerate physical body")
    return [previous[i] * math.sqrt(desired[i] / source[i]) for i in range(3)]


class ChaosBody:
    def __init__(self, actor, world, log):
        self.actor, self.world, self.log = actor, world, log
        self.body = actor.static_mesh_component
        self.epoch = None
        self.seq = 0
        self.suspended = False
        self.saved_velocity = None
        self.last_mass = None
        self.physics_time = 0.0

    def reset(self, command):
        c = self.body
        c.set_simulate_physics(False)
        q = command["spawn_q"]
        self.actor.set_actor_location_and_rotation(
            unreal.Vector(*command["spawn_cm"]), unreal.Quat(q[1], q[2], q[3], q[0]).rotator(), False, True)
        c.set_collision_profile_name("PhysicsActor")
        c.set_enable_gravity(True)
        c.set_linear_damping(0.0)
        c.set_angular_damping(0.0)  # aero damping is already included in the supplied wrench
        c.set_mass_override_in_kg("None", command["mass_kg"], True)
        # Match the declared airframe inertia instead of the collision proxy's inertia.
        c.set_simulate_physics(True)
        current = c.get_inertia_tensor()
        target = command["inertia_kg_cm2"]
        if min(current.x, current.y, current.z) <= 0:
            raise RuntimeError("Chaos collision body has no usable inertia; rebuild this level")
        bi = c.get_editor_property("body_instance")
        old = bi.get_editor_property("inertia_tensor_scale")
        scale = inertia_scale([current.x, current.y, current.z], target, [old.x, old.y, old.z])
        bi.set_editor_property("inertia_tensor_scale", unreal.Vector(*scale))
        bi.set_editor_property("use_ccd", True)
        c.set_editor_property("body_instance", bi)
        c.set_mass_override_in_kg("None", command["mass_kg"], True)
        self.verify_mass_properties(command)
        c.set_physics_linear_velocity(unreal.Vector(0, 0, 0))
        c.set_physics_angular_velocity_in_radians(unreal.Vector(0, 0, 0))
        if not c.is_simulating_physics():
            raise RuntimeError("Chaos did not start; the drone needs simple collision geometry")
        self.epoch, self.seq = command["epoch"], 0
        self.physics_time = 0.0
        self.last_mass = command["mass_kg"]
        self.suspended, self.saved_velocity = False, None
        self.log(f"CHAOS active epoch={self.epoch} mass={self.last_mass:.3f} kg inertia={c.get_inertia_tensor()}")

    def verify_mass_properties(self, command):
        measured = self.body.get_inertia_tensor()
        actual = [self.body.get_mass(), measured.x, measured.y, measured.z]
        expected = [command["mass_kg"], *command["inertia_kg_cm2"]]
        if not all(math.isfinite(x) and math.isclose(x, y, rel_tol=.01, abs_tol=1e-5)
                   for x, y in zip(actual, expected)):
            self.body.set_simulate_physics(False)
            raise RuntimeError(f"Chaos mass/inertia mismatch: actual={actual}, expected={expected}; "
                               "flight stopped. Use --physics core until the body setup is corrected")

    def apply(self, command, age, dt):
        for key, size in (("spawn_cm", 3), ("spawn_q", 4), ("force", 3), ("torque", 3), ("inertia_kg_cm2", 3)):
            if not finite_vector(command.get(key), size):
                raise ValueError(f"invalid Chaos command {key}")
        if not math.isfinite(command["mass_kg"]) or command["mass_kg"] <= 0:
            raise ValueError("invalid Chaos mass")
        if self.epoch != command["epoch"]:
            self.reset(command)
        suspended = command.get("paused", False) or age > 0.25
        if suspended != self.suspended:
            if suspended:
                self.saved_velocity = (self.body.get_physics_linear_velocity(),
                                       self.body.get_physics_angular_velocity_in_radians())
                self.body.set_simulate_physics(False)
                self.log("Chaos paused (operator or bridge timeout)")
            else:
                self.body.set_simulate_physics(True)
                self.body.set_physics_linear_velocity(self.saved_velocity[0])
                self.body.set_physics_angular_velocity_in_radians(self.saved_velocity[1])
                self.log("Chaos resumed")
            self.suspended = suspended
        if not suspended:
            self.physics_time += min(max(dt, 0.0), 1/30)
            if command["mass_kg"] != self.last_mass:
                self.body.set_mass_override_in_kg("None", command["mass_kg"], True)
                self.verify_mass_properties(command)
                self.last_mass = command["mass_kg"]
            self.body.add_force(unreal.Vector(*command["force"]))
            self.body.add_torque_in_radians(unreal.Vector(*command["torque"]))

    def feedback(self):
        if self.epoch is None or self.suspended:
            return None
        p = self.actor.get_actor_location()
        q = self.actor.get_actor_transform().rotation
        v = self.body.get_physics_linear_velocity()
        w = self.body.get_physics_angular_velocity_in_radians()
        origin, extent = self.actor.get_actor_bounds(True)
        support = unreal.SystemLibrary.line_trace_single(
            self.world, origin, unreal.Vector(origin.x,origin.y,origin.z-extent.z-3.),
            unreal.TraceTypeQuery.TRACE_TYPE_QUERY1, False, [self.actor], unreal.DrawDebugTrace.NONE)
        self.seq += 1
        return {"epoch": self.epoch, "seq": self.seq,
                "time_s": self.physics_time,
                "pos_cm": [p.x, p.y, p.z], "q_wxyz": [q.w, q.x, q.y, q.z],
                "vel_cm_s": [v.x, v.y, v.z], "omega_world_rad_s": [w.x, w.y, w.z],
                "on_ground": support is not None and abs(v.z) < 30.}
