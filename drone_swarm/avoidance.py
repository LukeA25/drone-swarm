"""Collision avoidance strategies for simulated formation transitions."""
from time import perf_counter_ns

import numpy as np
from .model import MAX_ACCEL, MAX_SPEED, limit
from .simulation import SAFE, simulate

METHODS = ("baseline", "centralized", "reactive", "hybrid")


class PlanningError(RuntimeError):
    """The planner could not find a schedule within its search limits."""


def schedule_paths(start, target, dt):
    """Try staggered starts on fixed paths, prioritizing longer moves."""
    horizon = 30
    steps = int(horizon / dt)
    paths = []
    for origin, goal in zip(start, target):
        path, arrival = simulate(origin[None, :], goal[None, :], dt, horizon)
        if arrival is None:
            raise PlanningError("A nominal path did not settle")
        paths.append(path[:, 0])

    priority = np.argsort(-np.linalg.norm(target - start, axis=1), kind="stable")
    orders = [priority, priority[::-1], np.arange(len(start))]
    for order in orders:
        schedule = _schedule_in_order(paths, order, steps, dt)
        if schedule is not None:
            return schedule
    raise PlanningError("No schedule found in three priority orders")


def _schedule_in_order(paths, order, steps, dt):
    scheduled = np.empty((steps + 1, len(paths), 3))
    completed = []
    times = np.arange(steps + 1)
    longest = 0
    for drone in order:
        path = paths[drone]
        others = scheduled[:, completed]
        for delay in range(0, round(8 / dt) + 1, max(1, round(0.15 / dt))):
            if delay + len(path) > steps + 1:
                break
            candidate = path[np.clip(times - delay, 0, len(path) - 1)]
            relative = candidate[:, None, :] - others
            first = relative[:-1]
            change = np.diff(relative, axis=0)
            squared = np.sum(change**2, axis=2)
            fraction = np.divide(-np.sum(first * change, axis=2), squared,
                                 out=np.zeros_like(squared), where=squared > 0)
            closest = first + np.clip(fraction, 0, 1)[..., None] * change
            if np.all(np.sum(closest**2, axis=2) >= SAFE**2):
                scheduled[:, drone] = candidate
                completed.append(drone)
                longest = max(longest, delay + len(path))
                break
        if not completed or completed[-1] != drone:
            return None
    return scheduled[:longest]


def avoidance_acceleration(position, velocity):
    """Predict close approaches and steer nearby agents apart."""
    first, second = np.triu_indices(len(position), k=1)
    relative = position[first] - position[second]
    motion = velocity[first] - velocity[second]
    correction = pairwise_corrections(relative, motion)
    acceleration = np.zeros_like(position)
    np.add.at(acceleration, first, correction)
    np.add.at(acceleration, second, -correction)
    return acceleration


def pairwise_corrections(relative, motion, *, trigger_distance=1.05):
    """Compute the repulsive contribution from each observed relative state."""
    speed_squared = np.sum(motion**2, axis=1)
    closing = -np.sum(relative * motion, axis=1)
    ahead = np.clip(closing / np.maximum(speed_squared, 1e-12), 0, 0.8)
    predicted = relative + ahead[:, None] * motion
    gap = np.linalg.norm(predicted, axis=1)
    active = (gap < trigger_distance) & ((closing > 0.05) | (gap < SAFE))
    # At a symmetric head-on crossing, choose a perpendicular direction.
    side = np.cross(motion, [0., 0., 1.])
    vertical = np.linalg.norm(side, axis=1) < 1e-8
    side[vertical] = np.cross(motion[vertical], [0., 1., 0.])
    head_on = gap < 1e-8
    predicted[head_on] = side[head_on]
    direction = predicted / np.maximum(np.linalg.norm(predicted, axis=1, keepdims=True), 1e-12)
    strength = np.where(active, 4 * np.maximum(trigger_distance - gap, 0), 0.)
    return direction * strength[:, None]


def execute(start, target, dt, method, reference=None, impulse=None, update_times=None):
    """Simulate one transition and return sampled positions and settling time."""
    if method == "baseline" and impulse is None:
        return simulate(start, target, dt, update_times=update_times)

    position = start.copy()
    velocity = np.zeros_like(start)
    history = [position]
    settled = 0
    for step in range(round(30 / dt)):
        if impulse is not None and step == round(1 / dt):
            velocity = limit(velocity + impulse, MAX_SPEED)
        if update_times is not None:
            before = perf_counter_ns()
        if reference is not None and step + 1 < len(reference):
            desired_position = reference[step]
            desired_velocity = (reference[step] - reference[max(0, step - 1)]) / dt
            next_velocity = (reference[step + 1] - desired_position) / dt
            acceleration = (next_velocity - desired_velocity) / dt
            acceleration += 4 * (desired_position - position) + 3 * (desired_velocity - velocity)
        else:
            acceleration = limit(target - position - 2 * velocity, MAX_ACCEL)
        if method in ("reactive", "hybrid"):
            acceleration += avoidance_acceleration(position, velocity)
        velocity = limit(velocity + dt * limit(acceleration, MAX_ACCEL), MAX_SPEED)
        position = position + dt * velocity
        if update_times is not None:
            update_times.append(perf_counter_ns() - before)
        history.append(position)
        within = (np.linalg.norm(position - target, axis=1).max() <= 0.1
                  and np.linalg.norm(velocity, axis=1).max() <= 0.1)
        settled = settled + 1 if within else 0
        if (settled - 1) * dt >= 0.5:
            return np.array(history), (step + 1) * dt
    return np.array(history), None
