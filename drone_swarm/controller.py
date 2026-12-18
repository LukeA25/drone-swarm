"""Formation requests over a simulated shared link."""
from collections import deque
from dataclasses import dataclass
from struct import Struct
from time import perf_counter_ns

import numpy as np

from .avoidance import PlanningError, pairwise_corrections, schedule_paths
from .model import MAX_ACCEL, MAX_SPEED, limit
from .planner import assign_targets, formation3d
from .simulation import SAFE, metrics

DT = .05
HEADER = Struct("<BHI")  # type, sender, request or sample sequence
STATE = Struct("<d6f")  # sample time, position, velocity
START = Struct("<d")
LINKS = {"fast": (2_000_000, .005), "delayed": (1_000_000, .080),
         "constrained": (250_000, .080), "saturated": (125_000, .080)}
METHODS = ("centralized", "onboard")


class Link:
    """Reliable FIFO shared channel with one serialization per broadcast."""

    def __init__(self, profile):
        self.bitrate, self.delay = LINKS[profile]
        self.available = 0.
        self.traffic = {}

    def send(self, kind, at, size=0):
        size += HEADER.size
        self.traffic[kind] = self.traffic.get(kind, 0) + size
        self.available = max(self.available, at) + size * 8 / self.bitrate
        return self.available + self.delay

    def connect(self, count):
        hello = self.send("discover", 0.)
        replies = max(self.send("join", hello) for _ in range(count))
        announced = self.send("register", replies)
        return max(self.send("register_ack", announced) for _ in range(count))


class Inbox:
    """Local cache of state samples delivered over the shared radio."""

    def __init__(self, count):
        self.samples = np.zeros((count, 6))
        self.timestamps = np.full(count, -np.inf)

    def receive(self, sender, sampled_at, state):
        self.samples[sender] = state
        self.timestamps[sender] = sampled_at

    def correction(self, drone, position, velocity, now, *, trigger_distance=1.05):
        ages = now - self.timestamps
        valid = (ages <= .5) & (ages >= 0.)
        valid[drone] = False
        states = self.samples[valid]
        estimated = states[:, :3] + ages[valid, None] * states[:, 3:]
        relative = position - estimated
        near = np.linalg.norm(relative, axis=1) <= 4.
        return pairwise_corrections(
            relative[near], velocity - states[near, 3:], trigger_distance=trigger_distance
        ).sum(axis=0)


class PeerTelemetry:
    """Deliver state broadcasts to a separate inbox for each drone."""

    def __init__(self, link, count):
        self.link = link
        self.inboxes = [Inbox(count) for _ in range(count)]
        self.pending = deque()
        self.max_delivery_delay = 0.

    def broadcast(self, now, position, velocity):
        for sender, state in enumerate(np.column_stack((position, velocity))):
            packet = STATE.pack(now, *state)
            delivered = self.link.send("state", now, len(packet))
            self.max_delivery_delay = max(self.max_delivery_delay, delivered - now)
            self.pending.append((delivered, sender, packet))

    def deliver(self, now):
        while self.pending and self.pending[0][0] <= now:
            _, sender, packet = self.pending.popleft()
            sampled_at, *state = STATE.unpack(packet)
            for inbox in self.inboxes:
                inbox.receive(sender, sampled_at, state)


@dataclass
class Outcome:
    summary: dict
    events: dict
    history: np.ndarray
    target: np.ndarray


def request_formation(start, formation, method, profile, *, slots=None, planner=schedule_paths,
                      onboard_compute_delay_s=0.):
    """Run a request from stationary poses and return timing, traffic, and trajectories."""
    if method not in METHODS:
        raise ValueError(f"Unknown method {method!r}")
    if not 0. <= onboard_compute_delay_s <= DT:
        raise ValueError("Onboard compute delay must be between zero and one control period.")
    link = Link(profile)
    count = len(start)
    connected = link.connect(count)
    # A persistent network is already connected when the operator issues the request.
    link.available = 0.
    setup_bytes = sum(link.traffic.values())
    link.traffic.clear()
    begin = perf_counter_ns()
    target = assign_targets(start, formation3d(formation) if slots is None else slots, "minimum")
    assignment = (perf_counter_ns() - begin) / 1e9

    planning = 0.
    reference = None
    if method == "centralized":
        begin = perf_counter_ns()
        try:
            reference = planner(start, target, DT)
        except PlanningError:
            pass
        planning = (perf_counter_ns() - begin) / 1e9

    summary = dict(method=method, link=profile, drones=count, connection_s=connected,
                   connection_bytes=setup_bytes, assignment_s=assignment, planning_s=planning)
    events = dict(connected_after_startup_s=connected, request_s=0., assignment_s=assignment,
                  planning_finished_s=assignment + planning)
    if method == "centralized" and reference is None:
        summary.update(status="planning_failed", command_bytes=0, telemetry_bytes=0)
        return Outcome(summary, events, start[None], target)

    # Stage every command, await readiness, then commit a shared future start.
    # Each central command contains goal + float32 XYZ at each fixed-period sample.
    command_size = 12 if reference is None else 12 + 4 + 12 * len(reference)
    ready = assignment + planning
    last_command = max(link.send("command", ready, command_size) for _ in range(count))
    last_ack = max(link.send("ready", last_command) for _ in range(count))
    committed = link.send("commit", last_ack, START.size)
    launch = committed + DT
    events.update(transfer_s=committed - ready, commands_delivered_s=last_command, ready_s=last_ack,
                  commit_delivered_s=committed, launch_s=launch)

    link.available -= launch
    position = start.copy()
    velocity = np.zeros_like(start)
    history = [position.copy()]
    peers = PeerTelemetry(link, count) if reference is None else None
    compute_delay = onboard_compute_delay_s if peers is not None else 0.
    previous_acceleration = np.zeros_like(start)
    update_times = []
    accumulated = np.zeros(count)
    settled = 0
    first_motion = None
    arrived = None

    for step in range(round(30 / DT)):
        now = step * DT
        if peers is not None:
            if step % 2 == 0:  # 10 Hz state broadcast per drone
                peers.broadcast(now, position, velocity)
            peers.deliver(now)

        accelerations = []
        timing = np.empty(count)
        for i, (pos, vel, goal) in enumerate(zip(position, velocity, target)):
            begin = perf_counter_ns()
            acceleration = goal - pos - 2 * vel
            if peers is not None:
                acceleration += peers.inboxes[i].correction(i, pos, vel, now)
            elif step + 1 < len(reference):
                desired = reference[step, i]
                speed = (desired - reference[max(0, step - 1), i]) / DT
                next_speed = (reference[step + 1, i] - desired) / DT
                acceleration = (next_speed - speed) / DT + 4 * (desired - pos) + 3 * (speed - vel)
            timing[i] = (perf_counter_ns() - begin) / 1e3
            accelerations.append(acceleration)

        update_times.append(timing)
        accumulated += timing
        acceleration = limit(np.asarray(accelerations), MAX_ACCEL)
        if compute_delay:
            # Keep the previous command active while this tick's command is computed.
            velocity = limit(velocity + compute_delay * previous_acceleration, MAX_SPEED)
            position = position + compute_delay * velocity
            previous_acceleration = acceleration
        remaining = DT - compute_delay
        velocity = limit(velocity + remaining * acceleration, MAX_SPEED)
        position = position + remaining * velocity
        history.append(position.copy())
        end = launch + (step + 1) * DT
        if first_motion is None and np.any(np.linalg.norm(velocity, axis=1) > .001):
            first_motion = end
        within = (np.linalg.norm(position - target, axis=1).max() <= .1
                  and np.linalg.norm(velocity, axis=1).max() <= .1)
        settled = settled + 1 if within else 0
        if settled >= round(.5 / DT) + 1:
            arrived = end
            break

    events.update(first_motion_s=first_motion, settled_s=arrived, finished_s=end)
    history = np.asarray(history)
    gap, episodes, travel, _ = metrics(history)
    status = "timeout" if arrived is None else "clear" if episodes == 0 else "violation"
    summary.update(status=status, transfer_s=committed - ready, launch_s=launch, first_motion_s=first_motion,
                   command_to_settle_s=arrived, motion_to_settle_s=(
                       arrived - first_motion if arrived is not None and first_motion is not None else None),
                   min_spacing_m=gap, episodes=episodes, travel_m=travel,
                   command_bytes=sum(size for kind, size in link.traffic.items() if kind != "state"),
                   telemetry_bytes=link.traffic.get("state", 0),
                   modeled_compute_delay_ms=compute_delay * 1e3,
                   max_telemetry_delivery_s=peers.max_delivery_delay if peers else 0.,
                   slowest_drone_p95_update_us=np.percentile(update_times, 95, axis=0).max(),
                   busiest_drone_compute_ms=accumulated.max() / 1e3)
    return Outcome(summary, events, history, target)
