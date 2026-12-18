"""Replay the 60-drone baseline reference using simulated Crazyflies."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
import pybullet as pb
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.utils.enums import DroneModel
from .avoidance import avoidance_acceleration
from .controller import LINKS, Link, PeerTelemetry
from .model import MAX_ACCEL, MAX_SPEED, limit
from .simulation import SAFE, metrics, run_show
from .planner import formation3d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--replay", type=Path, help="Track a point-model experiment NPZ")
    parser.add_argument("--live-avoidance", action="store_true",
                        help="Apply avoidance to actual quadrotor states during replay")
    parser.add_argument("--onboard-link", choices=LINKS,
                        help="Use live neighbor telemetry and track the replay's assigned goals")
    parser.add_argument("--avoidance-trigger", type=float,
                        help="Predicted separation in meters that triggers onboard avoidance (default: 0.900)")
    parser.add_argument("--impulse", type=float, nargs=3, metavar=("VX", "VY", "VZ"),
                        help="Velocity change in m/s for drone 0 at 1 s")
    parser.add_argument("--metrics-json", type=Path, help="Write replay metrics as JSON")
    parser.add_argument("--tracking-plot", type=Path,
                        help="Save RMS and maximum position tracking error for a reference replay")
    args = parser.parse_args()
    if not args.replay and (args.live_avoidance or args.impulse or args.metrics_json or args.onboard_link):
        parser.error("Live avoidance, impulses, and metric output require --replay")
    if args.tracking_plot and (not args.replay or args.onboard_link):
        parser.error("--tracking-plot requires a reference replay without --onboard-link")
    if args.onboard_link and args.live_avoidance:
        parser.error("Choose one live avoidance mode")
    if args.avoidance_trigger is not None and not args.onboard_link:
        parser.error("--avoidance-trigger requires --onboard-link")
    trigger_distance = 0.90 if args.avoidance_trigger is None else args.avoidance_trigger
    if not np.isfinite(trigger_distance) or trigger_distance < SAFE:
        parser.error(f"--avoidance-trigger must be finite and at least {SAFE:.3f} m")
    if args.impulse and not np.all(np.isfinite(args.impulse)):
        parser.error("--impulse requires finite values")
    dt = 0.05
    hz = 48
    if args.replay:
        with np.load(args.replay) as replay:
            dt = float(replay["dt"])
            path = replay["positions"]
            goal = replay["targets"]
        reference_duration = (len(path) - 1) * dt
        if args.impulse and reference_duration <= 1:
            parser.error("Reference must extend past the impulse at 1 s")
        # Hold the last reference sample to measure settling without a setpoint jump.
        path = np.concatenate((path, np.broadcast_to(path[-1], (round(2 / dt), *goal.shape))))
        labels = [args.replay.stem] * len(path)
    else:
        print("Point-model reference:")
        path, goals, labels = run_show("minimum", dt, "helix", formation3d, "sphere")
    model = DroneModel.CF2X
    print(f"Loading {len(path[0])} quadrotors…", flush=True)
    env = CtrlAviary(drone_model=model, num_drones=len(path[0]), initial_xyzs=path[0],
                     ctrl_freq=hz, pyb_freq=240, gui=args.gui, user_debug_gui=False)
    try:
        controllers = [DSLPIDControl(drone_model=model) for _ in path[0]]
        # CtrlAviary already loaded the bodies and sampled their initial states.
        obs = env._computeObs()
        if args.gui:
            pb.resetDebugVisualizerCamera(18, 35, -15, [0, 0, 7], physicsClientId=env.CLIENT)
            for body in env.DRONE_IDS:
                pb.addUserDebugText("●", [0, 0, 0], [0, .6, 1], 1.3,
                                    parentObjectUniqueId=int(body), physicsClientId=env.CLIENT)
        history = [obs[:, :3].copy()]
        phases = [labels[0]]
        if args.replay:
            worst_errors = [np.linalg.norm(obs[:, :3] - goal, axis=1).max()]
            worst_speeds = [np.linalg.norm(obs[:, 10:13], axis=1).max()]
        peers = PeerTelemetry(Link(args.onboard_link), len(obs)) if args.onboard_link else None
        desired_position = obs[:, :3].copy()
        desired_velocity = np.zeros_like(desired_position)
        start = time.monotonic()
        steps = 30 * hz if peers else int(np.ceil((len(path)-1)*dt*hz))
        for tick in range(steps):
            if args.impulse and tick == hz:
                body = int(env.DRONE_IDS[0])
                linear, angular = pb.getBaseVelocity(body, physicsClientId=env.CLIENT)
                pb.resetBaseVelocity(body, np.asarray(linear) + args.impulse, angular,
                                     physicsClientId=env.CLIENT)
                env._updateAndStoreKinematicInformation()
                obs = env._computeObs()
            frame = tick / (hz*dt)
            i = min(int(frame), len(path)-2)
            if labels[i+1] != phases[-1]:
                print(f"Flying: {labels[i+1]} ({tick/hz:.3f} s)", flush=True)
            delta = path[i+1] - path[i]
            target = path[i] + (frame-i)*delta
            target_velocity = delta / dt
            if peers is not None:
                now = tick / hz
                pos, vel = obs[:, :3], obs[:, 10:13]
                if tick == 0 or tick * 10 // hz != (tick - 1) * 10 // hz:
                    peers.broadcast(now, pos, vel)
                peers.deliver(now)
                correction = np.asarray([inbox.correction(j, pos[j], vel[j], now,
                                                         trigger_distance=trigger_distance)
                                         for j, inbox in enumerate(peers.inboxes)])
                acceleration = limit(goal - desired_position - 2 * desired_velocity + correction,
                                     MAX_ACCEL)
                desired_velocity = limit(desired_velocity + acceleration / hz, MAX_SPEED)
                desired_position = desired_position + desired_velocity / hz
                target, target_velocity = desired_position, desired_velocity
            if args.live_avoidance:
                # Shift the tracking setpoint using feedback from the physics state.
                correction = limit(avoidance_acceleration(obs[:, :3], obs[:, 10:13]), 2.)
                target = target + 0.20 * correction
                target_velocity = target_velocity + 0.35 * correction
            rpm = [controller.computeControlFromState(
                control_timestep=1/hz, state=state, target_pos=pos, target_vel=vel)[0]
                for controller, state, pos, vel in zip(controllers, obs, target, target_velocity)]
            obs, _, done, truncated, _ = env.step(np.asarray(rpm))
            history.append(obs[:, :3].copy())
            if args.replay:
                worst_errors.append(np.linalg.norm(obs[:, :3] - goal, axis=1).max())
                worst_speeds.append(np.linalg.norm(obs[:, 10:13], axis=1).max())
            phases.append(labels[i+1])
            if peers and len(worst_errors) >= hz // 2 + 1:
                if (max(worst_errors[-(hz // 2 + 1):]) <= .10
                        and max(worst_speeds[-(hz // 2 + 1):]) <= .10):
                    break
            if done or truncated:
                raise RuntimeError("Physics simulation stopped before completing the show")
            if args.gui:
                time.sleep(max(0, start+(tick+1)/hz-time.monotonic()))
        actual = np.asarray(history)
        if args.replay:
            gap, count, travel, _ = metrics(actual)
            consecutive = 0
            arrival = None
            for tick, (error, speed) in enumerate(zip(worst_errors, worst_speeds)):
                consecutive = consecutive + 1 if error <= 0.10 and speed <= 0.10 else 0
                if consecutive == hz // 2 + 1:
                    arrival = tick / hz
                elif consecutive == 0:
                    arrival = None
            settled = "unverified" if arrival is None else f"{arrival:.3f} s"
            if peers is not None:
                result = dict(method="live_onboard", link=args.onboard_link,
                              avoidance_trigger_m=trigger_distance, min_spacing_m=float(gap),
                              episodes=count, settled_s=arrival, final_error_m=float(worst_errors[-1]))
                if args.metrics_json:
                    args.metrics_json.write_text(json.dumps(result, indent=2) + "\n")
                print(result)
                return
            sample_times = np.arange(len(actual)) / hz
            moving = sample_times <= reference_duration
            frame = sample_times[moving] / dt
            indices = frame.astype(int)
            fraction = (frame - indices)[:, None, None]
            nominal = path[indices] + fraction * (path[indices + 1] - path[indices])
            errors = np.linalg.norm(actual[moving] - nominal, axis=2)
            rms = np.sqrt(np.mean(errors**2))
            peak = errors.max()
            if args.tracking_plot:
                from matplotlib.figure import Figure

                fig = Figure(figsize=(8, 4), layout="constrained")
                ax = fig.subplots()
                ax.plot(sample_times[moving], np.sqrt(np.mean(errors**2, axis=1)), label="Swarm RMS")
                ax.plot(sample_times[moving], errors.max(axis=1), label="Swarm maximum")
                ax.set(xlabel="Time since launch (s)", ylabel="Position tracking error (m)")
                ax.legend()
                args.tracking_plot.parent.mkdir(parents=True, exist_ok=True)
                fig.savefig(args.tracking_plot)
            if args.metrics_json:
                args.metrics_json.write_text(json.dumps(dict(
                    reference=args.replay.stem, live_avoidance=args.live_avoidance,
                    impulse_mps=args.impulse, min_spacing_m=float(gap), episodes=count,
                    travel_m=float(travel), final_error_m=float(worst_errors[-1]),
                    settled_s=arrival, tracking_rms_m=float(rms), tracking_peak_m=float(peak),
                ), indent=2) + "\n")
            mode = " + live avoidance" if args.live_avoidance else ""
            print(f"{args.replay.stem}{mode}: closest={gap:.3f} m, episodes={count}, "
                  f"travel={travel:.3f} m, final error={worst_errors[-1]:.3f} m, settled={settled}, "
                  f"tracking RMS={rms:.3f} m, peak={peak:.3f} m")
            return
        print("PyBullet measurements (including the hold after each transition):")
        split = phases.index("Grid to Helix") - 1
        for name, positions, goal in (("grid", actual[:split+1], goals[labels.index("Holding grid")]),
                                      ("helix", actual[split:], goals[-1])):
            gap, count, _, _ = metrics(positions)
            error = np.linalg.norm(positions[-1]-goal, axis=1).max()
            print(f"{name}: closest={gap:.3f} m, episodes={count}, worst final error={error:.3f} m")
    finally:
        if pb.isConnected(env.CLIENT):
            env.close()


if __name__ == "__main__":
    main()
