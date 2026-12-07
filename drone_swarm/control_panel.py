"""Request formations while viewing the simulated swarm."""
import argparse

import matplotlib.pyplot as plt
from matplotlib.widgets import Button
import numpy as np

from .controller import DT, LINKS, METHODS, request_formation
from .planner import formation3d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", choices=("sphere", "grid", "helix", "x", "heart"), default="sphere")
    parser.add_argument("--method", choices=METHODS, default="onboard")
    parser.add_argument("--link", choices=LINKS, default="fast")
    args = parser.parse_args()

    position = formation3d(args.start)
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(projection="3d")
    fig.subplots_adjust(bottom=.19)
    ax.set(xlim=(-6, 6), ylim=(-6, 6), zlim=(0, 14),
           xlabel="X (m)", ylabel="Y (m)", zlabel="Altitude (m)")
    ax.set_box_aspect((12, 12, 14))
    points, = ax.plot(*position.T, linestyle="", marker="o", color="#17539a")
    caption = fig.text(.10, .12, f"{args.method.title()} · {args.link} link · Select a formation")
    buttons = []
    playback = iter(())
    active = False
    failed = False
    timer = fig.canvas.new_timer(interval=round(DT * 1000))

    def draw():
        nonlocal position, active
        sample = next(playback, None)
        if sample is None:
            timer.stop()
            active = False
        else:
            position = sample
            points.set_data_3d(*position.T)
            fig.canvas.draw_idle()

    def select(formation):
        nonlocal playback, active, failed
        if active or failed:
            return
        result = request_formation(position, formation, args.method, args.link)
        summary = result.summary
        print(summary, flush=True)
        first = summary.get("first_motion_s")
        settle = summary.get("command_to_settle_s")
        detail = (f" · First motion {first:.3f} s · Settled {settle:.3f} s" if settle is not None
                  else " · Choose another formation" if summary["status"] == "planning_failed"
                  else " · Reset before another request")
        caption.set_text(f"{formation.title()} · {summary['status'].replace('_', ' ')}{detail}")
        playback = iter(result.history)
        active = True
        failed = summary["status"] == "timeout"
        timer.start()
        fig.canvas.draw_idle()

    def reset(_):
        nonlocal position, active, failed
        timer.stop()
        position = formation3d(args.start)
        points.set_data_3d(*position.T)
        active = failed = False
        caption.set_text(f"{args.method.title()} · {args.link} link · Select a formation")
        fig.canvas.draw_idle()

    for i, shape in enumerate(("sphere", "grid", "helix", "x", "heart", "reset")):
        button = Button(fig.add_axes((.10 + i * .133, .04, .12, .055)), shape.title())
        button.on_clicked(reset if shape == "reset" else lambda _, choice=shape: select(choice))
        buttons.append(button)
    timer.add_callback(draw)
    plt.show()


if __name__ == "__main__":
    main()
