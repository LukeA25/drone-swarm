"""Build the article using the frozen benchmark data included in this archive."""
import csv
import json
from collections import Counter
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import (
    Flowable, LongTable, PageBreak, Paragraph, SimpleDocTemplate, TableStyle,
)

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "published-results"
OUTPUT = HERE / "CS6376-Drone-Swarm-Research-Paper.pdf"
INK = colors.HexColor("#172433")
BLUE = colors.HexColor("#17395D")
TEAL = colors.HexColor("#00766C")
GRAY = colors.HexColor("#556474")
RULE = colors.HexColor("#D5DFE8")
PALE = colors.HexColor("#EEF3F7")
profiles = ("fast", "delayed", "constrained", "saturated")


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


point = rows(DATA / "results.csv")
helix = {(r["link"], r["method"]): r for r in point if r["case"] == "grid-helix-1.10"}
counts = Counter((r["method"], r["status"]) for r in point)
assert (counts["centralized", "clear"], counts["onboard", "clear"]) == (12, 17)
methods = ("centralized", "onboard")


def fmt(value):
    return f"{float(value):.3f}"


def times(row):
    settle = fmt(row["command_to_settle_s"])
    return [fmt(row["first_motion_s"]), settle + ("*" if row["status"] == "violation" else "")]


summary = [[
    "Link", "Rate / delay", "Central launch", "Local launch", "Central settle", "Local settle", "Local min. gap",
]]
for profile, link in zip(profiles, ("2 Mbps / 5 ms", "1 Mbps / 80 ms", "250 kbps / 80 ms", "125 kbps / 80 ms")):
    c, o = (helix[profile, method] for method in methods)
    cl, cs = times(c)
    ol, os = times(o)
    summary.append([profile.title(), link, cl, ol, cs, os, fmt(o["min_spacing_m"])])

sensitivity = [["Delay (ms)", "Fast settle", "Delayed settle", "Constrained settle", "Saturated gap", "Local passes"]]
for delay in ("0", "0.1", "1", "5"):
    rs = point if delay == "0" else rows(DATA / f"delay-{delay}ms/results.csv")
    ob = {r["link"]: r for r in rs if r["case"] == "grid-helix-1.10" and r["method"] == "onboard"}
    sensitivity.append([delay, *[fmt(ob[p]["command_to_settle_s"]) for p in profiles[:3]],
                        fmt(ob["saturated"]["min_spacing_m"]), str(sum(
                            r["status"] == "clear" and r["method"] == "onboard" for r in rs)) + "/20"])

physics = [["Controller / link", "Trigger (m)", "Min. gap (m)", "Settled (s)", "Final error (m)"]]
for label, trigger, file in (
    ("Centralized reference", "N/A", "helix-centralized.json"),
    ("Local / fast", "1.050", "original/helix-fast-onboard.json"),
    ("Local / constrained", "1.050", "original/helix-constrained-onboard.json"),
    ("Local / fast", "0.900", "helix-fast-onboard.json"),
    ("Local / constrained", "0.900", "helix-constrained-onboard.json"),
):
    record = json.loads((DATA / "physics" / file).read_text())
    assert record["episodes"] == 0
    physics.append([label, trigger, fmt(record["min_spacing_m"]), "Timeout" if record["settled_s"] is None
                    else fmt(record["settled_s"]), fmt(record["final_error_m"])])

styles = {
    "title": ParagraphStyle("title", fontName="Times-Bold", fontSize=25, leading=28,
                            textColor=INK, alignment=TA_CENTER, spaceAfter=13),
    "author": ParagraphStyle("author", fontName="Helvetica", fontSize=10, leading=15,
                             textColor=GRAY, alignment=TA_CENTER, spaceAfter=20),
    "heading": ParagraphStyle("heading", fontName="Helvetica-Bold", fontSize=14, leading=17,
                              textColor=BLUE, spaceBefore=13, spaceAfter=7, keepWithNext=True),
    "sub": ParagraphStyle("sub", fontName="Helvetica-Bold", fontSize=11, leading=14,
                          textColor=BLUE, spaceBefore=9, spaceAfter=5, keepWithNext=True),
    "body": ParagraphStyle("body", fontName="Times-Roman", fontSize=11.25, leading=14.5,
                           textColor=INK, spaceAfter=7),
    "caption": ParagraphStyle("caption", fontName="Helvetica", fontSize=9, leading=12,
                              textColor=GRAY, spaceBefore=7, spaceAfter=8),
    "note": ParagraphStyle("note", fontName="Times-Roman", fontSize=10, leading=13,
                           textColor=INK, spaceBefore=4, spaceAfter=8),
    "equation": ParagraphStyle("equation", fontName="Times-Italic", fontSize=11.5, leading=15,
                               textColor=BLUE, leftIndent=20, spaceAfter=8),
    "ref": ParagraphStyle("ref", fontName="Times-Roman", fontSize=10, leading=13,
                          textColor=INK, spaceAfter=4, leftIndent=17, firstLineIndent=-17),
}
story = []


def p(s, kind="body"):
    story.append(Paragraph(s, styles[kind]))


def h(s):
    p(s, "heading")


def sub(s):
    p(s, "sub")


def page():
    story.append(PageBreak())


def table(data, widths):
    t = LongTable(data, colWidths=widths, hAlign="LEFT", repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), BLUE),
        ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
        ("TEXTCOLOR", (0, 1), (-1, -1), INK),
        ("FONTNAME", (0, 0), (-1, 0), "Helvetica-Bold"),
        ("FONTNAME", (0, 1), (-1, -1), "Helvetica"),
        ("FONTSIZE", (0, 0), (-1, -1), 8.6),
        ("ALIGN", (1, 0), (-1, -1), "RIGHT"),
        ("TOPPADDING", (0, 0), (-1, -1), 5.5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 5.5),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [PALE, colors.white]),
        ("LINEBELOW", (0, -1), (-1, -1), 0.5, RULE),
    ]))
    story.append(t)


class LatencyPlot(Flowable):
    """Plot each controller's reported command-to-settle time."""
    def __init__(self):
        super().__init__()
        self.width = 480
        self.height = 123

    def draw(self):
        c = self.canv
        x0, y0, scale = 99, 26, 25.7
        for sec in (0, 3, 6, 9, 12):
            x = x0 + sec * scale
            c.setStrokeColor(RULE)
            c.line(x, y0, x, 106)
            c.setFillColor(GRAY)
            c.setFont("Helvetica", 8)
            c.drawCentredString(x, 15, str(sec))
        c.drawCentredString(275, 3, "Command-to-settle time (s)")
        for i, profile in enumerate(profiles):
            y = 96 - 20 * i
            c.setFillColor(INK)
            c.setFont("Helvetica", 8.6)
            c.drawRightString(x0 - 8, y - 3, profile.title())
            for d, method, color in ((3, "centralized", BLUE), (-3, "onboard", TEAL)):
                r = helix[profile, method]
                if r["status"] != "clear":
                    c.setFillColor(TEAL)
                    c.drawString(x0 + 5, y - 6, "Spacing violation")
                    continue
                c.setFillColor(color)
                c.rect(x0, y + d - 2, float(r["command_to_settle_s"]) * scale, 4, fill=1, stroke=0)
        for xx, word, color in ((103, "Centralized", BLUE), (203, "Local", TEAL)):
            c.setFillColor(color)
            c.rect(xx, 113, 12, 4, fill=1, stroke=0)
            c.setFont("Helvetica", 8.6)
            c.drawString(xx + 16, 112, word)


p("Local Collision Avoidance for<br/>Drone Light-Show Formations", "title")
p("Luke Anderson<br/>Vanderbilt University, CS 6376-01 Hybrid/Embedded Systems", "author")
h("Abstract")
p("""Drone light shows require a swarm to change formations while maintaining separation and arriving in time for the next cue. This study evaluates where to compute collision avoidance for 60 simulated drones. A ground scheduler uploads sampled trajectories with staggered departures. A local controller receives goals and reacts to timestamped neighbor broadcasts. Across 20 matched geometry and network configurations, local avoidance met spacing and settling requirements in 17 cases, compared with 12 for centralized scheduling. In the expanded grid-to-double-helix transition, local avoidance finished 2.355 s sooner on the modeled 250 kbps link and violated spacing on the 125 kbps link, where telemetry offered 187.2 kbps. A separate PyBullet replay met both requirements after reducing the local avoidance trigger. The results favor local avoidance when the network can sustain fresh telemetry and the controller has demonstrated that the swarm settles.""")
h("1. Introduction")
p("""A light-show operator requests a new shape, and a ground controller assigns each drone a destination. Even an assignment that minimizes total distance can produce conflicting paths. The controller can resolve those conflicts before launch or let the drones react during flight. The first design sends relatively large trajectory commands and incurs a planning delay. The second sends compact goals but continually exchanges state information. Which design finishes sooner depends on both costs and on whether each design can complete the transition safely.""")
p("""The main question is whether local avoidance improves command-to-settle performance while maintaining separation under different network conditions. A secondary question is whether conclusions from a point model remain useful when the commands are tracked by simulated quadrotors. The study separates initial uploads from in-flight telemetry, varies onboard computation delay in the point model, and checks a selected transition in PyBullet. That separation makes it possible to distinguish a planning search failure, a loss of spacing, and a failure to settle.""")
p("""The intended system is a choreographed swarm with known starting and target positions. Both designs receive the same slot assignment in each matched case. The experiment examines the transition between formations, where crossing paths create conflicts and where the controller has to balance launch latency, spacing, and completion.""")
page()

h("2. Problem")
p("""Let <i>x</i><sub>i</sub> and <i>v</i><sub>i</sub> be drone <i>i</i>'s position and velocity, and let <i>g</i><sub>j</sub> denote a target slot. Given a stationary initial formation, the ground controller solves a one-to-one assignment that minimizes the sum of Euclidean distances to the selected slots. Both systems begin with this same assignment. The objective is to minimize the elapsed time from request to settlement, subject to the following experimental requirements.""")
p("""<b>Safety.</b> Each pair must maintain at least 0.750 m of center-to-center separation during the transition. Position samples define piecewise-linear segments. On one segment, let <i>r</i> be the starting relative position and <i>d</i> the relative displacement. The time fraction of closest approach is the projection of the origin onto that segment, clamped to its endpoints.""")
p("""<i>u</i>* = clip(&minus;(<i>r</i> · <i>d</i>)/(<i>d</i> · <i>d</i>), 0, 1), &nbsp;&nbsp;&nbsp; <i>g</i><sub>min</sub> = ||<i>r</i> + <i>u</i>*<i>d</i>||<sub>2</sub>""", "equation")
p("""A zero-displacement segment uses its initial separation. A contiguous interval below the threshold counts once per pair. This check captures close approaches between position samples under the interpolation model.""")
p("""<b>Bounded arrival.</b> Every drone must be within 0.100 m of its goal and at or below 0.100 m/s for samples spanning 0.500 s. The run has a 30 s execution horizon. A trial can meet spacing and time out, or reach the formation after violating spacing. A successful trial satisfies both requirements. This operationalizes a liveness objective over a finite experiment window [1].""")
h("3. Idea")
sub("3.1 Centralized departure scheduling")
p("""The scheduler first generates a nominal path for each drone. It inserts paths in priority order, trying departure offsets in 0.150 s increments with an approximately 8 s search limit. It checks each candidate against paths already scheduled, including drones waiting to depart or holding their goals. The planner tries three orders: longer moves first, the reverse order, and index order. It reports failure if all three searches are exhausted. This method varies timing along fixed paths. A successful schedule is transmitted as position samples with a common sample period.""")
sub("3.2 Onboard feedback")
p("""The ground controller sends each drone its assigned goal. Each drone stores the most recent delivered state from each peer. It discards observations more than 0.500 s old, extrapolates their positions at constant velocity, considers estimates within 4 m, and projects relative motion up to 0.800 s ahead. It adds a repulsive acceleration for sufficiently close predicted approaches to its nominal goal tracking command. The 1.050 m trigger in the point model activates earlier than the 0.750 m scoring threshold. The feedback rule uses available observations and falls back to goal tracking when they expire.""")
p("""More precisely, for a relative position <i>r</i> and relative velocity <i>w</i>, the rule evaluates <i>r</i> + <i>w</i><i>t</i>* at <i>t</i>* = clip(&minus;(<i>r</i> · <i>w</i>)/max(||<i>w</i>||<sub>2</sub><super>2</super>, 10<super>&minus;12</super>), 0, 0.800). An eligible pair contributes a term of magnitude 4 times the positive difference between the trigger distance and the predicted gap. The correction points away from the predicted encounter. An exact head-on projection uses a perpendicular direction. The final command sums those terms with the proportional and damping terms for goal tracking, then applies the acceleration limit.""")
page()

h("4. Details")
sub("4.1 Shared network and command timing")
p("""A reliable FIFO channel serializes each broadcast once. For a message with <i>B</i> bytes, bitrate <i>R</i>, fixed propagation delay <i>d</i><sub>p</sub>, send request time <i>t</i>, and channel availability <i>a</i>, the channel becomes available at max(<i>t</i>, <i>a</i>) + 8<i>B</i>/<i>R</i>. Delivery occurs <i>d</i><sub>p</sub> seconds later. Startup models discovery, registration, and acknowledgment. Warm command timing begins after startup. Each request stages the commands, collects readiness acknowledgments, and broadcasts a timestamped start with a 50 ms guard. Launch latency is reported at first detected motion. Command-to-settle time includes measured ground computation, modeled network coordination, and simulated motion and settling.""")
p("""A telemetry message carries a 7 B application header, an 8 B timestamp, and six 32-bit state values for position and velocity. At 10 broadcasts per second from each of 60 drones, the offered application load is 60 × 10 × 39 × 8 = <b>187.2 kbps</b>. A simultaneous batch takes 74.880 ms to serialize at 250 kbps and 149.760 ms at 125 kbps, compared with its 100 ms recurrence. At 125 kbps a batch is still draining when the next one arrives, even before accounting for propagation delay. The model assumes synchronized clocks and known starting positions. Radio framing, contention, interference, jitter, and loss are outside the channel model.""")
sub("4.2 Experimental design and host compute")
p("""The point model bounds speed at 2.000 m/s and acceleration at 2.000 m/s², with a 50 ms control period. The benchmark crosses five 60-drone transitions with four link profiles. The transitions are sphere to grid, grid to double helix, both grid and double helix expanded uniformly by 10%, grid to X, and double helix to sphere. The expanded case permits a direct comparison because the tested ground scheduler found a feasible plan. Each of the 40 controller and condition combinations runs three times. Tables report median host-based timings and count each distinct configuration once.""")
p("""Assignment and schedule search are timed on an Apple M3 Pro host and contribute to the warm-command timeline. For per-drone compute, each virtual drone's high-level control calculation is timed on the same host. The reported statistic is the highest 95th percentile across drones, excluding network handling, integration, and motor control. This describes relative Python implementation cost. The 0.100, 1.000, and 5.000 ms sensitivity cases explicitly hold each drone's previous acceleration for part of its 50 ms tick and apply the new command for the remainder. Those delays occupy 0.2%, 2%, and 10% of the control period. Embedded execution time remains unmeasured.""")
sub("4.3 Quadrotor replay")
p("""The expanded transition is replayed with Crazyflie models in gym-pybullet-drones [2]. The centralized controller tracks stored trajectories. Onboard avoidance receives delivered simulated state and updates position and velocity references for the same PID tracking layer. Control runs at 48 Hz and physics at 240 Hz. Replays evaluate motion after launch. The fast and constrained profiles were tested with the original 1.050 m trigger and then with a 0.900 m trigger to examine observed settling failures.""")
page()

h("4.4 Point-model results")
p("""Local avoidance passed all 15 configurations on the fast, delayed, and constrained links and 17 of 20 overall. Its three failures were spacing violations on the saturated network, covering both grid-to-helix geometries and grid to X. Centralized scheduling passed 12 of 20. Its eight failures were planning failures for the original grid-to-helix and grid-to-X transitions across all four profiles. Search exhaustion identifies a limitation of the chosen schedules and departure offsets. Alternate paths and more exhaustive searches could change those outcomes.""")
table(summary, [57, 87, 70, 62, 67, 62, 75])
p("<b>Table 1.</b> Expanded grid-to-double-helix results. Launch and settle columns are seconds from the request. Gap is in meters. *The swarm settled after a spacing violation. Centralized minimum gap was 0.768 m on all four links.", "caption")
story.append(LatencyPlot())
p("<b>Figure 1.</b> Successful command-to-settle times for the expanded transition. The onboard run on the saturated link is excluded from the bars because it violated spacing.", "caption")
p("""The fast link favored centralized scheduling by 0.130 s despite a 0.470 s advantage in launch latency for local avoidance. On the delayed and constrained links, local avoidance settled 0.192 s and 2.355 s sooner, respectively. In the expanded saturated case, the onboard minimum gap was 0.673 m and the maximum modeled delivery delay among submitted state packets reached 3.365 s. The 0.500 s age filter discarded stale observations, degrading the information available for avoidance.""")
p("""On the fast link the centralized request submitted 93,975 B of command-stage traffic and no in-flight peer telemetry. The local request submitted 1,575 B upfront and 163,800 B of in-flight telemetry. These are swarm totals. The schedule search took about 0.101 s on the experiment host. The largest per-drone P95 update times were 7.966 µs for centralized tracking and 65.358 µs for local avoidance. Local control saved time when the trajectory upload was expensive and the link still delivered usable updates throughout flight.""")
page()

h("4.5 Compute-delay sensitivity")
table(sensitivity, [73, 72, 75, 86, 84, 90])
p("<b>Table 2.</b> Expanded transition under assumed local computation delays. Settle times are command-to-settle seconds. Saturated gap is in meters. Local passes count successful configurations across the full benchmark.", "caption")
p("""Across the tested delays, centralized scheduling remained faster on the fast link and local avoidance remained faster on the delayed and constrained links. No saturated expanded run passed spacing. Every delay scenario retained 17 local passes and 12 centralized passes. The sub-tick delays slightly change acceleration integration and therefore the first sampled time at which the settling condition holds. For example, the 1 ms local run on the fast link qualified one 50 ms sample earlier than the zero-delay run. These results show sensitivity to the tested delay magnitudes. They do not establish that a physical flight controller can meet its deadlines under concurrent sensing, radio, and stabilization workloads.""")
h("4.6 Quadrotor results and interpretation")
table(physics, [150, 79, 82, 79, 90])
p("<b>Table 3.</b> Expanded transition in PyBullet. Time starts at launch and excludes ground planning and upload. Every replay recorded zero spacing violations. Final error is the largest position error across drones at the end of the run.", "caption")
p("""The centralized reference satisfied the spacing and settling checks. Both original local runs maintained spacing yet timed out at 30 s. Avoidance corrections were still active at the cutoff in an instrumented fast-link replay. The closest goal slots were 0.965 m apart. A 1.050 m trigger could therefore respond to closing motion near the final formation. Lowering the trigger to 0.900 m allowed both local replays to settle while their measured separations remained above 0.750 m. On the fast link this reduced the minimum gap from 0.900 m to 0.856 m. This was a follow-up tuning experiment on the same geometry and does not establish that 0.900 m generalizes to other formations.""")
p("""The point model measures the full request timeline. PyBullet measures flight after launch with delayed peer messages and zero imposed compute delay. Its settling times are comparable within Table 3.""")
page()

h("5. Related Work")
p("""Crazyswarm demonstrated coordinated flight with 49 physical nano-quadrotors, integrating ground coordination, onboard control, and external localization [3]. It provides an experimental precedent for large indoor swarms. This study instead uses a controlled simulation to isolate trajectory upload and peer telemetry under four shared-link profiles. The channel and timing numbers characterize the study's model, independently of any particular Crazyswarm radio topology.""")
p("""Reciprocal collision avoidance methods such as ORCA compute velocity constraints from relative state [4]. The controller tested here sums repulsive accelerations from predicted close approaches. It uses delayed observations and offers no reciprocal collision-avoidance guarantee. Separately, Panerati et al. developed the PyBullet multi-quadrotor environment used for the flight-tracking check [2]. Its dynamics model gives a second test of the control design while leaving communication and embedded execution time explicit modeling choices.""")
h("6. Conclusions")
p("""<b>Use onboard local avoidance when the network can sustain fresh peer telemetry under the expected swarm load and the controller has demonstrated spacing and settling for the intended transitions.</b> Local avoidance passed more tested conditions and reduced request traffic by approximately 98.3% in the expanded case. It also reduced completion time on the delayed and constrained profiles. With 60 drones transmitting 39 B at 10 Hz, the tested 125 kbps link could not sustain the 187.2 kbps application load. The 250 kbps case provides a working point in this model. An actual link budget must also account for overhead and bursts, and should verify delivered state age under load.""")
p("""When the link cannot support timely telemetry throughout flight, a verified centralized schedule is a candidate because the upload can occur before motion. Its applicability depends on finding and validating a safe schedule for the transition. The two modes were evaluated separately. A controller that chooses between them before launch is a design implication of the results. The study covers five point-model transitions and one quadrotor geometry. Generalization requires testing additional formations, realistic wireless disturbances, and execution on the target embedded controller.""")
h("References")
p('[1] R. Alur. <i>Principles of Cyber-Physical Systems.</i> MIT Press, 2015.', "ref")
p('[2] J. Panerati et al. “Learning to Fly: A Gym Environment with PyBullet Physics for Reinforcement Learning of Multi-agent Quadcopter Control.” <i>IEEE/RSJ IROS</i>, 2021. <link href="https://arxiv.org/abs/2103.02142" color="#17395D">arXiv:2103.02142</link>.', "ref")
p('[3] J. A. Preiss, W. Hönig, G. S. Sukhatme, and N. Ayanian. “Crazyswarm: A Large Nano-Quadcopter Swarm.” <i>IEEE ICRA</i>, 2017. <link href="https://doi.org/10.1109/ICRA.2017.7989376" color="#17395D">doi:10.1109/ICRA.2017.7989376</link>.', "ref")
p('[4] J. van den Berg, S. J. Guy, M. Lin, and D. Manocha. “Reciprocal n-Body Collision Avoidance.” In <i>Robotics Research</i>, Springer, 2011, pp. 3–19. <link href="https://gamma.cs.unc.edu/ORCA/publications/ORCA.pdf" color="#17395D">Author manuscript</link>.', "ref")


def footer(canvas, doc):
    w, h = letter
    canvas.setStrokeColor(RULE)
    canvas.line(66, 52, w - 66, 52)
    canvas.setFillColor(GRAY)
    canvas.setFont("Helvetica", 8)
    canvas.drawString(66, 36, "Luke Anderson  /  Vanderbilt University  /  CS 6376-01")
    canvas.drawRightString(w - 66, 36, str(doc.page))


if __name__ == "__main__":
    doc = SimpleDocTemplate(str(OUTPUT), pagesize=letter, leftMargin=60, rightMargin=60,
                            topMargin=53, bottomMargin=64, author="Luke Anderson",
                            title="Local Collision Avoidance for Drone Light-Show Formations")
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
