"""
    each case is waypoints (time, fields), fields not set carry over from
    waypoint before

        x y z     pelvis position from bar (midpoint of bars), m
        pitch     pelvis lean about world y, rad, + leans forward
        sl sr     left right shoulder roll goal, outward +
        lz rz     left right grip offset up, m

    each field is cubic spline through its waypoints
"""
import inspect
import numpy as np

from utils.TransformHelpers import *
from utils.TrajectoryUtils import spline
from muscleup.robot import *

FIELDS = ('x', 'y', 'z', "pitch", "sl", "sr", "lz", "rz")

# body waypoints, center of mass kept under or over bar
HANG = dict(x=-0.03, y=0.0, z=-0.73, pitch=0.00)
PULL = dict(x=-0.11, y=0.0, z=-0.45, pitch=-0.20)
DIP = dict(x=-0.10, y=0.0, z=-0.15, pitch=0.00)
SUPPORT = dict(x=-0.09, y=0.0, z=0.12, pitch=0.30)

# both grips on one bar, elbows tucked
EVEN = dict(sl=TUCK, sr=TUCK, lz=0.0, rz=0.0)

class Scenario():
    def __init__(self, name, waypoints, about, notes=()):
        # waypoints [(time, {field: value})], notes [(time, text)]
        self.name = name
        self.about = about
        self.notes = list(notes)
        vals = dict(HANG, **EVEN)
        (self.T, rows) = ([], [])
        for (t, wp) in waypoints:
            vals = dict(vals, **wp)
            self.T.append(t)
            rows.append([vals[f] for f in FIELDS])
        self.P = np.array(rows)
        self.period = self.T[-1]

        # slider support: waypoints height sliders move, feedforward
        # rates of sliders that move every waypoint, typewriter swing pattern
        self.bottom_waypoints = []
        self.top_waypoints = []
        self.dzdot = 0.0                       # bar offset rate
        self.ydot = 0.0                        # side to side amplitude rate
        self.yunit = np.zeros(len(waypoints))  # pelvis y per unit amplitude, per waypoint
        self.sliders = []                      # (key, label, lo, hi, start) for window

    def heights(self, bottom, top):
        # bottom and top waypoint heights
        z = FIELDS.index('z')
        self.P[self.bottom_waypoints, z] = bottom
        self.P[self.top_waypoints,    z] = top

    def offset(self, dz, dzdot=0.0):
        # bar offset, right bar dz/2 up and left dz/2 down, so pelvis heights stay relative to bars' midpoint
        self.P[:, FIELDS.index("lz")] = -dz/2
        self.P[:, FIELDS.index("rz")] = dz/2
        self.dzdot = dzdot

    def shift(self, a, adot=0.0):
        # side to side amplitude, pelvis y = a * pattern (world y, + toward robot's left)
        self.P[:, FIELDS.index('y')] = a * self.yunit
        self.ydot = adot

    def knob(self, values, rates):
        # slider values into waypoints
        if "bottom" in values:
            self.heights(values["bottom"], values["top"])
        if "offset" in values:
            self.offset(values["offset"], rates["offset"])
        if "sideways" in values:
            self.shift(values["sideways"], rates["sideways"])

    def vel(self, k, P):
        # waypoint velocity: average of neighbors, 0 at ends and holds
        T = self.T
        if k == 0 or k == len(T) - 1:
            return np.zeros(P.shape[1])
        v = (P[k+1] - P[k-1]) / (T[k+1] - T[k-1])
        hold = (P[k] == P[k-1]) | (P[k] == P[k+1])
        return np.where(hold, 0.0, v)

    def curve(self, t, P):
        # spline through waypoint rows P at t
        t = t % self.period
        k = next(k for k in range(len(self.T) - 1) if t <= self.T[k+1])
        return spline(t - self.T[k], self.T[k+1] - self.T[k],
                      P[k], P[k+1], self.vel(k, P), self.vel(k+1, P))

    def target(self, t):
        # ik targets at t
        (s, sdot) = self.curve(t, self.P)
        (f, fd) = (dict(zip(FIELDS, s)), dict(zip(FIELDS, sdot)))
        u = self.curve(t, self.yunit[:, None])[0][0] if self.ydot else 0.0
        hand = {"left":  PBAR + pxyz(0,  WIDTH, f["lz"]),
                "right": PBAR + pxyz(0, -WIDTH, f["rz"])}
        vhand = {"left":  vxyz(0, 0, fd["lz"] - self.dzdot/2),
                 "right": vxyz(0, 0, fd["rz"] + self.dzdot/2)}
        return {"pd":    PBAR + pxyz(f['x'], f['y'], f['z']),
                "vd":    vxyz(fd['x'], fd['y'] + self.ydot * u, fd['z']),
                "Rd":    Roty(f["pitch"]),
                "wd":    ny() * fd["pitch"],
                "hand":  hand, "vhand": vhand,
                "qgoal": joint_goal(f["sl"], f["sr"]),
                "bars":  bars(f)}

    def note(self, t0, t1):
        # notes in (t0, t1]
        (a, b) = (t0 % self.period, t1 % self.period)
        return [txt for (tn, txt) in self.notes if (a < tn <= b) or (b < a and (tn > a or tn <= b))]

def bars(f):
    # one bar if grips are level, else one short bar per hand
    if abs(f["lz"] - f["rz"]) < 1e-6:
        return [(PBAR + pxyz(0, 0, f["lz"]), 1.2)]
    return [(PBAR + pxyz(0,  0.36, f["lz"]), 0.56), (PBAR + pxyz(0, -0.36, f["rz"]), 0.56)]

####   muscle up ####
# default heights
BOTTOM = -0.78
TOP = 0.19

# bar offset slider range
OFFSET_MAX = 0.40

def muscleup(bottom=BOTTOM, top=TOP, offset=0.0):
    """muscle-up, bottom and top set hang and support heights, offset
       raises the right bar offset/2 and lowers the left bar offset/2"""
    sc = Scenario("muscleup", [
        (0.0, HANG), (1.5, HANG),                 # hold bottom
        (3.5, PULL), (5.0, DIP),                  # pull, transition
        (6.5, SUPPORT), (8.5, SUPPORT),           # press, hold top
        (10.0, DIP), (11.5, PULL), (13.0, HANG)], # lower
        "The muscle-up: hang, pull, transition, press to support, lower.",
        notes=[(1.5, "pull"), (3.5, "transition"), (5.0, "press"),
               (6.5, "support hold"), (8.5, "lower")])
    sc.bottom_waypoints = [0, 1, 8]      # hang waypoints
    sc.top_waypoints = [4, 5]            # support waypoints
    sc.heights(bottom, top)
    sc.offset(offset)
    sc.sliders = [("bottom",  "bottom (hang) pelvis z, m",      -1.20,       -0.50,       bottom),
                  ("top",     "top (support) pelvis z, m",      -0.05,        0.60,       top),
                  ("offset",  "bar offset, m (+ right higher)", -OFFSET_MAX,  OFFSET_MAX, offset)]
    sc.about += f"  Bottom z={bottom:+.2f}, top z={top:+.2f}, bar offset {offset:+.2f}."
    return sc

####   typewriter   ####
# straight arm hang, muscleup default bottom
STRAIGHT = dict(HANG, z=BOTTOM)

# amplitude slider range, side to side at top of pull
SIDEWAYS_MAX = 0.40

def typewriter(sideways=0.0):
    waypoints = [(0.0, STRAIGHT), (1.5, STRAIGHT),    # hold bottom
                 (3.5, PULL), (4.0, PULL),            # pull, hold
                 (5.0, PULL), (6.5, PULL),            # left, right
                 (8.0, PULL), (9.5, PULL),            # left, right
                 (10.5, PULL), (11.0, PULL),          # center, hold
                 (13.0, STRAIGHT)]                    # lower
    sc = Scenario("typewriter", waypoints,
        "typewriter: pull up, side to side along bar twice, lower",
        notes=[(1.5, "pull"), (4.0, "side to side"), (10.5, "lower")])
    sc.yunit = np.array([0, 0, 0, 0, 1, -1, 1, -1, 0, 0, 0], dtype=float)
    sc.shift(sideways)
    sc.sliders = [("sideways", "side to side, m", 0.0, SIDEWAYS_MAX, sideways)]
    sc.about += f"  amplitude {sideways:.2f}."
    return sc

SCENARIOS = {"muscleup": muscleup, "typewriter": typewriter}

def make(name, **options):
    # build case
    if name not in SCENARIOS:
        raise ValueError(f"unknown case '{name}': choose from {', '.join(SCENARIOS)}")
    f = SCENARIOS[name]
    known = inspect.signature(f).parameters
    return f(**{k: v for (k, v) in options.items() if k in known})
