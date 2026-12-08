"""
    runs one of two demo cases from scenarios.py live in rviz, at
    100 hz: muscleup (default), typewriter.  Slider window opens for
    each: muscleup (bottom and top heights, bar offset)
    and typewriter (side to side amplitude)

    world frame: x forward (way robot faces), y to robot's left (along bar), z up

    Node:       /trajectory
    Parameters:  case, bottom top offset (muscleup), sideways (typewriter)
    Publish:    /joint_states                   sensor_msgs/JointState
                /pose                           geometry_msgs/PoseStamped
                /twist                          geometry_msgs/TwistStamped
                /visualization_marker_array     visualization_msgs/MarkerArray
    Broadcast:   'world' -> 'pelvis'
"""
import rclpy
import threading
import numpy as np

from math import pi
from asyncio import Future
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseStamped, TwistStamped
from geometry_msgs.msg import TransformStamped, Vector3
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from utils.TransformHelpers import *
from muscleup.KinematicChain import KinematicChain
from muscleup.robot import *
from muscleup.ik import G1
from muscleup.scenarios import make

# slider start values a case can take
OPTIONS = ("bottom", "top", "offset", "sideways")

# slider rate limit, every slider, m/s
RATE = 0.3

def parse(given):
    # {'bottom': '-1.0'} -> {'bottom': -1.0}, every option is a number
    return {k: float(v) for (k, v) in given.items()}

def first_limit(locked, seen, straight, t):
    # once per arm, first joint at limit (seen) and first elbow lockout (straight)
    msgs = []
    for s in SIDES:
        hit = [n for n in locked if n in ARM[s]]
        if hit and s not in seen:
            seen[s] = (t, hit[0])
            msgs.append(f"{s} arm: {', '.join(hit)} at its limit")
        if f"{s}_elbow_joint" in locked and s not in straight:
            straight[s] = t
            msgs.append(f"{s} arm straight (elbow at the lockout): out of reach")
    return msgs

class TrajectoryNode(Node):
    def __init__(self, name, future):
        super().__init__(name)
        self.future = future

        # case and options
        self.case = self.declare_parameter("case", "muscleup").value
        given = {k: str(self.declare_parameter(k, "").value) for k in OPTIONS}
        opts = parse({k: v for (k, v) in given.items() if v != ""})

        # hand chains pelvis -> waist -> arm -> palm
        chains = {s: KinematicChain(self, "pelvis", PALM[s], CHAIN[s]) for s in SIDES}

        # scenario and ik, starts on bar
        self.sc = make(self.case, **opts)
        self.g1 = G1(chains, self.sc.target(0.0))
        self.dt = self.g1.dt
        self.get_logger().info(f"Case '{self.case}': {self.sc.about}  Loop {self.sc.period:.1f} s.")

        # slider window
        self.win = None
        if self.sc.sliders:
            self.knobs = {k: start for (k, _, _, _, start) in self.sc.sliders}
            self.win = Sliders(self.sc.name, self.sc.sliders)

        # publishers and tf broadcaster
        self.pubjoint = self.create_publisher(JointState, "/joint_states", 10)
        self.pubpose = self.create_publisher(PoseStamped, "/pose", 10)
        self.pubtwist = self.create_publisher(TwistStamped, "/twist", 10)
        self.pubmarker = self.create_publisher(MarkerArray, "/visualization_marker_array", 10)
        self.tfbroad = TransformBroadcaster(self)
        (self.seen, self.straight) = ({}, {})      # arms at limit this loop

        # wait for rviz then run at 100hz
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers("/joint_states")):
            pass
        self.t = -self.dt
        self.now = self.get_clock().now()
        self.timer = self.create_timer(self.dt, self.update)

    # Shutdown
    def shutdown(self):
        # Destroy the timer, then shut down the node.
        self.timer.destroy()
        self.destroy_node()

    # Update - send a new joint command every time step.
    def update(self):
        # Increment time.  We do so explicitly to avoid system jitter.
        self.t = self.t + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # sliders rate limited into scenario
        if self.win is not None:
            if not self.win.ok:
                self.get_logger().warn(f"No slider window: {self.win.error}")
                self.win = None
            else:
                rates = {}
                for k in self.knobs:
                    d = np.clip(self.win.values[k] - self.knobs[k], -RATE * self.dt, RATE * self.dt)
                    self.knobs[k] += d
                    rates[k] = d / self.dt
                self.sc.knob(self.knobs, rates)

        # ik step
        tg = self.sc.target(self.t)
        out = self.g1.step(tg)

        # log phases and first limit per arm per loop
        tloop = self.t % self.sc.period
        if tloop < self.dt:
            (self.seen, self.straight) = ({}, {})
        for txt in self.sc.note(self.t - self.dt, self.t):
            self.get_logger().info(f"t = {tloop:5.2f}  {txt}")
        for txt in first_limit(out["locked"], self.seen, self.straight, tloop):
            self.get_logger().warn(f"t = {tloop:5.2f}  {txt}")

        # publish pelvis tf, joints + fingers, desired pose and twist, bars
        header = Header(stamp=self.now.to_msg(), frame_id="world")
        self.tfbroad.sendTransform(TransformStamped(
            header=header, child_frame_id="pelvis",
            transform=Transform_from_Rp(self.g1.Rc, self.g1.pc)))
        self.pubjoint.publish(JointState(
            header=header, name=JOINTS + list(FINGERS),
            position=self.g1.qc.tolist() + list(FINGERS.values()),
            velocity=out["qdot"][6:].tolist() + [0.0] * len(FINGERS)))
        self.pubpose.publish(PoseStamped(header=header, pose=Pose_from_Rp(tg["Rd"], tg["pd"])))
        self.pubtwist.publish(TwistStamped(header=header, twist=Twist_from_vw(tg["vd"], tg["wd"])))
        bars = [Marker(header=header, action=Marker.DELETEALL)]
        for (pc, length) in tg["bars"]:
            bars.append(Marker(header=header, ns="bar", id=len(bars), type=Marker.CYLINDER,
                               action=Marker.ADD, pose=Pose_from_Rp(Rotx(pi/2), pc),
                               scale=Vector3(x=2*BAR_RADIUS, y=2*BAR_RADIUS, z=float(length)),
                               color=ColorRGBA(r=0.8, g=0.8, b=0.85, a=1.0)))
        self.pubmarker.publish(MarkerArray(markers=bars))

####   slider window   ####
# tk window with the sliders a scenario lists (key, label, lo, hi,
# start), start values marked under each slider, runs in own thread,
# node reads values[key]
class Sliders():
    def __init__(self, title, specs):
        self.title = title
        self.specs = specs
        self.values = {k: start for (k, _, _, _, start) in specs}
        self.ok = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            import tkinter as tk
            root = tk.Tk()
        except Exception as e:
            self.ok = False
            self.error = str(e)
            return
        root.title(f"{self.title} sliders")

        def slider(row, key, text, lo, hi, value):
            tk.Label(root, text=text, font=("Sans", 11, "bold")).grid(
                row=row, column=0, sticky='w', padx=10, pady=(10, 0))
            var = tk.DoubleVar(value=value)
            s = tk.Scale(root, from_=lo, to=hi, resolution=0.01, orient="horizontal",
                         length=380, variable=var,
                         command=lambda v: self.values.__setitem__(key, float(v)))
            s.grid(row=row + 1, column=0, padx=10, sticky='w')
            mark = tk.Canvas(root, height=16, highlightthickness=0)
            mark.grid(row=row + 2, column=0, padx=10, sticky="we")
            return (key, var, s, mark, value)

        rows = [slider(3*i, *spec) for (i, spec) in enumerate(self.specs)]

        # start marker, triangle under the slider at its start value
        def marker(s, mark, value):
            x = s.coords(value)[0]
            mark.delete("all")
            mark.create_polygon(x - 6, 14, x + 6, 14, x, 3, fill="royalblue")
            mark.create_text(x + 9, 9, text=f"start {value:+.2f}", anchor='w',
                             fill="royalblue", font=("Sans", 9))
        for (key, var, s, mark, value) in rows:
            s.bind("<Configure>", lambda e, s=s, mark=mark, value=value: marker(s, mark, value))

        def reset():
            for (key, var, s, mark, value) in rows:
                var.set(value)
                self.values[key] = value
        n = 3 * len(rows)
        tk.Button(root, text="reset to start", command=reset).grid(row=n, column=0, pady=8)
        root.mainloop()

####  main code ####
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Create a future object to signal when the trajectory ends.
    future = Future()

    # Initialize the trajectory generator node.
    trajectory = TrajectoryNode("trajectory", future)

    # Spin, meaning keep running (taking care of the timer callbacks
    # and message passing), until interrupted or the trajectory is
    # complete (as signaled by the future object).
    try:
        rclpy.spin_until_future_complete(trajectory, future)
    except KeyboardInterrupt:
        pass

    # Report the reason for shutting down.
    if future.done():
        trajectory.get_logger().info("Stopping: " + future.result())
    else:
        trajectory.get_logger().info("Stopping: Interrupted")

    # Shutdown the node and ROS.
    trajectory.shutdown()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == "__main__":
    main()
