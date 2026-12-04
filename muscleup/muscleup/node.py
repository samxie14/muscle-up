'''node.py

   runs any test case from scenarios.py live in rviz, a slider window
   opens for the cases that list sliders: muscleup (bottom and top
   heights, bar offset, hand spacing) and typewriter (side-to-side
   amplitude)

   world frame: x forward (the way the robot faces), y to the robot's
   left (along the bar), z up

   Node:        /muscleup
   Parameters:  case target dz low pose sync out bottom top offset spacing
                sideways mode priority damping
   Publish:     /joint_states                   sensor_msgs/JointState
                /pose                           geometry_msgs/PoseStamped
                /twist                          geometry_msgs/TwistStamped
                /visualization_marker_array     visualization_msgs/MarkerArray
   Broadcast:   'world' -> 'pelvis'

'''

import rclpy
import threading
import numpy as np

from math                       import pi
from asyncio                    import Future
from rclpy.node                 import Node
from tf2_ros                    import TransformBroadcaster
from geometry_msgs.msg          import PoseStamped, TwistStamped
from geometry_msgs.msg          import TransformStamped, Vector3
from sensor_msgs.msg            import JointState
from std_msgs.msg               import Header, ColorRGBA
from visualization_msgs.msg     import Marker, MarkerArray

from utils.TransformHelpers     import *
from muscleup.KinematicChain    import KinematicChain
from muscleup.robot             import *
from muscleup.ik                import G1, MODES
from muscleup.scenarios         import reach_limits, make

OPTIONS = ('target', 'dz', 'low', 'pose', 'sync', 'out', 'bottom', 'top', 'offset',
           'spacing', 'sideways', 'mode', 'priority', 'damping')

IKOPTS  = ('mode', 'priority', 'damping')

# slider rate limit, every slider, m/s
RATE = 0.3

# readout: sideways miss that counts as out of reach, m (in reach the
# torso trails at most 21 mm while swinging, at amplitude 0.15)
Y_MISS = 0.03

def parse(given):
    # {'target': '-1.0', 'sync': 'false'} -> {'target': -1.0, 'sync': False}
    opts = {}
    for (k, v) in given.items():
        if v.lower() in ('true', 'on', 'yes'):     v = True
        elif v.lower() in ('false', 'off', 'no'):  v = False
        else:
            try:               v = float(v)
            except ValueError: pass
        opts[k] = v
    return opts

def first_limit(locked, seen, straight, t):
    # once per arm, first joint at limit (seen) and first elbow lockout (straight)
    msgs = []
    for s in SIDES:
        hit = [n for n in locked if n in ARM[s]]
        if hit and s not in seen:
            seen[s] = (t, hit[0])
            msgs.append(f"{s} arm: {', '.join(hit)} at its limit")
        if f'{s}_elbow_joint' in locked and s not in straight:
            straight[s] = t
            msgs.append(f"{s} arm straight (elbow at the lockout): out of reach")
    return msgs

class FinalNode(Node):
    def __init__(self, name, future):
        super().__init__(name)
        self.future = future

        # case and options, '' is case default
        self.case = self.declare_parameter('case', 'muscleup').value
        given = {k: str(self.declare_parameter(k, '').value) for k in OPTIONS}
        opts  = parse({k: v for (k, v) in given.items() if v != ''})

        # hand chains from /robot_description, pelvis -> waist -> arm -> palm
        chains = {s: KinematicChain(self, 'pelvis', PALM[s], CHAIN[s]) for s in SIDES}

        # scenario and ik, starts on bar
        self.sc = make(self.case, **{k: v for (k, v) in opts.items() if k not in IKOPTS})
        self.g1 = G1(chains, self.sc.target(0.0),
                     mode=opts.get('mode', self.sc.mode),
                     priority=opts.get('priority', True),
                     damping=opts.get('damping', True))
        self.dt = self.g1.dt
        self.get_logger().info(f"Case '{self.case}': {self.sc.about}")
        self.get_logger().info(
            f"Torso prescribes {', '.join(MODES[self.g1.mode])}; "
            f"{'priority' if self.g1.priority else 'EQUAL WEIGHTS'}; "
            f"damping {'on' if self.g1.damping else 'OFF'}; loop {self.sc.period:.1f} s")

        # slider window, for cases that list sliders
        self.win = None
        if self.sc.sliders:
            self.knobs = {k: start for (k, _, _, _, start) in self.sc.sliders}
            self.win   = Sliders(self.sc.name, self.sc.sliders)
            if 'bottom' in self.knobs:
                (lo, hi) = reach_limits(self.knobs['spacing'], self.knobs['offset'])
                self.get_logger().info(
                    f"Slider window: bottom out of reach below {lo:+.2f}, top above {hi:+.2f} "
                    f"(these move with the bar offset and hand spacing)")

        # publishers and tf broadcaster
        self.pubjoint  = self.create_publisher(JointState, '/joint_states', 10)
        self.pubpose   = self.create_publisher(PoseStamped, '/pose', 10)
        self.pubtwist  = self.create_publisher(TwistStamped, '/twist', 10)
        self.pubmarker = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.tfbroad   = TransformBroadcaster(self)
        (self.seen, self.straight) = ({}, {})      # arms at limit this loop

        # wait for rviz then run at 100hz
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers('/joint_states')):
            pass
        self.t     = -self.dt
        self.now   = self.get_clock().now()
        self.timer = self.create_timer(self.dt, self.update)

    # Shutdown
    def shutdown(self):
        self.timer.destroy()
        self.destroy_node()

    # Update - send a new joint command every time step.
    def update(self):
        self.t   = self.t   + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # sliders rate limited into the scenario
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
        tg  = self.sc.target(self.t)
        out = self.g1.step(tg)

        # slider readout, out of reach if an elbow is at the lockout, or the
        # height command is past the reach limits (muscleup, they move with
        # the bar offset and hand spacing), or the torso misses sideways by
        # more than Y_MISS (typewriter), never just a height tracking error
        if self.win is not None:
            out_of_reach = any('elbow' in n for n in out['locked'])
            cmd = tg['pd'][2] - PBAR[2]
            if 'bottom' in self.knobs:
                (lo, hi) = reach_limits(self.knobs['spacing'], self.knobs['offset'])
                out_of_reach = out_of_reach or not (lo <= cmd <= hi)
            if 'sideways' in self.knobs:
                out_of_reach = out_of_reach or abs(self.g1.pc[1] - tg['pd'][1]) > Y_MISS
            self.win.state = (cmd, self.g1.pc[2] - PBAR[2],
                              tg['pd'][1], self.g1.pc[1], out_of_reach)

        # log phases and first limit per arm per loop
        tloop = self.t % self.sc.period
        if tloop < self.dt:
            (self.seen, self.straight) = ({}, {})
        for txt in self.sc.note(self.t - self.dt, self.t):
            self.get_logger().info(f"t = {tloop:5.2f}  {txt}")
        for txt in first_limit(out['locked'], self.seen, self.straight, tloop):
            self.get_logger().warn(f"t = {tloop:5.2f}  {txt}")

        # publish pelvis tf, joints + fingers, desired pose and twist, bars
        header = Header(stamp=self.now.to_msg(), frame_id='world')
        self.tfbroad.sendTransform(TransformStamped(
            header=header, child_frame_id='pelvis',
            transform=Transform_from_Rp(self.g1.Rc, self.g1.pc)))
        self.pubjoint.publish(JointState(
            header=header, name=JOINTS + list(FINGERS),
            position=self.g1.qc.tolist() + list(FINGERS.values()),
            velocity=out['qdot'][6:].tolist() + [0.0] * len(FINGERS)))
        self.pubpose.publish(PoseStamped(header=header, pose=Pose_from_Rp(tg['Rd'], tg['pd'])))
        self.pubtwist.publish(TwistStamped(header=header, twist=Twist_from_vw(tg['vd'], tg['wd'])))
        bars = [Marker(header=header, action=Marker.DELETEALL)]
        for (pc, length) in tg['bars']:
            bars.append(Marker(header=header, ns='bar', id=len(bars), type=Marker.CYLINDER,
                               action=Marker.ADD, pose=Pose_from_Rp(Rotx(pi/2), pc),
                               scale=Vector3(x=2*BAR_RADIUS, y=2*BAR_RADIUS, z=float(length)),
                               color=ColorRGBA(r=0.8, g=0.8, b=0.85, a=1.0)))
        self.pubmarker.publish(MarkerArray(markers=bars))

#
#   Slider Window
#
#   tk window with the sliders a scenario lists (key, label, lo, hi,
#   start), start values marked under each slider, runs in own thread,
#   node reads values[key] and writes state (cmd z, actual z, cmd y,
#   actual y, out of reach)
#
class Sliders():
    def __init__(self, title, specs):
        self.title   = title
        self.specs   = specs
        self.values  = {k: start for (k, _, _, _, start) in specs}
        self.state   = None
        self.ok      = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            import tkinter as tk
            root = tk.Tk()
        except Exception as e:            # no tkinter or display
            self.ok = False
            self.error = str(e)
            return
        root.title(f'{self.title} sliders')

        def slider(row, key, text, lo, hi, value):
            tk.Label(root, text=text, font=('Sans', 11, 'bold')).grid(
                row=row, column=0, sticky='w', padx=10, pady=(10, 0))
            var = tk.DoubleVar(value=value)
            s = tk.Scale(root, from_=lo, to=hi, resolution=0.01, orient='horizontal',
                         length=380, variable=var,
                         command=lambda v: self.values.__setitem__(key, float(v)))
            s.grid(row=row + 1, column=0, padx=10, sticky='w')
            mark = tk.Canvas(root, height=16, highlightthickness=0)
            mark.grid(row=row + 2, column=0, padx=10, sticky='we')
            return (key, var, s, mark, value)

        rows = [slider(3*i, *spec) for (i, spec) in enumerate(self.specs)]

        # start marker, triangle under the slider at its start value,
        # redrawn once the slider is laid out
        def marker(s, mark, value):
            x = s.coords(value)[0]
            mark.delete('all')
            mark.create_polygon(x - 6, 14, x + 6, 14, x, 3, fill='royalblue')
            mark.create_text(x + 9, 9, text=f'start {value:+.2f}', anchor='w',
                             fill='royalblue', font=('Sans', 9))
        for (key, var, s, mark, value) in rows:
            s.bind('<Configure>', lambda e, s=s, mark=mark, value=value: marker(s, mark, value))

        def reset():
            for (key, var, s, mark, value) in rows:
                var.set(value)
                self.values[key] = value
        n = 3 * len(rows)
        tk.Button(root, text='Reset to the start', command=reset).grid(row=n, column=0, pady=8)

        status = tk.Label(root, text='', font=('Mono', 10), justify='left')
        status.grid(row=n + 1, column=0, sticky='w', padx=10, pady=(0, 10))

        def poll():
            if self.state is not None:
                (cmd, actual, cmdy, actualy, out) = self.state
                (dz, dy) = (actual - cmd, actualy - cmdy)
                side = 'sideways' in self.values           # typewriter shows y too
                where = f"{100*abs(dz):.1f} cm {'above' if dz > 0 else 'below'}"
                if side and abs(dy) > 0.005:
                    where += f" and {100*abs(dy):.1f} cm {'left' if dy > 0 else 'right'} of"
                where += " the target"
                if out:
                    (txt, color) = (f'OUT OF REACH: torso stops {where}', 'firebrick')
                else:
                    (txt, color) = ('in reach', 'darkgreen')
                lines = f'commanded z {cmd:+.3f}   actual z {actual:+.3f}\n'
                if side:
                    lines += f'commanded y {cmdy:+.3f}   actual y {actualy:+.3f}\n'
                status.config(text=lines + txt, fg=color)
            root.after(100, poll)
        poll()
        root.mainloop()

#
#  Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Create a future object to signal when the trajectory ends.
    future = Future()

    # Initialize the trajectory generator node.
    node = FinalNode('muscleup', future)

    # spin until interrupted
    try:
        rclpy.spin_until_future_complete(node, future)
    except KeyboardInterrupt:
        pass

    # Shutdown the node and ROS.
    node.shutdown()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == "__main__":
    main()
