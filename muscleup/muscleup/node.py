'''node.py

   runs any test case from scenarios.py live in rviz, slider window
   sets the muscleup bottom and top heights, the bar offset, the hand
   spacing and the pelvis sideways position

   world frame: x forward (the way the robot faces), y to the robot's
   left (along the bar), z up

   Node:        /muscleup
   Parameters:  case target dz low pose sync out bottom top offset spacing
                sideways
                mode priority damping sliders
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
from muscleup.scenarios         import FIELDS, OFFSET_MAX, SPACING_MIN, SPACING_MAX, SIDEWAYS_MAX
from muscleup.scenarios         import reach_limits, make

OPTIONS = ('target', 'dz', 'low', 'pose', 'sync', 'out', 'bottom', 'top', 'offset',
           'spacing', 'sideways', 'mode', 'priority', 'damping', 'sliders')

IKOPTS  = ('mode', 'priority', 'damping')

# slider rate limit, every slider, m/s
RATE = 0.3

# readout: sideways miss that counts as out of reach, m (the torso tracks
# y exactly when in reach, so unlike z there is no damping lag to allow for)
Y_MISS = 0.02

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

        # slider window, muscleup only
        self.win = None
        if self.case == 'muscleup' and opts.get('sliders', True) is not False:
            z = self.sc.P[:, 2]
            self.hz  = [z[self.sc.bottom_knots[0]], z[self.sc.top_knots[0]],
                        2 * self.sc.P[0, FIELDS.index('rz')],
                        2 * (WIDTH + self.sc.P[0, FIELDS.index('ly')]),
                        self.sc.P[0, FIELDS.index('y')]]
            self.win = Sliders(*self.hz)
            (lo, hi) = reach_limits(self.hz[3], self.hz[2])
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

        # slider heights rate limited into scenario
        if self.win is not None:
            if not self.win.ok:
                self.get_logger().warn(f"No slider window: {self.win.error}")
                self.win = None
            else:
                step = [np.clip(want - h, -RATE * self.dt, RATE * self.dt) for (want, h)
                        in zip((self.win.bottom, self.win.top, self.win.offset,
                                self.win.spacing, self.win.sideways), self.hz)]
                self.hz = [h + d for (h, d) in zip(self.hz, step)]
                self.sc.heights(self.hz[0], self.hz[1])
                self.sc.offset(self.hz[2], step[2] / self.dt)
                self.sc.spacing(self.hz[3], step[3] / self.dt)
                self.sc.shift(self.hz[4], step[4] / self.dt)

        # ik step
        tg  = self.sc.target(self.t)
        out = self.g1.step(tg)
        # slider readout, out of reach if an elbow is at the lockout or the
        # target is past where the arms go straight, not just tracking error,
        # the limits move with the bar offset and hand spacing
        if self.win is not None:
            cmd = tg['pd'][2] - PBAR[2]
            (lo, hi) = reach_limits(self.hz[3], self.hz[2])
            out_of_reach = (any('elbow' in n for n in out['locked'])
                            or not (lo <= cmd <= hi)
                            or abs(self.g1.pc[1] - tg['pd'][1]) > Y_MISS)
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
#   tk window with bottom and top pelvis height, bar offset, hand
#   spacing and pelvis sideways sliders for muscleup, start values marked
#   under each slider, runs in own thread, node reads the sliders and
#   writes state (cmd z, actual z, cmd y, actual y, out of reach)
#
class Sliders():
    def __init__(self, bottom, top, offset=0.0, spacing=2*WIDTH, sideways=0.0):
        (self.bottom, self.top, self.offset) = (bottom, top, offset)
        (self.spacing, self.sideways)        = (spacing, sideways)
        self.default = (bottom, top, offset, spacing, sideways)
        self.state              = None
        self.ok = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            import tkinter as tk
            root = tk.Tk()
        except Exception as e:            # no tkinter or display
            self.ok = False
            self.error = str(e)
            return
        root.title('Muscle-up heights')

        def slider(row, text, lo, hi, value, setter):
            tk.Label(root, text=text, font=('Sans', 11, 'bold')).grid(
                row=row, column=0, sticky='w', padx=10, pady=(10, 0))
            var = tk.DoubleVar(value=value)
            s = tk.Scale(root, from_=lo, to=hi, resolution=0.01, orient='horizontal',
                         length=380, variable=var, command=lambda v: setter(float(v)))
            s.grid(row=row + 1, column=0, padx=10, sticky='w')
            mark = tk.Canvas(root, height=16, highlightthickness=0)
            mark.grid(row=row + 2, column=0, padx=10, sticky='we')
            return (var, s, mark, value)

        sb = slider(0, 'Bottom (hang) pelvis z, m', -1.20, -0.50, self.bottom,
                    lambda v: setattr(self, 'bottom', v))
        st = slider(3, 'Top (support) pelvis z, m', -0.05,  0.60, self.top,
                    lambda v: setattr(self, 'top', v))
        so = slider(6, 'Bar offset, m (+ right bar higher, - left bar higher)',
                    -OFFSET_MAX, OFFSET_MAX, self.offset,
                    lambda v: setattr(self, 'offset', v))
        sw = slider(9, 'Hand spacing on the bar, m', SPACING_MIN, SPACING_MAX, self.spacing,
                    lambda v: setattr(self, 'spacing', v))
        sy = slider(12, "Pelvis sideways y, m (+ robot's left, - robot's right)",
                    -SIDEWAYS_MAX, SIDEWAYS_MAX, self.sideways,
                    lambda v: setattr(self, 'sideways', v))
        (vb, vt, vo, vw, vy) = (sb[0], st[0], so[0], sw[0], sy[0])

        # start marker, triangle under the slider at its start value,
        # redrawn once the slider is laid out
        def marker(s, mark, value):
            x = s.coords(value)[0]
            mark.delete('all')
            mark.create_polygon(x - 6, 14, x + 6, 14, x, 3, fill='royalblue')
            mark.create_text(x + 9, 9, text=f'start {value:+.2f}', anchor='w',
                             fill='royalblue', font=('Sans', 9))
        for (var, s, mark, value) in (sb, st, so, sw, sy):
            s.bind('<Configure>', lambda e, s=s, mark=mark, value=value: marker(s, mark, value))

        def reset():
            (b, t, o, w, y) = self.default
            vb.set(b); vt.set(t); vo.set(o); vw.set(w); vy.set(y)
            (self.bottom, self.top, self.offset) = (b, t, o)
            (self.spacing, self.sideways)        = (w, y)
        tk.Button(root, text='Reset to the normal muscle-up', command=reset).grid(
            row=15, column=0, pady=8)

        status = tk.Label(root, text='', font=('Mono', 10), justify='left')
        status.grid(row=16, column=0, sticky='w', padx=10, pady=(0, 10))

        def poll():
            if self.state is not None:
                (cmd, actual, cmdy, actualy, out) = self.state
                (dz, dy) = (actual - cmd, actualy - cmdy)
                where = f"{100*abs(dz):.1f} cm {'above' if dz > 0 else 'below'}"
                if abs(dy) > 0.005:
                    where += f" and {100*abs(dy):.1f} cm {'left' if dy > 0 else 'right'} of"
                where += " the target"
                if out:
                    (txt, color) = (f'OUT OF REACH: torso stops {where}', 'firebrick')
                else:
                    (txt, color) = ('in reach', 'darkgreen')
                status.config(text=f'commanded z {cmd:+.3f}   actual z {actual:+.3f}\n'
                                   f'commanded y {cmdy:+.3f}   actual y {actualy:+.3f}\n' + txt,
                              fg=color)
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
