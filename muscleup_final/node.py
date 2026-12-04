'''node.py   (final)

   The ROS node: runs any test case from scenarios.py live in RViz.

      ros2 launch muscleup_final final.launch.py case:=extend_low

   Node:        /muscleup_final
   Parameters:  case, plus the case and IK options as strings ('' = the
                case's default): target dz low pose sync out bottom top
                mode priority damping sliders
   Window:      case muscleup opens a slider window (sliders.py) for the
                bottom and top pelvis heights; sliders:=false turns it off
   Publish:     /joint_states                 sensor_msgs/JointState
                /pose  /twist                 desired pelvis (PoseStamped, TwistStamped)
                /visualization_marker_array   the bar(s)
   Broadcast:   'world' -> 'pelvis'
'''

import rclpy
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
from muscleup_final.robot       import *
from muscleup_final.ik          import MODES
from muscleup_final.run         import parse, build, first_limit
from muscleup_final.scenarios   import BOTTOM_REACH, TOP_REACH
from muscleup_final.sliders     import Sliders


OPTIONS = ('target', 'dz', 'low', 'pose', 'sync', 'out', 'bottom', 'top',
           'mode', 'priority', 'damping', 'sliders')

# How fast the slider heights reach the scenario (m/s), so dragging a
# slider never makes the target jump.
RATE = 0.3


class FinalNode(Node):
    def __init__(self, name, future):
        super().__init__(name)
        self.future = future

        # The case and its options (strings, '' = the case's default).
        self.case = self.declare_parameter('case', 'muscleup').value
        given = {k: str(self.declare_parameter(k, '').value) for k in OPTIONS}
        opts  = parse([f'{k}={v}' for (k, v) in given.items() if v != ''])

        # The test case and the IK (Newton-Raphson onto the bar happens here).
        (self.sc, self.g1) = build(self.case, opts)
        self.dt = self.g1.dt
        self.get_logger().info(f"Case '{self.case}': {self.sc.about}")
        self.get_logger().info(
            f"Torso prescribes {', '.join(MODES[self.g1.mode])}; "
            f"{'priority' if self.g1.priority else 'EQUAL WEIGHTS'}; "
            f"damping {'on' if self.g1.damping else 'OFF'}; loop {self.sc.period:.1f} s")

        # The slider window (muscle-up only): bottom and top heights.
        self.win = None
        if self.case == 'muscleup' and opts.get('sliders', True) is not False:
            z = self.sc.P[:, 2]
            self.hz  = [z[self.sc.bottom_knots[0]], z[self.sc.top_knots[0]]]
            self.win = Sliders(self.hz[0], self.hz[1], BOTTOM_REACH, TOP_REACH)
            self.get_logger().info(
                f"Slider window: bottom out of reach below {BOTTOM_REACH:+.2f}, "
                f"top out of reach above {TOP_REACH:+.2f}")

        # Publishers and the TF broadcaster.
        self.pubjoint  = self.create_publisher(JointState, '/joint_states', 10)
        self.pubpose   = self.create_publisher(PoseStamped, '/pose', 10)
        self.pubtwist  = self.create_publisher(TwistStamped, '/twist', 10)
        self.pubmarker = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.tfbroad   = TransformBroadcaster(self)
        (self.seen, self.straight) = ({}, {})      # arms at a limit, this loop

        # Wait for RVIZ, then run at 100Hz.
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers('/joint_states')):
            pass
        self.t     = -self.dt
        self.now   = self.get_clock().now()
        self.timer = self.create_timer(self.dt, self.update)

    def shutdown(self):
        self.timer.destroy()
        self.destroy_node()

    def update(self):
        self.t   = self.t   + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # Slider heights, rate-limited, into the scenario.
        if self.win is not None:
            if not self.win.ok:
                self.get_logger().warn(f"No slider window: {self.win.error}")
                self.win = None
            else:
                for (k, want) in enumerate((self.win.bottom, self.win.top)):
                    self.hz[k] += np.clip(want - self.hz[k], -RATE * self.dt, RATE * self.dt)
                self.sc.heights(*self.hz)

        # One IK step.
        tg  = self.sc.target(self.t)
        out = self.g1.step(tg)
        if self.win is not None:
            (self.win.cmd, self.win.actual) = (tg['pd'][2] - PBAR[2], self.g1.p[2] - PBAR[2])

        # Log the phases, and when each arm first reaches a limit (once
        # per loop).
        tloop = self.t % self.sc.period
        if tloop < self.dt:
            (self.seen, self.straight) = ({}, {})
        for txt in self.sc.note(self.t - self.dt, self.t):
            self.get_logger().info(f"t = {tloop:5.2f}  {txt}")
        for txt in first_limit(out['locked'], self.seen, self.straight, tloop):
            self.get_logger().warn(f"t = {tloop:5.2f}  {txt}")

        # Publish the pelvis TF, joints (plus the fixed fingers), the
        # desired pelvis pose/twist, and the bar(s).
        header = Header(stamp=self.now.to_msg(), frame_id='world')
        self.tfbroad.sendTransform(TransformStamped(
            header=header, child_frame_id='pelvis',
            transform=Transform_from_Rp(self.g1.R, self.g1.p)))
        self.pubjoint.publish(JointState(
            header=header, name=JOINTS + list(FINGERS),
            position=self.g1.q.tolist() + list(FINGERS.values()),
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


def main(args=None):
    rclpy.init(args=args)
    future = Future()
    node = FinalNode('muscleup_final', future)
    try:
        rclpy.spin_until_future_complete(node, future)
    except KeyboardInterrupt:
        pass
    node.shutdown()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == "__main__":
    main()
