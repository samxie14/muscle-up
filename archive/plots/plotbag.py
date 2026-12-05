#!/usr/bin/env python3
'''plotbag.py

   plot a ros2 bag recorded while a muscleup case runs, in the style of
   the class plots (joint positions over joint velocities), but only for
   the joints you pick, plus the commanded vs actual pelvis height

   record (in ~/robotws/data, before launching the case):
      ros2 bag record -o <name> /joint_states /pose /tf

   plot:
      python3 plotbag.py <name>                       joints: elbows, shoulder pitch
      python3 plotbag.py <name> --joints elbow wrist_roll
      python3 plotbag.py <name> --pelvis              adds commanded vs actual pelvis z
      python3 plotbag.py <name> --t0 2 --t1 15        time window, s
      python3 plotbag.py <name> --out name.png        save instead of show

   not part of the muscleup package, needs a sourced ros2 jazzy terminal
'''

import argparse
import numpy as np
import matplotlib.pyplot as plt
import rosbag2_py

from rclpy.serialization   import deserialize_message
from rosidl_runtime_py.utilities import get_message

def read(bag):
    # every message in the bag, {topic: [(t, msg)]}, t in s from the start
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {name: [] for name in types}
    while reader.has_next():
        (topic, raw, t) = reader.read_next()
        data[topic].append((t * 1e-9, deserialize_message(raw, types[topic])))
    t0 = min(m[0][0] for m in data.values() if m)
    return {k: [(t - t0, m) for (t, m) in v] for (k, v) in data.items()}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--joints', nargs='+', default=['elbow', 'shoulder_pitch'])
    ap.add_argument('--pelvis', action='store_true')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=1e9)
    ap.add_argument('--title', default=None)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()

    data  = read(a.bag)
    js    = [(t, m) for (t, m) in data.get('/joint_states', []) if a.t0 <= t <= a.t1]
    names = [n for n in js[0][1].name if any(k in n for k in a.joints)]
    t     = np.array([t for (t, _) in js])
    pos   = np.array([[m.position[list(m.name).index(n)] for n in names] for (_, m) in js])
    vel   = np.array([[m.velocity[list(m.name).index(n)] for n in names] for (_, m) in js])

    rows = 3 if a.pelvis else 2
    (fig, ax) = plt.subplots(rows, 1, sharex=True, figsize=(8, 2.6 * rows))
    # left arm dashed over the right, so both show when they match
    for (k, n) in enumerate(names):
        style = '--' if n.startswith('left') else '-'
        ax[0].plot(t, pos[:, k], style, label=n.replace('_joint', ''), zorder=3 if style == '--' else 2)
        ax[1].plot(t, vel[:, k], style, zorder=3 if style == '--' else 2)
    ax[0].set_ylabel('Position (rad)')
    ax[1].set_ylabel('Velocity (rad/sec)')
    ax[0].legend(fontsize=7, loc='best')
    ax[0].set_title(a.title or f"Joint Data in '{a.bag}'")

    if a.pelvis:
        # commanded pelvis z from /pose, actual from the world -> pelvis tf
        pd = [(t, m.pose.position.z) for (t, m) in data.get('/pose', []) if a.t0 <= t <= a.t1]
        pc = [(t, tr.transform.translation.z) for (t, m) in data.get('/tf', [])
              for tr in m.transforms if tr.child_frame_id == 'pelvis' and a.t0 <= t <= a.t1]
        if pd: ax[2].plot(*zip(*pd), '--', label='commanded')
        if pc: ax[2].plot(*zip(*pc), label='actual')
        ax[2].set_ylabel('Pelvis z (m, world)')
        ax[2].legend(fontsize=7)

    for x in ax:
        x.grid(True)
    ax[-1].set_xlabel('Time (sec)')
    fig.tight_layout()
    if a.out:
        fig.savefig(a.out, dpi=150)
        print(f'saved {a.out}')
    else:
        plt.show()

if __name__ == '__main__':
    main()
