# Commands

Where each block goes:

* **MAC TERMINAL**: the macOS Terminal app.
* **UBUNTU TERMINAL**: a terminal *inside the Ubuntu desktop* (the one you
  open through Windows App). RViz needs this one; it can't open from
  `multipass shell`.

## 0. Remove the old version (once)

The old `muscle-up` folder (package `muscleup_final`) breaks the build if
it is still in the workspace.

**UBUNTU TERMINAL**
```bash
cd ~/robotws
rm -rf src/muscle-up build/muscleup_final install/muscleup_final
ls src
```
`ls src` should not show `muscle-up`.

## 1. Copy the project into the VM (once, and after every change)

**MAC TERMINAL**
```bash
multipass start jazzy
rm -f ~/Downloads/muscleup.zip
cd ~/Desktop/muscle-up
zip -r ~/Downloads/muscleup.zip muscleup -x "*/__pycache__/*"
multipass transfer ~/Downloads/muscleup.zip jazzy:/home/ubuntu/
```

**UBUNTU TERMINAL**
```bash
cd ~/robotws/src
rm -rf ~/robotws/src/muscleup ~/robotws/build/muscleup ~/robotws/install/muscleup
unzip -o ~/muscleup.zip
ls ~/robotws/src/muscleup
```
The last line should show `launch  muscleup  package.xml  resource  rviz  setup.cfg  setup.py  urdf`.

## 2. Build (once, and after every copy)

**UBUNTU TERMINAL**
```bash
cd ~/robotws
colcon build --symlink-install
source ~/robotws/install/setup.bash
```

## 3. Run a case

**UBUNTU TERMINAL** (in each new terminal, first: `source ~/robotws/install/setup.bash`)

Run one command. It loops until you press **Ctrl+C** (or close RViz); then
run the next. The terminal prints each phase and when each arm reaches a
limit.

The muscle-up. By default the arms are as straight as they can get
while still in range: the hang is at −0.78 and the support at +0.19
(elbows about 0.96 / 1.05 rad, torso within about 17 mm).

A **slider window** opens with it: *Bottom* is the pelvis
height in the hang, *Top* is the height in support, *Bar offset* splits the
bar into two uneven bars (+: right bar higher, −: left bar higher; each bar
moves half the offset, up to ±0.40). Drag Bottom below
−0.80 (too low: arms straight) and Top above +0.21 (too high: arms
locked out) to test both limits in one motion. The window shows the
commanded vs actual height and how far short the torso stops. Drag them
back (or press Reset) and the motion recovers. The heights follow the
sliders at 0.3 m/s, so dragging never makes the target jump.
```bash
ros2 launch muscleup final.launch.py
```
No window: `sliders:=false`.

Straight arms at the bottom: bent hang → full extension → asked to go lower → back in range → pull-up:
```bash
ros2 launch muscleup final.launch.py case:=extend_low
```
```bash
ros2 launch muscleup final.launch.py case:=extend_low target:=-1.5
```

Straight arms at the top: support → pushed up past lockout → back → lower:
```bash
ros2 launch muscleup final.launch.py case:=extend_high
```

Side to side (too far left, then too far right):
```bash
ros2 launch muscleup final.launch.py case:=side view:=muscleup.rviz
```

Front and back of the bar:
```bash
ros2 launch muscleup final.launch.py case:=swing
```

Twist (pelvis turned left and right):
```bash
ros2 launch muscleup final.launch.py case:=twist view:=muscleup.rviz
```

Two bars at different heights, one hand on each:
```bash
ros2 launch muscleup final.launch.py case:=uneven view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=uneven dz:=0.35 view:=muscleup.rviz
```

Asymmetric grips: which arm runs out of reach first:
```bash
ros2 launch muscleup final.launch.py case:=asym view:=muscleup.rviz
```

How much of the torso to prescribe (same hard reach, one mode at a time):
```bash
ros2 launch muscleup final.launch.py case:=reach dz:=0.10 mode:=full view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=reach dz:=0.10 mode:=upright view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=reach dz:=0.10 mode:=height view:=muscleup.rviz
```

Chicken dance (the arm's 7th DOF):
```bash
ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=chicken sync:=false view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=chicken pose:=straight view:=muscleup.rviz
```

Comparisons (no primary correction, all rows equal like update 1; no damping):
```bash
ros2 launch muscleup final.launch.py case:=extend_low priority:=false
```
```bash
ros2 launch muscleup final.launch.py case:=extend_low damping:=false
```

Options: `view:=muscleup.rviz` is the front view (default: side).
`target` (extend_low/extend_high: pelvis height; side/swing: distance;
twist: angle), `dz` (uneven/asym/reach: how much higher the right grip
is), `low` (asym), `pose` (chicken: hang, pull, straight), `sync`, `out`
(chicken), `bottom`, `top` (muscleup: hang / support pelvis height),
`offset` (muscleup: right bar minus left bar height, ±0.40),
`sliders` (muscleup: false = no window), `mode` (full, pos, upright, height), `priority`, `damping`.
