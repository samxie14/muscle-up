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
(elbows about 1.09 rad at both ends, torso within about 6 mm).

A **slider window** opens with it: *Bottom* is the pelvis
height in the hang, *Top* is the height in support. Drag Bottom below
−0.80 (too low: arms straight) and Top above +0.21 (too high: arms
locked out) to test both limits in one motion. The window shows the
commanded vs actual height and how far short the torso stops. Drag them
back (or press Reset) and the motion recovers. The heights follow the
sliders at 0.3 m/s, so dragging never makes the target jump.
```bash
ros2 launch muscleup final.launch.py
```
Start with bent arms at both ends (the old default):
```bash
ros2 launch muscleup final.launch.py bottom:=-0.73 top:=0.12
```
Start with heights already set (just past, or well past, each limit):
```bash
ros2 launch muscleup final.launch.py bottom:=-0.82 top:=0.24
```
```bash
ros2 launch muscleup final.launch.py bottom:=-1.2 top:=0.6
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

Comparisons (equal weights like update 1; no damping):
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
`sliders` (muscleup: false = no window), `mode` (full, pos, upright, height), `priority`, `damping`.

---

## 4. Printed numbers (only if you need them)

These run the same cases without RViz and print a short check: hands on
the bar, joint speed / jumps / oscillation, limits, which arm runs out of
reach first, and how fast it recovers.

**UBUNTU TERMINAL** (or `multipass shell jazzy` from the MAC TERMINAL)
```bash
source ~/robotws/install/setup.bash
cd ~/robotws/src/muscleup
python3 -m muscleup.run list
python3 -m muscleup.run muscleup
python3 -m muscleup.run muscleup bottom=-0.82 top=0.24
python3 -m muscleup.run muscleup bottom=-1.2 top=0.6
python3 -m muscleup.run extend_low
python3 -m muscleup.run extend_high
python3 -m muscleup.run side
python3 -m muscleup.run asym
python3 -m muscleup.run chicken
python3 -m muscleup.run extend_low priority=false
python3 -m muscleup.run extend_low damping=false
python3 -m muscleup.run compare reach dz=0.10
python3 -m muscleup.run compare reach dz=0.25
```
Any case and option from section 3 works here as `name=value`.
