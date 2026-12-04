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

## 3. Run a demo

**UBUNTU TERMINAL** (in each new terminal, first: `source ~/robotws/install/setup.bash`)

Run one command. It loops until you press **Ctrl+C** (or close RViz); then
run the next. The terminal prints each phase and when each arm reaches a
limit. There are three demos.

### Demo 1: the muscle-up, with sliders

```bash
ros2 launch muscleup final.launch.py
```

By default the arms are as straight as they can get while still in range:
the hang is at −0.78 and the support at +0.19 (elbows about 0.96 / 1.05 rad,
torso within about 17 mm).

A **slider window** opens with four sliders:

* *Bottom*: the pelvis height in the hang.
* *Top*: the pelvis height in support.
* *Bar offset*: splits the bar into two uneven bars (+: right bar higher,
  −: left bar higher). Each bar moves half the offset, up to ±0.40.
* *Hand spacing*: the distance between the hands along the bar (0.25 to
  0.85, default 0.44).

Drag Bottom below −0.80 (too low: arms straight) and Top above +0.21 (too
high: arms locked out) to test both limits in one motion. The window shows
the commanded and actual height, and how far short the torso stops. Drag them
back (or press *Reset to the start*) and the motion recovers. The sliders
move the target at 0.3 m/s, so dragging never makes it jump.

### Demo 2: the typewriter (side to side in the pull-up)

```bash
ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz
```

The robot hangs with straight arms, pulls up, moves side to side along the
bar twice (left, right, left, right), comes back to the middle and lowers
(13 s loop). Its own slider window has one slider, *Side-to-side
amplitude*: how far each swing goes, from 0 (a plain pull-up, the start) to
0.40 m. Left is the robot's left. The window shows the commanded and actual
z and y, and turns red when the torso falls more than 3 cm short sideways
or an elbow is straight. The front view (`view:=muscleup.rviz`) shows the
sideways motion best.

### Demo 3: the chicken dance (in the pull-up)

```bash
ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz
```

The robot hangs with straight arms, pulls up, flaps both elbows out and in
three times (shoulder roll 0.20 ↔ 1.2 rad), then lowers (12.5 s loop).
While it flaps, the hands and the body stay fixed: only each arm's 7th
degree of freedom (the elbow's swivel circle) moves.

## Archive

Other cases and options. We don't expect to need them, but they still work.

**Start the sliders somewhere else:**
```bash
ros2 launch muscleup final.launch.py bottom:=-0.9 top:=0.25 offset:=0.2 spacing:=0.6
```
```bash
ros2 launch muscleup final.launch.py case:=typewriter sideways:=0.15 view:=muscleup.rviz
```

**Straight arms at the bottom**: bent hang → full extension → asked to go
lower → back in range → pull-up (`target`: pelvis height):
```bash
ros2 launch muscleup final.launch.py case:=extend_low
```
```bash
ros2 launch muscleup final.launch.py case:=extend_low target:=-1.5
```

**Straight arms at the top**: support → pushed up past lockout → back → lower:
```bash
ros2 launch muscleup final.launch.py case:=extend_high
```
```bash
ros2 launch muscleup final.launch.py case:=extend_high target:=0.5
```

**Two bars at different heights**, one hand on each (`dz`: how much higher
the right bar is):
```bash
ros2 launch muscleup final.launch.py case:=uneven dz:=0.35 view:=muscleup.rviz
```

**Asymmetric grips**: which arm runs out of reach first (`dz`, `low`):
```bash
ros2 launch muscleup final.launch.py case:=asym view:=muscleup.rviz
```

**How much of the torso to prescribe** (`mode`: full, pos, upright, height):
```bash
ros2 launch muscleup final.launch.py case:=reach dz:=0.10 mode:=full view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=reach dz:=0.10 mode:=height view:=muscleup.rviz
```

**Chicken dance variants** (`sync`: both elbows together or alternating;
`pose`: where it flaps: hang, pull, support, straight; `out`: shoulder roll the elbows
flap out to, rad, default 1.2):
```bash
ros2 launch muscleup final.launch.py case:=chicken sync:=false view:=muscleup.rviz
```
```bash
ros2 launch muscleup final.launch.py case:=chicken pose:=hang view:=muscleup.rviz
```

**Comparisons**: no primary correction (all rows equal, like update 1), or
no damping:
```bash
ros2 launch muscleup final.launch.py case:=extend_low priority:=false
```
```bash
ros2 launch muscleup final.launch.py case:=extend_low damping:=false
```

**All options**:

| Option | Cases | Meaning |
|---|---|---|
| `case` | all | muscleup (default), typewriter, chicken, extend_low, extend_high, uneven, asym, reach |
| `view` | all | `muscleup_side.rviz` (default, side view) or `muscleup.rviz` (front view) |
| `bottom`, `top` | muscleup | hang / support pelvis height, rel. bar |
| `offset` | muscleup | right bar minus left bar height, ±0.40 |
| `spacing` | muscleup | distance between the hands, 0.25 to 0.85 |
| `sideways` | typewriter | side-to-side amplitude, 0 to 0.40 |
| `target` | extend_low, extend_high | pelvis height asked for |
| `dz` | uneven, asym, reach | how much higher the right grip is |
| `low` | asym | the pelvis height in the last phase |
| `mode` | all | torso rows: full, pos, upright, height |
| `pose`, `sync`, `out` | chicken | where it flaps (hang/pull/support/straight), together/alternating, shoulder roll out (rad) |
| `priority`, `damping` | all | `false` turns off the primary correction / damping |
