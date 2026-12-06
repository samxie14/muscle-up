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
the hang is at −0.78 and the support at +0.19 (elbows about 0.95 / 1.05 rad,
torso within about 17 mm).

A **slider window** opens with four sliders:

* *bottom*: the pelvis height in the hang.
* *top*: the pelvis height in support.
* *bar offset*: splits the bar into two uneven bars (+: right bar higher,
  −: left bar higher). Each bar moves half the offset, up to ±0.40.
* *hand spacing*: the distance between the hands along the bar (0.25 to
  0.85, default 0.44).

Drag Bottom below −0.80 (too low: arms straight) and Top above +0.21 (too
high: arms locked out) to test both limits in one motion. The window shows
the commanded and actual height, and how far short the torso stops. Drag them
back (or press *reset to start*) and the motion recovers. The sliders
move the target at 0.3 m/s, so dragging never makes it jump.

### Demo 2: the typewriter (side to side in the pull-up)

```bash
ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz
```

The robot hangs with straight arms, pulls up, moves side to side along the
bar twice (left, right, left, right), comes back to the middle and lowers
(13 s loop). Its own slider window has one slider, *side-to-side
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

## 4. Other options

**Start the sliders somewhere else** (also the backup if a slider
misbehaves during the demo: each of these starts already out of reach):
```bash
ros2 launch muscleup final.launch.py bottom:=-0.95                      # too low
```
```bash
ros2 launch muscleup final.launch.py top:=0.35                          # too high
```
```bash
ros2 launch muscleup final.launch.py offset:=0.2 view:=muscleup.rviz    # uneven bars
```
```bash
ros2 launch muscleup final.launch.py case:=typewriter sideways:=0.2 view:=muscleup.rviz
```

**All options**:

| Option | Cases | Meaning |
|---|---|---|
| `case` | all | muscleup (default), typewriter, chicken |
| `view` | all | `muscleup_side.rviz` (default, side view) or `muscleup.rviz` (front view) |
| `bottom`, `top` | muscleup | hang / support pelvis height, rel. bar (start −0.78 / +0.19) |
| `offset` | muscleup | right bar minus left bar height, ±0.40 (start 0) |
| `spacing` | muscleup | distance between the hands, 0.25 to 0.85 (start 0.44) |
| `sideways` | typewriter | side-to-side amplitude, 0 to 0.40 (start 0) |

A case ignores options it doesn't take.
