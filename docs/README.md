# ME 133a Final: G1 Muscle-up and Its Limits

The Unitree G1 hangs from a bar and does a muscle-up, and a set of test
cases push it past its limits: straight arms at the bottom and top, two
bars at different heights, asymmetric grips, how much of the torso to
prescribe, and a "chicken dance" with the arm's 7th DOF. The three main
demos are the muscle-up (sliders change the hang and support heights, the
bar offset and the hand spacing live), the typewriter (a pull-up that swings
side to side along the bar; a slider sets how far) and the chicken dance
(a pull-up that flaps its elbows).

* **How to run every case:** [`commands.md`](commands.md)
* **How it works, and answers to the expected questions:** [`STUDY_GUIDE.md`](STUDY_GUIDE.md) (Part II)
* **The demo, step by step, with likely questions:** [`PRESENTATION.md`](PRESENTATION.md)
* Earlier versions (updates 1 and 2): [`archive/`](../archive/README.md)

| File | What it does |
|---|---|
| `muscleup/robot.py` | joints, limits, bar and grip, joint goal |
| `muscleup/KinematicChain.py` | our HW5 forward kinematics |
| `muscleup/ik.py` | the IK (lecture GI §3): secondary solves grip + torso + waist with the joint goal in its null space, then the primary (grip + joint limits) correction |
| `muscleup/scenarios.py` | every test case as keyframes |
| `muscleup/node.py` | the ROS node (`final`) and the slider window, started by `launch/final.launch.py` |
