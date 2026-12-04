# ME 133a Final: G1 Muscle-up and Its Limits

The Unitree G1 hangs from a bar and does a muscle-up, and a set of test
cases push it past its limits: straight arms at the bottom and top, side to
side, twist, two bars at different heights, asymmetric grips, how much of
the torso to prescribe, and a "chicken dance" with the arm's 7th DOF.

* **How to run every case:** [`commands.md`](commands.md)
* **How it works, and answers to the expected questions:** [`STUDY_GUIDE.md`](STUDY_GUIDE.md) (Part II)
* Earlier versions (updates 1 and 2): [`archive/`](archive/README.md)

| File | What it does |
|---|---|
| `muscleup_final/robot.py` | joints, limits, bar and grip, joint centers, the two hand chains |
| `muscleup_final/KinematicChain.py` | our HW5 forward kinematics |
| `muscleup_final/ik.py` | the IK: grip (+ joint limits) first, torso second, posture in the null space |
| `muscleup_final/scenarios.py` | every test case as keyframes |
| `muscleup_final/node.py` | the ROS node (`final`), started by `launch/final.launch.py` |
| `muscleup_final/run.py` | the same cases offline, with a short printed check |
