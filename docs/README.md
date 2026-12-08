# ME 133a Final: G1 Muscle-up and Its Limits

The Unitree G1 hangs from a bar and does a muscle-up, and two demos push
it to its limits: the muscle-up (sliders change the hang and support
heights and the bar offset live, past where straight arms can reach) and
the typewriter (a pull-up that swings side to side along the bar; a slider
sets how far).

* **How to run every case:** [`commands.md`](commands.md)
* **How it works, and answers to the expected questions:** [`STUDY_GUIDE.md`](STUDY_GUIDE.md), organized by the four question areas in the instructions: (a) DOFs, tasks, Jacobians; (b) Jacobians and FK; (c) the IK; (d) tuning; plus Other, ending with §27, the code explained step by step
* **The presentation script (about 5 min; Part 1 Karen, Part 2 Sam) with the questions for each half:** [`PRESENTATION.md`](PRESENTATION.md)
* Earlier versions (updates 1 and 2): [`archive/`](../archive/README.md)

| File | What it does |
|---|---|
| `muscleup/robot.py` | joints, limits, bar and grip, joint goal |
| `muscleup/KinematicChain.py` | our HW5 forward kinematics |
| `muscleup/ik.py` | the IK (lecture GI §3): secondary solves grip + torso + waist with the joint goal in its null space, then the primary (grip + joint limits) correction |
| `muscleup/scenarios.py` | the two demos as waypoints, and the slider hooks |
| `muscleup/node.py` | the ROS node (`final`) and the slider window, started by `launch/final.launch.py` |

## Notes for Sam

- The presentation breakdown (who says what, plus the questions for each half) is in [`PRESENTATION.md`](PRESENTATION.md).
- Karen is covering (a) and (b): the DOFs, the tasks and Jacobians, how we calculate the Jacobians, and forward kinematics. Sam is responsible for (c) and (d): the IK (priorities, weighting, singularities) and tuning. We're both responsible for miscellaneous questions and anything not specifically in those categories.
- did we cover the term waypoints in class? Or what are we calling the intermediate steps? we might have to change the naming convention in the report if Claude hallucinated waypoints
  - *Checked (Claude):* the Trajectories lecture notes use it. §1.4 is titled "Segments, Waypoints, Goals" and says "Intermediate points are often labeled waypoints, referring to the trajectory having to pass through these points" (`archive/refs/Trajectories.pdf`). So "waypoints" (and "segments" for the pieces between them) are the class's terms.
