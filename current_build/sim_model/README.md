# sim_model: the arm model behind every check

| File | What it is |
| --- | --- |
| `arm_model.py` | The D6 arm as code: which STL each part is, where it sits, joint axes and limits, servo sizes, masses, the gripper's opening range. The `build_guide/` checks and the gripper video load the arm from here, and `assembly/build_assembly.py` uses the same numbers, so **when a part changes, update it here first** |
| `simulate_designs.py` | The collision, tipping, servo-torque and workspace checks. `build_guide/simulate_build.py` runs them on D6 |

You don't run these files on their own. They are libraries: run `build_guide/fit_check.py` or `build_guide/simulate_build.py`.

The old D0–D6 comparison in `old_data/` also imports them. Running it writes its results back into `old_data/`, not here.
