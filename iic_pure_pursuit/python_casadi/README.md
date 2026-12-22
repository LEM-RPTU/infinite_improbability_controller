# python_casadi: the MPC problems of iic_pure_pursuit

The MPC problems are defined here in Python with CasADi. When a controller plugin (C++) is configured, it calls these
scripts with its ROS parameters and loads the files they export (`*.casadi`, `*.json`, see `.gitignore`).

| File | Purpose |
|---|---|
| `mpc_problems/mpc_problem.py` | Shared core of the staged MPC problems: `MpcProblemDefinition`, builders (kinematic model, kinematic limits, mpc_components), solver and the exported cycle function |
| `mpc_problems/kinematics_only.py` | Stage A.1: kinematic model and limits, no obstacles. Exports `mpc_problems/kinematics_only.casadi` |
| `create_mpc_problem.py` | The problem of the old controller `PurePursuitIIC` (with static obstacles), exported to `mpc_problem_definition.casadi` |
| `kinematics/` | Kinematic models (`differential.py`, `ackermann.py`) with their constraints; `kinematic.py` discretizes them (Euler or RK4) |
| `mpc_components/` | Parts of the objective function (and constraints) that can be added, e.g. `lqr_for_differential` |
| `casadi_utility.py` | Reshaping helpers |
| `visualization/` | Plot scripts (`plot_*.py`) and their shared `visualization_utility.py`, see below. **Never called at runtime.** |

## Visualizing the MPC problem

The plot scripts build a problem exactly as its script does for the controller. `--mpc_problem` chooses which one:
`kinematics_only` (the default, stage A.1) or `create_mpc_problem` (the old controller's problem, with obstacles).
They take the same arguments as that problem's script; every parameter that is not given takes its default (from
`parse_arguments`, the kinematic or the mpc_component), and all values are printed at the start. Without `--mpc_components`
the default components of the kinematic are used. `--save <dir>` writes PNG files instead of opening windows.

```bash
cd iic_pure_pursuit/python_casadi
python3 visualization/plot_kinematics.py  --kinematic_type ackermann            # the model alone: open-loop simulation, Euler vs. RK4
python3 visualization/plot_mpc_cycle.py   --kinematic_type ackermann --use_rk4  # one solved cycle: prediction, states, inputs, how IPOPT converged
python3 visualization/plot_constraints.py --kinematic_type ackermann --use_rk4  # every constraint with its bounds (and the obstacle map, if any)
python3 visualization/plot_objective.py   --kinematic_type ackermann --use_rk4  # every cost term: slices and the landscape over the position
```

The cycle, constraint and objective plots solve one MPC cycle in a test scenario: the robot starts 0.2 m next to a global plan
(straight, 90° left turn, straight) (`--initial_y`, `--desired_velocity`). For problems with obstacles, a box partly blocks
the plan (`--no_obstacle` removes it). To use the parameters of a real setup, pass them like the controller does, e.g. the old
controller on the differential robot (`nav2_dynamic/config/navigation/nav2_params_static_obstacle_avoidance.yaml`):

```bash
python3 visualization/plot_mpc_cycle.py --mpc_problem create_mpc_problem --kinematic_type differential --use_rk4 --state_const_tolerance 1e-9 \
  --max_number_obstacles 3 --max_angular_acceleration 0.2 --mpc_components lqr_for_differential
```

To only export a problem (what the controller does), e.g. stage A.1:

```bash
python3 mpc_problems/kinematics_only.py --kinematic_type ackermann --use_rk4 --mpc_components lqr_for_ackermann
```

New constraints and cost terms show up in the plots without changing them: `plot_constraints.py` groups the constraints by
the label each one gets (`MpcProblemDefinition.constraint_labels`), and `plot_objective.py` evaluates every entry of
`MpcProblemDefinition.cost_terms` (one per mpc_component, plus the slack of the obstacle constraints, if any). A kinematic or
mpc_component labels its constraints by appending `(name, k)` to `constraints['labels']` for every row it adds to `g`;
unlabeled rows are shown as `<name> (row i)`.
