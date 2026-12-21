# python_casadi: the MPC problem of iic_pure_pursuit

The MPC problem is defined here in Python with CasADi. When the controller plugin (C++) is configured, it calls these
scripts with its ROS parameters and loads the files they export (`*.casadi`, `*.json`, see `.gitignore`).

| File | Purpose |
|---|---|
| `create_mpc_problem.py` | Defines the optimization problem (`define_mpc_problem`) and exports it to `mpc_problem_definition.casadi` |
| `kinematics/` | Kinematic models (`differential.py`, `ackermann.py`) with their constraints; `kinematic.py` discretizes them (Euler or RK4) |
| `mpc_components/` | Parts of the objective function (and constraints) that can be added, e.g. `lqr_for_differential` |
| `casadi_utility.py` | Reshaping helpers |
| `plot_*.py`, `visualization_utility.py` | Visualizations of the problem, see below. **Never called at runtime.** |

## Visualizing the MPC problem

The plot scripts build the problem with `define_mpc_problem()`, exactly as the controller does. They take the same arguments as
`create_mpc_problem.py`; every parameter that is not given takes its default (from `parse_arguments`, the kinematic or the
mpc_component), and all values are printed at the start. Without `--mpc_components` the default components of the kinematic are used.
`--save <dir>` writes PNG files instead of opening windows.

```bash
cd iic_pure_pursuit/python_casadi
python3 plot_kinematics.py  --kinematic_type ackermann            # the model alone: open-loop simulation, Euler vs. RK4
python3 plot_mpc_cycle.py   --kinematic_type ackermann --use_rk4  # one solved cycle: prediction, states, inputs, cost terms
python3 plot_constraints.py --kinematic_type ackermann --use_rk4  # every constraint with its bounds, obstacle function map
python3 plot_objective.py   --kinematic_type ackermann --use_rk4  # every cost term: slices and the landscape over the position
```

The cycle, constraint and objective plots solve one MPC cycle in a test scenario: the robot starts 0.2 m next to a global plan
(straight, 90° left turn, straight) that a box partly blocks (`--initial_y`, `--desired_velocity`, `--no_obstacle`).
To use the parameters of a real setup, pass them like the controller does, e.g. for the differential robot
(`nav2_dynamic/config/navigation/nav2_params_static_obstacle_avoidance.yaml`):

```bash
python3 plot_mpc_cycle.py --kinematic_type differential --use_rk4 --state_const_tolerance 1e-9 --max_number_obstacles 3 \
  --max_angular_acceleration 0.2 --mpc_components lqr_for_differential
```

New constraints and cost terms show up in the plots without changing them: `plot_constraints.py` groups the constraints by
the label each one gets (`MpcProblemDefinition.constraint_labels`), and `plot_objective.py` evaluates every entry of
`MpcProblemDefinition.cost_terms` (one per mpc_component, plus the slack of the obstacle constraints). A kinematic or
mpc_component labels its constraints by appending `(name, k)` to `constraints['labels']` for every row it adds to `g`;
unlabeled rows are shown as `<name> (row i)`.
