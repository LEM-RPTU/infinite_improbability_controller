# ROS2 Package for C++ and Python Source Code

Nav2 controller plugin based on MPC supporting static and dynamic obstacles, while having a high modularity regarding model kinematics and cost function and constraints.

## Table of Contents
1. [About this repository](#about-this-repository)
2. [Getting started](#getting-started)
6. [Building and Running](#building-and-running)
3. [Steps to create a new combined package from scratch](#steps-to-create-a-new-combined-package-from-scratch)


## About this repository

This repo provides two Nav2 controller plugins based on MPC. What is special about it and what you should be aware of while using it:
- special velocity smoother: The plugins are supposed to be used with our own velocity smoother, since this one can be modeled as an integrater in the MPC problem definition (without doing any approximation)
- behavior tree node for communicating the waypoints
- flexibility regarding kinematic (with some constraints like mendatory states)
- modularity regarding mpc problem definition
- obstacle avoidance
    - static obstacles as polygons
    - dynamic obstacles as circles whose position is predicted leading to expected value and covariance of their positions
- plugin is programmed in C++, but during initalisation, it calls python scripts
- individualisations regarding the dynamics modeling and the MPC problem definition are done by adding python scripts in the folders 'python_casadi/kinematics' and 'python_casadi/mpc_components' and setting the corresponding ROS parameters. Depending on the defined selected kinematic and MPC components, further ROS parameters are declared.
- dependecy on casadi in C++ and python: use same release version in both (see [here](https://github.com/casadi/casadi/releases))
- a second plugin without obstacle avoidance as a simple baseline for MPC related research
- use of casadi and continous numerical optimisation solver (e.g. IPOPT) in contrast to e.g. MPPI controller plugin

## Getting started

The current repository looks like
```bash
infinite_improbability_controller
├── casadi
├── iic_pure_pursuit
│   ├── CMakeLists.txt
│   ├── config
│   │   └── default_params.yaml
│   ├── iic_pure_pursuit.xml
│   ├── include
│   │   └── iic_pure_pursuit
│   │       ├── infinite_improbability_controller.hpp
│   │       ├── kinematic_info.hpp
│   │       ├── mpc_problem.hpp
│   │       ├── parameter_handler.hpp
│   │       ├── polygon_obstacles.hpp
│   │       ├── pure_pursuit_iic.hpp
│   │       └── references_to_mpc.hpp
│   ├── LICENSE
│   ├── package.xml
│   ├── python_casadi
│   │   ├── casadi_utility.py
│   │   ├── create_mpc_problem.py
│   │   ├── __init__.py
│   │   ├── kinematics
│   │   │   ├── ackermann.py
│   │   │   ├── differential.py
│   │   │   ├── __init__.py
│   │   │   └── kinematic.py
│   │   ├── mpc_components
│   │   │   ├── cost_on_small_turning_radius.py
│   │   │   ├── __init__.py
│   │   │   ├── lqr_for_ackermann.py
│   │   │   ├── lqr_for_differential.py
│   │   │   └── mpc_components_utility.py
│   │   ├── mpc_problem_definition.casadi
│   │   ├── plot_ackermann.py
│   │   ├── plot_differential.py
│   │   └── README.md
│   ├── README.md
│   └── src
│       ├── infinite_improbability_controller.cpp
│       ├── kinematic_info.cpp
│       ├── mpc_problem.cpp
│       ├── parameter_handler.cpp
│       ├── polygon_obstacles.cpp
│       ├── pure_pursuit_iic.cpp
│       └── references_to_mpc.cpp
├── nav2_iic_interfaces
│   ├── CMakeLists.txt
│   ├── LICENSE
│   ├── package.xml
│   └── srv
│       └── GiveWaypointsToMpc.srv
├── nav2_iic_plugin
│   ├── behavior_trees
│   │   ├── navigate_through_poses_w_replanning_and_recovery.xml
│   │   └── navigate_to_pose_w_replanning_and_recovery.xml
│   ├── CMakeLists.txt
│   ├── include
│   │   └── nav2_iic_plugin
│   │       └── bt_waypoint_pub.hpp
│   ├── LICENSE
│   ├── package.xml
│   └── src
│       └── bt_waypoint_pub.cpp
├── nav2_iic_velocity_smoother
│   ├── LICENSE
│   ├── nav2_iic_velocity_smoother
│   │   ├── __init__.py
│   │   └── vel_smoother_integrator.py
│   ├── package.xml
│   ├── resource
│   │   └── nav2_iic_velocity_smoother
│   ├── setup.cfg
│   ├── setup.py
│   └── test
│       ├── test_copyright.py
│       ├── test_flake8.py
│       └── test_pep257.py
└── README.md

```
where all C++ source code is in `src` (with its header files in `include/cpp_python_package`) and all Python source code in the subfolder `cpp_python_package`. Note that the file `__init__.py` in the folder `cpp_python_package` is necessary and that all Python source files must have the line 
```python
#!/usr/bin/env python3
```
on top of the file (see `cpp_python_package/py_subscriber.py`).

## Building and Running
To build, please navitage into your workspace (adapt the first line in case it is different than `ros_ws`) and run
```bash
cd ros_ws
source /opt/ros/humble/setup.bash
colcon build
```
Now, source your workspace and run the C++ publisher
```bash
source install/setup.bash
ros2 run cpp_python_package cpp_publisher
```
and open another terminal which runs the Python subscriber
```bash
source install/setup.bash
ros2 run cpp_python_package py_subscriber.py
```
You should see that the Python subscriber receives the values published from the C++ publisher.




build with
```bash
colcon build  --cmake-args -DWITH_IPOPT=ON -DWITH_OPENMP=ON -DWITH_THREAD=ON
```
after installing
```bash
sudo apt install coinor-libipopt-dev
```
Source for that is [here](https://github.com/zehuilu/Tutorial-on-CasADi-with-CPP).




## TODO / Roadmap:

nächsten TODOs von mir:
- testen ob das ganze auch im odom frame anstatt im map frame gut funktioniert (oder ob irgendwo eine Transformation fehlt). Einstellung in local_costmap Parameter global_frame
- kinematic_params auch von Python an C++ übergeben (wie auch mit state und inputs, aber zusätzlich mit default-Werten). Das Objekt kinematic_info an Konstruktor von ParameterHandler mitgeben, damit die entsprechenden ROS-Parameter (mit den default-Werten) erstellt werden.
- testen ob Aussuchen der Wegpunkte so funktioniert wie es soll
- in iic::increase_weigths_k_at_waypoints() iteriere ich in for loop bis einschließlich `i<=(length_prediction_horizon+1)`, aber die Indizes sollten doch nur [0, ... N] gehen (N+1 Einträge). Würde erwarten, dass das Programm abstürzt bei so einem Fehler. Prüfen ob es stimmt oder korrigieren!
- throw exception after every RCLCPP_FATAL() and message should always include "Error" (for searching in log files)
- check directly while loading the ROS parameter 'kinematic_type', whether such a python script exists
- at beginning call python script, that checks whether all kinematics are ok (e.g. whether all indexis are given from 0 to (dimension - 1))
- increase time dependend weight not only at waypoints, but also at the point, where the goal should be reached (see 'goal_pose_should_be_reached_at_given_step' in ReferencesToMPC). But not just all by constant factor. If there are multiple time steps where the goal should be reached, split up the increased weight over them somehow.
- does KinematicInformation::print() even work with cout << ... or do I have to use RCLCPP_INFO()?

Hi, paar Gedanken bzgl. MPC-Problem:
- Wir machen ja das Einstellen der ganzen Parameter zur Laufzeit wieder rückgängig. Ich glaub auf Dauer würde ich gerne die Maximal- und Soll-Geschwindigkeit als casadi-Parameter lassen. Grund: ein controller-plugin soll auch die Function setSpeedLimit() haben (siehe [hier](https://github.com/ros-navigation/navigation2/blob/main/nav2_core/include/nav2_core/controller.hpp)).
    - Die Variable `glb` und `gub` wird erst beim symbolischen Aufrufen vom solver verwendet. An der Stelle sollten `glb` und `gub` als MX-Variablen erlaubt sein. Also könnte ich `max_linear_velocity` als input von `mpc_cycle_func` definieren (und nicht als Parameter vom Optimierungsproblem), was das Aufsplitten der constraint `-max_linear_velocity < linear_velocities[k] < max_linear_velocity` vermeidet.
    - Vergleiche andere Implementierungen wie [hier in Zeile 468](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)
    - Vorher-/Nachher-Vergleich der computation time!
- Außerdem soll die Soll-Geschwindigkeit =0 sein, für die Zeit nachdem das Ende vom Referenzpfad erreicht ist.
    - Zeitpunkt, ab wann das Ende erreicht ist, kann leicht in `getReferencePosesFromGlobalPlan()` nebenbei mitbestimmt werden.
    - Vorher-/Nachher-Vergleich der computation time!
- Gewichtung auf heading, damit besser vorwärts als Rückwärts.
    - Problem: Bedingt durch state equation, kann heading auch als 1.5*pi etstehen, obwohl reference heading auf -0.5*pi steht. Das ist der gleiche Winkel, also muss ich die Kostenfunktion da auf 0 kommen
    - Ansatz 1: Brauche Kostenfunktion, die um 2pi periodisch ist. Bsp.: sin(0.5*(heading-referenceHeading))^2
    - (Ansatz 1 lässt sich auch über Quaternion begründen)
    - Ansatz 2: modulo verwenden. Bsp.: (mod(heading-referenceHeading-π, 2π)-π)^(2)
- Initial Guess anpassen, dass Heading zum Heading der aktuellen pose passt. ACHTUNG: initial_guess ist über das gesamte N, also den selben offset komplett durchziehen, nicht nur auf x_k sondern auch x_k_+_i \forall i, TESTE BERECHNUNGSZEIT-QUATSCH WENNS GEFIXT IST
- Option geben einen offset zu definieren zwischen dem Punkt, der den Roboter repräsentiert (z.B. `base_link`) und dem Punkt, für den die Kinematik definiert ist (bei differential drive zwischen den Rädern). Also Optimierungsvariablen sind die Zustände (und damit u.a. die Positionen aus der kinematik). Dann wird aus Position und heading_angle symbolisch die prädizierte Position von z.B. `base_link` hergeleitet und in den nachfolgenden constraints und Kosten genutzt. Sehr schlimm für Performance?

Optimierung (ich weiß, eher am Ende):
- Momentan läuft der solver für z.B. für 100ms und dann macht der MPC garnichts mehr für 400ms bis der nächste Zklus anfängt. Wir könnten in der Zwischenzeit in einem weiteren thread schonmal das Problem so lösen wie es voraussichtlich aussehen wird im nächsten Zyklus und das Ergebnis in nächsten Zyklus als besseren initial guess nehmen.
- Wie schon erwähnt, würde ich gerne das Kompensieren der Berechnungszeit (wie schon in Python) auch in C++ übernehmen (Therefore also export casadi-Function for time discrete state space model). Würde eigentlich auch gerne die zu erwartende Berechnungszeit zur Laufzeit updaten
- Funktioniert `mpc_cycle_func` auch mit SX anstatt MX?

- see `pure_pursuit_iic.hpp` use `LifecyclePublisher` instead of regular `Publisher`? If so, why? wtf?
```cpp
# pure_pursuit_iic.hpp
  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> relevant_poses_of_global_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> computation_time_pub_;

  rclcpp::Client<nav2_iic_interfaces::srv::MpcCalculation>::SharedPtr mpcCalculationClient;
  rclcpp::Service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr give_waypoints_to_mpc_srv;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub;

```

- in `create_mpc_problem.py` die neue Variante von initial guess ausprobieren (steht auskommentiert schon da). Performance vergleichen!
- `pure_pursuit_iic.cpp` take the indices from `chosen_indices.push_back(index_closest);` find the poses with indices and publish them for debugging

- save in python and load in c++ skippen und Ausgabe von Python direkt in C++ laden?
- different kinematics (Ackermann?) 
- bzgl. Zeile `bool navigating_through_waypoints = this->waypoints.poses.size() > 0;`: Wenn ich NavigateToPose mache und davor NavigateThroughPoses gemacht hab, könnten in `this->waypoints` immernoch die alten waypoints stehen oder werden die überschrieben? Testen!

## Steps to create a new combined package from scratch
-   Create a C++ package:
    ```bash
    ros2 pkg create --build-type ament_cmake <package_name>
    ```

-   In the new package folder, create a new folder with the same name as the package. This is the folder for the Python source code files. Inside this folder, it is necessary to create an empty file `__init__.py` which shows Python that this folder is a Python module.

-   Edit the file `CMakeLists.txt` of the new package by adding the following lines:
    -   Below the line `find_package(ament_cmake REQUIRED)`, add the line
        ```cmake
        find_package(ament_cmake_python REQUIRED)
        ```
        and any other dependencies of your project, e.g.
        ```cmake
        find_package(rclcpp REQUIRED)
        find_package(rclpy REQUIRED)

        find_package(geometry_msgs REQUIRED)
        ```
    -   After the sections where the Cpp dependencies and executables are defined, add the following part for the Python files:
        ```cmake
        # Install Python modules
        ament_python_install_package(${PROJECT_NAME})

        # Install Python executables
        install(PROGRAMS
            package_name/python_script.py
            DESTINATION lib/${PROJECT_NAME}
        )
        ```
        where you have to adapt `package_name/python_script.py` to your package name and the file name of your Python script (ensure that the line `#!/usr/bin/env python3` is included on top of your Python file).
    
-   Edit the file `package.xml` by adding the following lines:
    -   Below the line `<buildtool_depend>ament_cmake</buildtool_depend>`, add the line
        ```xml
        <buildtool_depend>ament_cmake_python</buildtool_depend>
        ```
        and any other dependencies of your project, e.g.
        ```xml
        <depend>rclcpp</depend>
        <depend>rclpy</depend>
        <depend>geometry_msgs</depend>
        ```

