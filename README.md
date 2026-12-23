# ROS 2 pick and place that recovers from its own failures

[![CI](https://github.com/jiscop85/ros2-pick-and-place/actions/workflows/ci.yml/badge.svg)](https://github.com/jiscop85/ros2-pick-and-place/actions/workflows/ci.yml)

A six-axis arm brings three parts over a wall to their places. Detections are wrong, parts slip out of the gripper, the controller stops in the middle of a motion, and the task still ends with every part in place. C++17 and ROS 2 Jazzy, simulation only.

![A run in which the first grasp fails, a part is lost on the way and motions are aborted](docs/run.webp)

*Real output of the simulator at twice the speed, with 8 % probability for every kind of fault. The bar shows the current step and every failure with its cause.*

## Results

21,000 simulated runs: 1,000 for each combination of fault and strategy, with the same random parts for every strategy. Each cell shows the share of runs with all three parts in place, judged by the true positions, and the median time of those runs.

| Faults | script | restart | recover |
| --- | --- | --- | --- |
| no faults | 100.0 % · 21 s | 100.0 % · 21 s | 100.0 % · 21 s |
| wrong detection 10 % | 76.3 % · 21 s | 100.0 % · 22 s | 100.0 % · 22 s |
| missed detection 10 % | 73.7 % · 21 s | 100.0 % · 22 s | 100.0 % · 21 s |
| slipping part 10 % | 53.1 % · 21 s | 96.3 % · 25 s | 96.6 % · 24 s |
| aborted motion 10 % | 21.0 % · 21 s | 94.4 % · 28 s | 99.2 % · 21 s |
| all of them 5 % | 26.1 % · 21 s | 94.5 % · 30 s | 98.1 % · 22 s |
| all of them 10 % | 5.6 % · 21 s | 83.4 % · 42 s | 94.8 % · 26 s |

- **script**: a fixed list of steps. A failed step ends the work on that part.
- **restart**: checks every step. After a failure the arm goes home and starts the part again.
- **recover**: the behaviour tree in this repository. It repairs the failed step where it is and restarts only when it must.

![Share of complete runs by fault and strategy](docs/trials.png)

**What this shows.** Checking is what matters most: both strategies that check beat the script by far. Repairing on the spot then saves time and wins when motions are aborted. When a part slips, it makes almost no difference, because the part has to be picked again anyway.

**Where it still fails.** Most remaining failures are parts that fell where the arm cannot reach them from above. The task reports them as not reachable and goes on with the next part.

In no run did the arm touch the table or the wall, and in no run did the task report success while a part was missing.

## How it is built

```mermaid
flowchart LR
  subgraph core["pick_place_core (C++, no ROS)"]
    BT[Behaviour tree] --> T[Task]
    K[Kinematics and planner] --> T
    T --> R{{Robot interface}}
    R -.-> S[Simulator]
  end
  subgraph ros["pick_place_ros"]
    TN[task_node] -- FollowJointTrajectory --> SN[sim_node]
    TN -- GripperCommand --> SN
    TN -- detect_parts --> SN
    SN -- joint_states --> TN
  end
  R -.-> TN
  S -.-> SN
```

The task talks to a small `Robot` interface with two implementations: the simulator itself, for thousands of runs in minutes, and ROS 2 actions. The simulated cell offers the standard interfaces of a real arm controller, so the task node does not know that there is no hardware.

| Part | Content |
| --- | --- |
| [`arm`](src/pick_place_core/src/arm.cpp) | Closed-form inverse kinematics with all eight solutions |
| [`planning`](src/pick_place_core/src/planning.cpp) | RRT-Connect with shortcuts, straight tool movements, timing within the speed limits |
| [`geometry`](src/pick_place_core/src/geometry.cpp) | Distances between capsules and boxes for the collision check |
| [`behaviour_tree`](src/pick_place_core/src/behaviour_tree.cpp) | Sequence, fallback, retry, guard; every failure keeps its reason |
| [`task`](src/pick_place_core/src/task.cpp) | The three strategies |
| [`simulator`](src/pick_place_core/src/simulator.cpp) | The cell and its faults |
| [`task_node`](src/pick_place_ros/src/task_node.cpp), [`sim_node`](src/pick_place_ros/src/sim_node.cpp) | ROS 2 nodes; every command has a deadline |

The tree for one part, simplified:

```mermaid
flowchart TD
  A[Up to 6 attempts] --> F{Fallback}
  F --> S[Sequence]
  F --> C[Clean up, then fail]
  S --> S1[Look] --> S2[Move above] --> S3[Go down] --> S4[Close] --> S5[Feel the part]
  S5 --> G[Guard: part still in the gripper] --> V[Release and verify]
  G --> G1[Lift] --> G2[Carry over the wall] --> G3[Put down]
```

Looks and motions are also repeated on their own, up to four times. The guard is checked before every tick and stops a running motion as soon as the part is gone.

## Run it

With [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) installed, in a workspace that contains this repository:

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

ros2 launch pick_place_ros cell.launch.py rviz:=true faults:=0.08 seed:=43
ros2 topic echo /task_report                          # every step with time, result and cause

ros2 run pick_place_core trials 1000                  # the table above, about 40 minutes
```

## Tests

`colcon test` runs in CI in the official ROS 2 Jazzy container:

- inverse kinematics on 2,000 random poses, distances against dense sampling, planned paths against the collision check, timing against the joint limits
- the robot model (URDF) against the kinematics of the planner, through KDL
- the complete system: both nodes as separate processes, once without faults and once with 10 % faults, judged by the true positions of the parts

## Limits

- The simulation is kinematic. There are no contact forces; grasping and slipping follow simple rules.
- The parts are boxes with known identity, and the detector is simulated.
- The table is flat and the wall is known. The planner does not see unknown obstacles.
- Nothing here has run on a real arm.

## References

- J. Kuffner, S. LaValle, "RRT-Connect: An efficient approach to single-query path planning", *ICRA*, 2000.
- M. Colledanchise, P. Ögren, *Behavior Trees in Robotics and AI: An Introduction*, CRC Press, 2018.
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005.
