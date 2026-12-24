# ROS 2 pick and place that recovers from its own failures

[![CI](https://github.com/jiscop85/ros2-pick-and-place/actions/workflows/ci.yml/badge.svg)](https://github.com/jiscop85/ros2-pick-and-place/actions/workflows/ci.yml)

A six-axis arm finds three parts with a colour and depth camera and brings them over a wall to their places. Parts slip out of the gripper, the controller stops in the middle of a motion, the arm blocks its own camera, and the task still ends with every part in place. C++17 and ROS 2 Jazzy, simulation only.

![A run with the camera: one motion is aborted, every part is lost once on the way, and all three end up in place](docs/run.webp)

*Real output of the simulator at twice the speed, with 8 % probability for a lost part and for an aborted motion. Top right: what the robot's camera sees and the parts it finds. The bar shows the current step and every failure with its cause.*

## Results

28,500 simulated runs, with the same random parts for every strategy. Each cell shows the share of runs with all three parts in place, judged by the true positions, and the median time of those runs.

- **script**: a fixed list of steps. A failed step ends the work on that part.
- **restart**: checks every step. After a failure the arm goes home and starts the part again.
- **recover**: the behaviour tree in this repository. It repairs the failed step where it is and restarts only when it must.

### Recovery from faults

Ideal detections with injected faults, 1,000 runs per cell:

| | script | restart | recover |
| --- | --- | --- | --- |
| no faults | 100.0 % · 21 s | 100.0 % · 21 s | 100.0 % · 21 s |
| wrong detection 10 % | 76.3 % · 21 s | 100.0 % · 22 s | 100.0 % · 22 s |
| missed detection 10 % | 73.7 % · 21 s | 100.0 % · 21 s | 100.0 % · 21 s |
| slipping part 10 % | 53.1 % · 21 s | 96.9 % · 22 s | 96.7 % · 22 s |
| aborted motion 10 % | 21.0 % · 21 s | 94.6 % · 25 s | 99.2 % · 21 s |
| all of them 5 % | 26.1 % · 21 s | 95.1 % · 25 s | 98.1 % · 22 s |
| all of them 10 % | 5.6 % · 21 s | 82.1 % · 30 s | 94.6 % · 25 s |

![Share of complete runs by fault and strategy](docs/trials.png)

Checking is what matters most: both strategies that check beat the script by far. Repairing on the spot then saves time and wins when motions are aborted. When a part slips, it makes almost no difference, because the part has to be picked again anyway. Most remaining failures are parts that fell where the arm cannot reach them from above; the task reports them and goes on with the next part.

### Seeing instead of knowing

Now the robot gets only the pictures. On 2,000 new scenes with the arm out of the way, all 6,000 parts were found:

| | Median error | 95 % below | Largest |
| --- | --- | --- | --- |
| Position | 0.4 mm | 1.0 mm | 1.9 mm |
| Angle | 1.0° | 3.1° | 6.8° |
| Length, width | 0.5 mm | 1.6 mm | 4.3 mm |

<img src="docs/camera.png" width="560" alt="Camera picture of the cell with the three detected parts outlined.">

The complete task with the camera, 500 runs per cell. The robot's idea of where its camera stands is wrong by the given distance and angle, in a random direction:

| | script | restart | recover |
| --- | --- | --- | --- |
| camera, exact calibration | 100.0 % · 21 s | 100.0 % · 21 s | 100.0 % · 21 s |
| calibration 2 mm, 0.1° | 100.0 % · 21 s | 100.0 % · 21 s | 100.0 % · 21 s |
| calibration 5 mm, 0.3° | 97.6 % · 21 s | 98.4 % · 21 s | 98.6 % · 21 s |
| calibration 10 mm, 0.6° | 70.2 % · 21 s | 74.6 % · 22 s | 74.0 % · 22 s |
| 2 mm, 0.1°, slip and abort 5 % | 35.0 % · 21 s | 95.4 % · 24 s | 98.6 % · 21 s |

![Share of complete runs by calibration error and strategy](docs/trials_camera.png)

**Up to 5 mm the calibration hardly matters**, because closing the gripper centres the part. **At 10 mm recovery does not help any more.** Trying again repairs random faults, but this error is the same every time. It also deceives the check at the end, which uses the same camera: in 45 of 500 runs the task reported success although a part stood in the wrong place. With 5 mm or less it happened in no run.

In no run did the arm touch the table or the wall.

## How it is built

```mermaid
flowchart LR
  subgraph core["pick_place_core (C++, no ROS)"]
    BT[Behaviour tree] --> T[Task]
    K[Kinematics and planner] --> T
    T --> R{{Robot interface}}
    R -.-> S[Simulator]
    P[Perception]
    CAM[Camera model] --> S
  end
  subgraph ros["pick_place_ros"]
    TN[task_node] -- FollowJointTrajectory --> SN[sim_node]
    TN -- GripperCommand --> SN
    TN -- detect_parts --> PN[perception_node]
    SN -- colour and depth images --> PN
    SN -- joint_states --> TN & PN
  end
  R -.-> TN
  S -.-> SN
  P -.-> PN
```

The task talks to a small `Robot` interface with two implementations: the simulator itself, for thousands of runs in minutes, and ROS 2 actions. The simulated cell offers the standard interfaces of a real arm controller and a real camera driver, so the other nodes do not know that there is no hardware.

| Part | Content |
| --- | --- |
| [`arm`](src/pick_place_core/src/arm.cpp) | Closed-form inverse kinematics with all eight solutions |
| [`planning`](src/pick_place_core/src/planning.cpp) | RRT-Connect with shortcuts, straight tool movements, timing within the speed limits |
| [`geometry`](src/pick_place_core/src/geometry.cpp) | Distances between capsules and boxes for the collision check |
| [`behaviour_tree`](src/pick_place_core/src/behaviour_tree.cpp) | Sequence, fallback, retry, guard; every failure keeps its reason |
| [`task`](src/pick_place_core/src/task.cpp) | The three strategies |
| [`perception`](src/pick_place_core/src/perception.cpp) | From colour and depth to position, angle and size of each part |
| [`camera`](src/pick_place_core/src/camera.cpp) | Ray-cast camera with the noise of a depth sensor |
| [`simulator`](src/pick_place_core/src/simulator.cpp) | The cell and its faults |
| [`task_node`](src/pick_place_ros/src/task_node.cpp), [`perception_node`](src/pick_place_ros/src/perception_node.cpp), [`sim_node`](src/pick_place_ros/src/sim_node.cpp) | ROS 2 nodes; every command has a deadline |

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

Looks and motions are also repeated on their own. If the part is not in the picture, the arm moves out of the way and looks again. The guard is checked before every tick and stops a running motion as soon as the part is gone.

### How the parts are found

1. Every pixel becomes a point in the robot's frame. Points on the arm are removed, using the joint angles at the time of the picture.
2. Points with the colour of a part, above the table, form a patch. Its flat top gives the height.
3. The top's pixels are projected onto that plane, which removes their depth noise, and the smallest rectangle around them gives position, angle and size.
4. If something closer to the camera touches the outline, the part is reported as *partly hidden* and not guessed.

## Run it

With [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) installed, in a workspace that contains this repository:

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

ros2 launch pick_place_ros cell.launch.py rviz:=true faults:=0.08
ros2 launch pick_place_ros cell.launch.py camera:=false faults:=0.1     # ideal detections with injected faults
ros2 topic echo /task_report                          # every step with time, result and cause

ros2 run pick_place_core trials faults 1000           # the tables above; together more than an hour on two cores
ros2 run pick_place_core trials camera 500
ros2 run pick_place_core trials vision 2000
```

## Tests

`colcon test` runs in CI in the official ROS 2 Jazzy container:

- inverse kinematics on 2,000 random poses, distances against dense sampling, planned paths against the collision check, timing against the joint limits
- the robot model (URDF) against the kinematics of the planner, through KDL
- the camera against exact geometry, and the detection against true positions, with hidden parts, an empty table and a misplaced camera
- the complete system as separate processes, with and without the camera, without faults and with 10 % faults, judged by the true positions of the parts

## Limits

- The simulation is kinematic. There are no contact forces; grasping and slipping follow simple rules. A part that is lost comes to rest upright.
- The camera pictures are simple: flat colours, one light, no reflections. The parts are boxes with known colours. Each threshold of the detection was set for these pictures.
- The table is flat and the wall is known. The planner does not see unknown obstacles.
- Nothing here has run on a real arm.

## References

- J. Kuffner, S. LaValle, "RRT-Connect: An efficient approach to single-query path planning", *ICRA*, 2000.
- M. Colledanchise, P. Ögren, *Behavior Trees in Robotics and AI: An Introduction*, CRC Press, 2018.
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005.
