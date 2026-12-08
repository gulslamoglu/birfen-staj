# 🤖 ROS Noetic Internship Projects — Birfen

![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![Gazebo](https://img.shields.io/badge/Simulation-Turtlesim%20%7C%20Gazebo-orange)
![TurtleBot3](https://img.shields.io/badge/Robot-TurtleBot3-blue)

A catkin workspace containing the robotics exercises I developed during my internship at **Birfen**. The projects build up from basic ROS concepts (topics, publishers, subscribers) to services, actions, TF transforms and map-based autonomous navigation with **TurtleBot3**, using `turtlesim` and Gazebo for simulation.

📓 My internship notes: [Notion](https://successful-helicopter-0c1.notion.site/56f9a251c4c74a8c9e70aaa24756c502?v=91a4cdc4e48349728553ea7c069c9fff&pvs=4)

---

## 📚 Topics Covered

| Concept | Projects |
|---|---|
| Nodes, publishers & subscribers | First node, `cmd_vel` publisher, pose subscriber, odometry subscriber |
| Motion control | Circle drawing, shape drawing, multi-turtle control, boundary-aware controller |
| Services | Elevator control, string concatenation |
| Actions | Elevator control with `actionlib`, `move_base` navigation |
| TF & transforms | TF broadcaster, robot pose lookup, quaternion → Euler conversion |
| Perception | Laser-scan obstacle avoidance on TurtleBot3 |

---

## 🗂️ Projects

### 1. Basics with turtlesim — [`src/my_ros_examples/scripts`](src/my_ros_examples/scripts)
| Script | Description |
|---|---|
| `pub.py` | My first node: initialises a ROS node and logs a message at 10 Hz. |
| `my_cmd_vel_pub.py` | Publishes `Twist` messages on `/cmd_vel` to drive the robot forward at 0.2 m/s. |
| `draw_circle.py` | Draws a circle by combining linear and angular velocity. |
| `pose_subscriber.py` | Subscribes to `/turtle1/pose` and logs the turtle's position. |
| `turtle_controller.py` | Closed-loop controller: keeps the turtle inside a region using its pose, and changes the pen colour through the `/turtle1/set_pen` service. |

### 2. Shapes and multiple turtles — [`src/turtlesim_example`](src/turtlesim_example)
| Script | Description |
|---|---|
| `square_circle_triangle.py` | Interactive menu that draws a square, circle or triangle. |
| `multi_turtle_control.py` | Sends independent velocity commands to several turtles. |

### 3. Services — [`src/Service_ornek`](src/Service_ornek)
| Package | Description |
|---|---|
| `elevator_control_example` | `ElevatorControl.srv` (`int32 floor → bool success, string message`). The server rejects floors above 5; the client asks the user for a target floor. Also includes `elevator_control_action.py`, the same example rewritten as an **actionlib** action server. |
| `my_string_concat_service` | A service that concatenates two strings (`birlestir.srv`), with client and server nodes. |

> **Service vs Action:** a service is a synchronous request/response call that blocks until the result arrives, while an action is asynchronous, supports feedback during execution and can be pre-empted, which makes it a better fit for long-running tasks like moving an elevator or a robot.

### 4. TF transforms — [`src/learning_tf`](src/learning_tf)
`turtle_tf_broadcaster.py` converts each turtle's pose into a TF transform relative to the `world` frame. `start_demo.launch` starts turtlesim, keyboard teleop and broadcasters for two turtles.

### 5. TurtleBot3 odometry and orientation
| Location | Description |
|---|---|
| [`src/my_turtlebot3_pkg/scripts/odom_sub_node.py`](src/my_turtlebot3_pkg/scripts) | Subscribes to `/odom` and logs the robot's odometry. |
| [`src/topic01_quaternion/src/tf_orientation_tb3_robot.py`](src/topic01_quaternion/src) | Reads position, velocity and orientation from `/odom` and converts the quaternion to roll / pitch / yaw. |
| [`src/new_topic_example/robotun_konumu.py`](src/new_topic_example) | Looks up the robot's pose between two frames using a TF listener. |

### 6. Obstacle avoidance — [`src/turtlebot3_example`](src/turtlebot3_example)
`turtlebot_controller.py` subscribes to `/scan` (LaserScan). It drives forward and turns in place when an obstacle is closer than 0.5 m.

### 7. Map navigation with `move_base` — [`src/topic03_map_navigation`](src/topic03_map_navigation/src)
`navigate_goal.py` sends a goal pose to the `move_base` action server and reports whether the robot reached it.

---

## 🚀 Getting Started

### Prerequisites
- Ubuntu 20.04
- [ROS Noetic](http://wiki.ros.org/noetic/Installation/Ubuntu)
- TurtleBot3 packages (for the TurtleBot3 examples):
  ```bash
  sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations ros-noetic-navigation
  ```

### Build
```bash
git clone https://github.com/gulslamoglu/birfen-staj.git ~/birfen_ws
cd ~/birfen_ws
rm -rf build devel          # remove build artefacts committed from the original machine
catkin_make
source devel/setup.bash
```

### Run examples
```bash
# Terminal 1
roscore

# turtlesim examples
rosrun turtlesim turtlesim_node
rosrun my_ros_examples draw_circle.py
rosrun turtlesim_example square_circle_triangle.py

# Services
rosrun elevator_control_example elevator_control_server.py
rosrun elevator_control_example elevator_control_client.py

# TF demo
roslaunch learning_tf start_demo.launch

# TurtleBot3 in Gazebo
export TURTLEBOT3_MODEL=burger
roslaunch turtlebot3_gazebo turtlebot3_world.launch
rosrun turtlebot3_example turtlebot_controller.py
```
> If a script won't start, make it executable first: `chmod +x <script>.py`.

---

## 👩‍💻 Author

**Gül İslamoğlu**
- GitHub: [@gulslamoglu](https://github.com/gulslamoglu)
- Email: [gulislamogluu@hotmail.com](mailto:gulislamogluu@hotmail.com)
- Notes: [Internship notes on Notion](https://successful-helicopter-0c1.notion.site/56f9a251c4c74a8c9e70aaa24756c502?v=91a4cdc4e48349728553ea7c069c9fff&pvs=4)
