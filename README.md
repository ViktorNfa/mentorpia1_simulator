# MentorPi Ackermann Robot Simulator & RViz Joint Visualizer (ROS 2)

## Overview
A simple ROS 2 package for simulating an Ackermann-steered robot in Gazebo and visualizing its joints in RViz.  
*Note*: Steering uses Gazebo's AckermannSteering plugin. A small node converts `AckermannDrive` messages to the `Twist` it expects.

## Requirements
Tested on Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress.

## Installation
1. **Clone this repo** into your ROS 2 workspace (e.g., `~/ros2_ws/src`).
   ```bash
   cd ~/ros2_ws/src
   git clone https://github.com/ViktorNfa/mentorpia1_simulator
   ```

2. **Build the workspace**

    ```bash
    cd ~/ros2_ws
    rosdep install --from-paths src --ignore-src -y
    colcon build
    ```

3. **Source the setup file**:
    ```bash
    source ~/ros2_ws/install/setup.bash
    ```

## Usage
1. **Launch the Simulation**
    ```bash
    ros2 launch mentorpia1_simulator mentorpia1_simulator.launch.py
    ```
    This starts Gazebo with the robot model and the Ackermann converter. You can publish Ackermann steering commands as:
    ```bash
    ros2 topic pub /cmd_ackermann ackermann_msgs/msg/AckermannDrive "{steering_angle: 0.3, speed: 1.0}"
    ```

2. **Launch RViz**
    ```bash
    ros2 launch mentorpia1_simulator display.launch.py
    ```
    This opens RViz, displaying the robot model and its joints.

## Troubleshooting
The robot keeps following the last command it received. To stop it, publish a command with `speed: 0.0`.

## Contributing
Feel free to fork, develop, and submit a Pull Request for any improvements.

## License
Licensed under the MIT License.