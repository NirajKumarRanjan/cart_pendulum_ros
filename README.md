# cart_pendulum_ros
ROS-based simulation and PID control of a cart-mounted inverted pendulum using Gazebo. Includes URDF modeling, controller configuration, and Python-based pendulum stabilization.
# Cart-Pendulum: ROS & Gazebo Simulation

```{=html}
<p align="center">
```
`<strong>`{=html}Simulation • Robot Modeling • Feedback Control •
Inverted-Pendulum Stabilization`</strong>`{=html}
```{=html}
</p>
```
```{=html}
<p align="center">
```
`<img src="https://img.shields.io/badge/ROS-Melodic-blue?logo=ros" alt="ROS Melodic">`{=html}
`<img src="https://img.shields.io/badge/Simulator-Gazebo-orange" alt="Gazebo">`{=html}
`<img src="https://img.shields.io/badge/Language-Python%203-yellow?logo=python">`{=html}
`<img src="https://img.shields.io/badge/Model-URDF-green">`{=html}
`<img src="https://img.shields.io/badge/Control-PID-purple">`{=html}
```{=html}
</p>
```
A ROS-based simulation project for a **cart-mounted inverted pendulum**,
built with URDF, Gazebo and Python. It provides an environment for
studying pendulum dynamics, joint-state feedback and PID-based
stabilization.

> **Project status:** Simulation and controller-development project.
> Controller gains may require tuning for the model and physics
> configuration.

## Contents

-   [Overview](#overview)
-   [System architecture](#system-architecture)
-   [Control principle](#control-principle)
-   [Requirements](#requirements)
-   [Installation](#installation)
-   [Build and launch](#build-and-launch)
-   [Run the controller](#run-the-controller)
-   [ROS interfaces](#ros-interfaces)
-   [Controller parameters](#controller-parameters)
-   [Troubleshooting](#troubleshooting)

## Overview

The system consists of a cart that moves along a horizontal axis and a
pendulum connected through a revolute joint. The control objective is to
keep the pendulum near its desired upright configuration by moving the
cart to counteract pendulum motion.

### Features

-   URDF-based cart, wheel and pendulum model.
-   Gazebo physics simulation.
-   Joint-state feedback through `/joint_states`.
-   Python PID controller for pendulum stabilization.
-   Cart velocity commands through `/cmd_vel`.
-   Configurable PID gains and cart-centering behavior.

## System architecture

``` mermaid
flowchart TD
    A[URDF robot description] --> B[Gazebo simulation]
    B --> C[Joint states]
    C --> D["/joint_states"]
    D --> E[Python PID controller]
    E --> F[Angle error and PID calculation]
    F --> G["/cmd_vel"]
    G --> B
    B --> H[Cart and pendulum dynamics]
    H --> C
```

  Component                 Responsibility
  ------------------------- -----------------------------------------------
  URDF / Xacro              Defines links, joints and physical properties
  Gazebo                    Simulates cart-pendulum dynamics
  `robot_state_publisher`   Publishes link transforms
  Joint-state controller    Publishes simulated joint states
  Python PID node           Computes cart commands from pendulum feedback
  RViz                      Visualizes the robot model and TF frames

## Control principle

Let the pendulum angle be (`\theta`{=tex}), and the desired angle be
(`\theta`{=tex}\_d). The angular error is

\[ e(t)=`\theta`{=tex}\_d-`\theta`{=tex}(t) \]

The PID control signal is

\[ u(t)=K_p e(t)+K_i`\int`{=tex}\_0\^t
e(`\tau`{=tex}),d`\tau`{=tex}+K_d`\frac{de(t)}{dt}`{=tex} \]

where (K_p), (K_i), and (K_d) are the proportional, integral and
derivative gains.

For a discrete controller with sample interval (`\Delta `{=tex}t),

\[ I_k=I\_{k-1}+e_k`\Delta `{=tex}t,`\qquad`{=tex}
D_k=`\frac{e_k-e_{k-1}}{\Delta t}`{=tex} \]

\[ u_k=K_p e_k+K_i I_k+K_dD_k \]

A cart-centering term can also be used to reduce drift:

\[ u\_{`\mathrm{total}`{=tex}}=u\_{`\mathrm{balance}`{=tex}}-K_c x_c \]

where (x_c) is the estimated cart displacement from its reference
position and (K_c) is the cart-centering gain. The balance and centering
terms must be tuned together.

## Requirements

The development environment used ROS 1 and Gazebo.

  Software           Environment
  ------------------ --------------------------
  Operating system   Ubuntu 18.04
  ROS                ROS Melodic
  Simulator          Gazebo supplied with ROS
  Language           Python 3
  Build system       Catkin
  Visualization      RViz

The commands below assume ROS Melodic is already installed.

## Installation

### 1. Install ROS packages

``` bash
sudo apt update
sudo apt install -y \
  ros-melodic-gazebo-ros \
  ros-melodic-gazebo-ros-control \
  ros-melodic-robot-state-publisher \
  ros-melodic-joint-state-controller \
  ros-melodic-effort-controllers \
  ros-melodic-position-controllers \
  ros-melodic-rviz \
  python3-rospy
```

### 2. Create a catkin workspace

``` bash
mkdir -p ~/cat_pendulum_ws/src
cd ~/cat_pendulum_ws
catkin_make
```

### 3. Clone the repository

Replace `<REPOSITORY_URL>` with the URL of this GitHub repository.

``` bash
cd ~/cat_pendulum_ws/src
git clone <REPOSITORY_URL> cart_pendulum
```

### 4. Install package dependencies and build

``` bash
cd ~/cat_pendulum_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

To source the workspace automatically:

``` bash
echo "source ~/cat_pendulum_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## Build and launch

Find the launch files included in the package:

``` bash
roscd cart_pendulum
find . -name "*.launch"
```

Launch the simulation using the actual launch-file name in the
repository:

``` bash
roslaunch cart_pendulum <simulation_launch_file>.launch
```

Check that joint states are being published:

``` bash
rostopic list
rostopic echo /joint_states
```

## Run the controller

If the controller is located in `scripts/pendulum_balance_1.py`:

``` bash
roscd cart_pendulum
chmod +x scripts/pendulum_balance_1.py
rosrun cart_pendulum pendulum_balance_1.py
```

Alternatively:

``` bash
python3 scripts/pendulum_balance_1.py
```

The controller subscribes to joint-state feedback and publishes cart
velocity commands. Verify that topic names and joint names match the
running simulation.

### Safe shutdown

The controller should publish a zero-velocity command when stopped. If
it does not, publish one manually:

``` bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

## ROS interfaces

  --------------------------------------------------------------------------
  Topic                   Message type               Purpose
  ----------------------- -------------------------- -----------------------
  `/joint_states`         `sensor_msgs/JointState`   Pendulum and wheel
                                                     joint feedback

  `/cmd_vel`              `geometry_msgs/Twist`      Cart velocity command

  `/tf`                   `tf2_msgs/TFMessage`       Dynamic transforms

  `/tf_static`            `tf2_msgs/TFMessage`       Static transforms
  --------------------------------------------------------------------------

Useful inspection commands:

``` bash
rostopic list
rostopic info /joint_states
rostopic info /cmd_vel
rosnode list
```

## Controller parameters

The following values document one controller configuration used during
development. They are reference values, not universal gains.

  ------------------------------------------------------------------------
  Parameter                                    Value Description
  --------------------- ---------------------------- ---------------------
  Desired pendulum              (-`\pi`{=tex}/2) rad Reference angle in
  angle                                              the script's
                                                     convention

  (K_p)                                         20.5 Proportional gain

  (K_i)                                      0.00001 Integral gain

  (K_d)                                         4.15 Derivative gain

  Wheel radius                                0.04 m Used for cart
                                                     displacement
                                                     estimation

  Cart-centering gain                            0.5 Cart-position
  (K_c)                                              feedback gain

  Cart deadband                               0.10 m Small displacement
                                                     region

  Maximum velocity                              10.0 Script limit; verify
                                                     units and scaling

  Controller rate                              50 Hz Control-loop update
                                                     rate
  ------------------------------------------------------------------------

**Note:** The desired angle of (-`\pi`{=tex}/2) rad reflects the
coordinate convention used in the development script. Verify the
pendulum joint axis and URDF zero position before reusing these values.

## Troubleshooting

### Pendulum or wheel joints do not appear in RViz

Check the joint-state message:

``` bash
rostopic echo /joint_states
```

Confirm that `robot_state_publisher` is running and that URDF joint
names match the names in the joint-state messages.

### Controller does not load

Inspect available controller types and active controllers:

``` bash
rosservice call /controller_manager/list_controller_types
rosservice call /controller_manager/list_controllers
```

The controller hardware interface must match the joint interface
configured in the URDF/Gazebo transmission. For example, an effort
controller requires an effort interface.

### Cart moves away while balancing

A pendulum-only PID loop does not necessarily regulate cart position.
Check the cart displacement estimate, wheel feedback, sign conventions,
velocity limits and centering term. Tune gains cautiously in a bounded
test environment.

### No joint-state feedback

``` bash
rostopic hz /joint_states
rostopic echo /joint_states
```

Check the Gazebo controller manager, joint-state controller and
launch-file configuration.

## Future improvements

-   State-space and LQR control.
-   Swing-up control followed by balance control.
-   Simultaneous cart-position and pendulum-angle regulation.
-   Controller gain tuning and parameter studies.
-   Plots of pendulum angle, cart displacement and control input.
-   Automated simulation tests.

## License

Add the license applicable to this repository before distributing or
reusing the project. If no license file is present, all rights remain
reserved by the copyright holder by default.

------------------------------------------------------------------------

```{=html}
<p align="center">
```
`<strong>`{=html}DNA Robotics`</strong>`{=html}`<br>`{=html} Robotics •
Automation • Control Systems
```{=html}
</p>
```
