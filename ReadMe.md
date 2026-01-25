# Safe exploration of the 'Gazebo' Environment by a robot

This project implements a safety-supervised robot control architecture using ROS 2 and a Gazebo simulation. The system extends Assignment 1 by integrating realistic sensor data (laser scanner and odometry) and enforcing safety constraints in a simulated environment. The system implements a supervisory control pattern: user commands express intent, while a dedicated safety node verifies and filters all commands before they reach the robot while also monitoring the robot's pose and stopping it if it is unsafe. Additionally, the UI provides an on-demand interation with the system through services to retrieve the average velocity of the robot and to set the safety threshold.


## Architecture Sketch

The architecture consists of three main components:

1. Simulation Environment (Gazebo)
2. User Interface (UI) Node
3. Safety Node


```mermaid
graph TD
    User((User)) -->|Input| UI[UI Node]
    UI -->|/ui_cmd_vel| Safety[Safety Node]
    UI <-->|Srv: /get_average_cmd| Safety
    UI <-->|Srv: /set_threshold| Safety
    Safety -->|/cmd_vel| Sim[Gazebo]
    Sim -->|/odom| Safety
    Sim -->|/scan| Safety
```

## Component Definitions

### 1. Simulation Environment
- **Function**: The simulation (Gazebo) provides:
  - Robot dynamics (single robot interaction)
  - Static obstacles
- **Topics**:
  - Publishes: `/scan` — laser scanner data (sensor_msgs/LaserScan)
               `/odom` — robot odometry (nav_msgs/Odometry)
  - Subscribes: `/cmd_vel` — safe velocity commands

### 2. UI Node
- **Function**: A command-line interface for controlling the robot and interacting with system services.
- **Key Features**:
  - **Motion Control**: Accepts user input for linear and angular velocity and publishes to `/ui_cmd_vel` for a fixed duration.
  - **Service Client**:
    - Calls `/set_threshold` to adjust safety parameters dynamically.
    - Calls `/get_avg_cmd_last5` to retrieve velocity command statistics.
- **Topics**:
  - Publishes: `/ui_cmd_vel` (user intent)

### 3. Safety Node
- **Function**: The supervisor node that prevents collisions, monitor and manage robot state.
- **Logic**:
  - **Monitoring**: Continuously checks `/scan` data against a safety threshold.
  - **Collision Prevention**: If an obstacle is too close (`< threshold`), it overrides user commands and stops the robot.
  - **Rollback Mechanism**: Enters a "Rollback" state to autonomously back away from an obstacle until a safe pose is reached.
- **Services**:
    - `SetThreshold`: Updates the safety distance threshold at runtime.
    - `GetAverageCmd`: Returns the average of recent user inputs.
- **Topics**:
  - Subscribes: `/ui_cmd_vel`, `/scan`, `/odom`.
  - Publishes: `/cmd_vel` (safe commands), `/closest_obstacle` (monitoring).


## List of Components and Files
```text
ros2_ws/src/
RT_Assignment2/
├── Makefile                         # Automation for building and running the full system
├── assignment2_rt/                  # Main package for control logic
│   ├── include/                     # Header files
│   │   └── util.h                   
│   ├── launch/                      # Directory for launch files
│   │   └── assignment2.launch.py    # Starts nodes (Gazebo-sim, UI, safety_inspection_window)
│   ├── src/                         # Source code for C++ nodes
│   │   ├── safety_node.cpp          # collision avoidance & cmd filtering
│   │   ├── ui_node.cpp              # User interface for manual control input
│   │   └── util.cpp                 # helper function
│   ├── CMakeLists.txt               
│   ├── package.xml                  
│   └── ReadMe.md                    # Project documentation
└── assignment2_rt_msgs/             # Separate package for custom interfaces
    ├── msg/                         # Folder for custom topic messages
    │   └── ClosestObstacle.msg      # Custom message format for obstacle distance data
    ├── srv/                         # Folder for custom service definitions
    │   ├── GetAverageCmd.srv        # Service definition to retrieve average velocity 
    │   └── SetThreshold.srv         # Service definition to dynamically adjust safety limits
    ├── CMakeLists.txt               
    └── package.xml
                    
```

## Installation and Running

### Prerequisites
- ROS 2 (Jazzy or compatible)
- `colcon` build tool
- `gazebo_ros` package
- `assignment2_rt_msgs` (custom message package included in workspace)

### Option 1: Using Makefile
The project includes a Makefile for easy building and running.

1. Source ROS 2 environment:
```bash
source /opt/ros/jazzy/setup.bash
```
2. Navigate to the project folder:
```bash
cd ~/ros2_ws/src/Assignment_2__RT
```
3. Build the project:
```bash
make build
```
4. Run the simulation and nodes:
```bash
make run
```

### Option 2: Manual Build and Run
If prefered touse standard ROS 2 commands:

1. **Build**:
   Navigate to the workspace root and build:
   ```bash
   cd ~/ros2_ws
   colcon build
   source install/setup.bash
   ```

2. **Run**:
   Launch the system using the launch file:
   ```bash
   ros2 launch assignment2_rt assignment2.launch.py
   ```
This will start:
- Gazebo simulation with the robot.
- Safety Node (supervising the robot).
- UI Node (for user control and on-demand interaction with the system).

### Using the UI
The UI Node prompt user to enter commands in the terminal:
Main menu:
1. **Move (m)**: Enter linear (m/s) and angular (rad/s) velocities to drive the robot.
2. **Set Threshold (t)**: Change the safety distance threshold dynamically via service.
3. **Get Average (a)**: Retrieve the average of the last 5 commands via service.
4. **Quit (q)**: Exit the UI.

Motion Mode:
1. Enter linear (m/s) and angular (rad/s) velocities to drive the robot.
2. Enter b to go to main menu.
3. Enter q to quit the UI.

Threshold Setting Service:
1. Enter safety distance threshold (m) to dynamically adjust safety limits.
2. Recieve success response if the threshold is set successfully.
3. Recieve error response if entry value is not valid.

Average Velocity Retrieval Service:
1. Upon request, gives off average angular and 
2. average linear velocity of the last 5 commands.

The **Safety Node** will automatically override user's commands if the robot gets too close to an obstacle, entering a "Rollback" state to safely back away.