
# Algorithm Simulation (ROS 2)

## Introduction

This section presents the ROS 2 simulation implementation of the entropy-based distributed behavior model described in the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

The simulation uses ROS 2 Humble and the Crazyswarm2 simulation backend to evaluate the behavior of multiple simulated Crazyflie UAVs under different algorithm parameter configurations.

The purpose of this implementation is to investigate the influence of inter-agent distances and entropy thresholds on individual and collective swarm behavior before implementing the algorithm using physical UAVs.

The simulation results constitute the formal simulation component of the thesis and provide a reference for comparison with the real-world experimental results.

For the theoretical background, research objectives, and general description of the entropy-based behavior model, refer to the [main repository](../../README.md).

---

## Contents

| Section | Description |
| --- | --- |
| [ROS 2 Package](entropy_swarm/) | ROS 2 implementation of the entropy-based swarm controller. |
| [Source Code](entropy_swarm/entropy_swarm/) | Algorithm implementation, agent representation, and Crazyswarm2 communication interface. |
| [Simulation Results](Results/) | Recorded simulation data and graphical results. |
| [CSV Files](Results/CSV%20files/) | Simulation data organized by algorithm parameter configurations. |
| [Charts](Results/Charts/) | UAV trajectories, individual entropy, and inter-agent distance plots. |
| [Simulation Results Report](Results/Simultaion%20Results%20april%208.1.pdf) | Document summarizing the simulation results. |

---

## Simulation Overview

The simulation implements the entropy-based distributed behavior model using simulated Crazyflie UAVs operating within the Crazyswarm2 simulation environment.

Each UAV is represented by an individual object containing its position, entropy, assigned waypoint, and algorithm parameters.

The entropy swarm controller obtains the simulated UAV positions through ROS 2 transformation messages and evaluates the spatial relationships between agents.

At each control iteration, the algorithm calculates the inter-agent distances and individual entropy values, determines the corresponding behavior, and generates the desired motion commands.

The Crazyswarm2 strategy converts these commands into relative GoTo requests and sends them to the simulated UAVs.

The implementation allows the algorithm to be evaluated without requiring physical Crazyflies, Crazyradio communication, or external motion capture measurements.

---

## System Architecture

The simulation architecture integrates the entropy swarm controller, ROS 2 communication, and the Crazyswarm2 simulation backend.

```mermaid
flowchart TD
    A["ROS 2 Entropy Swarm Node"]
    B["Central Controller"]
    C["Individual UAV Objects"]
    D["Inter-Agent Distance Calculation"]
    E["Tsallis Entropy Calculation"]
    F["Behavior Selection"]

    G["Repelling"]
    H["Grouping"]
    I["Mission"]

    J["Velocity and Heading"]
    K["Crazyswarm2 Strategy"]
    L["Relative GoTo Commands"]
    M["Crazyswarm2 Simulation Backend"]
    N["Simulated Crazyflie UAVs"]
    O["ROS 2 TF Position Feedback"]
    P["CSV Data Recording"]
    Q["Data Analysis and Visualization"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F

    F --> G
    F --> H
    F --> I

    G --> J
    H --> J
    I --> J

    J --> K
    K --> L
    L --> M
    M --> N
    N --> O
    O --> C

    B --> P
    P --> Q
```

The main components of the architecture are:

- **ROS 2 Entropy Swarm Node:** Initializes the simulation controller and manages ROS 2 communication.
- **Central Controller:** Coordinates agent initialization, waypoint assignment, mission execution, and data recording.
- **Individual UAV Objects:** Maintain the state and configuration of each agent.
- **Entropy-Based Behavior Model:** Calculates inter-agent distances, individual entropy, and desired motion.
- **Crazyswarm2 Strategy:** Converts the calculated motion into commands supported by Crazyswarm2.
- **Simulation Backend:** Executes the motion commands and provides simulated vehicle states.
- **Data Analysis:** Processes recorded simulation data and generates graphical results.

Although behavior calculations are performed individually for each agent, mission execution is coordinated through a central ROS 2 controller.

---

## Software Requirements

| Software | Purpose |
| --- | --- |
| Ubuntu 22.04 LTS | Operating system |
| ROS 2 Humble | Robotic communication framework |
| Crazyswarm2 | Multi-UAV simulation and control framework |
| Python 3 | Algorithm implementation |
| colcon | ROS 2 package compilation |
| Git | Repository management |

### ROS 2 Dependencies

The implementation uses the following ROS 2 packages and interfaces:

- `rclpy`
- `geometry_msgs`
- `std_msgs`
- `tf2_msgs`
- `builtin_interfaces`
- `crazyflie_interfaces`

### Python Dependencies

The principal Python libraries used by the controller and data analysis scripts are:

- NumPy
- Pandas
- Matplotlib
- Pillow

No physical UAVs or motion capture hardware are required for this simulation.

### Reference Documentation

- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Crazyswarm2 Documentation](https://imrclab.github.io/crazyswarm2/)
- [Crazyswarm2 GitHub Repository](https://github.com/IMRCLab/crazyswarm2)

---

## Source Code

The implementation is organized as a ROS 2 Python package named `entropy_swarm`.

| File | Description |
| --- | --- |
| [entropy_swarm_node.py](entropy_swarm/entropy_swarm/entropy_swarm_node.py) | Main ROS 2 node responsible for initializing and executing the swarm controller. |
| [CentralControl.py](entropy_swarm/entropy_swarm/CentralControl.py) | Agent initialization, waypoint assignment, mission coordination, and simulation data recording. |
| [Calculations.py](entropy_swarm/entropy_swarm/Calculations.py) | Inter-agent distance calculations, entropy calculation, behavior selection, velocity, and heading calculations. |
| [UAV.py](entropy_swarm/entropy_swarm/UAV.py) | Representation of individual UAVs and their associated state variables. |
| [Management.py](entropy_swarm/entropy_swarm/Management.py) | Counters used to monitor the execution of different swarm behaviors. |
| [Strategy.py](entropy_swarm/entropy_swarm/Strategy.py) | Base interface for UAV communication and motion strategies. |
| [Crazyswarm2Strategy.py](entropy_swarm/entropy_swarm/Strategies/Crazyswarm2Strategy.py) | ROS 2 communication, position feedback, takeoff, movement commands, and landing. |
| [plots and average.py](entropy_swarm/entropy_swarm/plots%20and%20average.py) | Simulation data processing, traveled distance calculations, and figure generation. |
| [package.xml](entropy_swarm/package.xml) | ROS 2 package metadata and declared dependencies. |
| [setup.py](entropy_swarm/setup.py) | Python package configuration and ROS 2 executable registration. |

---

## Algorithm Implementation

The algorithm evaluates the spatial relationships between individual agents and their neighboring agents.

The main mathematical quantities are:

| Quantity | Symbol | Description |
| --- | --- | --- |
| Inter-agent distance | d_ij | Euclidean distance between agents i and j in the XY plane. |
| Bounded distance | e_ij | Inter-agent distance limited by the minimum and maximum distance parameters. |
| Individual entropy | S_i | Tsallis-based entropy associated with the spatial relationship between an agent and the other agents. |

The calculated entropy and relative distances are used to determine the corresponding behavior of each agent.

### Behavior Selection

The implementation evaluates the distance to the closest neighboring agent and the calculated individual entropy.

The general behavior selection follows the following conditions:

| Behavior | General condition |
| --- | --- |
| Repelling | The closest inter-agent distance is smaller than Dmin minus the repelling tolerance. |
| Grouping | The entropy is greater than or equal to the entropy threshold, provided that the repelling condition has not been activated. |
| Mission | The entropy is smaller than the entropy threshold, provided that the repelling condition has not been activated. |

Additional distance conditions and heading calculations are implemented in `Calculations.py`.

Agents that have reached their assigned waypoint are commanded to remain in position until the next mission waypoint is assigned.

### Motion Execution

The algorithm calculates the desired velocity magnitude and heading for each agent.

The central controller converts these quantities into XY velocity components, which are passed to the Crazyswarm2 strategy.

The strategy converts the velocity components into bounded displacement commands and determines the corresponding command duration.

These commands are executed using the relative GoTo service provided by Crazyswarm2.

---

## ROS 2 Communication

The simulation uses ROS 2 services for motion commands and transformation messages for position feedback.

### Position Feedback

| Topic | Purpose |
| --- | --- |
| `/tf` | Receives dynamic transformation information associated with simulated UAVs. |
| `/tf_static` | Receives static transformation information. |

The strategy maintains the latest received transformations for each UAV and uses the corresponding XY positions in the entropy-based calculations.

### Flight Commands

For each simulated Crazyflie, the strategy establishes communication with the following services:

| Service | Purpose |
| --- | --- |
| `/CF1/takeoff` | Commands takeoff to the desired altitude. |
| `/CF1/go_to` | Commands a relative position displacement. |
| `/CF1/land` | Commands landing at the end of the mission. |

Equivalent services are used for CF2, CF3, and any additional configured UAVs.

The internal agent identifiers are mapped to the corresponding Crazyswarm2 vehicle names:

| Internal Identifier | ROS 2 Vehicle Name |
| --- | --- |
| Drone1 | CF1 |
| Drone2 | CF2 |
| Drone3 | CF3 |

The vehicle names defined in the Crazyswarm2 configuration must match the names expected by the entropy swarm controller.

---

## Installation and Configuration

### 1. Install ROS 2 and Crazyswarm2

Before installing the entropy swarm package, ensure that ROS 2 Humble and Crazyswarm2 are installed and that the Crazyswarm2 simulation backend is operational.

Follow the corresponding installation instructions:

- [ROS 2 Humble Installation](https://docs.ros.org/en/humble/Installation.html)
- [Crazyswarm2 Documentation](https://imrclab.github.io/crazyswarm2/)

The following instructions assume that an existing ROS 2 workspace is available at `~/ros2_ws`.

### 2. Clone the Repository

```bash
cd ~
git clone https://github.com/sevilresearch/sUASentropySwarm.git
```

### 3. Copy the ROS 2 Package

Copy the entropy swarm package into the source directory of the existing ROS 2 workspace.

```bash
mkdir -p ~/ros2_ws/src

cp -r "$HOME/sUASentropySwarm/Simulation/ROS2 Simulation/entropy_swarm" \
      "$HOME/ros2_ws/src/"
```

If the workspace already contains a package named `entropy_swarm`, preserve the existing version before replacing it.

### 4. Install Python Dependencies

```bash
sudo apt update

sudo apt install python3-numpy \
                 python3-pandas \
                 python3-matplotlib \
                 python3-pil
```

### 5. Build the Package

```bash
source /opt/ros/humble/setup.bash

cd ~/ros2_ws

rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install --packages-select entropy_swarm

source install/setup.bash
```

Verify that the package is available:

```bash
ros2 pkg list | grep entropy_swarm
```

Verify that the executable is registered:

```bash
ros2 pkg executables entropy_swarm
```

The expected executable is:

```text
entropy_swarm entropy_swarm_node
```

---

## Simulation Configuration

Before running the simulation, configure the simulated Crazyflie vehicles in Crazyswarm2.

The three-agent experiments use the following vehicle identifiers:

- CF1
- CF2
- CF3

The initial vehicle positions defined in the Crazyswarm2 configuration must correspond to the selected experimental conditions.

### ROS 2 Node Parameters

The following parameters are declared in `entropy_swarm_node.py`.

| Parameter | Default value | Description |
| --- | --- | --- |
| num_of_uavs | 3 | Number of UAV objects initialized by the controller. |
| separating_distance | 5.0 | Initial separation parameter used when constructing internal UAV objects. |
| row_length | 3 | Number of agents per initialization row. |
| takeoff_delay_sec | 25.0 | Waiting time before starting the entropy swarm mission. |

The initial physical positions of simulated UAVs are determined by the Crazyswarm2 configuration.

The internal initialization parameters should not be interpreted as the actual initial positions obtained from the simulation backend.

---

## Running the Simulation

### Terminal 1 — Start Crazyswarm2

Open a terminal and execute:

```bash
source /opt/ros/humble/setup.bash

source ~/ros2_ws/install/setup.bash

ros2 launch crazyflie launch.py backend:=sim
```

This starts the Crazyswarm2 simulation backend.

### Terminal 2 — Verify Communication

Open a second terminal:

```bash
source /opt/ros/humble/setup.bash

source ~/ros2_ws/install/setup.bash
```

Verify the available flight services:

```bash
ros2 service list | grep -E 'takeoff|go_to|land'
```

Verify that transformation messages are available:

```bash
ros2 topic list | grep tf
```

Inspect the position feedback:

```bash
ros2 topic echo /tf --once
```

Before executing the controller, confirm that the expected Crazyflie identifiers and transformation frames are available.

### Terminal 3 — Execute the Entropy Swarm Controller

Open a third terminal and execute:

```bash
source /opt/ros/humble/setup.bash

source ~/ros2_ws/install/setup.bash

ros2 run entropy_swarm entropy_swarm_node
```

The simulation can also be started with explicit ROS 2 parameters:

```bash
ros2 run entropy_swarm entropy_swarm_node \
    --ros-args \
    -p num_of_uavs:=3 \
    -p takeoff_delay_sec:=25.0
```

The controller initializes the UAV objects, establishes communication with the simulation backend, commands takeoff, and begins the entropy-based mission after the configured waiting period.

The simulation continues until the agents complete their assigned mission waypoints.

The controller then requests landing and shuts down the ROS 2 node.

---

## Algorithm Parameters

The algorithm parameters are primarily defined in `CentralControl.py`, `Calculations.py`, and `Crazyswarm2Strategy.py`.

### Parameters in the Current Source Code

| Parameter | Variable | Current value |
| --- | --- | --- |
| Minimum inter-agent distance | minDistance | 0.40 m |
| Maximum distance | maxDistance | 2.70 m |
| Nominal maximum velocity | Vmax | 0.20 m/s |
| Tsallis entropy parameter | q | 0.50 |
| Entropy threshold | threshold | 0.80 |
| Nominal flight altitude | z | 0.50 m |
| Waypoint tolerance | closeEnough | 0.30 m |
| Repelling tolerance | EPS | 0.05 m |
| Command duration | commandDuration | 0.30 s |

These values correspond to the source code currently included in the repository. They do not necessarily correspond to the parameter configurations used to generate every archived simulation result.

### Crazyswarm2 Motion Parameters

Additional motion parameters are defined in `Crazyswarm2Strategy.py`.

| Parameter | Variable | Current value |
| --- | --- | --- |
| Maximum displacement per command | STEP_MAX | 0.30 m |
| Minimum nonzero displacement | STEP_MIN | 0.05 m |
| Nominal cruise velocity | CRUISE_V | 0.30 m/s |
| Minimum command duration | DUR_MIN | 0.30 s |
| Maximum command duration | DUR_MAX | 2.00 s |
| Takeoff duration | TAKEOFF_T | 3.00 s |
| Maximum vertical correction rate | MAX_CLIMB_MPS | 1.00 m/s |
| Yaw control | USE_YAW | False |

The nominal velocity calculated by the behavior model is distinct from the cruise velocity used by the Crazyswarm2 strategy to determine command duration.

The actual simulated vehicle velocity depends on the generated displacement, command duration, and simulation backend.

---

## Mission Configuration

The reference mission consists of four waypoints forming a square trajectory.

The current reference waypoints are defined in `CentralControl.py`.

| Waypoint | X (m) | Y (m) |
| --- | --- | --- |
| 1 | -1.00 | 1.00 |
| 2 | 1.00 | 1.00 |
| 3 | 1.00 | -1.00 |
| 4 | -1.00 | -1.00 |

The reference square has a side length of 2 m.

Individual waypoint targets are assigned with offsets based on the minimum inter-agent distance.

For agent index i, starting from zero, the assigned target is calculated as:

- X target = X reference - i × Dmin
- Y target = Y reference + i × Dmin

This approach assigns distinct target positions to the individual agents.

Once an agent reaches its target within the defined waypoint tolerance, it waits until all agents have reached their corresponding targets before receiving the next waypoint.

The simulation terminates after all agents have completed their final waypoint.

---

## Simulation Methodology

The simulation experiments investigate the influence of three principal algorithm parameters:

- Minimum inter-agent distance (Dmin).
- Maximum inter-agent distance (Dmax).
- Entropy threshold.

The archived simulation configurations include the following parameter values:

| Parameter | Evaluated values |
| --- | --- |
| Dmin | 0.30, 0.35, 0.40 m |
| Dmax | 1.00, 1.10, 1.20 m |
| Entropy threshold | Different values depending on the selected distance configuration |

The entropy threshold was varied for different combinations of minimum and maximum inter-agent distances.

The results are organized according to the corresponding minimum inter-agent distance and individual parameter configuration.

The archived configurations are identified by their filenames.

### File Naming Convention

The simulation results use the following general naming convention:

```text
dmin<Dmin>dmax<Dmax>tresh<Threshold>
```

For example:

```text
dmin0.35dmax1.1tresh1.2.csv
```

This filename corresponds to:

| Parameter | Value |
| --- | --- |
| Dmin | 0.35 m |
| Dmax | 1.10 m |
| Entropy threshold | 1.20 |

The spelling `tresh` is retained in the archived filenames for consistency with the original simulation records.

To reproduce an individual configuration, update the corresponding distance and entropy threshold values in the source code before executing the simulation.

---

## Simulation Data Recording

The simulation controller automatically records data during mission execution.

The output file is generated relative to the controller module:

```text
entropy_swarm/data-files/entropySave.csv
```

The recorded variables for a three-agent simulation are:

| Variable | Description |
| --- | --- |
| X1, Y1 | XY position of CF1 |
| EntropyCF1 | Individual entropy of CF1 |
| X2, Y2 | XY position of CF2 |
| EntropyCF2 | Individual entropy of CF2 |
| X3, Y3 | XY position of CF3 |
| EntropyCF3 | Individual entropy of CF3 |
| TimeDifference | Elapsed mission time in seconds |

Although the file uses the CSV extension, the recorded values are separated by spaces.

Data are recorded every five iterations of the main control loop.

The elapsed time is obtained from the difference between the current system time and the starting time of the mission loop.

A new simulation overwrites the existing `entropySave.csv` file.

Save the generated data using the corresponding parameter-based filename before starting another simulation.

The archived simulation data are available in:

[Results/CSV files](Results/CSV%20files/)

---

## Data Analysis

The Python script [plots and average.py](entropy_swarm/entropy_swarm/plots%20and%20average.py) processes the recorded simulation data.

The script calculates:

- Total traveled distance for each UAV.
- Average displacement per recorded step.
- Average traveled distance across the UAVs.
- Pairwise inter-agent distances.

It also generates the following figures:

| Output file | Description |
| --- | --- |
| xy_trajectories.png | XY trajectories and total traveled distance of each UAV. |
| entropy_vs_time.png | Individual UAV entropy as a function of time. |
| distances_vs_time.png | Pairwise inter-agent distances as a function of time. |

### Running the Analysis

Navigate to the Python module directory:

```bash
cd ~/ros2_ws/src/entropy_swarm/entropy_swarm
```

The script reads the following file by default:

```python
CSV_PATH = SCRIPT_DIR / "data-files" / "entropySave.csv"
```

To analyze an archived simulation result, either copy the corresponding CSV file into this location or update the `CSV_PATH` variable to reference the desired file.

Execute:

```bash
python3 "plots and average.py"
```

The generated figures are saved in:

```text
plots/
```

The plotting script automatically determines the number of agents from the available position columns.

For the three-agent experiments, the distance plot includes:

- CF1-CF2
- CF2-CF3
- CF1-CF3

These quantities represent pairwise distances rather than the average distance of the swarm.

---

## Simulation Results

The simulation results are available in the [Results](Results/) directory.

The data and figures are organized according to the minimum inter-agent distance.

### Minimum Inter-Agent Distance: 0.30 m

- [CSV Data](Results/CSV%20files/dmin0.30/)
- [Charts](Results/Charts/dmin0.30/)

### Minimum Inter-Agent Distance: 0.35 m

- [CSV Data](Results/CSV%20files/dmin0.35/)
- [Charts](Results/Charts/dmin0.35/)

### Minimum Inter-Agent Distance: 0.40 m

- [CSV Data](Results/CSV%20files/dmin0.40/)
- [Charts](Results/Charts/dmin0.40/)

### Representative Simulation Results

The following figures correspond to the simulation configuration:

| Parameter | Value |
| --- | --- |
| Dmin | 0.35 m |
| Dmax | 1.10 m |
| Entropy threshold | 1.20 |

#### XY Trajectories

![XY Trajectories](Results/Charts/dmin0.35/dmin0.35dmax1.1tresh1.2/xy_trajectories.png)

#### Individual Entropy

![Entropy vs Time](Results/Charts/dmin0.35/dmin0.35dmax1.1tresh1.2/entropy_vs_time.png)

#### Inter-Agent Distances

![Inter-Agent Distances](Results/Charts/dmin0.35/dmin0.35dmax1.1tresh1.2/distances_vs_time.png)

These figures illustrate the spatial trajectories, individual entropy evolution, and pairwise distances obtained during mission execution.

Additional configurations and graphical results are available in the corresponding results folders.

A summary of the simulation evaluation is available in the [Simulation Results Report](Results/Simultaion%20Results%20april%208.1.pdf).

---

## Comparison with Real-World Experiments

The ROS 2 simulation provides a controlled environment for evaluating the entropy-based distributed behavior model without requiring physical UAVs.

The physical implementation introduces additional factors associated with real-world operation, including:

- Physical UAV dynamics.
- Radio communication.
- Position measurement uncertainty.
- Onboard state estimation.
- Battery condition and hardware performance.

The simulation results provide a reference for evaluating the influence of these factors on individual and collective swarm behavior.

The real-world implementation, experimental methodology, and corresponding results are available in the [Real-World Experiments](../../Real%20World/) section.

---

## Development History

The ROS 2 implementation builds upon previous implementations of the entropy-based distributed behavior model.

The source code acknowledges the contributions of:

| Contributor | Contribution |
| --- | --- |
| Jason Carnahan | Original AirSim-based implementation, 2021. |
| Tara Moore | Subsequent AirSim modifications, 2025. |
| Juan José Molina Galeano | Adaptation to ROS 2 and Crazyswarm2, simulation development and evaluation, 2026. |

The original source code attribution is preserved in the corresponding Python files.

Related research repository:

[EntropySwarm](https://github.com/sevilresearch/EntropySwarm)

---

## Documentation Notes

The archived simulation results were generated using different parameter configurations during the development and evaluation of the entropy-based algorithm.

The current source code contains the parameter values associated with its saved development state.

When reproducing a specific simulation result, verify the corresponding algorithm parameters, initial vehicle positions, mission configuration, and motion settings before execution.

---

[Return to Simulation](../README.md)

[Return to the main repository](../../README.md)
