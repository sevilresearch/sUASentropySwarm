
# AirSim Simulation

## Introduction

The AirSim implementation represents an initial stage in the development of the entropy-based distributed behavior model associated with the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

AirSim provided a virtual UAV environment for implementing and testing the algorithm before transitioning to ROS 2, Crazyswarm2, and physical Crazyflie UAVs.

This implementation introduces individual UAV motion, inter-agent distance calculations, Tsallis entropy, behavior selection, and waypoint navigation within a simulated environment.

The AirSim implementation is included as complementary material for technical reference and future research. It is not part of the formal experimental methodology, results, or comparative analysis presented in the thesis.

For the theoretical background and research objectives, refer to the [main repository](../../README.md).

---

## Contents

| Section | Description |
| --- | --- |
| [Installation Guide](AirSim_Installation_Guide_with_Example.pdf) | AirSim installation, environment configuration, and introductory flight example. |
| [Source Code](entropy%20swarm/) | Python implementation of the entropy-based swarm algorithm. |
| [Python Dependencies](entropy%20swarm/requirements.txt) | Required Python libraries. |
| [AirSim Configuration](entropy%20swarm/data-files/settings.json) | Sample configuration for three simulated UAVs. |
| [Simulation Data](entropy%20swarm/data-files/entropySave.csv) | Recorded simulation positions and entropy values. |
| [Simulation Results](entropy%20swarm/data-files/plots/) | Trajectory, entropy, and inter-agent distance plots. |

---

## System Architecture

The AirSim implementation uses a Python-based controller connected to the AirSim simulation environment through its multirotor API.

The CentralControl class coordinates the simulation, while individual UAV objects maintain their positions, entropy values, assigned waypoints, and motion parameters.

The Calculations class implements the mathematical operations and behavior selection for each UAV.

```mermaid
flowchart TD
    A["main.py"]
    B["Graphical User Interface"]
    C["CentralControl.py"]
    D["Individual UAV Objects"]
    E["Calculations.py"]
    F["Distance and Entropy Calculations"]
    G["Behavior Selection"]

    H1["Repelling"]
    H2["Grouping"]
    H3["Mission"]

    I["AirSimStrategy.py"]
    J["AirSim Multirotor API"]
    K["Unreal Engine / AirSim Environment"]
    L["Vehicle Position and Orientation"]
    M["Simulation Data"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G

    G --> H1
    G --> H2
    G --> H3

    H1 --> I
    H2 --> I
    H3 --> I

    I --> J
    J --> K
    K --> L
    L --> I
    I -->|Position feedback| D

    C --> M
```

The general operating sequence is:

1. Configure the number of UAVs and initial formation through the graphical user interface.
2. Initialize the individual UAV objects and mission waypoints.
3. Generate the AirSim vehicle configuration.
4. Establish communication with the AirSim environment.
5. Obtain UAV positions and orientations.
6. Calculate inter-agent distances and individual entropy values.
7. Determine the corresponding behavior of each UAV.
8. Generate velocity, altitude, and heading commands.
9. Update the simulated UAV states and record simulation data.
10. Repeat the process until the mission termination conditions are satisfied.

Although behavior calculations are performed for individual UAV objects, the simulation is coordinated through a central Python controller.

---

## Hardware Requirements

The following specifications are recommended in the installation guide:

- Computer running Windows 10 or Windows 11 (64-bit).
- At least 16 GB of RAM.
- Dedicated graphics card recommended.
- Approximately 100 GB of available storage.

Physical UAVs, Crazyradio, Flow decks, and OptiTrack are not required.

---

## Software Requirements

| Software | Purpose |
| --- | --- |
| Windows 10/11 | Operating system |
| Visual Studio 2022 | Compilation of AirSim and its Unreal Engine plugin |
| Unreal Engine 4.27.2 | Virtual simulation environment |
| Microsoft AirSim | UAV simulation |
| Git | Repository management |
| Python 3 | Execution of the swarm controller |
| Tkinter | Graphical user interface |

Refer to the [AirSim Installation Guide](AirSim_Installation_Guide_with_Example.pdf) for detailed installation instructions.

### Python Dependencies

The original dependency versions are documented in the [requirements.txt](entropy%20swarm/requirements.txt) file.

| Library | Version specified |
| --- | --- |
| Pillow | 8.3.1 |
| NumPy | 1.21.2 |
| Pandas | 1.3.2 |
| Matplotlib | 3.4.3 |
| AirSim | 1.5.0 |
| Squaternion | 0.3.2 |
| PyWin32 | Not specified |
| PyPiWin32 | Not specified |
| attrs | Not specified |

These are legacy dependency specifications retained with the original implementation. Compatibility with newer Python versions may require dependency updates.

---

## Source Code

The Python implementation is located in the [entropy swarm](entropy%20swarm/) folder.

| File | Description |
| --- | --- |
| [main.py](entropy%20swarm/main.py) | Main entry point for launching the graphical user interface. |
| [gui.py](entropy%20swarm/gui.py) | User interface for configuring and initiating the simulation. |
| [CentralControl.py](entropy%20swarm/CentralControl.py) | UAV initialization, waypoint assignment, simulation coordination, and data recording. |
| [Calculations.py](entropy%20swarm/Calculations.py) | Distance and angle calculations, Tsallis entropy, behavior selection, and motion calculations. |
| [UAV.py](entropy%20swarm/UAV.py) | Individual UAV representation and state information. |
| [Management.py](entropy%20swarm/Management.py) | Counters used to monitor the execution of different swarm behaviors. |
| [Strategy.py](entropy%20swarm/Strategy.py) | Abstract interface for UAV communication and movement strategies. |
| [AirSimStrategy.py](entropy%20swarm/Strategies/AirSimStrategy.py) | AirSim communication, vehicle state acquisition, movement commands, and configuration generation. |
| [main_quick_test.py](entropy%20swarm/main_quick_test.py) | Preliminary non-GUI test script. |
| [jason_python_lib.py](entropy%20swarm/jason_python_lib.py) | Supporting functions for the graphical user interface. |
| [plots and average.py](entropy%20swarm/plots%20and%20average.py) | Simulation data processing, traveled distance calculations, and plot generation. |
| [check_csv.py](entropy%20swarm/check_csv.py) | Recorded data inspection and basic trajectory statistics. |

---

## Algorithm Parameters

The following values correspond to the current version of the AirSim source code.

| Parameter | Variable | Value |
| --- | --- | --- |
| Minimum inter-agent distance | minDistance | 5 m |
| Maximum distance | maxDistance | 50 m |
| Nominal maximum velocity | Vmax | 1.25 m/s |
| Tsallis entropy parameter | q | 0.50 |
| Entropy threshold | threshold | N - 2.5 |
| Command duration | commandDuration | 0.10 s |
| Waypoint tolerance | closeEnough | 2 m |
| Repelling tolerance | EPS | 0.20 m |
| Mission altitude | z | -25 m (NED coordinate frame) |

The number of UAVs is represented by N.

The entropy threshold and behavior calculations are defined in `Calculations.py`. The remaining mission and initialization parameters are primarily defined in `CentralControl.py`.

The nominal maximum velocity is used as a reference for behavior-dependent velocity calculations and is not necessarily a strict upper velocity limit.

### Mission Waypoints

The current implementation defines four reference waypoints.

| Waypoint | X (m) | Y (m) |
| --- | --- | --- |
| 1 | 25 | 100 |
| 2 | 75 | 100 |
| 3 | 75 | 50 |
| 4 | 25 | 50 |

Individual UAV waypoint targets are assigned with offsets to avoid directing all UAVs toward the same position.

These configurations were used during preliminary algorithm development and are independent of the experimental parameters used in the formal thesis evaluation.

---

## Installation and Configuration

### 1. Install AirSim

Follow the [AirSim Installation Guide](AirSim_Installation_Guide_with_Example.pdf) included in this repository.

Additional documentation is available at:

- [AirSim Documentation](https://microsoft.github.io/AirSim/)
- [AirSim GitHub Repository](https://github.com/microsoft/AirSim)
- [AirSim Windows Installation](https://microsoft.github.io/AirSim/build_windows/)
- [AirSim Python APIs](https://microsoft.github.io/AirSim/apis/)

### 2. Navigate to the Source Code

From the main repository directory, execute:

```powershell
cd "Simulation/AirSim Simulation/entropy swarm"
```

### 3. Install Python Dependencies

Creating a separate Python virtual environment is recommended.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

The dependency file contains historical package versions. If installation fails, review compatibility between the selected Python version and the specified libraries.

### 4. Configure AirSim

AirSim uses a `settings.json` file to define the simulated vehicles and their initial configuration.

A sample three-UAV configuration is available in:

[data-files/settings.json](entropy%20swarm/data-files/settings.json)

The AirSim strategy can also generate a configuration based on the number of UAVs and formation parameters selected through the GUI.

Before executing the program, open:

```text
Strategies/AirSimStrategy.py
```

Locate the variable:

```python
self.UNIQUE_SAVE_LOCATION
```

Update this variable to point to the `settings.json` location used by your AirSim installation.

The standard Windows location is generally:

```text
Documents/AirSim/settings.json
```

The generated vehicle configuration and the initial coordinates stored by the controller must be consistent. Verify both configurations before conducting a simulation.

---

## Running the Simulation

### Graphical User Interface

Launch the application from the `entropy swarm` directory:

```powershell
python main.py
```

The graphical user interface allows the user to configure:

- Simulation strategy.
- Number of UAVs.
- Initial separation distance.
- Number of UAVs per formation row.

For entropy-based swarm behavior, configure at least two UAVs.

Select the AirSim strategy, enter the desired formation parameters, and click **Submit**.

Ensure the Unreal Engine environment is running with the corresponding AirSim vehicle configuration loaded.

The controller establishes communication with AirSim, enables API control, initializes the vehicles, and executes the entropy-based swarm mission.

If the client reports a connection error, verify that the Unreal Engine simulation is running and that the correct configuration has been loaded.

### Preliminary Test Script

The file `main_quick_test.py` contains an alternative initialization example configured for six UAVs.

This script is retained for development reference. It does not currently include the complete AirSim connection and initialization sequence used by the graphical interface.

The GUI-based implementation is the recommended entry point.

---

## Simulation Data

Simulation data are recorded by the central controller in:

```text
data-files/entropySave.csv
```

The recorded variables include:

| Variable | Description |
| --- | --- |
| X1, X2, ..., XN | X position of each UAV |
| Y1, Y2, ..., YN | Y position of each UAV |
| EntropyDrone1, ..., EntropyDroneN | Individual entropy of each UAV |
| TimeDifference | Elapsed time from the beginning of the mission loop, in seconds |

Although the file uses the CSV extension, the values are separated by spaces.

The controller records data every five iterations.

The existing output file is overwritten when a new simulation begins. Save a separate copy before starting another experiment if the previous results need to be preserved.

[View recorded simulation data](entropy%20swarm/data-files/entropySave.csv)

---

## Data Analysis

The script [plots and average.py](entropy%20swarm/plots%20and%20average.py) processes the recorded simulation data and generates:

- Individual UAV trajectories.
- Individual entropy evolution.
- Pairwise inter-agent distances.
- Total traveled distance per UAV.
- Average traveled distance across the UAVs.

Before executing the script, update the `CSV_PATH` variable to reference the desired simulation data file.

For example:

```python
CSV_PATH = Path("data-files/entropySave.csv")
```

Then execute:

```powershell
python "plots and average.py"
```

The generated figures are saved in:

```text
data-files/plots/
```

The `TimeDifference` field generated by the controller represents elapsed time rather than an incremental time step. The plotting script should use these values directly for the time axis instead of calculating their cumulative sum.

---

## Preliminary Simulation Results

The repository contains examples of the figures generated during the initial AirSim implementation.

### UAV Trajectories

The following figure illustrates the XY trajectories of the simulated UAVs during mission execution.

![XY Trajectories](entropy%20swarm/data-files/plots/xy_trajectories.png)

### Individual Entropy

The following figure illustrates the evolution of individual UAV entropy during the simulation.

![Entropy](entropy%20swarm/data-files/plots/entropy_vs_time.png)

### Inter-Agent Distances

The following figure illustrates the pairwise distances between the simulated UAVs.

![Inter-Agent Distances](entropy%20swarm/data-files/plots/distances_vs_time.png)

These figures are provided as preliminary development results. The time axes should be verified against the recorded elapsed-time data before quantitative interpretation.

They are not included in the formal experimental evaluation of the thesis.

---

## Development History

The source code acknowledges the contributions of the following researchers:

| Contributor | Development period |
| --- | --- |
| Jason Carnahan | Original implementation, 2021 |
| Tara Moore | Subsequent modifications, 2025 |
| Juan José Molina Galeano | Further modifications, testing, and data analysis, March 2026 |

The original source code attribution is preserved in the corresponding Python files.

Related research repository:

[EntropySwarm](https://github.com/sevilresearch/EntropySwarm)

---

## Transition to ROS 2

AirSim provided an initial platform for implementing and testing the entropy-based distributed behavior model.

Following this preliminary development stage, the research transitioned to ROS 2 and Crazyswarm2 to support algorithm simulation and physical implementation using Crazyflie UAVs.

The formal thesis research is documented in the following sections:

- [Algorithm Simulation (ROS 2)](../ROS2%20Simulation/)
- [Real-World Experiments](../../Real%20World/)

---

[Return to Simulation](../README.md)

[Return to the main repository](../../README.md)
