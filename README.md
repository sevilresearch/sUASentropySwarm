

# Validation of Entropy-Based Distributed Behavior Model Using Small UAV

## Overview

This repository contains the source code, experimental methodology, simulation results, real-world experimental data, and analysis tools developed for the Master's thesis titled **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

This research investigates the application of Tsallis entropy as a decision-making mechanism for multi-agent unmanned aircraft systems (UAS), allowing individual agents to adapt their behavior according to their spatial relationship with neighboring agents and their assigned mission objectives.

The research encompasses the development, implementation, and validation of an entropy-based distributed behavior model through simulation and real-world experiments using Crazyflie 2.1 nano-UAVs, ROS 2, Crazyswarm2, and the OptiTrack motion capture system.

The repository also includes introductory Crazyflie flight examples, hardware and software configuration instructions, experimental procedures, collected data, and analysis tools to support reproducibility and future research.


---

## Research Objectives

The main objective of this research is to implement and validate an entropy-based distributed behavior model using physical small unmanned aircraft systems.

The specific objectives are:

- Implement an entropy-based decision-making algorithm for multi-agent UAV systems.
- Evaluate the influence of entropy thresholds and inter-agent distance parameters on swarm behavior.
- Implement the algorithm in a physical multi-UAV system using ROS 2 and Crazyswarm2.
- Evaluate individual and collective behavior during mission execution.
- Compare simulation and real-world experimental results.
- Provide a documented and reproducible framework for future research.

---

## Repository Organization

The repository is organized into three main sections, covering introductory flight exercises, simulation, and real-world experimental validation.

| Section | Description |
| --- | --- |
| [First Flight](first_flight/) | Introductory Crazyflie flight examples using Python, the Flow deck, and OptiTrack in a Windows environment. |
| [Simulation](simulation/) | Implementation and evaluation of the entropy-based distributed behavior model in a simulated environment. |
| [Real-World Experiments](real_world/) | ROS 2 implementation, physical experiments, collected data, and experimental results. |

### 1. First Flight

The [First Flight](first_flight/) section provides a series of introductory examples designed to familiarize users with the Crazyflie platform before implementing more advanced autonomous and multi-agent systems.

These examples are implemented in Python using the Bitcraze Crazyflie Python library and executed in a Windows environment without ROS 2.

The examples introduce two different positioning approaches:

- Onboard positioning using the Flow deck.
- External positioning using the OptiTrack motion capture system.

#### Flight Examples

| Example | Description | Positioning System |
| --- | --- | --- |
| 1 | Hover | Flow deck |
| 2 | Waypoint Navigation (x, y, z) | Flow deck |
| 3 | Two-Drone Square Mission | Flow deck |
| 4 | Hover | OptiTrack |
| 5 | Waypoint Navigation (x, y, z) | OptiTrack |
| 6 | Autonomous Square Mission | OptiTrack |

The examples progressively introduce basic flight control, position estimation, waypoint navigation, and coordinated multi-UAV flight.

Additional information regarding hardware requirements, software installation, and execution instructions is available in the First Flight section.

### 2. Simulation

The [Simulation](simulation/) section contains the simulation implementation of the entropy-based distributed behavior model.

The simulated environment is used to evaluate the algorithm before its implementation on physical UAVs and to investigate the influence of different parameter configurations on individual and collective behavior.

The simulation studies consider:

- Individual agent trajectories.
- Individual entropy evolution.
- Inter-agent distances.
- Behavior transitions.
- Mission execution.
- Influence of parameter selection on swarm behavior.

This section contains the simulation source code and associated results.

### 3. Real-World Experiments

The [Real-World Experiments](real_world/) section focuses on the implementation and experimental validation of the entropy-based distributed behavior model using physical UAVs.

The experimental platform consists of three Crazyflie 2.1 nano-UAVs operating within an indoor motion capture environment.

The system integrates:

- Ubuntu and ROS 2 Humble.
- Crazyswarm2.
- Crazyflie 2.1 nano-UAVs.
- Crazyradio communication interface.
- OptiTrack motion capture system.
- Python-based entropy swarm controller.

A total of 27 experimental runs were conducted to investigate the influence of three main parameters:

- Minimum inter-agent distance (Dmin).
- Maximum inter-agent distance (Dmax).
- Entropy threshold.

The experimental evaluation includes trajectory analysis, entropy evolution, average inter-agent distance, minimum separation, traveled distance, and mission behavior.

This section is organized to provide access to:

- Hardware and software configuration.
- ROS 2 source code.
- Experimental methodology.
- Experimental configurations.
- Raw experimental data.
- Analysis scripts.
- Figures and performance metrics.

---

## Entropy-Based Distributed Behavior Model

The implemented algorithm uses Tsallis entropy to evaluate the spatial relationship between individual agents and their neighboring agents.

At each control iteration, the behavior of an agent is determined according to its current spatial configuration, calculated entropy, and mission objectives.

The model considers three main behaviors:

### Repelling

When the distance between agents becomes smaller than the defined minimum distance, a repelling behavior is activated to increase their separation.

### Grouping

The grouping behavior encourages agents to maintain cohesion by moving toward neighboring agents or their local center of mass.

### Mission

The mission behavior directs individual agents toward their assigned mission objectives or waypoints.

The interaction between these behaviors allows the swarm to adapt its spatial configuration while progressing toward its mission objectives.

---

## Main Algorithm Parameters

The behavior of the swarm is influenced by several configurable parameters.

| Parameter | Symbol | Description |
| --- | --- | --- |
| Minimum distance | Dmin | Defines the minimum desired separation between agents. |
| Maximum distance | Dmax | Defines the upper distance parameter used in the entropy calculation. |
| Entropy threshold | S_threshold | Determines the transition between grouping and mission behaviors. |
| Tsallis parameter | q | Defines the entropy formulation. |
| Maximum velocity | Vmax | Limits the commanded velocity of each agent. |
| Flight altitude | z | Defines the nominal operating altitude of the UAVs. |

Different combinations of these parameters are evaluated to investigate their influence on the performance and behavior of the swarm.

Specific parameter values and experimental configurations are documented within the corresponding Simulation and Real-World Experiments sections.

---

## System Architecture

The physical implementation integrates the OptiTrack motion capture system, ROS 2, Crazyswarm2, and the entropy-based swarm controller.

```mermaid
flowchart TD
    A[OptiTrack Motion Capture System]
    B[ROS 2 Position Data]
    C[Entropy Swarm Controller]
    D[Distance and Entropy Calculation]
    E[Behavior Selection]
    F[Repelling]
    G[Grouping]
    H[Mission]
    I[Crazyswarm2]
    J[Crazyflie UAVs]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    E --> G
    E --> H
    F --> I
    G --> I
    H --> I
    I --> J
    J -. Position Feedback .-> A
```

The OptiTrack system provides position measurements for each Crazyflie. These measurements are made available within the ROS 2 environment and used by the entropy swarm controller to calculate inter-agent distances and individual entropy values.

Based on these calculations, the controller determines the corresponding behavior and generates motion commands for each agent.

Crazyswarm2 provides the communication interface between the ROS 2 environment and the Crazyflie UAVs.

---

## Experimental Evaluation

The performance of the entropy-based distributed behavior model is evaluated through simulation and real-world experiments.

The following metrics are considered:

| Metric | Description |
| --- | --- |
| Agent trajectory | Spatial path followed by each UAV during mission execution. |
| Individual entropy | Evolution of the entropy associated with each agent over time. |
| Average inter-agent distance | Average spatial separation between agents. |
| Minimum inter-agent distance | Minimum recorded separation between agents during an experiment. |
| Total traveled distance | Total distance traveled by each agent during mission execution. |
| Mission completion | Evaluation of the ability of the agents to reach their assigned mission objectives. |
| Behavior transitions | Evolution of repelling, grouping, and mission behaviors during an experiment. |

The collected data and analysis tools support the evaluation and comparison of the algorithm's performance in simulated and physical environments.

---

## Hardware Requirements

Depending on the selected section, the following hardware may be required:

- Crazyflie 2.1 nano-UAVs.
- Crazyradio PA or Crazyradio 2.0.
- Flow deck.
- OptiTrack motion capture system.
- Reflective markers and rigid body configurations.
- Computer running Windows.
- Computer running Ubuntu.

The Flow deck is used in the introductory onboard positioning examples. The OptiTrack motion capture system provides external position measurements for the corresponding flight examples and real-world experiments.

Detailed hardware requirements are provided in each section.

---

## Software Requirements

The software requirements depend on the selected implementation.

| Software | First Flight | Simulation | Real-World Experiments |
| --- | --- | --- | --- |
| Windows | Yes | See section | No |
| Ubuntu 22.04 | No | See section | Yes |
| Python 3 | Yes | See section | Yes |
| Crazyflie Python Library (cflib) | Yes | No | Used by the Crazyflie software stack |
| Crazyflie Client (cfclient) | Recommended | No | Recommended for hardware configuration |
| OptiTrack Motive | Examples 4–6 | No | Yes |
| NatNet Python Client | Examples 4–6 | No | No direct dependency in the entropy controller |
| ROS 2 Humble | No | See section | Yes |
| Crazyswarm2 | No | See section | Yes |

Installation and execution instructions are provided in the README file of each corresponding section.

---

## Getting Started

Clone the repository using:

```bash
git clone https://github.com/sevilresearch/sUASentropySwarm.git
```

Navigate to the repository:

```bash
cd sUASentropySwarm
```

Select the section according to your objective:

- If you are new to Crazyflies, start with [First Flight](first_flight/).
- If you are interested in the entropy-based algorithm and its simulated behavior, navigate to [Simulation](simulation/).
- If you want to reproduce the physical experiments, navigate to [Real-World Experiments](real_world/).

It is recommended to complete the introductory flight examples and verify the hardware configuration before conducting multi-UAV experiments.

---


## Research Status

This repository documents the development and results of a Master's thesis conducted at the Intelligent Systems and Robotics Laboratory at the University of West Florida.

- [x] Crazyflie hardware familiarization.
- [x] Flight validation using the Flow deck.
- [x] Flight validation using OptiTrack.
- [x] ROS 2 and Crazyswarm2 integration.
- [x] Single-UAV flight validation.
- [x] Multi-UAV flight validation.
- [x] Entropy-based swarm algorithm implementation.
- [x] Simulation experiments.
- [x] Real-world experimental data collection.
- [ ] Final comparative analysis of simulation and real-world results.
- [ ] Final thesis documentation and defense.


Expected thesis completion: Spring 2027.

---

## Related Work

This research builds upon the entropy-based distributed behavior modeling approach presented in:

Fina, L., Smith, D. S., Carnahan, J., and Sevil, H. E. (2022). "Entropy-Based Distributed Behavior Modeling for Multi-Agent UAVs." *Drones*, 6(7), 164.

https://doi.org/10.3390/drones6070164

Related research repositories:

- [EntropySwarm](https://github.com/sevilresearch/EntropySwarm)
- [vSLAMaero](https://github.com/sevilresearch/vSLAMaero)

---


## Thesis Information and Citation

**Thesis Title:** Validation of Entropy-Based Distributed Behavior Model Using Small UAV

**Author:** Juan José Molina Galeano

**Advisor:** Dr. Hakki Erhan Sevil

**Degree:** Master of Engineering in Intelligent Systems and Robotics

**Institution:** University of West Florida (UWF)

**Laboratory:** Intelligent Systems and Robotics Laboratory

**Status:** In progress

This repository serves as the official research repository for the Master's thesis, providing access to its implementation, experimental methodology, collected data, and results.

The formal thesis citation will be provided upon completion and publication.

---

## Resources and Documentation

The following resources provide additional information regarding the hardware and software platforms used in this project:

- [Bitcraze Documentation](https://www.bitcraze.io/documentation/)
- [Getting Started with Crazyflie 2.x](https://www.bitcraze.io/documentation/tutorials/getting-started-with-crazyflie-2-x/)
- [Crazyflie Python Library](https://github.com/bitcraze/crazyflie-lib-python)
- [Crazyflie Client](https://github.com/bitcraze/crazyflie-clients-python)
- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Crazyswarm2 Documentation](https://imrclab.github.io/crazyswarm2/)
- [Crazyswarm2 GitHub Repository](https://github.com/IMRCLab/crazyswarm2)
- [OptiTrack Documentation](https://docs.optitrack.com/)

---


## Acknowledgments

This thesis is conducted at the Intelligent Systems and Robotics Laboratory at the University of West Florida under the supervision of Dr. Hakki Erhan Sevil.

The author gratefully acknowledges the guidance and support provided by the thesis advisor, the University of West Florida, and the members of the Intelligent Systems and Robotics Laboratory.


---

## License

This repository is distributed under the MIT License.

See the [LICENSE](LICENSE) file for additional information.




