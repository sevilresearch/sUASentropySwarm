
# Real-World Experiments

## Introduction

This section presents the real-world implementation and experimental validation of the entropy-based distributed behavior model developed for the Master's thesis titled **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

The experimental implementation uses three Crazyflie 2.1 nano-UAVs operating within an indoor motion capture environment. The system integrates ROS 2 Humble, Crazyswarm2, and OptiTrack to obtain real-time position measurements and execute the entropy-based swarm algorithm.

The primary objective of these experiments is to evaluate the behavior and performance of the algorithm under physical operating conditions and compare the experimental results with those obtained in simulation.

The experiments investigate how different combinations of inter-agent distance parameters and entropy thresholds influence individual agent behavior, swarm cohesion, spatial separation, and mission execution.

---

## Contents

| Section | Description |
| --- | --- |
| [System Setup](setup/) | Hardware requirements, software installation, and system configuration. |
| [Source Code](src/) | ROS 2 implementation of the entropy-based distributed behavior algorithm. |
| [Experimental Methodology](experiments/) | Experimental procedures, initial conditions, and parameter configurations. |
| [Experimental Results](results/) | Raw experimental data, figures, and performance metrics. |
| [Data Analysis](analysis/) | Python scripts used to process experimental data and generate figures. |

---

## Experimental Platform

The experimental platform consists of three Crazyflie 2.1 nano-UAVs operating in an indoor laboratory environment at the University of West Florida.

The system uses the OptiTrack motion capture system to obtain position measurements for each UAV. These measurements are available within the ROS 2 environment and are used by the entropy swarm controller to evaluate the spatial relationships between agents.

Crazyswarm2 provides the communication interface between ROS 2 and the Crazyflie UAVs, allowing the controller to execute the motion commands associated with each agent's selected behavior.

### Hardware

- Three Crazyflie 2.1 nano-UAVs.
- Crazyradio communication interface.
- OptiTrack motion capture system.
- Reflective markers for rigid body tracking.
- Computer for ROS 2 execution.
- Computer running OptiTrack Motive.

### Software

- Ubuntu 22.04 LTS.
- ROS 2 Humble.
- Crazyswarm2.
- OptiTrack Motive.
- Crazyflie firmware.
- Python 3.

Detailed installation and configuration instructions are available in the [System Setup](setup/) section.

---

## System Architecture

The experimental implementation integrates position tracking, entropy calculation, behavior selection, and flight control.

```mermaid
flowchart TD
    A[OptiTrack Motion Capture System]
    B[ROS 2 Position Measurements]
    C[Entropy Swarm Controller]
    D[Inter-Agent Distance Calculation]
    E[Tsallis Entropy Calculation]
    F[Behavior Selection]
    G[Repelling]
    H[Grouping]
    I[Mission]
    J[Crazyswarm2]
    K[Crazyflie UAVs]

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
    K -. Position Feedback .-> A
```

The entropy swarm controller processes the position measurements of the agents, calculates inter-agent distances and individual entropy values, and determines the corresponding behavior.

The resulting motion commands are transmitted to the Crazyflie UAVs through Crazyswarm2.

---

## Swarm Behaviors

The implemented algorithm considers three main behaviors.

### Repelling

Repelling increases the separation between agents when their relative distance becomes smaller than the defined minimum distance.

### Grouping

Grouping encourages cohesion by directing agents toward neighboring agents according to the entropy-based behavior model.

### Mission

Mission behavior directs each agent toward its assigned mission objective.

During an experiment, individual agents transition between these behaviors according to their spatial configuration and the conditions defined by the algorithm.

---

## Experimental Methodology

A total of 27 real-world experimental runs were conducted using different combinations of minimum inter-agent distance, maximum inter-agent distance, and entropy threshold.

The experiments were designed to investigate the influence of these parameters on the behavior and performance of the swarm under physical operating conditions.

### Experimental Parameters

| Parameter | Symbol | Values |
| --- | --- | --- |
| Minimum inter-agent distance | Dmin | 0.30, 0.35, 0.40 m |
| Maximum inter-agent distance | Dmax | 1.00, 1.10, 1.20 m |
| Entropy threshold | S_threshold | Variable |
| Tsallis entropy parameter | q | 0.50 |
| Maximum velocity | Vmax | 0.30 m/s |
| Nominal flight altitude | z | 0.50 m |

The complete parameter combinations, initial conditions, and experimental procedures are documented in the [Experimental Methodology](experiments/) section.

---

## Experimental Results

The experimental results are organized according to the following categories:

| Results | Description |
| --- | --- |
| [Raw Data](results/raw_data/) | Position, entropy, and other recorded experimental data. |
| [Trajectories](results/trajectories/) | XY trajectories of the individual UAVs. |
| [Entropy](results/entropy/) | Evolution of individual entropy over time. |
| [Average Distance](results/average_distance/) | Evolution of the average inter-agent distance over time. |
| [Trajectory Frames](results/trajectory_frames/) | Sequential visualization of agent positions and behavior transitions. |
| [Performance Metrics](results/performance_metrics/) | Quantitative evaluation of experimental performance. |

The results are used to evaluate individual and collective swarm behavior and investigate the influence of the selected experimental parameters.

---

## Performance Evaluation

The experimental evaluation considers the following metrics:

- Individual agent trajectories.
- Individual entropy evolution.
- Average inter-agent distance.
- Minimum inter-agent separation.
- Total distance traveled by each agent.
- Mission completion.
- Transitions between repelling, grouping, and mission behaviors.

The Python scripts used to process the experimental data and generate the corresponding figures are available in the [Data Analysis](analysis/) section.

---

## Reproducing the Experiments

The recommended procedure for reproducing the experiments is:

1. Review the hardware and software requirements.
2. Configure the OptiTrack motion capture system.
3. Install and configure ROS 2 and Crazyswarm2.
4. Verify communication and position tracking for each Crazyflie.
5. Perform individual UAV flight validation.
6. Verify coordinated multi-UAV flight.
7. Install and configure the entropy_swarm ROS 2 package.
8. Select the corresponding experimental parameters and initial conditions.
9. Execute the experiment following the documented procedure.
10. Process and analyze the collected experimental data.

Users unfamiliar with the Crazyflie platform are encouraged to review the [First Flight](../first_flight/) section before proceeding with the real-world experiments.

---

## Safety Considerations

Physical UAV experiments must be conducted in a controlled environment with sufficient operating space and appropriate supervision.

Before executing the entropy swarm controller, verify the following:

- Crazyflie hardware and battery condition.
- Radio communication stability.
- Motion capture tracking quality.
- Position estimation stability.
- Correct UAV identification and initial positions.
- Flight altitude and velocity settings.
- Availability of an emergency stop procedure.

Individual flight validation should be completed before conducting multi-UAV experiments.

---

## Thesis Information

**Thesis Title:** Validation of Entropy-Based Distributed Behavior Model Using Small UAV

**Author:** Juan José Molina Galeano

**Advisor:** Dr. Hakki Erhan Sevil

**Institution:** University of West Florida

**Laboratory:** Intelligent Systems and Robotics Laboratory

---

[Return to the main repository](../README.md)

