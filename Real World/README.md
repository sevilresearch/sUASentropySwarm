

# Real-World Experiments

## Introduction

This section presents the physical implementation and experimental validation of the entropy-based distributed behavior model described in the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

The experimental implementation uses three Crazyflie 2.1 nano-UAVs operating within an indoor motion capture environment. The system integrates ROS 2 Humble, Crazyswarm2, and OptiTrack to obtain real-time position measurements and execute the entropy-based swarm algorithm.

The objective of these experiments is to evaluate the performance of the algorithm under physical operating conditions and compare the obtained results with the numerical simulation results.

For the theoretical background, research objectives, and description of the entropy-based behavior model, refer to the [main repository](../README.md).

---

## Contents

| Section | Description |
| --- | --- |
| [System Setup](setup/) | Hardware, software installation, and system configuration. |
| [Source Code](src/) | ROS 2 implementation of the entropy swarm controller. |
| [Experimental Methodology](experiments/) | Experimental procedures, initial conditions, and parameter configurations. |
| [Experimental Results](results/) | Recorded experimental data, figures, and performance metrics. |
| [Data Analysis](analysis/) | Python scripts for data processing and visualization. |

---

## Experimental Platform

The physical experiments were conducted at the Intelligent Systems and Robotics Laboratory at the University of West Florida.

The experimental platform consists of three Crazyflie 2.1 nano-UAVs equipped with reflective markers for position tracking using the OptiTrack motion capture system.

The main hardware and software components are:

| Component | Description |
| --- | --- |
| UAV platform | Crazyflie 2.1 |
| Number of UAVs | 3 |
| Position tracking | OptiTrack |
| Motion capture software | Motive |
| Communication interface | Crazyradio |
| Operating system | Ubuntu 22.04 LTS |
| Robotic framework | ROS 2 Humble |
| Multi-UAV framework | Crazyswarm2 |
| Programming language | Python |

Detailed hardware requirements, software installation, and configuration instructions are available in the [System Setup](setup/) section.

---

## System Architecture

The physical implementation integrates external position tracking, ROS 2 communication, entropy-based behavior selection, and onboard UAV flight control.

```mermaid
flowchart TD
    A[OptiTrack Motion Capture System]
    B[Motion Capture Interface / ROS 2]
    C[Entropy Swarm Controller]
    D[Inter-Agent Distance Calculation]
    E[Tsallis Entropy Calculation]
    F[Behavior Selection]
    G[Motion Commands]
    H[External Position Feedback]
    I[Crazyswarm2]
    J[Crazyradio]
    K1[Crazyflie 1]
    K2[Crazyflie 2]
    K3[Crazyflie 3]

    A --> B
    B --> C
    B --> H
    C --> D
    D --> E
    E --> F
    F --> G
    G --> I
    H --> I
    I --> J
    J --> K1
    J --> K2
    J --> K3
    K1 -. Position Tracking .-> A
    K2 -. Position Tracking .-> A
    K3 -. Position Tracking .-> A
```

The OptiTrack motion capture system provides position measurements for each UAV. These measurements are available within the ROS 2 environment and are used by the entropy swarm controller to calculate inter-agent distances, individual entropy values, and the corresponding behavior of each agent.

The selected behavior determines the motion commands transmitted to the UAVs through Crazyswarm2 and Crazyradio.

External position measurements also support the onboard state estimation of the Crazyflie UAVs.

---

## ROS 2 Implementation

The entropy-based distributed behavior model is implemented in the `entropy_swarm` ROS 2 package.

The implementation is responsible for:

- Receiving individual UAV position measurements.
- Calculating inter-agent distances.
- Calculating individual Tsallis entropy values.
- Selecting the corresponding behavior for each agent.
- Generating motion commands.
- Executing the assigned mission objectives.
- Recording experimental data.

The source code and execution instructions are available in the [Source Code](src/) section.

---

## Experimental Methodology

A total of 27 experimental runs were conducted using different combinations of minimum inter-agent distance, maximum inter-agent distance, and entropy threshold.

The experimental configurations were selected to investigate the influence of these parameters on individual and collective swarm behavior.

### Experimental Parameters

| Parameter | Values |
| --- | --- |
| Number of agents | 3 |
| Minimum inter-agent distance (Dmin) | 0.30, 0.35, 0.40 m |
| Maximum inter-agent distance (Dmax) | 1.00, 1.10, 1.20 m |
| Entropy threshold | Variable |
| Tsallis entropy parameter (q) | 0.50 |
| Maximum velocity | 0.30 m/s |
| Nominal flight altitude | 0.50 m |

The complete parameter combinations, initial conditions, workspace configuration, and experimental procedures are available in the [Experimental Methodology](experiments/) section.

---

## Experimental Results

The experimental results include recorded flight data, graphical representations of individual and collective behavior, and quantitative performance metrics.

| Results | Description |
| --- | --- |
| [Raw Data](results/raw_data/) | Recorded experimental data. |
| [Trajectories](results/trajectories/) | Individual UAV trajectories. |
| [Entropy](results/entropy/) | Individual entropy evolution over time. |
| [Average Distance](results/average_distance/) | Average inter-agent distance over time. |
| [Trajectory Frames](results/trajectory_frames/) | Sequential visualization of agent positions and behaviors. |
| [Performance Metrics](results/performance_metrics/) | Quantitative evaluation of experimental performance. |

The scripts used to process the experimental data and generate the corresponding figures are available in the [Data Analysis](analysis/) section.

---

## Reproducing the Experiments

The following sequence is recommended for reproducing the physical experiments:

1. Review the [System Setup](setup/) instructions.
2. Configure the hardware and software environment.
3. Verify communication, position tracking, and state estimation.
4. Complete individual and coordinated flight validation.
5. Install the [ROS 2 entropy swarm package](src/).
6. Select the corresponding [experimental configuration](experiments/).
7. Execute the experiment following the documented procedure.
8. Process the recorded data using the [analysis scripts](analysis/).

Users unfamiliar with the Crazyflie platform should review the [First Flight](../first_flight/) section before conducting physical swarm experiments.

---

## Safety Considerations

All physical experiments must be conducted in a controlled environment with sufficient operating space and appropriate supervision.

Before executing the entropy swarm controller, verify UAV hardware condition, battery levels, radio communication, motion capture tracking, position estimation, initial positions, and flight parameters.

An emergency stop procedure must be available throughout the experiment.

Individual UAV flight validation must be completed before conducting multi-UAV experiments.

---

[Return to the main repository](../README.md)
