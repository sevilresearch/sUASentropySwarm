
# AirSim Simulation

## Introduction

The AirSim implementation was developed during the preliminary stages of the research associated with the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

AirSim provided an initial environment for implementing and testing the entropy-based distributed behavior model using simulated unmanned aircraft systems operating within a virtual environment.

This implementation was used to explore the interaction between individual agent motion, inter-agent distances, entropy calculations, and behavior selection before transitioning to the ROS 2-based implementation and physical UAV experiments.

The AirSim implementation is included in this repository as complementary material for technical reference and future development. It is not part of the formal experimental methodology, results, or comparative analysis presented in the thesis.

For the theoretical background and research objectives, refer to the [main repository](../../README.md).

---

## Objectives

The main objectives of this preliminary implementation were:

- Become familiar with the control of simulated UAVs.
- Implement the entropy-based distributed behavior model within a virtual environment.
- Evaluate communication between the algorithm and the simulated UAVs.
- Observe individual and collective agent behavior.
- Explore the implementation of repelling, grouping, and mission behaviors.
- Establish an initial development platform before transitioning to ROS 2 and physical UAVs.

---

## Simulation Environment

AirSim is an open-source simulation platform for autonomous vehicles, developed by Microsoft.

The platform provides a virtual environment for operating simulated UAVs and obtaining vehicle state information through its application programming interface (API).

The entropy-based swarm controller uses the simulated vehicle positions to evaluate the spatial relationships between agents, calculate entropy values, determine their corresponding behaviors, and generate motion commands.

Unlike the real-world implementation, vehicle state information is obtained from the simulation environment rather than an external motion capture system.

---

## System Architecture

The following diagram illustrates the conceptual architecture of the AirSim implementation.

```mermaid
flowchart TD
    A["AirSim Virtual Environment"]
    B["AirSim API"]
    C["Vehicle Position and State"]
    D["Inter-Agent Distance Calculation"]
    E["Tsallis Entropy Calculation"]
    F["Behavior Selection"]

    G["Repelling"]
    H["Grouping"]
    I["Mission"]

    J["Motion Commands"]
    K["AirSim Vehicle Control"]
    L["Simulated UAV Motion"]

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
    L --> A
```

The general operating sequence consists of:

1. Obtain the position of each simulated UAV.
2. Calculate the relative distances between agents.
3. Calculate the corresponding entropy values.
4. Determine the behavior of each agent.
5. Generate motion commands according to the selected behavior.
6. Execute the motion commands within the simulation environment.
7. Obtain updated vehicle states and repeat the process.

---

## Hardware Requirements

- Computer capable of running the AirSim simulation environment.
- Graphics hardware appropriate for the selected virtual environment.

Physical UAVs, Crazyradio, Flow decks, and the OptiTrack motion capture system are not required for this implementation.

---

## Software Requirements

The principal software components associated with the AirSim implementation are:

- Microsoft AirSim.
- Compatible simulation environment.
- Python 3.
- AirSim Python API.

Additional Python dependencies depend on the source code used for the corresponding simulation.

For installation and environment configuration, refer to the official AirSim documentation:

- [AirSim Documentation](https://microsoft.github.io/AirSim/)
- [AirSim GitHub Repository](https://github.com/microsoft/AirSim)
- [AirSim Python APIs](https://microsoft.github.io/AirSim/apis/)

---

## Algorithm Parameters

The implementation follows the general entropy-based distributed behavior model described in the main repository.

The principal parameters associated with the model include:

| Parameter | Symbol |
| --- | --- |
| Minimum inter-agent distance | Dmin |
| Maximum inter-agent distance | Dmax |
| Entropy threshold | S_threshold |
| Tsallis entropy parameter | q |
| Maximum velocity | Vmax |

The parameter values and vehicle configurations used during preliminary testing are defined in the corresponding source code.

---

## General Execution Procedure

The general procedure for executing the AirSim implementation is:

1. Install and configure the AirSim simulation environment.
2. Configure the simulated UAVs.
3. Start the virtual environment.
4. Install the Python dependencies required by the source code.
5. Verify communication between the Python API and AirSim.
6. Configure the algorithm parameters and mission objectives.
7. Execute the simulation script.
8. Observe the resulting UAV trajectories and swarm behavior.

The specific configuration files, dependencies, and execution commands depend on the corresponding implementation.

---

## Transition to ROS 2

The AirSim implementation represents an initial stage in the development of the entropy-based swarm algorithm.

Following this preliminary implementation, development transitioned to ROS 2 and Crazyswarm2 to support the implementation and experimental validation of the algorithm using Crazyflie 2.1 nano-UAVs.

The formal simulation and real-world experimental results presented in the thesis are documented separately in the corresponding sections of this repository.

---

## Research Scope

The AirSim implementation is provided exclusively as complementary material.

Results obtained using AirSim are not included in the formal comparative analysis between Algorithm Simulation and Real-World Experiments presented in the thesis.

---

[Return to Simulation](../README.md)

[Return to the main repository](../../README.md)

