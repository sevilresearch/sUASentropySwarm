
# Validation of Entropy-Based Distributed Behavior Model Using Small UAV

## Overview

This repository contains the implementation, experimental methodology, simulation results, real-world experimental data, and analysis tools corresponding to the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

This research investigates the application of Tsallis entropy as a decision-making mechanism for multi-agent unmanned aircraft systems (UAS), allowing individual agents to adapt their behavior according to their spatial relationships with neighboring agents and their assigned mission objectives.

The research encompasses numerical simulation, implementation in the AirSim simulation environment, and real-world experimental validation using Crazyflie 2.1 nano-UAVs, ROS 2, Crazyswarm2, and the OptiTrack motion capture system.

The repository also provides introductory Crazyflie flight examples, system configuration instructions, experimental procedures, collected data, and analysis tools to support reproducibility and future research.

---

## Research Objectives

The main objective of this thesis is to implement and experimentally validate an entropy-based distributed behavior model using small unmanned aircraft systems.

The specific objectives are:

- Implement an entropy-based decision-making algorithm for multi-agent UAV systems.
- Evaluate the influence of inter-agent distance parameters and entropy thresholds on swarm behavior.
- Evaluate the algorithm through numerical simulation.
- Implement the algorithm in the AirSim simulation environment.
- Implement the algorithm using physical UAVs through ROS 2 and Crazyswarm2.
- Evaluate individual and collective swarm behavior under different experimental conditions.
- Compare simulation and real-world experimental results.
- Provide a documented framework to support reproducibility and future research.

---

## Theoretical Background

The entropy-based distributed behavior model uses Tsallis entropy to characterize the spatial relationship between individual agents and their neighboring agents.

Unlike a predefined formation control approach, the model allows individual agents to adapt their behavior according to their relative distances, calculated entropy, and assigned mission objectives.

The algorithm evaluates the spatial configuration of the swarm at each iteration and determines the corresponding behavior of each agent.

The mathematical formulation and implementation are based on the entropy-based distributed behavior modeling approach described in the Related Work section.

---

## Swarm Behaviors

The entropy-based distributed behavior model considers three main behaviors: repelling, grouping, and mission.

### Repelling

Repelling behavior increases the separation between agents when their relative distance becomes smaller than the defined minimum inter-agent distance.

This behavior contributes to maintaining spatial separation and reducing the risk of collisions between agents.

### Grouping

Grouping behavior promotes swarm cohesion by directing individual agents toward neighboring agents according to the conditions established by the entropy-based model.

### Mission

Mission behavior directs individual agents toward their assigned mission objectives or waypoints.

The interaction between these three behaviors allows the agents to adapt their spatial configuration while progressing toward their respective mission objectives.

---

## Main Algorithm Parameters

The behavior of the swarm is influenced by several parameters associated with the entropy calculation, spatial configuration, and motion of the agents.

| Parameter | Symbol | Description |
| --- | --- | --- |
| Minimum inter-agent distance | Dmin | Defines the distance below which repelling behavior is activated. |
| Maximum inter-agent distance | Dmax | Defines the upper distance parameter used in the entropy calculation. |
| Entropy threshold | S_threshold | Defines the threshold used in the selection between grouping and mission behaviors. |
| Tsallis entropy parameter | q | Defines the entropic index used in the Tsallis entropy formulation. |
| Maximum velocity | Vmax | Defines the maximum commanded velocity of an agent. |
| Flight altitude | z | Defines the nominal operating altitude of the UAVs, where applicable. |

Different combinations of these parameters are evaluated to investigate their influence on individual and collective swarm behavior.

The specific parameter values, initial conditions, and experimental configurations are documented within each corresponding implementation.

---

## Research Framework

The research evaluates the entropy-based distributed behavior model through three different implementation environments.

```mermaid
flowchart TD
    A["Entropy-Based Distributed Behavior Model"]

    B["Numerical Simulation"]
    C["AirSim Simulation"]
    D["Real-World Experiments"]

    E["Numerical Results"]
    F["Virtual UAV Results"]
    G["Physical UAV Results"]

    H["Performance Evaluation and Comparative Analysis"]

    A --> B
    A --> C
    A --> D

    B --> E
    C --> F
    D --> G

    E --> H
    F --> H
    G --> H
```

Each implementation uses the same underlying entropy-based behavior model while operating within a different environment.

- **Numerical Simulation:** Evaluates the mathematical behavior of the algorithm under controlled simulation conditions.
- **AirSim Simulation:** Evaluates the implementation of the algorithm using simulated UAVs within a virtual environment.
- **Real-World Experiments:** Evaluates the implementation of the algorithm using physical UAVs under laboratory operating conditions.

The individual system architectures, software requirements, implementation details, and execution instructions are documented within their respective sections.

---

## Repository Organization

The repository is organized into three main sections.

| Section | Description |
| --- | --- |
| [First Flight](first_flight/) | Introductory Crazyflie flight examples and hardware familiarization. |
| [Simulation](simulation/) | Numerical simulation and AirSim implementation of the entropy-based distributed behavior model. |
| [Real-World Experiments](real_world/) | Physical implementation, experimental methodology, collected data, and performance evaluation. |

### Repository Structure

```text
sUASentropySwarm/
│
├── first_flight/
│   ├── flow_deck/
│   ├── optitrack/
│   └── README.md
│
├── simulation/
│   ├── numerical_simulation/
│   ├── airsim/
│   └── README.md
│
├── real_world/
│   ├── setup/
│   ├── src/
│   ├── experiments/
│   ├── results/
│   ├── analysis/
│   └── README.md
│
├── README.md
└── LICENSE
```

### 1. First Flight

The [First Flight](first_flight/) section provides introductory examples designed to familiarize users with the Crazyflie platform before conducting more advanced autonomous and multi-UAV experiments.

These examples are implemented in Python using the Bitcraze Crazyflie Python library and executed in a Windows environment without ROS 2.

The examples introduce basic flight control, onboard position estimation, external position tracking, waypoint navigation, and coordinated flight using the Flow deck and the OptiTrack motion capture system.

Hardware requirements, software installation, example descriptions, and execution instructions are available in the First Flight section.

### 2. Simulation

The [Simulation](simulation/) section contains the simulation implementations of the entropy-based distributed behavior model.

This section is divided into two environments:

#### Numerical Simulation

The [Numerical Simulation](simulation/numerical_simulation/) evaluates the mathematical behavior of the algorithm using a numerical representation of the agents, their spatial relationships, and their corresponding behaviors.

This implementation provides a reference for investigating the influence of algorithm parameters on individual and collective swarm behavior.

#### AirSim Simulation

The [AirSim Simulation](simulation/airsim/) evaluates the implementation of the entropy-based distributed behavior model using simulated UAVs operating within a virtual environment.

The corresponding system architecture, source code, configuration instructions, and available results are documented within each simulation section.

### 3. Real-World Experiments

The [Real-World Experiments](real_world/) section presents the physical implementation and experimental validation of the entropy-based distributed behavior model using three Crazyflie 2.1 nano-UAVs.

The experimental platform integrates ROS 2 Humble, Crazyswarm2, and the OptiTrack motion capture system.

The experimental evaluation includes 27 real-world experimental runs conducted using different combinations of minimum inter-agent distance, maximum inter-agent distance, and entropy threshold.

This section contains the system architecture, hardware and software configuration instructions, ROS 2 source code, experimental methodology, recorded data, results, and analysis scripts.

---

## Performance Evaluation

The performance of the entropy-based distributed behavior model is evaluated using individual and collective metrics obtained from simulation and real-world experiments.

The principal evaluation metrics include:

| Metric | Description |
| --- | --- |
| Individual agent trajectory | Spatial path followed by each agent during mission execution. |
| Individual entropy | Evolution of the calculated entropy of each agent over time. |
| Average inter-agent distance | Average spatial separation between agents during mission execution. |
| Minimum inter-agent distance | Minimum recorded separation between agents. |
| Total traveled distance | Total distance traveled by each agent during an experiment. |
| Mission completion | Evaluation of the agents' ability to reach their assigned mission objectives. |
| Behavior transitions | Transitions between repelling, grouping, and mission behaviors. |

These metrics are used to investigate the influence of the algorithm parameters and evaluate the performance of the model under different operating conditions.

Detailed results, figures, experimental configurations, and analysis procedures are available within the corresponding implementation sections.

---

## Getting Started

Clone the repository using the following command:

```bash
git clone https://github.com/sevilresearch/sUASentropySwarm.git
```

Navigate to the repository:

```bash
cd sUASentropySwarm
```

Select the corresponding section according to your objective:

- [First Flight](first_flight/): Learn how to operate the Crazyflie platform and perform basic flight exercises.
- [Numerical Simulation](simulation/numerical_simulation/): Evaluate the mathematical implementation of the entropy-based algorithm.
- [AirSim Simulation](simulation/airsim/): Explore the implementation of the algorithm in a virtual UAV environment.
- [Real-World Experiments](real_world/): Configure the physical experimental platform, execute the ROS 2 implementation, or analyze experimental results.

Users unfamiliar with the Crazyflie platform are encouraged to complete the introductory flight examples before conducting physical multi-UAV experiments.

---

## Related Work

This research builds upon previous work on entropy-based distributed behavior modeling for multi-agent UAV systems.

The following research repository provides additional information regarding the theoretical foundation and previous implementation of the entropy-based swarm model:

- [EntropySwarm](https://github.com/sevilresearch/EntropySwarm)

Additional references and publications associated with the theoretical development of the model are provided in the thesis.

---

## Resources and Documentation

The following resources provide additional information regarding the principal hardware and software platforms used in this research:

| Resource | Documentation |
| --- | --- |
| Crazyflie platform | [Bitcraze Documentation](https://www.bitcraze.io/documentation/) |
| Crazyflie introductory tutorial | [Getting Started with Crazyflie 2.x](https://www.bitcraze.io/documentation/tutorials/getting-started-with-crazyflie-2-x/) |
| Crazyflie Python library | [Crazyflie Python Library](https://github.com/bitcraze/crazyflie-lib-python) |
| Crazyflie Client | [Crazyflie Client](https://github.com/bitcraze/crazyflie-clients-python) |
| AirSim | [AirSim Documentation](https://microsoft.github.io/AirSim/) |
| ROS 2 Humble | [ROS 2 Documentation](https://docs.ros.org/en/humble/) |
| Crazyswarm2 | [Crazyswarm2 Documentation](https://imrclab.github.io/crazyswarm2/) |
| OptiTrack | [OptiTrack Documentation](https://docs.optitrack.com/) |

---

## Thesis Information and Citation

**Thesis Title:** Validation of Entropy-Based Distributed Behavior Model Using Small UAV

**Author:** Juan José Molina Galeano

**Advisor:** Dr. Hakki Erhan Sevil

**Degree:** Master of Engineering in Intelligent Systems and Robotics

**Institution:** University of West Florida (UWF)

**Laboratory:** Intelligent Systems and Robotics Laboratory

**Research Status:** In progress

This repository serves as the research repository for the Master's thesis, providing access to its implementation, experimental methodology, collected data, and results.

The formal thesis citation will be provided upon completion and publication.

---

## Acknowledgments

This thesis is conducted at the Intelligent Systems and Robotics Laboratory at the University of West Florida under the supervision of Dr. Hakki Erhan Sevil.

The author gratefully acknowledges the guidance and support provided by the thesis advisor, the University of West Florida, and the members of the Intelligent Systems and Robotics Laboratory.

---

## License

This repository is distributed under the MIT License.

See the [LICENSE](LICENSE) file for additional information.
