
# Validation of Entropy-Based Distributed Behavior Model Using Small UAV

## Overview

This repository contains the source code, experimental methodology, simulation results, real-world experimental data, and analysis tools corresponding to the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

This research investigates the application of Tsallis entropy as a decision-making mechanism for multi-agent unmanned aircraft systems (UAS), allowing individual agents to adapt their behavior according to their spatial relationships with neighboring agents and their assigned mission objectives.

The research encompasses algorithm simulation, implementation in the AirSim simulation environment, and real-world experimental validation using Crazyflie 2.1 nano-UAVs, ROS 2, Crazyswarm2, and the OptiTrack motion capture system.

The repository also includes introductory Crazyflie flight examples, system configuration instructions, experimental procedures, collected data, and analysis tools to support reproducibility and future research.

---

## Research Objectives

The main objective of this thesis is to implement and experimentally validate an entropy-based distributed behavior model using small unmanned aircraft systems.

The specific objectives are:

- Implement an entropy-based decision-making algorithm for multi-agent UAV systems.
- Investigate the influence of inter-agent distance parameters and entropy thresholds on swarm behavior.
- Evaluate individual and collective agent behavior through algorithm simulation.
- Implement and evaluate the algorithm in the AirSim simulation environment.
- Implement the algorithm using physical UAVs through ROS 2 and Crazyswarm2.
- Evaluate swarm behavior and mission performance under different experimental conditions.
- Compare simulation and real-world experimental results.
- Provide a documented framework to support reproducibility and future research.

---

## Theoretical Background

The entropy-based distributed behavior model uses Tsallis entropy to characterize the spatial relationships between individual agents and their neighboring agents.

Rather than maintaining a predefined formation, the model allows individual agents to adapt their behavior according to their relative distances, calculated entropy, and assigned mission objectives.

At each iteration, the algorithm evaluates the spatial configuration of the swarm and determines the corresponding behavior of each agent.

The mathematical formulation and implementation are based on previous research on entropy-based distributed behavior modeling for multi-agent UAV systems.

---

## Swarm Behaviors

The implemented model considers three main behaviors: repelling, grouping, and mission.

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

Specific parameter values, initial conditions, and experimental configurations are documented within their corresponding implementation sections.

---

## Research Framework

The research evaluates the entropy-based distributed behavior model through three different implementation environments.

```mermaid
flowchart TD
    A["Entropy-Based Distributed Behavior Model"]

    B["Algorithm Simulation"]
    C["AirSim Simulation"]
    D["Real-World Experiments"]

    E["Algorithm Simulation Results"]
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

Each implementation evaluates the same underlying entropy-based behavior model within a different operating environment.

| Implementation | Purpose |
| --- | --- |
| Algorithm Simulation | Evaluate individual and collective agent behavior and investigate the influence of the algorithm parameters. |
| AirSim Simulation | Evaluate the implementation of the algorithm using simulated UAVs operating within a virtual environment. |
| Real-World Experiments | Evaluate the implementation and performance of the algorithm using physical UAVs under laboratory operating conditions. |

The corresponding system architectures, source code, configuration instructions, and results are documented within their respective sections.

---

## Repository Organization

The repository includes introductory flight examples and the different implementations of the entropy-based distributed behavior model.

### 1. First Flight

The First Flight section provides introductory examples designed to familiarize users with the Crazyflie platform before conducting more advanced autonomous and multi-UAV experiments.

These examples are implemented in Python using the Bitcraze Crazyflie Python library and executed in a Windows environment without ROS 2.

The examples introduce basic flight control, onboard position estimation, external position tracking, waypoint navigation, and coordinated flight.

Two positioning approaches are considered:

- Onboard positioning using the Flow deck.
- External positioning using the OptiTrack motion capture system.

#### Available Examples

| Example | Description | Positioning System |
| --- | --- | --- |
| 1 | Hover | Flow deck |
| 2 | Waypoint Navigation (x, y, z) | Flow deck |
| 3 | Two-Drone Square Mission | Flow deck-based positioning |
| 4 | Hover | OptiTrack |
| 5 | Waypoint Navigation (x, y, z) | OptiTrack |
| 6 | Autonomous Square Mission | OptiTrack |

Hardware requirements, software installation, source code, example descriptions, and execution instructions are available in the First Flight section.

### 2. Algorithm Simulation

The Algorithm Simulation section presents the computational implementation of the entropy-based distributed behavior model.

The simulation evaluates the spatial relationships between agents, individual entropy values, behavior transitions, and mission execution under different parameter configurations.

The purpose of this implementation is to investigate the influence of the algorithm parameters on individual and collective swarm behavior without requiring physical UAVs.

The simulation results provide a reference for evaluating the performance of the algorithm in the AirSim environment and during real-world experiments.

The corresponding source code, system architecture, configuration parameters, and results are available in the Simulation section.

### 3. AirSim Simulation

The AirSim Simulation section presents the implementation of the entropy-based distributed behavior model using simulated UAVs operating within a virtual environment.

This implementation introduces a simulated vehicle environment in which UAV state information and motion commands are used to evaluate the applicability of the entropy-based behavior model.

The corresponding system architecture, software requirements, source code, configuration instructions, and available results are documented in the AirSim section.

### 4. Real-World Experiments

The Real-World Experiments section presents the physical implementation and experimental validation of the entropy-based distributed behavior model using three Crazyflie 2.1 nano-UAVs.

The experimental platform integrates ROS 2 Humble, Crazyswarm2, and the OptiTrack motion capture system.

A total of 27 real-world experimental runs were conducted using different combinations of minimum inter-agent distance, maximum inter-agent distance, and entropy threshold.

The objective of these experiments is to evaluate the behavior and performance of the algorithm under physical operating conditions and compare the obtained results with those from simulation.

This section includes:

- System architecture.
- Hardware and software configuration.
- ROS 2 source code.
- Experimental methodology and configurations.
- Raw experimental data.
- Experimental results.
- Data analysis and visualization scripts.

---

## Performance Evaluation

The performance of the entropy-based distributed behavior model is evaluated using individual and collective metrics obtained from simulation and real-world experiments.

| Metric | Description |
| --- | --- |
| Individual agent trajectory | Spatial path followed by each agent during mission execution. |
| Individual entropy | Evolution of the calculated entropy of each agent over time. |
| Average inter-agent distance | Average spatial separation between agents during mission execution. |
| Minimum inter-agent distance | Minimum recorded separation between agents during an experiment. |
| Total traveled distance | Total distance traveled by each agent during mission execution. |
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

- **First Flight:** Learn how to operate the Crazyflie platform and perform introductory flight exercises.
- **Algorithm Simulation:** Understand and evaluate the entropy-based behavior algorithm.
- **AirSim Simulation:** Explore the implementation of the algorithm within a virtual UAV environment.
- **Real-World Experiments:** Configure the physical experimental platform, execute the ROS 2 implementation, or analyze the experimental results.

Hardware requirements, software dependencies, installation procedures, and execution instructions are provided within each corresponding section.

Users unfamiliar with the Crazyflie platform are encouraged to complete the introductory flight examples before conducting physical multi-UAV experiments.

---

## Related Work

This research builds upon previous work on entropy-based distributed behavior modeling for multi-agent UAV systems.

The following research repository provides additional information regarding the theoretical foundation and previous implementation of the entropy-based swarm model:

- [EntropySwarm](https://github.com/sevilresearch/EntropySwarm)

Additional references and publications associated with the theoretical development of the model are provided in the thesis.

---

## Resources and Documentation

The following resources provide additional information regarding the principal hardware and software platforms used in this research.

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

| | |
| --- | --- |
| **Thesis Title** | Validation of Entropy-Based Distributed Behavior Model Using Small UAV |
| **Author** | Juan José Molina Galeano |
| **Advisor** | Dr. Hakki Erhan Sevil |
| **Degree** | Master of Engineering in Intelligent Systems and Robotics |
| **Institution** | University of West Florida (UWF) |
| **Laboratory** | Intelligent Systems and Robotics Laboratory |
| **Research Status** | In progress |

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
