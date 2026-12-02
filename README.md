
# Validation of Entropy-Based Distributed Behavior Model Using Small UAV

## Overview

This repository contains the source code, experimental methodology, simulation results, real-world experimental data, and analysis tools corresponding to the Master's thesis **"Validation of Entropy-Based Distributed Behavior Model Using Small UAV"** at the University of West Florida (UWF).

This research investigates the application of Tsallis entropy as a decision-making mechanism for multi-agent unmanned aircraft systems (UAS), allowing individual agents to adapt their behavior according to their spatial relationships with neighboring agents and their assigned mission objectives.

The thesis focuses on the evaluation and validation of the entropy-based distributed behavior model through algorithm simulation and real-world experiments using Crazyflie 2.1 nano-UAVs, ROS 2, Crazyswarm2, and the OptiTrack motion capture system.

The repository also includes complementary material developed during the preliminary stages of the research, including introductory Crazyflie flight examples and an initial implementation of the entropy-based algorithm in the AirSim simulation environment.

The source code, experimental data, and documentation are provided to support reproducibility, technical reference, and future research.

---

## Research Objectives

The main objective of this thesis is to implement and experimentally validate an entropy-based distributed behavior model using small unmanned aircraft systems.

The specific objectives are:

- Implement an entropy-based decision-making algorithm for multi-agent UAV systems.
- Investigate the influence of inter-agent distance parameters and entropy thresholds on swarm behavior.
- Evaluate individual and collective agent behavior through algorithm simulation.
- Implement the algorithm using physical UAVs through ROS 2 and Crazyswarm2.
- Evaluate swarm behavior and mission performance under different experimental conditions.
- Compare algorithm simulation and real-world experimental results.
- Provide a documented framework to support reproducibility and future research.

---

## Theoretical Background

The entropy-based distributed behavior model uses Tsallis entropy to characterize the spatial relationships between individual agents and their neighboring agents.

Rather than maintaining a predefined formation, the model allows individual agents to adapt their behavior according to their relative distances, calculated entropy, and assigned mission objectives.

At each control iteration, the algorithm evaluates the spatial configuration of the swarm, calculates the corresponding entropy values, and determines the behavior of each agent.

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

The thesis evaluates the entropy-based distributed behavior model through two complementary implementation environments: Algorithm Simulation and Real-World Experiments.

```mermaid
flowchart TD
    A["Entropy-Based Distributed Behavior Model"]

    B["Algorithm Simulation"]
    C["Real-World Experiments"]

    D["Simulation Results"]
    E["Real-World Results"]

    F["Performance Evaluation and Comparative Analysis"]

    A --> B
    A --> C

    B --> D
    C --> E

    D --> F
    E --> F
```

| Implementation | Purpose |
| --- | --- |
| Algorithm Simulation | Evaluate individual and collective agent behavior and investigate the influence of algorithm parameters under controlled simulation conditions. |
| Real-World Experiments | Implement and experimentally validate the algorithm using physical UAVs under laboratory operating conditions. |

The results obtained from both implementations are used to evaluate the performance of the entropy-based distributed behavior model and investigate the differences between simulated and physical swarm behavior.

The corresponding system architectures, source code, experimental configurations, and results are documented within their respective sections.

---

## Repository Organization

The repository contains the implementations and results corresponding to the thesis, as well as complementary material developed during the preliminary stages of the research.

| Section | Classification | Description |
| --- | --- | --- |
| Algorithm Simulation | Thesis Research | Computational implementation and evaluation of the entropy-based algorithm. |
| Real-World Experiments | Thesis Research | Physical implementation and experimental validation using ROS 2 and Crazyflie UAVs. |
| First Flight | Complementary Material | Introductory Crazyflie flight examples and hardware familiarization. |
| AirSim Simulation | Complementary Material | Preliminary algorithm implementation and testing in a virtual UAV environment. |

### 1. Algorithm Simulation

The Algorithm Simulation section presents the computational implementation of the entropy-based distributed behavior model.

The simulation evaluates the spatial relationships between agents, individual entropy values, behavior transitions, and mission execution under different parameter configurations.

The purpose of this implementation is to investigate the influence of the algorithm parameters on individual and collective swarm behavior without requiring physical UAVs.

The simulation results provide a reference for evaluating and comparing the performance of the algorithm during real-world experiments.

This section includes:

- System architecture.
- Simulation source code.
- Simulation configurations.
- Simulation data.
- Results and performance metrics.

### 2. Real-World Experiments

The Real-World Experiments section presents the physical implementation and experimental validation of the entropy-based distributed behavior model using three Crazyflie 2.1 nano-UAVs.

The experimental platform integrates:

- ROS 2 Humble.
- Crazyswarm2.
- Crazyflie 2.1 nano-UAVs.
- Crazyradio communication interface.
- OptiTrack motion capture system.

A total of 27 real-world experimental runs were conducted using different combinations of minimum inter-agent distance, maximum inter-agent distance, and entropy threshold.

The objective of these experiments is to evaluate the behavior and performance of the algorithm under physical operating conditions and compare the obtained results with those from algorithm simulation.

This section includes:

- System architecture.
- Hardware and software configuration.
- ROS 2 source code.
- Experimental methodology.
- Experimental configurations.
- Raw experimental data.
- Experimental results.
- Data analysis and visualization scripts.

---

## Complementary Material

The following implementations were developed during the preliminary stages of the research. They are included in this repository to document the development process, facilitate hardware familiarization, and support future research.

### First Flight

The First Flight section provides introductory examples designed to familiarize users with the Crazyflie platform before conducting more advanced autonomous and multi-UAV experiments.

These examples are implemented in Python using the Bitcraze Crazyflie Python library and executed in a Windows environment without ROS 2.

The examples introduce basic flight control, hovering, onboard position estimation, external position tracking, waypoint navigation, and coordinated flight.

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

The two-drone square mission assumes that a suitable position estimation source, such as the Flow deck, is available on each UAV.

Hardware requirements, software installation, source code, example descriptions, and execution instructions are available in the First Flight section.

### AirSim Simulation

The AirSim implementation was developed during the initial stages of the research to explore the application of the entropy-based distributed behavior model using simulated UAVs operating within a virtual environment.

AirSim provided an initial platform for algorithm implementation, development, and testing before transitioning to the ROS 2-based implementation and physical UAV experiments.

The source code and associated documentation are included in this repository as complementary material for technical reference and future development.

The AirSim implementation is not included in the formal experimental methodology, results, or comparative analysis presented in the thesis.

---

## Performance Evaluation

The performance of the entropy-based distributed behavior model is evaluated using individual and collective metrics obtained from algorithm simulation and real-world experiments.

| Metric | Description |
| --- | --- |
| Individual agent trajectory | Spatial path followed by each agent during mission execution. |
| Individual entropy | Evolution of the calculated entropy of each agent over time. |
| Average inter-agent distance | Average spatial separation between agents during mission execution. |
| Minimum inter-agent distance | Minimum recorded separation between agents. |
| Total traveled distance | Total distance traveled by each agent during an experiment. |
| Mission completion | Evaluation of the agents' ability to reach their assigned mission objectives. |
| Behavior transitions | Transitions between repelling, grouping, and mission behaviors. |

These metrics are used to investigate the influence of the algorithm parameters and evaluate the performance of the model under simulated and physical operating conditions.

Detailed results, figures, experimental configurations, and analysis procedures are available within the corresponding thesis research sections.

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

Select the corresponding section according to your objective.

### Thesis Research

- **Algorithm Simulation:** Understand and evaluate the entropy-based distributed behavior model through computational simulation.
- **Real-World Experiments:** Configure the physical experimental platform, execute the ROS 2 implementation, reproduce experiments, or analyze experimental results.

### Complementary Material

- **First Flight:** Learn how to operate Crazyflies and perform introductory flight exercises.
- **AirSim Simulation:** Explore the preliminary implementation of the entropy-based algorithm within a virtual UAV environment.

Hardware requirements, software dependencies, installation procedures, system architectures, and execution instructions are provided within each corresponding section.

Users unfamiliar with the Crazyflie platform are encouraged to complete the introductory flight examples before conducting physical multi-UAV experiments.

---

## Related Work

This research builds upon previous work on entropy-based distributed behavior modeling for multi-agent UAV systems.

The following research repository provides additional information regarding the theoretical foundation and previous implementation of the entropy-based swarm model:

- [EntropySwarm](https://github.com/sevilresearch/EntropySwarm)

Additional references and publications associated with the theoretical development of the model are provided in the thesis.

---

## Resources and Documentation

The following resources provide additional information regarding the principal hardware and software platforms used throughout the development of this research.

| Resource | Documentation |
| --- | --- |
| Crazyflie platform | [Bitcraze Documentation](https://www.bitcraze.io/documentation/) |
| Crazyflie introductory tutorial | [Getting Started with Crazyflie 2.x](https://www.bitcraze.io/documentation/tutorials/getting-started-with-crazyflie-2-x/) |
| Crazyflie Python library | [Crazyflie Python Library](https://github.com/bitcraze/crazyflie-lib-python) |
| Crazyflie Client | [Crazyflie Client](https://github.com/bitcraze/crazyflie-clients-python) |
| ROS 2 Humble | [ROS 2 Documentation](https://docs.ros.org/en/humble/) |
| Crazyswarm2 | [Crazyswarm2 Documentation](https://imrclab.github.io/crazyswarm2/) |
| OptiTrack | [OptiTrack Documentation](https://docs.optitrack.com/) |
| AirSim | [AirSim Documentation](https://microsoft.github.io/AirSim/) |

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
