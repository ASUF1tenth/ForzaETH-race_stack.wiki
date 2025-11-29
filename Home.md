# Welcome to ForzaETH Race Stack Wiki

## 🏁 Purpose of this Fork

This repository is an **immutable** synchronized version of the **ForzaETH** race stack. We use this fork as a reference point to study high-performance autonomous racing architectures.

**We do not modify the code here.**
Instead, we document our understanding of their implementation, dissect complex logic, and map their modules to our own architecture.

## 🗺️ Navigation & Analysis

We break down the stack into the standard AV pipeline. Click the sections below to see our analysis of specific files and nodes.

### 1\. ⚙️ System

  * **Launch Files:** Understanding the node lifecycle.
  * **Params:** Analysis of `config.yaml` and vehicle parameters.
  * **Docker/Environment:** How the container is structured.
      * *Reference:* [Deep Dive: ROS 2 Lifecycle Management](https://asuf1tenth.pages.dev/System/)

### 2\. 👁️ Perception

Analysis of how raw sensor data is processed into a state estimation.

  * **LiDAR Processing:** Point cloud filtering and clustering.
  * **SLAM/Localization:** How the vehicle knows where it is on the map.
      * *Code Reference:* `/perception/`
      * *Concept:* [Particle Filters Explained](https://asuf1tenth.pages.dev/Perception/State-Estimation/)

### 3\. 🧠 Planning

Dissecting the decision-making engine.

  * **Global Planner:** Path generation algorithms (e.g., Raceline optimization).
  * **Local Planner:** Obstacle avoidance and dynamic switching.
      * *Code Reference:* `/planner/`
      * *Concept:* [Minimum Curvature Optimization](https://asuf1tenth.pages.dev/Planning/)

### 4\. 🎮 Control

How trajectory commands are converted to actuation.

  * **Longitudinal Controller:** Controlling the trailing velocity behind the opponent.
  * **Lateral Controller:** Controlling the steering angle to implement the required trajectory.
      * *Code Reference:* `/controller/`
  * *Concept:* [Model-and Acceleration-Based Pursuit](https://asuf1tenth.pages.dev/Control/)

-----

## 🔗 External Resources

  * **[Official ForzaETH Repository](https://github.com/ForzaETH/race_stack):** The original source.
  * **[ASUF1tenth Knowledge Garden](https://asuf1tenth.pages.dev):** Our team's central knowledge base containing theory, tutorials, and architectural decisions.

-----

*Maintained by the **ASU F1TENTH** Team.*
