# Autonomous Ground Vehicle (AGV)

> A ROS 2-based autonomous four-wheel differential drive mobile robot for localization, mapping, autonomous navigation, exploration, and semantic perception.

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Gazebo](https://img.shields.io/badge/Gazebo-Ignition-green)
![SLAM](https://img.shields.io/badge/SLAM-2D%20LiDAR-red)
![Docker](https://img.shields.io/badge/Docker-Containerized-blue)
![License](https://img.shields.io/badge/License-MIT-success)

---

## 📖 Overview

This project focuses on the development of an **Autonomous Ground Vehicle (AGV)** capable of operating in both indoor and outdoor environments. The robot utilizes **Simultaneous Localization and Mapping (SLAM)**, autonomous exploration, path planning, and deep learning-based semantic perception to navigate unknown environments while building semantically rich maps.

The platform is built entirely on **ROS 2**, making it modular, scalable, and suitable for research and real-world robotics applications.

---

## ✨ Features

- 🚗 Four-wheel differential drive robot
- 📍 Real-time localization using 2D LiDAR
- 🗺️ Simultaneous Localization and Mapping (SLAM)
- 🌍 Autonomous exploration of unknown environments
- 🎯 Autonomous navigation with obstacle avoidance
- 📦 Semantic segmentation using deep learning
- 📌 Object pose estimation relative to robot frame
- 🧠 Semantic mapping
- 📷 Intel RealSense D435i integration
- 🐳 Dockerized deployment
- 🔧 Modular ROS 2 architecture
- 📚 Git-based collaborative development

---

# Hardware

| Component | Model |
|-----------|------|
| SBC | NVIDIA Jetson Orin Nano |
| Camera | Intel RealSense D435i |
| LiDAR | 2D LiDAR |
| IMU | MPU / Compatible IMU |
| Motors | Servo Motors |
| Motor Driver | Servo Driver |
| Microcontroller | STM32 / Arduino |
| Battery | LiPo |

---

# Software Stack

- ROS 2 Jazzy
- Gazebo (Ignition)
- RViz2
- Docker
- OpenCV
- PCL
- SLAM Toolbox
- Nav2
- TF2
- RealSense ROS
- Git & GitHub

---

# Current Progress

## ✅ Robot Model's Tf Tree

Below is the tf tree of slam bot which helps to understand how the links are connected with each other

<p align="center">

![Tf_Tree](Images/frames.svg)

</p>

---

## ✅ Robot Model Imported into Gazebo

The robot URDF has been successfully imported into a custom Gazebo world.

<p align="center">

![Gazebo Robot](Images/gazebo_robot.png)

</p>

---

## ✅ RViz Visualization

Robot model, TF tree and LiDAR scans are successfully visualized in RViz2.

<p align="center">

![RViz](Images/rviz.png)

</p>

---

## ✅ RGB Camera Intergration

Successfully integrated rgb camera on the slam bot
 
<p align="center">

![RGB Camera](Images/rgb_camera.png)

</p>

---

## ✅ Slam Toolbox Integration

Successfully integrated slam toolbox for mapping the environment into a `.pgm` file for slam based navigation
 
<p align="center">

![Mapping](Images/mapping.png)

</p>

---

# Development Roadmap

## Phase 1 — Robot Description

- [x] Robot URDF
- [x] Gazebo Simulation
- [x] RViz Visualization
- [x] LiDAR Integration
- [x] RGB Camera Integration
- [x] IMU Integration
- [ ] Differential Drive Controller

---

## Phase 2 — Localization & Mapping

- [x] TF Tree
- [x] Robot Localization
- [x] SLAM Toolbox
- [x] Save Maps

---

## Phase 3 — Navigation

- [ ] Nav2 Stack
- [ ] Global Planner
- [ ] Local Planner
- [ ] Obstacle Avoidance

---

## Phase 4 — Autonomous Exploration

- [ ] Frontier Detection
- [ ] Exploration Planner
- [ ] Automatic Map Completion

---

## Phase 5 — Semantic Perception

- [x] RealSense Integration
- [ ] Semantic Segmentation
- [ ] Object Detection
- [ ] Pose Estimation
- [ ] Semantic Mapping

---

## Phase 6 — Deployment

- [ ] Docker Support
- [ ] Jetson Deployment
- [ ] Hardware Testing
- [ ] Outdoor Testing

---

# Future Work

- Multi-floor mapping
- Dynamic obstacle prediction
- Visual-Inertial SLAM
- Multi-robot collaboration
- Human-robot interaction
- Cloud robotics
- Digital twin integration

---

# Gallery

| Gazebo | RViz |
|---------|------|
| ![Gazebo](Images/gazebo_robot.png) | ![Rviz](Images/mapping.png) |

---

# Authors

- **Amrit Singh**
- **Yash Dilkhush**
- **Devanshu Mangal**
- **Dhairya Prajapati**
- **Vansh Sadadiwala**

---

# License

This project is licensed under the MIT License.
