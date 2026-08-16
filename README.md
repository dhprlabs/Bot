# Autonomous Ground Vehicle (AGV)

> A ROS2-based autonomous four-wheel differential drive mobile robot for localization, mapping, autonomous navigation, exploration, and semantic perception.

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue" alt="ROS2 Humble">
  <img src="https://img.shields.io/badge/Ubuntu-22.04-orange" alt="Ubuntu 22.04">
  <img src="https://img.shields.io/badge/Gazebo-Ignition-green" alt="Gazebo Ignition">
  <img src="https://img.shields.io/badge/SLAM-2D%20LiDAR-red" alt="2D LiDAR SLAM">
  <img src="https://img.shields.io/badge/Docker-Containerized-blue" alt="Docker">
  <img src="https://img.shields.io/badge/License-MIT-success" alt="MIT License">
</p>

---

## Current Progress

<!--
PROGRESS UPDATE:
For each new commit, replace only these three things:
1. Assets/current_gazebo.png
2. Assets/current_rviz.png
3. The YouTube video URL below

No other changes to this section are required.
-->

<p align="center">
  <strong>Project Progress — 60%</strong>
</p>

<p align="center">
  <svg width="600" height="36" viewBox="0 0 600 36" xmlns="http://www.w3.org/2000/svg">
    <rect x="0" y="6" width="600" height="24" rx="12" fill="#e9ecef"/>
    <rect x="0" y="6" width="360" height="24" rx="12" fill="#2da44e"/>
    <text x="300" y="23" text-anchor="middle" font-family="Arial, Helvetica, sans-serif" font-size="13" font-weight="600" fill="#ffffff">60%</text>
  </svg>
</p>

### Current Gazebo Simulation

<p align="center">
  <img src="Assets/current_gazebo.png" alt="Current Gazebo simulation" width="800">
</p>

### Current RViz Visualization

<p align="center">
  <img src="Assets/current_rviz.png" alt="Current RViz visualization" width="800">
</p>

### Current Progress Video

<p align="center">
  <a href="https://www.youtube.com/watch?v=af4l-Xq_0iQ">
    <img src="https://img.youtube.com/vi/af4l-Xq_0iQ/maxresdefault.jpg"
         alt="Watch the current project progress video on YouTube"
         width="800">
  </a>
</p>

<p align="center">
  <a href="https://www.youtube.com/watch?v=af4l-Xq_0iQ">
    Watch the current progress video on YouTube
  </a>
</p>

---

## Overview

This project focuses on the development of an **Autonomous Ground Vehicle (AGV)** capable of operating in both indoor and outdoor environments. The robot utilizes **Simultaneous Localization and Mapping (SLAM)**, autonomous exploration, path planning, and deep learning-based semantic perception to navigate unknown environments while building semantically rich maps.

The platform is built entirely on **ROS2**, making it modular, scalable, and suitable for research and real-world robotics applications.

---

## Features

- Four-wheel differential drive robot
- Real-time localization using 2D LiDAR
- Simultaneous Localization and Mapping (SLAM)
- Autonomous exploration of unknown environments
- Autonomous navigation with obstacle avoidance
- Semantic segmentation using deep learning
- Object pose estimation relative to the robot frame
- Semantic mapping
- Intel RealSense D435i integration
- Dockerized deployment
- Modular ROS2 architecture
- Git-based collaborative development

---

## Hardware

| Component | Model |
|-----------|-------|
| SBC | NVIDIA Jetson Orin Nano |
| Camera | Intel RealSense D435i |
| LiDAR | 2D LiDAR |
| IMU | MPU / Compatible IMU |
| Motors | Servo Motors |
| Motor Driver | Servo Driver |
| Microcontroller | STM32 / Arduino |
| Battery | LiPo |

---

## Software Stack

- ROS2 Humble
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

## Development Roadmap

### Phase 1 — Robot Description

- [x] Robot URDF
- [x] Gazebo Simulation
- [x] RViz Visualization
- [x] LiDAR Integration
- [x] RGB Camera Integration
- [x] IMU Integration
- [ ] Differential Drive Controller

### Phase 2 — Localization & Mapping

- [x] TF Tree
- [x] Robot Localization
- [x] SLAM Toolbox
- [x] Save Maps

### Phase 3 — Navigation

- [x] Nav2 Stack
- [x] Global Planner
- [x] Local Planner
- [x] Obstacle Avoidance

### Phase 4 — Autonomous Exploration

- [ ] Frontier Detection
- [ ] Exploration Planner
- [ ] Automatic Map Completion

### Phase 5 — Semantic Perception

- [x] RealSense Integration
- [ ] Semantic Segmentation
- [ ] Object Detection
- [ ] Pose Estimation
- [ ] Semantic Mapping

### Phase 6 — Deployment

- [ ] Docker Support
- [ ] Jetson Deployment
- [ ] Hardware Testing
- [ ] Outdoor Testing

---

## Future Work

- Multi-floor mapping
- Dynamic obstacle prediction
- Visual-Inertial SLAM
- Multi-robot collaboration
- Human-robot interaction
- Cloud robotics
- Digital twin integration

---

## Authors

- **Amrit Singh**
- **Yash Dilkhush**
- **Devanshu Mangal**
- **Dhairya Prajapati**
- **Vansh Sadadiwala**

