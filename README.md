# 🎿 AR VISUALIZATION PIPELINE
This project implements a LiDAR-based augmented reality pipeline that helps skiers perceive changes in terrain steepness. It was developed as part of the Bachelor’s thesis
[*LiDAR-Based Augmented Reality to Support Terrain Perception in Skiing*](https://www.cg.tuwien.ac.at/research/publications/2026/lesny-2026-lar/lesny-2026-lar-thesis.pdf). The project is organized into three main workflow groups, each with its own folder:

| Folder | Workflow | Description |
|--------|----------|-------------|
| [`0_Mounting_CAD`](0_Mounting_CAD) | **Mounting** | Establishing a suitable setup for scanning the environment |
| [`1_Camera_Pointcloud_Alignment`](1_Camera_Pointcloud_Alignment) | **Offline** | Exploring methods for processing the scanned environment offline |
| [`2_Online_Visualization`](2_Online_Visualization) | **Online** | Demonstrating how the system operates in real time |


## 0. MOUNTING WORKFLOW
**Folder:** `0_Mounting_CAD`

This section focuses on the mounting of the LiDAR and the camera on the ski helmet. A custom 3D mount was designed in Fusion and subsequently fabricated using 3D printing.

<p align="center">
  <img src="images_results/mount.png" width="48%">
  <img src="images_results/mount_2.png" width="47.9%">
</p>

## 1. OFFLINE WORKFLOW
**Folder:** `1_Camera_Pointcloud_Alignment`  
**Setup:** Insta360 One X2, MID360, Raspi

This part focuses on the offline processing pipeline. The main goal was to obtain a registered point cloud based on pose and orientation data, align the point cloud with the perspective view of the 360° video, and create simple initial visualizations based on this alignment. Example results are shown in [Video 1](https://youtu.be/mjcOky63Oic?si=hfeTE-yjq5ZJXcSi) and [Video 2](https://youtu.be/DBIVGjzhQW4?si=TgDebBEa8XkSLCV4).

<p align="center">
  <img src="images_results/offline.png" width="48%">
  <img src="images_results/offline_2.png" width="19.3%">
</p>

## 2. ONLINE WORKFLOW  
**Folder:** `2_Online_Visualization`  
**Setup:** XREAL One Pro, Mid360, Raspi

This part focuses on the real-time version of the project. It includes experiments related to the estimated energy consumption of the setup, as well as the real-time processing of pose and orientation data, point cloud registration, and the rendering of visualizations.
 

<p align="center">
  <img src="images_results/online.png" width="48%">
  <img src="images_results/online_2.png" width="47.6%">
</p>


### How to Run

1. Turn on hotspot if wireless connection needed, start the Unity APK on the Beam Pro.
2. Boot the Raspberry Pi and wait until the processing pipeline starts.

> **Important:** When running wired connection (using ethernet), the WIFI of Beam Pro has to be turned off, otherwise connection to glasses flicker. However, hotspot can be left turned on.
