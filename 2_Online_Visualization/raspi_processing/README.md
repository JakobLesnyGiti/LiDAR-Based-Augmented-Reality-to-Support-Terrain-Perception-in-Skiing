# Online Processing: Raspberry Pi

This section documents the transition from offline LiDAR experiments to an online augmented reality pipeline. The Raspberry Pi performs backend processing, including point cloud registration, ground segmentation, terrain modelling, pose estimation, and generation of visualization data. The Beam Pro renders the resulting overlays for the XREAL One Pro glasses.

**Hardware:** Livox Mid-360, Raspberry Pi 5 (8 GB), XREAL Beam Pro, XREAL One Pro, USB-C hub and power banks.


## Table of Contents

- [Online Processing: Raspberry Pi](#online-processing-raspberry-pi)
  - [Table of Contents](#table-of-contents)
  - [1. Energy Consumption and Battery Runtime](#1-energy-consumption-and-battery-runtime)
    - [1.1 Raspberry Pi 5](#11-raspberry-pi-5)
    - [1.2 Livox Mid-360](#12-livox-mid-360)
    - [1.3 Runtime Summary](#13-runtime-summary)
  - [2. Exploratory Visualization Design](#2-exploratory-visualization-design)
    - [2.1 Isolines and Heatmaps](#21-isolines-and-heatmaps)
      - [2.1.1 Isolines](#211-isolines)
      - [2.1.2 Heatmaps](#212-heatmaps)
    - [2.2 Slope Ahead HUD](#22-slope-ahead-hud)
    - [2.3 Slope-Aware Navigation](#23-slope-aware-navigation)
    - [2.4 Selected Approaches](#24-selected-approaches)
  - [3. Online Processing Pipeline](#3-online-processing-pipeline)
    - [3.1 Point Cloud History](#31-point-cloud-history)
    - [3.2 Ground Segmentation](#32-ground-segmentation)
      - [3.2.1 Reflectivity Filtering (Rejected Approach)](#321-reflectivity-filtering-rejected-approach)
      - [3.2.2 Grid-Based PCA Ground Classification (Selected Approach)](#322-grid-based-pca-ground-classification-selected-approach)
    - [3.3 Pose Tracking](#33-pose-tracking)
      - [3.3.1 Approximate 6DoF Tracking](#331-approximate-6dof-tracking)
      - [3.3.2 FastLIO–Unity Alignment](#332-fastliounity-alignment)
      - [3.3.3 Pose Extrapolation](#333-pose-extrapolation)
    - [3.4 Quadtree-Based Terrain Model](#34-quadtree-based-terrain-model)
    - [3.5 Static Grid-Based Terrain Model](#35-static-grid-based-terrain-model)
  - [4. Development Test Runs](#4-development-test-runs)
    - [4.1 Test Run — 2026-05-29](#41-test-run--2026-05-29)
    - [4.2 Test Run — 2026-05-30](#42-test-run--2026-05-30)
    - [4.3 Test Run — 2026-06-01](#43-test-run--2026-06-01)
  - [5. Limitations](#5-limitations)

## 1. Energy Consumption and Battery Runtime

The initial analysis estimates the operating time of the Raspberry Pi and LiDAR using two Verico Power Delivery POWERPRO PD V2 power banks, each rated at 30,000 mAh (111 Wh). These are theoretical estimates based on nominal battery capacity; conversion losses, temperature effects and other loads are not included.

### 1.1 Raspberry Pi 5

A conservative full-CPU-load power estimate of 12 W is used, based on [these measurements](https://www.origin-ic.com/blog/raspberry-pi-5-8gb/47752#heading-2).

$$t_{\mathrm{Pi}}=\frac{111\,\mathrm{Wh}}{12\,\mathrm{W}}=9.25\,\mathrm{h}$$

### 1.2 Livox Mid-360

According to the [Mid-360 user manual](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf), normal operation consumes 6.5 W. At temperatures between -20°C and 0°C, initial self-heating may require 14 W for up to 10 minutes.

Assuming the full heating period, with time in hours:

$$E_{\mathrm{LiDAR}}(t)=6.5t+1.25\quad [\mathrm{Wh}],\qquad t\geq 1\,\mathrm{h}$$

$$t_{\mathrm{LiDAR}}=\frac{111-1.25}{6.5}\approx16.88\,\mathrm{h}$$

### 1.3 Runtime Summary

| Component | Power / condition | Runtime |
| --- | --- | --- |
| Raspberry Pi 5 | 12 W, full CPU load | 9.25 h (estimated) |
| Mid-360 | 6.5 W plus initial heating | 16.88 h (estimated) |
| Beam Pro | Unity application, full discharge | 2.66 h (measured) |
| Beam Pro | Operation above approximately 20% battery | 2.12 h (derived) |

For the initial two-device setup, pooling the nominal battery capacities gives an idealized runtime of:

$$t_{\mathrm{combined}}=\frac{222-1.25}{12+6.5}\approx11.93\,\mathrm{h}$$

With separate power banks and no switching, the Raspberry Pi limits backend runtime to 9.25 h. For the complete AR system operating on the Beam Pro's internal battery, the limiting runtime is approximately **2.12 h**. External Beam Pro power is not included in this estimate.

## 2. Exploratory Visualization Design

The objective is to communicate local terrain steepness and support route selection without overwhelming the skier's field of view. Several concepts were explored before selecting arrow-based and path-based overlays.

### 2.1 Isolines and Heatmaps

An early AI-generated concept explored combining gradient arrows with colour-coded steepness. The arrows in this illustration are not mathematically accurate.

![Early gradient visualization concept](../images_results/chatGPT_Gradient_3D.png)

#### 2.1.1 Isolines

- Discretize the terrain into a regular grid and estimate local gradients.
- Interpolate the slope magnitudes across neighbouring cells.
- Extract contours of equal steepness and optionally colour the regions between them.

![Isolines](../images_results/isolines.png)

[Illustration reference](https://www.spektrum.de/lexikon/geographie/isolinien/3885)

#### 2.1.2 Heatmaps

- Compute the local gradient and assign a colour to each grid cell based on steepness.
- Triangulate neighbouring cell centres and interpolate colours across the resulting triangles.

![Interpolated heatmap](../images_results/heatmap_interpolate_color.png)

### 2.2 Slope Ahead HUD

A two-dimensional HUD could display a terrain profile ahead of the skier, for example over the next 15 m. Limited forward sensing and uncertainty about the relevant travel direction make this concept difficult to apply reliably with the current hardware.

![Slope ahead HUD](../images_results/slope_ahead.png)

### 2.3 Slope-Aware Navigation

Multiple candidate routes are evaluated using local terrain gradients. The early concept highlights a route with lower steepness in yellow.

![Path visualization concept](../images_results/idea_slope.png)

### 2.4 Selected Approaches

Dense overlays and contour extraction were not pursued further because of implementation complexity and potential visual clutter. The final prototype implements two complementary concepts:

- **Arrow-based:** Communicate local downhill directions and leave route selection to the skier.
- **Path-based:** Present candidate descent routes with gradient-dependent costs.

Neither visualization establishes that a route is safe to ski.

## 3. Online Processing Pipeline

The workflow consists of network setup, subsystem initialization, coordinate-frame calibration and continuous terrain visualization. FastLIO2 registers scans and estimates sensor motion. The Raspberry Pi processes terrain data, and the Beam Pro receives visualization updates over UDP; control and status communication use TCP. Terrain updates run at 10 Hz, with intermediate pose estimates at 100 Hz (thesis, Section 3.4).

### 3.1 Point Cloud History

Recent registered scans are accumulated in a temporal buffer. Longer histories increase coverage but also processing cost and the amount of potentially irrelevant terrain behind the skier.

For the design estimate, the required look-ahead distance is 33.47 m at 48.2 km/h (13.39 m/s), using a 2.50 s look-ahead time. At a scan frequency of 10 Hz, the approximate number of scans spanning this travelled distance is:

$$N=\frac{d_{\mathrm{required}}f}{v}+1\approx26$$

This is a historical sizing estimate, not a guarantee of forward sensing coverage: accumulating past scans cannot recover terrain that the sensor has never observed.

Supporting calculations: [`merged_scan_history.xlsx`](merged_scan_history.xlsx) and [`sensing_range.xlsx`](sensing_range.xlsx).

### 3.2 Ground Segmentation

The goal is to extract the terrain surface from registered point clouds while rejecting surrounding objects such as trees and masts. This is geometric ground classification, not semantic detection of ski-piste boundaries.

#### 3.2.1 Reflectivity Filtering (Rejected Approach)

Reflectivity was investigated as a potential supplementary feature for distinguishing snow from surrounding objects. Recorded Petzen data showed overlapping reflectivity values between snow and trees. Consequently, reflectivity alone was not considered reliable for this task.

![Reflectivity experiment](../images_results/intensity_relfectivity.png)

#### 3.2.2 Grid-Based PCA Ground Classification (Selected Approach)

A coarse height filter first removes points above the configured height threshold. The remaining points are partitioned into a horizontal grid. PCA of each local neighbourhood provides covariance eigenvalues and an estimated surface normal.

For ordered eigenvalues $\lambda_0\leq\lambda_1\leq\lambda_2$, planarity is defined as:

$$P=\frac{\lambda_1-\lambda_0}{\lambda_2}$$

The eigenvector associated with the smallest eigenvalue represents the local surface normal $\mathbf{n}$. In the gravity-aligned, z-up processing frame, surface inclination is given by:

$$\theta=\arccos(|n_z|)$$

A horizontal surface has $|n_z|\approx1$ and an inclination near 0°, whereas a vertical surface has $|n_z|\approx0$ and an inclination near 90°.

A valid cell is classified as ground if:

$$P\geq P_{\min}\quad\land\quad |n_z|\geq\cos(\theta_{\max})$$

Final parameters reported in thesis Table 4.1:

| Parameter | Value |
| --- | --- |
| Grid cell size | 1 m |
| PCA neighbourhood | 3 × 3 cells |
| Minimum planarity | 0.9 |
| Maximum inclination | 60° |
| Minimum points per cell | 3 |
| Minimum points for PCA | 3 |

![Petzen ground segmentation](../images_results/2026_02_29_Petzen_run2_ground_segmentation.png)

*Petzen ground segmentation experiment.*

![Garden ground segmentation](../images_results/garden_ground_segmentation.png)

*Development test in a garden.*

### 3.3 Pose Tracking

#### 3.3.1 Approximate 6DoF Tracking

The hardware configuration combines LiDAR-derived translation with the glasses' own orientation tracking. This approximates a 6DoF AR pose without relying on native positional tracking by the glasses.

#### 3.3.2 FastLIO–Unity Alignment

The user initiates calibration while the devices are stationary. Corresponding initial poses establish the relationship between the independently initialized reference frames. After accounting for axis conventions and gravity alignment, the remaining rotational correction is based on yaw.

The alignment is described by:

$$R_A=R_{U,0}R_{F,0}^{-1}$$

$$t_A=p_{U,0}-R_Ap_{F,0}$$

Here, the initial positions and rotations refer to corresponding glasses poses in Unity and FastLIO, respectively. The rotational correction remains fixed after calibration; AR placement is updated using the tracked translation.

#### 3.3.3 Pose Extrapolation

FastLIO2 provides registered scans and odometry at 10 Hz. Unity renders more frequently (approximately 60 FPS in the development setup). The final pipeline extrapolates the sensor pose at 100 Hz to reduce visible jitter between odometry updates. Extrapolation provides estimated intermediate poses rather than new independent measurements.

### 3.4 Quadtree-Based Terrain Model

For path visualization, an adaptive quadtree represents the segmented surface. Subdivision depends on point count, minimum cell size and maximum tree depth. Candidate goals are selected within a local radius and connected using a basic Dijkstra-based search with gradient-dependent costs.

The Beam Pro receives the cell-centre sequences, maps them into Unity space and joins consecutive centres with line segments. This is a proof-of-concept path generator, not a globally optimized navigation solution.

![Quadtree concept](../images_results/quad.png)

![Quadtree terrain model](../images_results/quadtree_dtm.png)

### 3.5 Static Grid-Based Terrain Model

For arrow visualization, ground points are grouped into a regular 2 m XY grid. Each cell stores its median elevation, centre position and local gradient. Unity places the arrows using the calibrated frame relationship and orients them downhill.

![Grid terrain model](../images_results/grid.png)

## 4. Development Test Runs

The following experiments document intermediate versions of the path-based visualization rather than the final configuration. The XReal Pro Glasses were not used during the first documented development runs. 

**Development setup:** Livox Mid-360, MacBook Pro M4 running Ubuntu 24.04 in UTM, and iPhone hotspot. The `fastlio.rviz` configuration is available in this directory according to the original development notes.

### 4.1 Test Run — 2026-05-29

[Video](https://youtu.be/-XJ0gDViH9A)

- Candidate goals selected at 10° intervals within a 10 m radius.
- Gradient-dependent uphill and downhill path costs.
- Yellow route selected using average and maximum slope characteristics.
- Replanning triggered by a deviation of at least 1 m from the yellow route.

**Observations:**

- Turning the head without triggering replanning could leave no paths visible (0:52).
- Deviating from the yellow route could cause other routes to disappear (2:21).
- Unnecessary uphill segments occurred (3:13); `PATH_MIN_GOAL_DROP` was increased from 0.10 to 0.5 m.
- The 10 Hz odometry rate caused noticeable differences between rendering and position-update frequencies.

At 70 km/h, the skier travels approximately 1.94 m in 100 ms. This illustrates the potential displacement between odometry updates, not a measured overlay error.

### 4.2 Test Run — 2026-05-30

[Video 1](https://youtu.be/11JZKiWH8QQ) · [Video 2](https://youtu.be/ApfjqgAa0KE)

- Retained gradient-dependent route selection and the yellow route.
- Introduced a red route representing the candidate closest to the LiDAR position.
- Replanning based on deviation from the active route.

| Parameter | Previous | Revised |
| --- | --- | --- |
| `uphill_weight` | 12.0 | 20.0 |
| `downhill_weight` | 7.0 | 12.0 |
| `PATH_DEVIATION_THRESHOLD` | 2.0 m | 3.0 m |
| `PATH_CANDIDATE_ANGLE_STEP_DEG` | 10° | 20° |

The original notes also describe a 1 m replanning trigger; the exact relationship between that trigger and the recorded 2–3 m parameter change was not verified against the code.

**Observations:** unnecessary uphill movement (Video 1, 1:46–1:56 and 2:22), frequent replanning (Video 1, 1:08), excessive route density, and locally attractive paths leading towards steeper unobserved terrain (Video 2).

### 4.3 Test Run — 2026-06-01

- Minimizing gradient alone favoured sideways routes rather than downhill progress.
- Limited forward sensing prevented global assessment of candidate paths.
- Low-frequency odometry remained an issue during this development stage.

## 5. Limitations

- **Sensing range:** The design target of 33.47 m is not reliably achieved. The thesis reports that most detected ground points on a 32° slope were within 10 m.
- **Latency and tracking:** The measured end-to-end delay was about 160 ms. Pose extrapolation mitigates update-rate differences but does not eliminate localization errors or processing latency.
- **Ground classification:** Geometric filtering cannot guarantee obstacle-free terrain or detect semantic piste boundaries.
- **Local path planning:** Candidate paths are limited to observed terrain and may favour sideways movement or lead towards steeper terrain beyond the sensing range.
- **Battery runtime:** The theoretical backend runtime does not account for all real-world losses; the Beam Pro limits untethered operation in the evaluated configuration.


