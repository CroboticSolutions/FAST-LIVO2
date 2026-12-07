# FAST-LIVO2 - NDT1.0

## Overview

This repository contains the adapted version of FAST-LIVO2 used in the AutoPilotNDT project for the miniThex fully actuated UAV.

The current simulation uses LiDAR-inertial odometry to estimate the UAV state and reconstruct the environment. The estimated state is integrated into the GenoM/POM estimation pipeline, while registered point clouds are used for visualization and inspection.

## Installation and usage

FAST-LIVO2 is intended to run inside the ROS Noetic SLAM Docker container provided by the [docker_files repository](https://github.com/CroboticSolutions/docker_files/tree/NDT_1.0). Refer to that repository for the complete installation procedure, Docker environment configuration and simulation startup instructions.

Once Gazebo and the GenoM components have been initialized, launch FAST-LIVO2 inside the SLAM container:

```bash
roslaunch fast_livo mapping_sim.launch
```

The main simulation configuration is located in:

```text
config/sim.yaml
```

### Main ROS interfaces

| Topic | Description |
|---|---|
| `/lidar3d/points/restamped` | LiDAR point cloud with wall-clock timestamps |
| `/livox/lidar` | Converted LiDAR measurements used by FAST-LIVO2 |
| `/minithex/imu` | Converted Rotorcraft IMU measurements |
| `/aft_mapped_to_init` | Estimated odometry |
| `/cloud_registered` | Registered point cloud expressed in the world frame |

In simulation, FAST-LIVO2 receives IMU measurements at approximately 50 Hz through /minithex/imu, obtained by converting and downsampling /rotorcraft/imu (~1000 Hz). POM receives the original Rotorcraft measurements directly. Both estimators therefore share the same simulated IMU.

The estimated odometry is then consumed by the high-level controller in the [genom_ros_ctl repository](https://github.com/CroboticSolutions/genom_ros_ctl/tree/NDT_1.0).

### Development and compilation

After modifying C++ source files, rebuild FAST-LIVO2 inside the SLAM container:

```bash
cd /root/catkin_ws
catkin build fast_livo -j4
source devel/setup.bash
```

Restart FAST-LIVO2 to apply the compiled changes.

Changes to launch and YAML configuration files generally require restarting the corresponding ROS nodes rather than recompiling the C++ package.

## Changes introduced in NDT_1.0

### 1. Correction of simulated LiDAR timestamps

**Modified file:** `launch/mapping_sim.launch`

**Problem**

FAST-LIVO2 reported synchronization errors between the LiDAR and IMU measurements and did not publish valid odometry.

The original Gazebo LiDAR topic used simulation timestamps, whereas the simulated IMU measurements used wall-clock timestamps.

Although a restamping node was already implemented in `genom_ros_ctl`, FAST-LIVO2 subscribed to the original LiDAR topic rather than the restamped one.

**Solution**

The input topic of the `pointcloud_to_livox` converter was changed from:

```text
/lidar3d/points
```

to:

```text
/lidar3d/points/restamped
```

This makes the LiDAR and IMU timestamps compatible with the time convention used by the simulation stack.

**Validation**

After applying the modification, FAST-LIVO2 successfully processed LiDAR and IMU measurements and resumed publishing odometry and mapping results.

**Related commit:** [26d791f - Fix simulated LiDAR timestamp input](https://github.com/CroboticSolutions/FAST-LIVO2/commit/26d791f)

### 2. Publication of pose covariance in ROS odometry

**Modified file:** `src/LIVMapper.cpp`

**Problem**

FAST-LIVO2 maintained a state covariance internally, but its original ROS odometry publisher did not export the covariance information required by the AutoPilotNDT state estimation pipeline.

Consequently, zero covariance values were forwarded to POM. Numerical instability and NaN state estimates were observed when using SLAM as a measurement source.

Experiments with manually assigned non-zero covariance values confirmed the importance of providing suitable measurement uncertainty to POM.

**Solution**

The odometry publication function was modified to export position and rotation covariance information from the internal FAST-LIVO2 state covariance.

The covariance blocks were adapted to the ordering and coordinate conventions of the ROS Odometry message.

The corresponding changes required to convert this information into the GenoM/POM representation are documented in the `genom_ros_ctl` repository.

### 3. Publication of linear velocity and its covariance

**Modified file:** `src/LIVMapper.cpp`

**Problem**

The original ROS odometry interface did not provide the estimated linear velocity and its associated uncertainty for integration with POM.

Publishing default zero-valued velocity measurements could introduce artificial information into the state estimation process.

**Solution**

The estimated linear velocity was extracted from the internal FAST-LIVO2 state and included in the ROS odometry message.

Since FAST-LIVO2 maintains velocity in world coordinates, it was transformed into the odometry child frame according to the ROS Odometry convention.

The associated velocity covariance was also transformed into the corresponding coordinate frame.

The odometry consumer in `genom_ros_ctl` subsequently transforms these quantities back into world coordinates, as required by the POM measurement interface when `intrinsic` is false.

Unavailable angular velocity uncertainty is represented separately using large covariance values rather than being treated as accurately measured zero angular velocity.

### 4. Simulated LiDAR point cloud filtering

**Modified file:** `src/pointcloud_to_livox.cpp`

**Problem**

Simulated LiDAR measurements can contain invalid points and maximum-range returns that do not represent actual obstacle surfaces.

Including these points in the SLAM input can introduce undesirable measurements and affect the mapping process.

**Solution**

The PointCloud2-to-Livox conversion was modified to filter invalid, non-finite and maximum-range points before forwarding the measurements to FAST-LIVO2.

The number of points reported in the converted message was updated accordingly.

### 5. Simulation extrinsic calibration

**Modified file:** `config/sim.yaml`

**Problem**

The existing LiDAR-IMU extrinsic configuration was not adapted to the sensor geometry of the simulated miniThex.

**Solution**

The extrinsic configuration was adapted to the current simulated sensor arrangement, using the nominal translation:

```text
[0.0, 0.0, 0.1] m
```

and an identity relative rotation.

These parameters must be reviewed whenever the simulated sensor geometry is modified.

**Related commit for changes 2-5:** [baca9b8 - Integrate SLAM odometry covariance, velocity and LiDAR simulation fixes](https://github.com/CroboticSolutions/FAST-LIVO2/commit/baca9b8)

## Validation status

The adapted FAST-LIVO2 pipeline has been integrated and tested within the AutoPilotNDT simulation environment, including the clean installation and system-level validation performed in December 2026.

The simulation produces odometry and registered point clouds for state estimation, visualization and inspection.

## Known limitations and future work

- Complete attitude covariance propagation into the quaternion covariance representation required by POM remains pending.
- Physical and simulated LiDAR-IMU extrinsic parameters require further comparison.
- Simulated LiDAR measurements do not currently reproduce the individual acquisition timestamps of a physical rotating LiDAR.
- The current simulation uses LiDAR-inertial estimation without camera integration.
- The correlation introduced by using the same simulated IMU in FAST-LIVO2 and POM requires consideration.

## Related repositories

- [genom_ros_ctl](https://github.com/CroboticSolutions/genom_ros_ctl/tree/NDT_1.0): high-level controller and SLAM-to-POM integration.
- [ros_gui_bridge](https://github.com/CroboticSolutions/ros_gui_bridge/tree/NDT_1.0): ROS communication with the GUI and registered point cloud export.
- [docker_files](https://github.com/CroboticSolutions/docker_files/tree/NDT_1.0): installation, deployment and development environment.