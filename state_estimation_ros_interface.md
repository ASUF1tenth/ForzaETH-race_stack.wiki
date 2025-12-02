# **State Estimation Launch File — ROS Interface Documentation**

## **1. Overview**

This launch file starts the robot localization (EKF) and car state node.  
It handles sensor fusion of VESC odometry + IMU, remaps odometry to `/state_estimation/odom` , and forwards configuration parameters to the mapping/localization subsystem.

## **2. Arguments (Inputs to the Launch File)**

|Argument|Default|Description|
|---|---|---|
|`loc_algo`|`slam`|Localization algorithm used|
|`pose_loc_topic`|`/tracked_pose`|Topic for pose localization input|
|`publish_tf`|`False`|Whether EKF publishes TF transforms|
|`pf_covariance`|`False`|Use covariance in particle filter|
|`loc_only`|`False`|Localization only (no mapping)|
|`map_name`|`hangar`|Map name used in localization|
|`racecar_version`|`2`|Hardware version|

## **3. Included Launch Files**

### **loc_map_launch.launch**

This file receives the following parameters:

`loc_only
`algo 
`map_name 
`racecar_version 
`pf_covariance`

It configures the mapping/localization subsystem (SLAM or particle filter).

## **4. Nodes Launched**

### **4.1 EKF Node**
**pkg:** `robot_localization`  
**type:** `ekf_localization_node`  
**name:** `robot_localization_ekf_node_map`
#### **Purpose**
Fuses IMU + VESC odometry to produce filtered odometry `/state_estimation/odom`.
#### **4.1.1 Important Parameters**

##### **General EKF Parameters**

|Parameter|Value|Meaning|
|---|---|---|
|`frequency`|50|EKF runs at 50 Hz|
|`two_d_mode`|true|Planar mode|
|`publish_tf`|false|Do not broadcast TF|
|`odom_frame`|`odom`|Odometry frame|
|`base_link_frame`|`base_link`|Vehicle body frame|
|`world_frame`|`odom`|Reference frame|

##### **VESC Odometry Input**

| Parameter      | Value        | Meaning                    |
| -------------- | ------------ | -------------------------- |
| `odom0`        | `/vesc/odom` | VESC wheel odometry        |
| `odom0_config` | `[ ... ]`    | EKF uses x_vel, y_vel only |

##### **IMU Input**

|Parameter|Value|Meaning|
|---|---|---|
|`imu0`|`/vesc/sensors/imu/raw`|IMU raw data|
|`imu0_config`|`[ ... ]`|Uses yaw + yaw rate|
|`imu0_remove_gravitational_acceleration`|true|Removes gravity|
|`imu0_relative`|true|Uses relative orientation|

#### **4.1.2 Remapping**

`<remap from="odometry/filtered" to="/state_estimation/odom" />`

EKF output is redirected to a unified odometry topic.

### **4.2 Car State Node**
**pkg:** `racecar`  
**type:** `carstate_node.py`
#### **Purpose**
Subscribes to `/state_estimation/odom` and provides high-level vehicle state.
#### **Parameters**

| Parameter      | Value                    | Meaning            |
| -------------- | ------------------------ | ------------------ |
| `debug`        | False                    | Enables logging    |
| `localization` | `$(arg loc_algo)`        | Localization mode  |
| `odom_topic`   | `/state_estimation/odom` | EKF fused odometry |

## **5. ROS Topics (Input/Output Interfaces)**

### **Subscriber Topics**

|Node|Topic|Type|Description|
|---|---|---|---|
|EKF|`/vesc/odom`|nav_msgs/Odometry|Wheel odom|
|EKF|`/vesc/sensors/imu/raw`|sensor_msgs/Imu|IMU yaw + rate|
|Car State Node|`/state_estimation/odom`|nav_msgs/Odometry|Fused odom|

### **Publisher Topics**

|Node|Topic|Type|Description|
|---|---|---|---|
|EKF|`/state_estimation/odom`|nav_msgs/Odometry|Fused odom|
|Car State Node|`/car_state` (if applicable)|custom|Vehicle state|

## **6. TF Frames**

|Frame|Meaning|
|---|---|
|`odom`|Start of track frame|
|`base_link`|Center of vehicle|
|`map`|Global SLAM map frame|

`publish_tf=false` → EKF computes transforms but does _not_ broadcast them.
## **7. State Estimation Data Flow**

` VESC Odom →                                                                                     
`             \                                                       
`               EKF → /state_estimation/odom → Car State Node              
`            /                                                                                                                       
`     IMU →                                                                                                                   




