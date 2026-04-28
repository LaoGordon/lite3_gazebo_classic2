# Lite3 Control Interface Spec

This document defines the stable external control interface for the Lite3 simulation stack.

## Standard Topics

The system exposes exactly two standard control topics:

| Topic | Message Type | Purpose |
|------|------|------|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Motion command |
| `/robot_mode` | `std_msgs/msg/Int32` | Main state transition command |

All teleoperation inputs should publish to these topics. New controllers should reuse this interface unless they require a genuinely different command model.

## Mode Definition

The current main-chain mode mapping is:

| Value | Mode | Description |
|------|------|------|
| `1` | `PASSIVE` | Disable active behavior |
| `2` | `FIXEDDOWN` | Fold or crouch posture |
| `3` | `FIXEDSTAND` | Stand posture |
| `4` | `TROTTING` | Locomotion mode |

The main external control path officially supports the four modes above.

## Velocity Semantics

`/cmd_vel` uses standard mobile-base semantics:

| Field | Meaning |
|------|------|
| `linear.x` | forward / backward velocity command |
| `linear.y` | lateral velocity command |
| `angular.z` | yaw rate command |

The current controller applies these nominal limits:

| Field | Limit |
|------|------|
| `linear.x` | `[-0.4, 0.4]` |
| `linear.y` | `[-0.3, 0.3]` |
| `angular.z` | `[-0.2, 0.2]` |

These limits are controller-side behavior, not a promise that all producers must clip in exactly the same way.

## Supported Input Nodes

The following input nodes already publish the standard interface:

| Package | Output |
|------|------|
| `keyboard_input` | `/cmd_vel`, `/robot_mode` |
| `joystick_input` | `/cmd_vel`, `/robot_mode` |
| `unitree_joystick_input` | `/cmd_vel`, `/robot_mode` |

## Scope Boundary

The standard interface is intended for the main locomotion chain:

- `PASSIVE`
- `FIXEDDOWN`
- `FIXEDSTAND`
- `TROTTING`

Experimental or development-only modes may use internal mappings, but they should not redefine the external standard interface without updating this document.

## Configurable Parameters

The `unitree_guide_controller` exposes ~50 ROS 2 parameters for tuning without recompilation. All parameters are declared under the `unitree_guide_controller` namespace in the YAML config and have safe defaults matching the original hardcoded values.

Parameters are grouped by subsystem:

### gait.* — Gait Timing and Foot Placement

| Parameter | Type | Default | Description | Priority |
|-----------|------|---------|-------------|----------|
| `gait.period` | double | 0.45 | Full gait cycle duration (s) | Core |
| `gait.st_ratio` | double | 0.5 | Stance phase ratio (0,1) | Core |
| `gait.bias` | double[4] | [0, 0.5, 0.5, 0] | Phase offsets for FR,FL,RR,RL (trot pattern) | Advanced |
| `gait.gait_height` | double | 0.08 | Swing foot clearance height (m) | Core |
| `gait.k_x` | double | 0.005 | Foot placement feedback gain (x) | Advanced |
| `gait.k_y` | double | 0.005 | Foot placement feedback gain (y) | Advanced |
| `gait.k_yaw` | double | 0.005 | Foot placement feedback gain (yaw) | Advanced |

### trotting.* — Trotting Control Gains and Limits

| Parameter | Type | Default | Description | Priority |
|-----------|------|---------|-------------|----------|
| `trotting.kp_body_x/y/z` | double | 50 | Body position PD proportional gain | Core |
| `trotting.kd_body_x/y/z` | double | 10 | Body position PD derivative gain | Core |
| `trotting.kp_orientation` | double | 780 | Body orientation proportional gain | Core |
| `trotting.kd_orientation_x/y/z` | double | 70 | Body orientation derivative gain | Core |
| `trotting.kp_swing_x/y/z` | double | 400 | Swing leg Cartesian PD proportional | Core |
| `trotting.kd_swing_x/y/z` | double | 10 | Swing leg Cartesian PD derivative | Core |
| `trotting.v_x_max/min` | double | 0.4 / -0.4 | Forward velocity limits (m/s) | Core |
| `trotting.v_y_max/min` | double | 0.3 / -0.3 | Lateral velocity limits (m/s) | Core |
| `trotting.w_yaw_max/min` | double | 0.2 / -0.2 | Yaw rate limits (rad/s) | Core |
| `trotting.vel_rate_limit` | double | 0.2 | Max velocity change per step (m/s) | Advanced |
| `trotting.pos_rate_limit` | double | 0.05 | Max position drift per step (m) | Advanced |
| `trotting.dd_pcd_x/y/z_limit` | double | 3/3/5 | Acceleration limits (m/s^2) | Advanced |
| `trotting.d_wbd_x/y/z_limit` | double | 40/40/10 | Angular acceleration limits (rad/s^2) | Advanced |
| `trotting.step_vel_threshold` | double | 0.03 | Velocity threshold to trigger stepping | Advanced |
| `trotting.step_pos_error_threshold` | double | 0.08 | Position error stepping threshold | Advanced |
| `trotting.step_vel_error_threshold` | double | 0.05 | Velocity error stepping threshold | Advanced |
| `trotting.step_yaw_threshold` | double | 0.05 | Yaw rate stepping threshold | Advanced |
| `trotting.swing_kp` | double | 30 | Swing leg joint PD kp | Core |
| `trotting.swing_kd` | double | 2.5 | Swing leg joint PD kd | Core |
| `trotting.stance_kp` | double | 3 | Stance leg joint PD kp | Core |
| `trotting.stance_kd` | double | 1.5 | Stance leg joint PD kd | Core |

### balance.* — QP Balance Controller Weights

| Parameter | Type | Default | Description | Priority |
|-----------|------|---------|-------------|----------|
| `balance.alpha` | double | 0.001 | Force regularization weight | Advanced |
| `balance.beta` | double | 0.1 | Force smoothness (temporal) weight | Advanced |
| `balance.friction_ratio` | double | 0.6 | Friction pyramid coefficient mu | Core |
| `balance.s_diagonal` | double[6] | [20,20,50,450,450,450] | Body dynamics tracking weight vector | Advanced |
| `balance.w_diagonal` | double[12] | [10,10,4,...] | Force regularization per-leg weight | Advanced |
| `balance.u_diagonal` | double[12] | [3,3,3,...] | Force smoothness per-leg weight | Advanced |

### estimator.* — State Estimator

| Parameter | Type | Default | Description | Priority |
|-----------|------|---------|-------------|----------|
| `estimator.low_pass_cutoff_freq` | double | 3.0 | Velocity low-pass filter cutoff (Hz) | Core |

**Priority key**: Core = commonly tuned for basic performance; Advanced = typically unchanged unless deep-tuning.
