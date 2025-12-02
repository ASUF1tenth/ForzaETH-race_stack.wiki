
## EKF Prediction Step Analysis: The `predict()` Function

The `predict()` function in `ekf.cpp` implements the **Process Model** (or **Motion Model**) of the Extended Kalman Filter (EKF). Its primary goal is to project the robot's current state (x) and uncertainty (p) forward in time (Delta t).

### 1. Function Inputs and Initial State

- **Inputs:**
    
    - `reference_time`: The timestamp for the prediction start.
        
    - `delta`: The time elapsed since the last update (Delta t).
    
	- `state_, transfer_function_, Jacobian, process_noise, control input 

        
- **Initial State Variables:** The function first extracts the current state variables from the `state_` vector, such as `roll`, `pitch`, `yaw`, `x_vel`, `y_vel`, `x_acc`, etc.
    

    

### 2. State Transition (Transfer Function $\mathbf{A}$) Calculation

The code constructs the **Transfer Function** , often denoted as $\mathbf{A}$. This matrix relates the change in the state to the current state variables over $\Delta t$. This calculation involves the non-linear kinematics of the vehicle (converting velocities from the body frame to positional changes in the world frame).

- **Example (Positional Update based on Velocity and Yaw):**
    
    C++
    
    ```
    transfer_function_(StateMemberX, StateMemberVx) = cy * cp * delta_sec;
    transfer_function_(StateMemberY, StateMemberVx) = sy * cp * delta_sec;
    // ...
    ```
    
- **Velocity/Acceleration Integration:** The function also includes terms for acceleration integration, assuming constant acceleration over Delta t:
    
    C++
    
    ```
    transfer_function_(StateMemberX, StateMemberAx) = 0.5 * transfer_function_(StateMemberX, StateMemberVx) * delta_sec;
    // ... (This applies the 0.5 * a * t^2 term)
    ```
    

### 3. Jacobian Matrix ($\mathbf{J}$) Calculation

Since the relationship between the state and its change over time is non-linear, the EKF requires the **Jacobian Matrix**  $\mathbf{J}$. $\mathbf{J}$ is a matrix of partial derivatives of the state transition function with respect to each state variable. This is pre-calculated analytically in the code.

- The Jacobian is essential for linearizing the process model around the current state, which is necessary for propagating the covariance.
    
- The terms involve complex derivatives, such as `dFx_dR` (partial derivative of the change in X position with respect to Roll).
    

### 4. Application of Control Input

The control terms, which are typically accelerations/angular accelerations, are applied directly to the velocity components of the state vector:

C++

```
state_(StateMemberVroll) += control_acceleration_(ControlMemberVroll) * delta_sec;
// ... (Similar updates for Vpitch, Vyaw) ...
```

This applies the change in velocity due to the control input ($\mathbf{v}_k = \mathbf{v}_{k-1} + \mathbf{a} \cdot \Delta t$).

### 5. State Projection

The predicted state is calculated using the Transfer Function:

$$\mathbf{x}_{k|k-1} = \mathbf{A} \cdot \mathbf{x}_{k-1}$$

C++

```
// (2) Project the state forward: x = Ax + Bu (really, x = f(x, u))
state_ = transfer_function_ * state_;
```

### 6. Estimate Error Covariance Projection

The most critical step in the prediction is propagating the uncertainty ($\mathbf{P}$) using the Jacobian ($\mathbf{J}$) and adding the Process Noise ($\mathbf{Q}$):

$$\mathbf{P}_{k|k-1} = \mathbf{J} \mathbf{P}_{k-1} \mathbf{J}^T + \Delta t \cdot \mathbf{Q}$$

C++

```
// (3) Project the error forward: P = J * P * J' + Q
estimate_error_covariance_ = (transfer_function_jacobian_ * estimate_error_covariance_ * transfer_function_jacobian_.transpose());
estimate_error_covariance_.noalias() += delta_sec * (*process_noise_covariance);
```

- **$\mathbf{J} \mathbf{P} \mathbf{J}^T$**: Accounts for how the uncertainty in the old state maps to the new state through the linearized motion.
    
- **$\mathbf{Q}$ (Process Noise)**: Represents the uncertainty introduced by the motion model itself (e.g., modeling errors, unmeasured forces). This value is crucial and is often configured via ROS parameters. The $\Delta t$ scaling helps ensure the noise accumulation is consistent with time.
---

#  EKF Correction Step Analysis: The `correct()` Function


The `correct()` function in `ekf.cpp` performs the **Measurement Update** of the Extended Kalman Filter (EKF).  
Its goal is to correct the predicted state using incoming sensor measurements (IMU, odometry, etc.).

---

##  1. Selecting Which States to Update

Each sensor provides only certain fields (e.g., IMU gives yaw + angular velocity).  
The function uses the `update_vector` to identify which elements of the state vector this measurement will update.

Example:

`odom_config = [false, false, false,                false, false, false,                true, true, false,                ...]`

This means odometry will only update `vx` and `vy`.

The code extracts these indices:

`std::vector<int> update_indices; for (int i = 0; i < update_size; ++i) {     if (update_vector[i])     {         update_indices.push_back(i);     } }`

Result:  
`update_indices = { StateMemberVx, StateMemberVy }` (example)

---

##  2. Building Sub-State and Sub-Measurement Vectors

The EKF only updates the states related to the current sensor, so it builds partial vectors:

`Eigen::VectorXd state_subset(update_size); Eigen::VectorXd measurement_subset(update_size); Eigen::MatrixXd measurement_covariance_subset(update_size, update_size); Eigen::MatrixXd state_to_measurement_subset(update_size, state_.rows());`

These come from the **parent EKF full state**, but sliced to match the current sensor.

- `state_subset` → the part of x that this measurement will update
    
- `measurement_subset` → the actual measurement values from the sensor
    
- `measurement_covariance_subset` → the R matrix
    
- `state_to_measurement_subset` → the H matrix (Jacobian)
    

---

##  3. Constructing the Measurement Matrix (H)

For robot_localization, H is identity-based (1 at measured indices):

`for (int i = 0; i < update_size; ++i) {     state_to_measurement_subset(i, update_indices[i]) = 1; }`

This means:

`z_i ≈ x(update_index)`

If the IMU gives yaw only:

`H = [0 0 0 0 0 1 0 0 ...]`

---

##  4. Computing the Innovation (Residual)

The difference between the actual measurement and predicted measurement:

`Eigen::VectorXd innovation_subset = measurement_subset - state_subset;`

Formula:

`innovation = z - H*x`

This tells us how wrong the prediction was.

---

##  5. Computing the Kalman Gain (K)

The most critical part:

`Eigen::MatrixXd S =      state_to_measurement_subset * estimate_error_covariance_ *      state_to_measurement_subset.transpose() + measurement_covariance_subset;  kalman_gain_subset =      estimate_error_covariance_ * state_to_measurement_subset.transpose() *      S.inverse();`

Mathematically:

`K = P * Hᵀ * (H * P * Hᵀ + R)⁻¹`

Kalman gain tells the filter how much to trust the sensor vs the prediction.

---

##  6. Updating the State Estimate

The corrected state is:

`state_ += kalman_gain_subset * innovation_subset;`

Formula:

`x_new = x_pred + K * innovation`

This moves the state toward the sensor reading.

---

## 7. Updating the Error Covariance

Finally:

`Eigen::MatrixXd I_KH = identity_ - kalman_gain_subset * state_to_measurement_subset; estimate_error_covariance_ = I_KH * estimate_error_covariance_;`

Formula:

`P_new = (I - K*H) * P_pred`

This reduces uncertainty in states where the sensor improved accuracy.