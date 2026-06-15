# High-Rate Asynchronous AMR Telemetry Bridge (ROS 2 Humble)

This repository contains a high-performance ROS 2 C++ node developed for an Autonomous Mobile Robot (AMR) navigation system. It establishes a low-latency, deterministic serial link between a Raspberry Pi 4 (running ROS 2 Humble inside Docker) and an Arduino UNO R4 embedded with an X-NUCLEO-IKS04A1 multi-sensor shield.

## Key Features
* **Asynchronous Multi-Rate Ingestion:** Captures raw IMU vectors ($LSM6DSV16X$) at **1000 Hz** and Magnetometer streams ($LIS2MDL$) at **100 Hz** without blocking.
* **Stream Alignment FSM:** Tailored C++ byte-by-byte Finite State Machine that decodes an optimized **24-byte packed binary payload** with strict framing checks (`0x02` start, `0x03` end).
* **Live Static Auto-Calibration:** Runs a zero-allocation, one-pass variance and mean accumulator during the first second of execution ($1000$ samples) to estimate sensor static bias offsets.
* **Real-Time Covariance Injection:** Dynamically evaluates physical sensor noise and populates the diagonal entries of the standard `sensor_msgs/msg/Imu` covariance matrices.

## Setup and Ingestion Verification
### Compilation
```bash
colcon build --packages-select pi_serial_bridge --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash


# High-Rate Asynchronous AMR Telemetry & Odometry Fusion Bridge (ROS 2 Humble)

This repository contains a high-performance, real-time ROS 2 C++ package developed for an Autonomous Mobile Robot (AMR). It establishes a deterministic, low-latency serial link with custom state estimation using an **Extended Kalman Filter (EKF)**.

The hardware stack integrates a **Raspberry Pi 4** (running ROS 2 Humble inside an optimized Docker container) communicating over USB at **921600 baud** with an **Arduino UNO R4** equipped with an **X-NUCLEO-IKS04A1** multi-sensor shield.

## 🚀 System Architecture & Module Splitting

The node has been completely restructured following professional clean-code and modular OOP (Object-Oriented Programming) paradigms in C++17. This prevents "spaghetti code" and decouples hardware communication from the state estimation mathematics.

```
pi_serial_bridge/
├── CMakeLists.txt              # Build configuration & Eigen3 linkage
├── package.xml                 # ROS 2 package dependencies
├── include/
│   └── pi_serial_bridge/
│       ├── ekf.hpp             # EKF state propagation & measurement updates
│       └── serial_link.hpp     # Linux termios configuration & FSM parser
└── src/
    ├── ekf.cpp                 # Jacobian derivation & algebraic EKF execution
    ├── serial_link.cpp         # Non-blocking byte-by-byte hardware reader
    └── pi_sensors_publisher.cpp # ROS 2 node orchestrator (the "glue" layer)
```

### Module Responsibilities

1. **`SerialLink` Class**: Talks directly to the Linux kernel (`termios`, `fcntl`). Handles raw file descriptors to read bytes asynchronously from `/dev/ttyACM0` and decodes the packet using a byte-by-byte Finite State Machine (FSM).
    
2. **`ExtendedKalmanFilter` Class**: A pure mathematical engine utilizing **Eigen3**. It has zero dependency on ROS 2, meaning it can be built and mathematically unit-tested standalone in any C++ environment.
    
3. **`PiSensorSerialBridge` Node**: The ROS 2 wrapper. It orchestrates the flow by feeding raw telemetry into `SerialLink`, sending decoded IMU readings to the `EKF` prediction step, subscribing to `/joint_states` to execute EKF correction steps, and publishing `/odom` at 1000 Hz.
    

## 📈 Extended Kalman Filter (EKF) Mathematical Design

The EKF fuses high-rate asynchronous inertial data from the IMU ($LSM6DSV16X$) with discrete wheel encoder velocity feedback to produce a drift-compensated 2D state estimate.

### 1. State Vector

The robot state is tracked in 2D space using a 6-DoF kinematic vector:

$$x_k = \begin{bmatrix} p_x \\ p_y \\ \theta \\ v_x \\ v_y \\ \omega_z \end{bmatrix}_k$$

Where:

- $p_x, p_y$ are the coordinate positions in the world frame (meters).
    
- $\theta$ is the robot's heading orientation (radians, dynamically normalized within $[-\pi, \pi]$).
    
- $v_x, v_y$ are the linear velocities in the local robot frame (m/s).
    
- $\omega_z$ is the angular velocity around the Z-axis (rad/s).
    

### 2. Process Model (Prediction Step)

Triggered at **1000 Hz** upon every valid IMU packet ingestion. It projects the state forward using a discrete non-linear kinematics model:

$$x_{k|k-1} = f(x_{k-1}, u_k)$$$$p_{x, k} = p_{x, k-1} + \left( v_{x, k-1} \cos\theta_{k-1} - v_{y, k-1} \sin\theta_{k-1} \right) \Delta t + \frac{1}{2} a_{x, k} \cos\theta_{k-1} \Delta t^2$$$$p_{y, k} = p_{y, k-1} + \left( v_{x, k-1} \sin\theta_{k-1} + v_{y, k-1} \cos\theta_{k-1} \right) \Delta t + \frac{1}{2} a_{x, k} \sin\theta_{k-1} \Delta t^2$$$$\theta_k = \theta_{k-1} + \omega_{z, k} \Delta t$$$$v_{x, k} = v_{x, k-1} + a_{x, k} \Delta t$$$$v_{y, k} = v_{y, k-1} + a_{y, k} \Delta t$$$$\omega_{z, k} = \omega_{z, k}^{IMU}$$

The state covariance matrix $P$ is projected using the Jacobian of the motion model $F_k$:

$$P_{k|k-1} = F_k P_{k-1} F_k^T + Q \Delta t$$

Where $F_k$ is analytically derived as:

$$F_k = \frac{\partial f}{\partial x} = \begin{bmatrix} 1 & 0 & -(v_x\sin\theta + v_y\cos\theta)\Delta t & \cos\theta \Delta t & -\sin\theta \Delta t & 0 \\ 0 & 1 & (v_x\cos\theta - v_y\sin\theta)\Delta t & \sin\theta \Delta t & \cos\theta \Delta t & 0 \\ 0 & 0 & 1 & 0 & 0 & \Delta t \\ 0 & 0 & 0 & 1 & 0 & 0 \\ 0 & 0 & 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 0 & 0 & 0 \end{bmatrix}$$

### 3. Measurement Model (Correction Step)

Triggered asynchronously whenever wheel encoder velocities are received on `/joint_states`.

$$z_k = \begin{bmatrix} v_{left} \\ v_{right} \end{bmatrix}_k$$

The observation model maps the current state vector $x_k$ to the expected wheel joint velocities:

$$h(x_k) = \begin{bmatrix} v_x - \frac{L}{2} \omega_z \\ v_x + \frac{L}{2} \omega_z \end{bmatrix}$$

Where $L$ is the wheel track gauge ($0.35$ m). The measurement Jacobian $H_k$ is:

$$H_k = \frac{\partial h}{\partial x} = \begin{bmatrix} 0 & 0 & 0 & 1.0 & 0 & -\frac{L}{2} \\ 0 & 0 & 0 & 1.0 & 0 & \frac{L}{2} \end{bmatrix}$$

The filter updates the state estimate and covariance via the standard Kalman gain calculation:

$$S_k = H_k P_{k|k-1} H_k^T + R$$$$K_k = P_{k|k-1} H_k^T S_k^{-1}$$$$x_{k|k} = x_{k|k-1} + K_k \left( z_k - h(x_{k|k-1}) \right)$$$$P_{k|k} = (I - K_k H_k) P_{k|k-1}$$

## 🛠️ Stream Alignment FSM & Telemetry Protocol

To prevent blocking issues and guarantee packet alignment, `SerialLink` utilizes a C++ Finite State Machine (FSM) parser. It decodes a high-density, **24-byte packed binary payload**:

|   |   |   |   |
|---|---|---|---|
|**Byte Offset**|**Type**|**Field**|**Description**|
|`0`|`uint8_t`|`0x02`|STX (Start of Text Marker)|
|`1 - 4`|`uint32_t`|`timestamp_us`|Microcontroller clock time (μs)|
|`5 - 10`|`int16_t[3]`|`acc_raw`|Accelerometer values ($X, Y, Z$)|
|`11 - 16`|`int16_t[3]`|`gyr_raw`|Gyroscope angular rate ($X, Y, Z$)|
|`17 - 22`|`int16_t[3]`|`mag_raw`|Magnetometer flux ($X, Y, Z$)|
|`23`|`uint8_t`|`0x03`|ETX (End of Text Marker)|

## 💻 Compilation & Execution

### 1. Source Environment

Source the ROS 2 Humble environment first inside your Docker container:

```
source /opt/ros/humble/setup.bash
```

### 2. Build the Package

Run an optimized Release compilation leveraging local CPU vector instruction sets (`-march=native` is applied via CMake for arm64 optimization on Pi 4):

```
cd /root/pi_serial_ws
colcon build --packages-select pi_serial_bridge --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 3. Run the State Estimator Node

Source the newly compiled workspace setup file and launch the publisher:

```
source install/setup.bash
ros2 run pi_serial_bridge pi_sensors_publisher
```
