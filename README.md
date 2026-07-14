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

## Test 2: Hardware Timing Profiling
This branch contains the timing instrumentation for the EKF predict step, alongside the execution scripts and the 10,000-sample test results running directly on the Raspberry Pi.
