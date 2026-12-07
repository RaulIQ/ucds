# ucds
UAV Companion Diagnostics System — a ROS 2-based platform for UAV telemetry monitoring, state estimation analysis, diagnostics, and software integration testing.

## Docker development environment

Use Docker Engine with the Compose plugin on Linux, or Docker Desktop on macOS and Windows. On Windows, use Linux container mode. See the [Docker Compose installation guide](https://docs.docker.com/compose/install/).

From the root of a fresh checkout, build the ROS 2 Jazzy image and open a development shell.

```sh
docker compose build dev
docker compose run --rm dev
```

In the container, run `ros2 --help` to verify that the ROS 2 CLI is available.
Compose mounts the local checkout at `/workspace/ucds`, so edits on the host are visible in the container immediately.

## Build the ROS 2 workspace

The repository root is the workspace, and `src/` contains the `ucds_diagnostics` package. From `/workspace/ucds` inside the development container, build the workspace and confirm that ROS 2 can find the package.

```bash
colcon build
source install/setup.bash
ros2 pkg prefix ucds_diagnostics
```

## Run the mock IMU publisher

The node publishes synthetic data for a stationary IMU at 100 Hz on `/imu/data`.
From `/workspace/ucds` inside the development container, build and run it.

```bash
colcon build --packages-select ucds_diagnostics
source install/setup.bash
ros2 run ucds_diagnostics mock_imu_publisher
```

In a second terminal in the same container, run the following command and check
that it prints `sensor_msgs/msg/Imu` messages with frame `imu_link`.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /imu/data
```
