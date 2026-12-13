<div align="center">

# Formula AI Simulator

**A CARLA-based simulation bridge for autonomous Formula Student vehicles**

Built on CARLA 0.9.16 and Unreal Engine 4.26, with a ROS 2 interface.

<p>
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2 Humble"/>
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Ubuntu 22.04"/>
  <img src="https://img.shields.io/badge/CARLA-0.9.16-1F6FEB?style=for-the-badge" alt="CARLA 0.9.16"/>
  <img src="https://img.shields.io/badge/Unreal_Engine-4.26-313131?style=for-the-badge&logo=unrealengine&logoColor=white" alt="Unreal Engine 4.26"/>
  <img src="https://img.shields.io/badge/Docker-ready-2496ED?style=for-the-badge&logo=docker&logoColor=white" alt="Docker"/>
  <img src="https://img.shields.io/badge/License-GPLv3-3DA639?style=for-the-badge" alt="License GPLv3"/>
</p>

<p>
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/ARL_dark.png">
    <img src="images/ARL.png" alt="The Autotronics Research Lab, Ain Shams University" height="90">
  </picture>
  &nbsp;&nbsp;&nbsp;&nbsp;
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/asurt_dark.png">
    <img src="images/asurt.png" alt="ASU Racing Team" height="90">
  </picture>
</p>

[Quick Start](#quick-start) •
[Docker](#run-with-docker) •
[Demo](#demo) •
[Citation](#how-to-cite)

</div>

---

## Quick Start

### 1. Download the simulator

```bash
make download_carla_assets
```

### 2. Install the CARLA Python API

```bash
pip3 install thirdparty_lib/carla/carla-0.9.16-cp310-cp310-linux_x86_64.whl
```

### 3. Build the workspace

```bash
make setup_ros2_workspace
```

### 4. Tune the kernel for sensor streaming

```bash
make setup_sensor_kernel
```

Raises the kernel socket buffers, network backlog and IP fragment limits so
high-rate camera and LiDAR streams over DDS are not dropped or throttled. The
target prints each value before and after, asks for `sudo` once, and writes
`/etc/sysctl.d/61-asurt-sensors.conf`, so the settings survive a reboot.
The buffer size defaults to 256 MiB; override it with
`NET_BUF=<bytes> make setup_sensor_kernel`.

> [!IMPORTANT]
> Run this on the host, also when you use Docker: the container shares the
> host's network stack, so it uses the host's kernel settings.

### 5. Run the simulator

```bash
make launch_carla_sim && \
ros2 lifecycle set /ASU_RT_Carla_Telemetry_Node 1 && \
ros2 lifecycle set /ASU_RT_Carla_Telemetry_Node 3
```

> [!TIP]
> Use `make launch_carla_sim_low` for lower rendering quality on weaker GPUs.

---

## Run With Docker

The image is based on ROS 2 Humble (`osrf/ros:humble-desktop`) and ships the
CARLA Python API, CycloneDDS and all build dependencies. The simulator binaries,
sources and config are bind-mounted from the host, so edits on the host are
visible inside the container without rebuilding the image.

### Prerequisites

- Docker with the Compose plugin (`docker compose`) or `docker-compose`.
- An NVIDIA GPU with the
  [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
  installed (the container uses `runtime: nvidia`).
- The simulator assets on the host:

  ```bash
  make download_carla_assets
  ```

- The sensor-streaming kernel settings on the host
  ([step 4](#4-tune-the-kernel-for-sensor-streaming)):

  ```bash
  make setup_sensor_kernel
  ```

### Build and start the container

```bash
make setup_docker
```

This builds the image, starts the `asurt_carla_simulator` container in the
background and waits until the entrypoint has built the ROS 2 workspace. The
container uses host networking, so ROS 2 topics are visible on the host and on
the LAN (CycloneDDS config: [docker/cyclonedds.xml](docker/cyclonedds.xml)).

To use a specific GPU instead of all of them:

```bash
GPUS=0 make setup_docker
```

### Open a shell in the container

```bash
make exec_docker_compose
```

This also runs `xhost +local:root` so the container can open windows on the
host display. Every command below runs inside that shell, from `/asurt`.

### Run the simulator (inside the container)

```bash
make launch_carla_sim
```

Then, from a second container shell (`make exec_docker_compose`), activate the
telemetry node:

```bash
ros2 lifecycle set /ASU_RT_Carla_Telemetry_Node 1 && \
ros2 lifecycle set /ASU_RT_Carla_Telemetry_Node 3
```

### Rebuild after editing sources (inside the container)

> [!NOTE]
> The entrypoint builds the workspace once, on the container's first start.
> Sources are mounted from the host but the build output is not, so rebuild
> after changing code.

```bash
make setup_ros2_workspace
source install/ros_apps/setup.bash
```

### Stop the container

```bash
make down_docker_compose
```

---

## Demo



https://github.com/user-attachments/assets/2e58af26-dad0-4858-b901-fbe0ca09b6b3



---

## How to Cite

If you use this simulator in your research or project, please cite it:

```bibtex
@software{carla_asu_bridge,
  author  = {Abdelghfar, Ebrahim},
  title   = {Formula AI Simulator: A CARLA-based Simulation Bridge for
             Autonomous Formula Student Vehicles},
  year    = {2026},
  url     = {https://github.com/ebrahimabdelghfar/Carla_ASU_Bridge},
  license = {GPL-3.0}
}
```

<details>
<summary>Plain text</summary>

> Ebrahim Abdelghfar, "Formula AI Simulator: A CARLA-based Simulation Bridge for
> Autonomous Formula Student Vehicles," 2026. [Online]. Available:
> https://github.com/ebrahimabdelghfar/Carla_ASU_Bridge

</details>

---

<div align="center">
<sub>Released under the <a href="LICENSE">GPLv3 License</a>.</sub>
</div>
