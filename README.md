# ros2_linux_hardware

ROS 2 packages for talking to I2C devices and GPIO lines on Linux, built around
the kernel's `/dev/i2c-N` and `/dev/gpiochipN` character-device interfaces.
The IIO package also reads Linux IIO sysfs and character devices. Tested on a
Raspberry Pi 4 running Ubuntu Server 24.04 + ROS 2 Jazzy.

## Packages

| Package | Description |
|---------|-------------|
| [`linux_gpio_interface`](linux_gpio_interface/README.md) | Thread-safe C++ wrapper around the Linux GPIO character-device (`/dev/gpiochipN`) interface. |
| [`linux_i2c_demos`](linux_i2c_demos/README.md) | Example ROS 2 nodes that use the device drivers. |
| [`linux_i2c_devices`](linux_i2c_devices/README.md) | Device drivers built on the I2C interface — LCM1602 LCD, SSD1306 OLED, PCA9685 PWM, HMC6343 compass, BMI160 IMU. |
| [`linux_i2c_interface`](linux_i2c_interface/) | Thread-safe C++ wrapper around the Linux I2C `/dev` interface. |
| [`linux_i2c_ros2_control`](linux_i2c_ros2_control/README.md) | `ros2_control` plugins for BMI160, HMC6343, PCA9685, and Linux GPIO. |
| [`linux_iio_devices`](linux_iio_devices/README.md) | ROS 2 sensor nodes using the Linux Industrial I/O subsystem. |

## Setup

- [Shared workspace setup](docs/setup.md)
- [Build the workspace](docs/build.md)
- [Raspberry Pi 4 setup](docs/raspberry-pi.md)
- [NVIDIA Jetson setup](docs/jetson.md)

## Docker

A multi-arch Dockerfile (linux/amd64, linux/arm64) is provided at the
repository root. Prebuilt images are published to GitHub Container Registry by
the [`docker`](.github/workflows/docker.yaml) workflow on every push to `main`
and on tags `v*`:

```
ghcr.io/tonybaltovski/ros2_linux_hardware:latest
ghcr.io/tonybaltovski/ros2_linux_hardware:main
```

### Pull and run on a Raspberry Pi

```bash
docker pull ghcr.io/tonybaltovski/ros2_linux_hardware:latest

docker run --rm -it \
  --device=/dev/i2c-1 \
  --device=/dev/gpiochip0 \
  --group-add "$(getent group i2c | cut -d: -f3)" \
  --group-add "$(getent group gpio | cut -d: -f3)" \
  --network host \
  ghcr.io/tonybaltovski/ros2_linux_hardware:latest \
  ros2 run linux_i2c_demos pca9685_servo_control
```

- `--device=` exposes each bus to the container (no `--privileged` needed).
- `--group-add` injects the host's GIDs so the (non-root) container user can
  open the device nodes regardless of how the upstream ROS image was built.
- `--network host` is the simplest way to let DDS discovery reach other ROS 2
  nodes on the LAN.

### Build locally

```bash
docker build -t ros2_linux_hardware .
```

For a cross-build from x86 to arm64 (uses qemu, slow):

```bash
docker buildx create --use --name multi
docker buildx build --platform linux/arm64 -t ros2_linux_hardware:arm64 --load .
```

## License

Apache 2.0 — see [LICENSE](LICENSE) for details.
