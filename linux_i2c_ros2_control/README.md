# linux_i2c_ros2_control

## PCA9685 — normalized PWM outputs (bench testing only)

`linux_i2c_ros2_control/Pca9685PwmSystem` exposes one to sixteen GPIO command
interfaces named `<gpio>/normalized`. Commands are in `[-1, 1]`; the plugin
maps them to configured minimum, center and maximum pulse widths.
This is a hardware interface only: it does not accept `cmd_vel`, estimate
thrust or implement an ESC arming sequence.

All parameters are required. Set `i2c_bus`, decimal `device_id`, and
`pwm_frequency` under `<hardware>`. Declare one to sixteen `<gpio>` elements,
each with a single `<command_interface name="normalized"/>` and these parameters:

- `channel`: distinct PCA9685 channel number, 0–15.
- `min_pulse_us`, `center_pulse_us`, `max_pulse_us`: calibrated pulse
  widths in microseconds, in strictly increasing order.

For example, replace every placeholder below with the values for your setup:

```xml
<ros2_control name="pwm_outputs" type="system">
  <hardware>
    <plugin>linux_i2c_ros2_control/Pca9685PwmSystem</plugin>
    <param name="i2c_bus">BUS</param>
    <param name="device_id">DECIMAL_ADDRESS</param>
    <param name="pwm_frequency">FREQUENCY_HZ</param>
  </hardware>
  <gpio name="channel_a">
    <command_interface name="normalized"/>
    <param name="channel">A_CHANNEL</param>
    <param name="min_pulse_us">A_MIN</param>
    <param name="center_pulse_us">A_NEUTRAL</param>
    <param name="max_pulse_us">A_MAX</param>
  </gpio>
  <gpio name="channel_b">
    <command_interface name="normalized"/>
    <param name="channel">B_CHANNEL</param>
    <param name="min_pulse_us">B_MIN</param>
    <param name="center_pulse_us">B_NEUTRAL</param>
    <param name="max_pulse_us">B_MAX</param>
  </gpio>
</ros2_control>
```

The PWM frequency must be 24–1526 Hz and the maximum pulse must fit within
the actual PCA9685 PWM period. A zero command produces the configured center
pulse; negative and positive commands interpolate independently toward the
minimum and maximum. Timing uses the nominal 25 MHz PCA9685 oscillator; check
and calibrate the actual pulse widths with a suitable instrument. Activation
initializes the PCA9685 and sends center pulses;
deactivation attempts to stop pulses on the configured channels. Initialization also
affects the other PCA9685 channels, so dedicate the device to this interface.

**Disconnect ESCs and motor power during bench tests.** This interface has no
command timeout, explicit ESC arming sequence, or hardware watchdog. Stopping
pulses is not necessarily safe for a particular ESC, and I2C failure or process
termination can leave the PCA9685 generating its last output. Do not use it to
operate a vessel without ESC-specific configuration and an independent
watchdog or motor-power cutoff. Verify signal behavior on a bench first.

## HMC6343 compass

`linux_i2c_ros2_control/Hmc6343SensorHardware` is a synchronous sensor plugin.
Declare one sensor with `yaw` and `sample_time_seconds` state interfaces:

```xml
<ros2_control name="compass" type="sensor">
  <hardware>
    <plugin>linux_i2c_ros2_control/Hmc6343SensorHardware</plugin>
    <param name="i2c_bus">BUS</param>
    <param name="device_id">DECIMAL_ADDRESS</param>
    <param name="magnetic_declination_rad">DECLINATION_RADIANS</param>
  </hardware>
  <sensor name="compass">
    <state_interface name="yaw"/>
    <state_interface name="sample_time_seconds"/>
  </sensor>
</ros2_control>
```

Replace each placeholder with values for your setup. Declination is east-positive.
The yaw state is true-north ENU yaw in radians: east is zero and
counterclockwise is positive. The sample time is in seconds from the same
process's steady clock. Failed reads invalidate both states. The device's
maximum measurement rate is 10 Hz; I2C transactions can block the control
loop. Calibrate the compass and verify its mounting and declination.

## BMI160 — IMU via `imu_sensor_broadcaster`

```bash
ros2 launch linux_i2c_ros2_control bmi160_imu_broadcaster.launch.py
```

Loads a `ros2_control` `SensorInterface` for the BMI160 and spawns
`imu_sensor_broadcaster`, which publishes `sensor_msgs/msg/Imu` on
`/imu_broadcaster/imu`.
Configure the I2C address and full-scale ranges via the URDF
[`bmi160_demo.urdf.xacro`](urdf/bmi160_demo.urdf.xacro).

For interactive testing without an IMU:

```bash
ros2 launch linux_i2c_ros2_control bmi160_imu_broadcaster.launch.py mock_hardware:=true
ros2 topic pub --once /mock_imu_input/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.2, 0.0, 0.0, 9.81]}"
ros2 topic echo /imu_broadcaster/imu
```

The array sets quaternion x/y/z/w, angular velocity x/y/z, then linear
acceleration x/y/z. The mock does not produce real sensor data or a valid
steady-clock sample timestamp.

## GPIO — via `gpio_command_controller`

```bash
ros2 launch linux_i2c_ros2_control gpio_ros2_control.launch.py
```

Loads a generic Linux GPIO `SystemInterface` and spawns
`gpio_controllers/GpioCommandController`. Default URDF
[`raspi_gpio.urdf.xacro`](urdf/raspi_gpio.urdf.xacro)
exposes one output (`led`, BCM 17) and one input (`button`, BCM 27, pull-up).
These defaults are for Raspberry Pi; for Jetson pin mapping and configuration,
see the [Jetson GPIO guide](../linux_gpio_interface/README.md#jetson-gpio-wiring).

Launch arguments:

| Argument | Default | Description |
|----------|---------|-------------|
| `chip` | `/dev/gpiochip0` | GPIO chip device path |
| `led_line` | `17` | Line offset for the LED |
| `button_line` | `27` | Line offset for the button |
| `mock_hardware` | `false` | Use a software GPIO system instead of a chip |

To drive the mock button input while observing the normal GPIO controller:

```bash
ros2 launch linux_i2c_ros2_control gpio_ros2_control.launch.py mock_hardware:=true
ros2 topic pub --once /mock_button_input/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"
ros2 topic echo /gpio_command_controller/gpio_states
```

The ordinary GPIO command controller still drives the mock LED output.

URDF schema (per `<gpio>`):

- `<param name="line">N</param>` — line offset on the chip (required).
- `<param name="direction">input|output</param>` — required.
- `<param name="initial_value">0|1</param>` — output only, default `0`.
- `<param name="bias">as_is|disabled|pull_up|pull_down</param>` — input only, default `as_is`.
- `<param name="drive">push_pull|open_drain|open_source</param>` — output only, default `push_pull`.

Hardware-level params:

- `<param name="chip">/dev/gpiochip0</param>` (default).
