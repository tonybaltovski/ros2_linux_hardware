# linux_i2c_demos

## Screen — display string messages

A single node supports both the LCM1602 LCD and SSD1306 OLED, selected via the
`display_type` parameter.

```bash
# LCM1602 LCD (default)
ros2 run linux_i2c_demos screen_from_str_topic

# SSD1306 OLED
ros2 run linux_i2c_demos screen_from_str_topic --ros-args \
  -p display_type:=ssd1306 -p device_id:=60
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `display_type` | `lcm1602` | `lcm1602`, `ssd1306`, or `mock` |
| `i2c_bus` | `1` | I2C bus number |
| `device_id` | `0x27` | 7-bit I2C address; use `60` (`0x3C`) for a typical SSD1306 |
| `rows` | `4` | Number of rows for lcm1602 or mock |
| `columns` | `20` | Number of columns for lcm1602 or mock |

Publish a message:

```bash
ros2 topic pub /screen_from_str_topic/input std_msgs/msg/String "{data: 'Hello, Pi!'}"
```

## Screen — display ROS log output

```bash
ros2 run linux_i2c_demos screen_rosout_logger
```

Accepts the same `display_type`, `i2c_bus`, `device_id`, `rows`, `columns`
parameters as above, plus:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `min_logger_level` | `20` (INFO) | Minimum `rcl_interfaces/Log` level to display |

All log messages at or above the configured level scroll upward on the screen.

### Mock screens

Both screen nodes support `display_type:=mock`; no I2C device is opened.
The configured rows and columns form a text display published as a
`std_msgs/msg/String` on the node's `~/mock_display` topic. Each row is
separated by a newline; redraws can publish intermediate frames. Run these
commands in separate terminals:

```bash
ros2 launch linux_i2c_demos screen_from_str_topic.launch.py display_type:=mock
ros2 topic echo /screen_from_str_topic/mock_display
ros2 topic pub --once /screen_from_str_topic/input std_msgs/msg/String "{data: 'Hello, Pi!'}"
```

For log output instead, launch `screen_rosout_logger.launch.py display_type:=mock`
and echo `/screen_rosout_logger/mock_display`.

## PCA9685 — servo control

```bash
ros2 run linux_i2c_demos pca9685_servo_control
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `i2c_bus` | `1` | I2C bus number |
| `device_id` | `0x40` | PCA9685 I2C address |
| `pwm_frequency` | `50.0` | PWM frequency in Hz |

Send throttle commands (one value per channel, normalised to [-1.0, +1.0]):

```bash
ros2 topic pub /pca9685_servo_control/servo_commands \
  std_msgs/msg/Float64MultiArray "{data: [-1.0, 0.0, 1.0]}"
```

Values are clamped to [-1.0, +1.0] and mapped to the default 1.0–2.0 ms
pulse-width range (standard hobby servo):

- **-1.0** (1.0 ms) → one extreme
- **0.0**  (1.5 ms) → centre
- **+1.0** (2.0 ms) → other extreme

The midpoint is not necessarily a safe stop for an ESC. Disconnect motor power
for bench testing; this demo has no command timeout or independent watchdog.

## HMC6343 — compass publisher

```bash
ros2 run linux_i2c_demos hmc6343_publisher
```

Publishes orientation and heading data from the HMC6343.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `i2c_bus` | `1` | I2C bus number |
| `device_id` | `0x19` | HMC6343 I2C address |
| `publish_rate` | `10.0` Hz | Output rate; chip max is 10 Hz |
| `frame_id` | `hmc6343` | `frame_id` stamped on messages |

## BMI160 — IMU publisher

```bash
ros2 run linux_i2c_demos bmi160_publisher
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `i2c_bus` | `1` | I2C bus number |
| `device_id` | `0x68` | `0x68` (SDO low) or `0x69` (SDO high) |
| `publish_rate` | `100.0` Hz | Output rate (chip ODR defaults to 100 Hz) |
| `accel_range_g` | `2` | One of `{2, 4, 8, 16}` |
| `gyro_range_dps` | `2000` | One of `{125, 250, 500, 1000, 2000}` |
| `frame_id` | `bmi160` | `frame_id` stamped on messages |
