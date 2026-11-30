# linux_i2c_devices

Device drivers for I2C peripherals. See the [workspace setup](../docs/setup.md) and [demo nodes](../linux_i2c_demos/README.md).

## Supported devices

- **LCM1602** — HD44780-compatible LCD with PCF8574 expander (default `0x27`).
- **SSD1306** — 128×64 OLED (default `0x3C`).
- **PCA9685** — 16-channel, 12-bit PWM controller (default `0x40`).
- **HMC6343** — 3-axis tilt-compensated compass (default `0x19`).
- **BMI160** — accelerometer and gyroscope (default `0x68`, `0x69` if SDO is high).

## Wiring

The following tables are for the Raspberry Pi 4. For Jetson, see
[Jetson I2C wiring](#jetson-i2c-wiring).

Check device I/O and I2C pull-up voltages before connecting; some 5 V LCD
backpacks need level shifting for 3.3 V hosts.

### LCM1602 LCD

| LCD Pin | Pi Pin |
|---------|--------|
| GND | GND (Pin 6) |
| VCC | 5V (Pin 2) |
| SDA | GPIO 2 / SDA1 (Pin 3) |
| SCL | GPIO 3 / SCL1 (Pin 5) |

### SSD1306 OLED

| OLED Pin | Pi Pin |
|----------|--------|
| GND | GND (Pin 6) |
| VCC | 3.3V (Pin 1) |
| SDA | GPIO 2 / SDA1 (Pin 3) |
| SCL | GPIO 3 / SCL1 (Pin 5) |

### PCA9685 PWM Board

| PCA9685 Pin | Pi Pin |
|-------------|--------|
| GND | GND (Pin 6) |
| VCC | 3.3V (Pin 1) |
| SDA | GPIO 2 / SDA1 (Pin 3) |
| SCL | GPIO 3 / SCL1 (Pin 5) |
| V+  | External servo power supply (5–6 V) |

> **Note:** The PCA9685 V+ terminal is the servo power rail and must be connected
> to an external supply — do **not** power servos from the Pi's 5V pin.

## Jetson I2C wiring

Find the SDA, SCL, ground, and suitable power pins in the pinout for your
specific Jetson carrier board. Configure the header for I2C if necessary as
described in the [Jetson setup](../docs/jetson.md). Connect SDA
to SDA, SCL to SCL, and ground to ground.

Check the board's I/O voltage and the peripheral's supply and pull-up
voltages before connecting it. In particular, some 5 V LCD backpacks pull SDA
and SCL up to 5 V; use appropriate level shifting where needed. A similar
40-pin connector does not guarantee electrical compatibility. Use a separate,
appropriately rated supply for PCA9685 servo power and connect its ground to
the signal ground.

Use the carrier-board documentation and adapter information to identify the
bus connected to the selected header pins. Bus numbering varies; do not
assume `/dev/i2c-1`.

Set the demo node's `i2c_bus` parameter to that bus number, or configure the
corresponding ros2_control hardware or launch argument. The BMI160 ros2_control
demo's bus is set in its xacro.

## Finding I2C devices

List the available I2C adapters:

```bash
i2cdetect -l
ls -l /dev/i2c-*
```

If probing is safe for every device on the selected bus, check for the expected
address with `i2cdetect -y BUS_NUMBER`. I2C probing can disturb some devices;
consult their documentation first.

## Troubleshooting

| Problem | Solution |
|---------|----------|
| `Could not open: /dev/i2c-N` | Confirm the bus number and that I2C is enabled. On Raspberry Pi, check `/boot/firmware/config.txt` and reboot; on Jetson, check the board's pinmux and device tree. |
| Permission denied on `/dev/i2c-N` | Add your user to the `i2c` group and install the udev rule; see [bus permissions](../docs/setup.md#bus-permissions). Log out and back in. |
| `i2cdetect` shows no devices | Check the selected bus and wiring; SDA/SCL may be swapped, or the device may need a pull-up resistor. |
| SSD1306 screen is blank after init | Ensure `display()` is called (the node does this via `print_msg`). Verify address with `i2cdetect`. |
| `Failed to set device` | If safe for the devices on the bus, verify the address with `i2cdetect -y BUS_NUMBER` and update `device_id`. |
| PCA9685 servos do not move | Ensure external power is connected to the V+ terminal. |
