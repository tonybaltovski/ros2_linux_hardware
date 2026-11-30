# linux_gpio_interface

Thread-safe access to GPIO lines exposed by Linux character devices. See the
[workspace setup](../docs/setup.md) and
[ros2_control GPIO demo](../linux_i2c_ros2_control/README.md#gpio--via-gpio_command_controller).

## GPIO header wiring

The default GPIO demo uses BCM 17 as an output (LED) and BCM 27 as an input
(button). Pi 40-pin header reference:

| Signal | BCM | Pi Pin |
|--------|-----|--------|
| LED out | 17 | Pin 11 |
| Button in | 27 | Pin 13 |
| GND | — | Pin 9 / 14 / 20 / 25 / 30 / 34 / 39 |
| 3.3V | — | Pin 1 / 17 |

Wire the button between BCM 27 and GND; the demo enables an internal pull-up.

## Jetson GPIO wiring

Use the pinout and electrical specifications for the exact Jetson module and
carrier board. Configure the chosen pins as GPIO with the appropriate pinmux
and reboot if needed; see the [Jetson setup](../docs/jetson.md).
The kernel must support the GPIO character device v2 API.
Do not connect a voltage outside the pin's specified range, and use a
current-limiting resistor with an LED.

Inspect the available GPIO chips and lines:

```bash
ls -l /dev/gpiochip*
gpioinfo
```

Use the board's pinout and line names to map each physical header pin to a
`gpiochipN` and a line offset. Where available, `gpiofind LINE_NAME` can help;
verify the result against the board documentation. A chip-relative offset is
not a physical header pin number, Raspberry Pi BCM number, or legacy global
GPIO number. Check that the selected lines are not already in use.

The [GPIO demo](../linux_i2c_ros2_control/README.md#gpio--via-gpio_command_controller)
uses one chip for both lines. After identifying two suitable lines on that
same chip, replace the placeholders:

```bash
ros2 launch linux_i2c_ros2_control gpio_ros2_control.launch.py \
  chip:=/dev/gpiochipN led_line:=LED_OFFSET button_line:=BUTTON_OFFSET
```

The demo requests a pull-up for the button. If the Jetson kernel or pinmux
does not support that request, configure a suitable external pull resistor and
change the button's `bias` in the demo URDF to `as_is`, then rebuild. For lines
on different chips, define separate hardware components rather than using this
single-chip demo unchanged. Do not drive an output until its wiring and
initial state have been verified.

## Troubleshooting

| Problem | Solution |
|---------|----------|
| `Could not open: /dev/gpiochip0` | Verify the chip exists with `ls /dev/gpiochip*`. |
| Permission denied | Add the user to the `gpio` group and install the udev rule. |
| GPIO request fails with `EBUSY` | Another process is holding the line. Stop it and retry. |
| GPIO input always reads 0 or 1 | Configure an appropriate bias or wire an external pull resistor. |
