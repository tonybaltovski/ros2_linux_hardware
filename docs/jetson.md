# Setup (NVIDIA Jetson)

The I2C and GPIO character-device interfaces can also be used on Jetson Linux.
Jetson hardware has not been tested with this workspace. Header pins, pinmux,
I2C bus numbers, GPIO chips, and line offsets depend on the Jetson module,
carrier board, and JetPack release; do not assume the Raspberry Pi defaults
apply. The GPIO interface requires kernel support for the GPIO character
device v2 API.

1. Install JetPack and a ROS 2 distribution compatible with its Ubuntu release.
   For example, JetPack 6.2 uses Ubuntu 22.04; JetPack 7 uses Ubuntu 24.04.
   This workspace has been tested with Jazzy on Ubuntu 24.04, not with every
   JetPack/ROS combination.
2. Consult the pinout and electrical specifications for your exact carrier
   board. On supported developer kits, use
   [NVIDIA Jetson-IO](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/HR/ConfiguringTheJetsonExpansionHeaders.html)
   to inspect and, if necessary, configure header pins for I2C or GPIO:

   ```bash
   sudo /opt/nvidia/jetson-io/jetson-io.py
   ```

   Save changes and reboot as prompted. Jetson-IO support and pin configuration
   options vary by board and JetPack release; custom carrier boards may require
   a board-specific device tree and pinmux.
3. Install inspection tools:

   ```bash
   sudo apt update
   sudo apt install -y i2c-tools libi2c-dev gpiod
   ```

4. Follow the [shared workspace setup](setup.md) to clone the repository and
   grant bus access, then [build the workspace](build.md).
5. Identify the header's I2C adapter and the GPIO chip and line offsets using
   the [Jetson I2C](../linux_i2c_devices/README.md#jetson-i2c-wiring) and
   [Jetson GPIO](../linux_gpio_interface/README.md#jetson-gpio-wiring) guides.
   Configure each demo or hardware plugin with those values.
