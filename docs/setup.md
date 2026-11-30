# Workspace setup

## Clone the repository

```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/tonybaltovski/ros2_linux_hardware.git \
  ~/ros2_ws/src/ros2_linux_hardware
cd ~/ros2_ws/src/ros2_linux_hardware
```

Skip the clone if the repository is already in your workspace; adjust the
paths below if it is not under `~/ros2_ws/src`.

## Bus permissions

Run these commands from the repository root to install the included udev rules
and allow members of the `i2c` and `gpio` groups to access the device nodes:

```bash
sudo groupadd -f i2c
sudo usermod -aG i2c $USER
sudo cp linux_i2c_interface/debian/udev /etc/udev/rules.d/60-linux-i2c-interface.rules
sudo groupadd -f gpio
sudo usermod -aG gpio $USER
sudo cp linux_gpio_interface/debian/udev /etc/udev/rules.d/60-linux-gpio-interface.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Log out and back in, or start a fresh login shell without rebooting:

```bash
su - "$USER"
id -nG
```

Confirm that both `i2c` and `gpio` appear. You may need to source your ROS
environment again in the new shell.

See [Build the workspace](build.md) for dependency installation and building.
