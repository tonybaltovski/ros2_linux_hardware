# Setup (Raspberry Pi 4, Ubuntu Server 24.04 + ROS 2 Jazzy)

## 1. Flash Ubuntu Server

1. Download [Ubuntu Server 24.04 LTS (64-bit)](https://ubuntu.com/download/raspberry-pi) for Raspberry Pi.
2. Flash the image to a microSD card using the [Raspberry Pi Imager](https://www.raspberrypi.com/software/) or `dd`.
3. Boot the Pi and complete first-login setup (default user `ubuntu`, password `ubuntu`).

## 2. Enable I2C

The Raspberry Pi's I2C bus is disabled by default. Enable it by adding a
device-tree overlay:

```bash
sudo nano /boot/firmware/config.txt
```

Add (or uncomment) under `[all]`:

```
dtparam=i2c_arm=on
```

Reboot:

```bash
sudo reboot
```

After reconnecting, verify the bus exists:

```bash
ls /dev/i2c-*       # expect /dev/i2c-1
```

GPIO requires no firmware change — `/dev/gpiochip0` is present out of the box.

## 3. Install host tools

```bash
sudo apt update
sudo apt install -y i2c-tools libi2c-dev
```

## 4. Set up the workspace

Follow the [shared workspace setup](setup.md) to clone the repository and
grant bus access, then [build the workspace](build.md).

To check connected device addresses, see the
[I2C wiring and troubleshooting guide](../linux_i2c_devices/README.md).
