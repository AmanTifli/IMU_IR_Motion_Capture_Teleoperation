# Setting up RPi5 Subnets for Olive IMUs

This guide explains how to configure two Olive X1 IMUs (Helmet and Controller) with unique subnets for use on a Raspberry Pi 5 running Ubuntu.  
It ensures each IMU is assigned a stable USB interface name and static IP address so that ROS2 topics can be properly broadcast and received.

---

## Why Separate Subnets?

Each Olive IMU operates as a standalone Ethernet device and expects a unique host IP within its own subnet.  
Because both IMUs share the same MAC address and cannot be differentiated by hardware, they cannot coexist on the same subnet without causing address conflicts and packet collisions.  
By assigning each IMU to a distinct subnet (e.g., `192.168.7.x` and `192.168.8.x`), we ensure proper routing and independent ROS2 communication channels.

---

## 1. Pre-Setup: Configure Olive X1 IMUs

Follow the official Olive Robotics documentation:  
[https://olive-robotics.com/docs2/quick-start/](https://olive-robotics.com/docs2/quick-start/)

Use the integrated Web UI to configure each IMU:

| Device | IMU Name | Network IP | Network Mask | Host PC / Gateway |
|:--------|:----------|:------------|:--------------|:------------------|
| Helmet IMU | `oliveimu001` | `192.168.7.1` | `255.255.255.0` | `192.168.7.200` |
| Controller IMU | `oliveimu002` | `192.168.8.2` | `255.255.255.0` | `192.168.8.200` |

---

## 2. Identify USB-Ethernet Interface

Plug in one IMU and run:

```bash
ip link
````

Look for an interface such as `enx0a575b00dfce` (name may vary).
Since both IMUs have the same MAC address, the only reliable way to differentiate them is by the **USB port** they are connected to.

Run:

```bash
udevadm info --attribute-walk --path=/sys/class/net/enx0a575b00dfce | grep KERNELS
```

You’ll get something like:

```
KERNELS=="2-1:1.0"
KERNELS=="2-1"
KERNELS=="usb2"
...
```

The value `KERNELS=="2-1"` is the **USB port ID**. Note this down.

---

## 3. Create Persistent Device Names (udev Rules)

To assign a stable name, create the following rule:

```bash
sudo nano /etc/udev/rules.d/70-imu.rules
```

Add:

```
SUBSYSTEM=="net", ACTION=="add", KERNELS=="2-1", NAME="oliveimu001"
```

Reload and apply:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Replug the IMU and verify it appears as:

```bash
ip link show oliveimu001
```

---

## 4. Configure Static IP with systemd-networkd

Enable the service:

```bash
sudo systemctl enable --now systemd-networkd
```

Create a network configuration for the Helmet IMU:

```bash
sudo nano /etc/systemd/network/10-imu.network
```

Add:

```
[Match]
Name=oliveimu001

[Network]
Address=192.168.7.200/24

[Link]
RequiredForOnline=yes
Unmanaged=no
```

Apply and verify:

```bash
sudo systemctl restart systemd-networkd
ip addr show oliveimu001
ping -c3 192.168.7.1
```

Helmet IMU setup is now complete.

---

## 5. Configure the Controller IMU (oliveimu002)

Repeat steps 2–4 for the Controller IMU.

Example udev rule (different USB port ID):

```
SUBSYSTEM=="net", ACTION=="add", KERNELS=="2-2", NAME="oliveimu002"
```

Example network config (`/etc/systemd/network/11-imu1.network`):

```
[Match]
Name=oliveimu002

[Network]
Address=192.168.8.200/24

[Link]
RequiredForOnline=yes
Unmanaged=no
```

---

## Notes and Best Practices

* Each IMU **must be connected to the same USB port** each time, since port IDs are fixed in the udev rules.
* Both IMUs **must be on separate subnets** to avoid address conflicts.
  Example:

  * Helmet IMU → `192.168.7.x`
  * Controller IMU → `192.168.8.x`
* The **Host PC/Gateway** address in each IMU’s web UI must match the static IP on the Pi:

  * Helmet → `192.168.7.200`
  * Controller → `192.168.8.200`
* ROS2 topics from each IMU will be broadcast within their respective subnet domains.

---

## 6. Verification: Check ROS2 Topics

After both IMUs are configured and connected, verify communication by listing ROS2 topics:

```bash
ros2 topic list
```

The expected output should include data streams from both IMUs (assuming helmet IMU ID was set to id001 and controller was id002):

```
/olive/imu/id001/acceleration
/olive/imu/id001/ahrs
/olive/imu/id001/magneticfield
/olive/imu/id001/mpu
/olive/imu/id001/odom
/olive/imu/id001/pose
/olive/imu/id001/status
/olive/imu/id001/temperature
/olive/imu/id001/velocity
/olive/imu/id002/acceleration
/olive/imu/id002/ahrs
/olive/imu/id002/magneticfield
/olive/imu/id002/mpu
/olive/imu/id002/odom
/olive/imu/id002/pose
/olive/imu/id002/status
/olive/imu/id002/temperature
/olive/imu/id002/velocity
/parameter_events
/rosout
/tf
```

If both `/olive/imu/id001/*` and `/olive/imu/id002/*` topics appear, your subnet and IMU setup are correct.

---

## Final Configuration Summary

**Udev rules (`/etc/udev/rules.d/70-imu.rules`):**

```
SUBSYSTEM=="net", ACTION=="add", KERNELS=="2-1", NAME="oliveimu001"
SUBSYSTEM=="net", ACTION=="add", KERNELS=="2-2", NAME="oliveimu002"
```

**Network configurations:**

* `/etc/systemd/network/10-imu.network` → Helmet IMU
* `/etc/systemd/network/11-imu1.network` → Controller IMU

---

Both IMUs should now consistently appear as `oliveimu001` and `oliveimu002` with static IPs across reboots, and ROS2 topics should broadcast reliably across their dedicated subnets.
