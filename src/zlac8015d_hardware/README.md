# ZLAC8015D Hardware Interface for ROS2 Control

ROS2 Control hardware interface for ZLAC8015D Dual Channel Servo Driver using Modbus RTU over RS485.

## Features

- ✅ Full ROS2 Control SystemInterface implementation
- ✅ Modbus RTU communication via libmodbus
- ✅ Velocity control mode
- ✅ Encoder feedback (position and velocity)
- ✅ Synchronous motor control (prevents drift)
- ✅ DiffDrive controller integration

## Dependencies

### System Dependencies

```bash
sudo apt-get install libmodbus-dev
```

### ROS2 Dependencies

- `rclcpp`
- `hardware_interface`
- `pluginlib`
- `rclcpp_lifecycle`
- `controller_manager`
- `diff_drive_controller`
- `joint_state_broadcaster`
- `robot_state_publisher`

Install ROS2 Control controllers:

```bash
sudo apt-get install ros-humble-controller-manager \
                     ros-humble-diff-drive-controller \
                     ros-humble-joint-state-broadcaster \
                     ros-humble-robot-state-publisher
```

## Building

```bash
cd ~/ros2_ws  # or your workspace
colcon build --packages-select zlac8015d_hardware
source install/setup.bash
```

## Configuration

### Hardware Parameters

Edit `robot.urdf.xacro` or your URDF file to configure hardware parameters:

```xml
<ros2_control name="ZLAC8015D" type="system">
  <hardware>
    <plugin>zlac8015d_hardware/ZLAC8015DHardware</plugin>
    <param name="port_name">/dev/ttyUSB0</param>
    <param name="baud_rate">115200</param>
    <param name="slave_id">1</param>
    <param name="wheel_radius">0.1</param>
    <param name="encoder_resolution">4096</param>
  </hardware>
  <joint name="left_wheel_joint">
    <command_interface name="velocity">
      <param name="min">-10</param>
      <param name="max">10</param>
    </command_interface>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="right_wheel_joint">
    <command_interface name="velocity">
      <param name="min">-10</param>
      <param name="max">10</param>
    </command_interface>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

### Controller Configuration

Edit `config/diffdrive_controller.yaml` to match your robot:

- `wheel_separation`: Distance between wheels (meters)
- `wheels_per_radius`: Wheel radius (meters)
- `publish_rate`: Controller update rate (Hz)

## Usage

### Launch Robot with DiffDrive Controller

```bash
ros2 launch zlac8015d_hardware robot_launch.py port_name:=/dev/ttyUSB0
```

### Control Robot with cmd_vel

```bash
# Move forward
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Rotate
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"

# Stop
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### Check Topics

```bash
# Joint states
ros2 topic echo /joint_states

# Odometry
ros2 topic echo /diffdrive_controller/odom

# Controller status
ros2 topic echo /diffdrive_controller/controller_state
```

### Manual Controller Management

```bash
# List controllers
ros2 control list_controllers

# Load controller manually
ros2 control load_controller diffdrive_controller

# Activate controller
ros2 control set_controller_state diffdrive_controller active

# Deactivate controller
ros2 control set_controller_state diffdrive_controller inactive
```

## Register Map

The driver uses the official ZLAC8015D Modbus RTU register map:

### Control Registers (Write)
- `0x200E`: Control Mode (3 = Velocity Mode)
- `0x200D`: Control Word (0x00 = Disable, 0x06 = Enable)
- `0x203A`: Set Target Velocity Left (0.1 RPM unit)
- `0x203B`: Set Target Velocity Right (0.1 RPM unit)

### Feedback Registers (Read)
- `0x20AB`: Left Motor Velocity (0.1 RPM unit)
- `0x20AC`: Right Motor Velocity (0.1 RPM unit)
- `0x2029/0x202A`: Encoder Count Left (32-bit)
- `0x202B/0x202C`: Encoder Count Right (32-bit)

## Troubleshooting

### Permission Denied on Serial Port

```bash
sudo usermod -a -G dialout $USER
# Log out and log back in
```

### Controller Not Found

Make sure diff_drive_controller is installed:

```bash
sudo apt-get install ros-humble-diff-drive-controller
```

### No Response from Motor

1. Check serial port: `ls -l /dev/ttyUSB*`
2. Verify baud rate (default: 115200)
3. Check Modbus slave ID (default: 1)
4. Verify RS485 connection

### Check Hardware Interface Status

```bash
ros2 topic echo /controller_manager/controller_manager_state
```

## License

Apache-2.0

