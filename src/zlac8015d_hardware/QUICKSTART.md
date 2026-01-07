# 🚀 Hızlı Başlangıç - ZLAC8015D DiffDrive

## 1️⃣ Gerekli Paketleri Yükle

```bash
sudo apt-get install libmodbus-dev
sudo apt-get install ros-humble-controller-manager \
                     ros-humble-diff-drive-controller \
                     ros-humble-joint-state-broadcaster \
                     ros-humble-robot-state-publisher
```

## 2️⃣ Serial Port İzinleri (İlk Kez)

```bash
sudo usermod -a -G dialout $USER
# Sonra terminal'i kapatıp tekrar aç
```

## 3️⃣ Derle

```bash
cd ~/ros2_ws  # veya workspace'iniz
colcon build --packages-select zlac8015d_hardware
source install/setup.bash
```

## 4️⃣ Robotu Başlat

```bash
ros2 launch zlac8015d_hardware robot_launch.py port_name:=/dev/ttyUSB0
```

**Not:** `/dev/ttyUSB0` yerine kendi serial port'unu yaz (örn: `/dev/ttyUSB1`)

## 5️⃣ Robotu Kontrol Et

Yeni bir terminal aç:

```bash
# İleri git (0.5 m/s)
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Dön (0.5 rad/s)
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"

# Dur
ros2 topic pub /diffdrive_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

## 📊 Durum Kontrolü

```bash
# Joint states
ros2 topic echo /joint_states

# Odometry
ros2 topic echo /diffdrive_controller/odom

# Controller durumu
ros2 control list_controllers
```

## ⚙️ Yapılandırma

Robot ölçülerini değiştirmek için:
- `config/diffdrive_controller.yaml` → `wheel_separation` ve `wheels_radius`
- `robot.urdf.xacro` → Hardware parametreleri

## 🔧 Sorun Giderme

**Serial port bulunamıyor:**
```bash
ls -l /dev/ttyUSB*
```

**Controller bulunamıyor:**
```bash
ros2 pkg list | grep diff
```

**Permission denied:**
```bash
sudo chmod 666 /dev/ttyUSB0
```

