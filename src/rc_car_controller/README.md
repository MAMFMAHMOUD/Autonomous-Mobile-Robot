# RC Car Controller — ROS2 Package

## المخطط العام

```
┌─────────────────────────────────────────────────────────────────┐
│                        Raspberry Pi (ROS2)                       │
│                                                                   │
│  RC Receiver                                                      │
│  (GPIO 18/23/24) ──→ [rc_reader_node]                            │
│                              │ /rc_car/rc_cmd_vel                │
│                              ↓                                    │
│                    [mode_manager_node] ←── /cmd_vel (Nav2)       │
│                              │ /rc_car/motor_cmd                 │
│                              ↓                                    │
│                    [serial_bridge_node]                           │
│                              │ /dev/ttyUSB0 (USB)                │
└──────────────────────────────┼──────────────────────────────────┘
                               ↓
                    ┌─────────────────┐
                    │   ESP32         │
                    │  Motor Driver   │
                    │  (L298N)        │
                    └─────────────────┘
```

## المود Switch

```
مفتاح على الـ Remote (CH5) ─────→ GPIO 24 على RPi
                                        ↓
                               rc_reader_node يكشفه
                                        ↓
                            /rc_car/mode_switch (Bool)
                                        ↓
                              mode_manager_node
                             /     \
                           RC       AUTO
                           ↓         ↓
                      RC signals   Nav2 /cmd_vel
```

## التثبيت

```bash
# 1. انسخ الـ package في workspace
cd ~/ros2_ws/src
git clone <repo> rc_car_controller

# 2. ثبّت dependencies
sudo apt install python3-pigpio
sudo pigpiod          # شغّل الـ daemon (أو أضفه في /etc/rc.local)
pip3 install pyserial

# 3. ابني
cd ~/ros2_ws
colcon build --packages-select rc_car_controller
source install/setup.bash

# 4. أعطِ صلاحيات الـ serial port
sudo usermod -aG dialout $USER
# logout وlogin مرة تانية
```

## تشغيل الـ Package

```bash
# تشغيل عادي
ros2 launch rc_car_controller car_controller.launch.py

# لو الـ ESP32 على port تاني
ros2 launch rc_car_controller car_controller.launch.py serial_port:=/dev/ttyACM0

# ابدأ في AUTO mode مباشرة
ros2 launch rc_car_controller car_controller.launch.py initial_mode:=1
```

## تحويل المود يدوياً

```bash
# من RC لـ AUTO (ييجي من Nav2)
ros2 service call /rc_car/set_mode std_srvs/srv/SetBool "{data: true}"

# من AUTO لـ RC
ros2 service call /rc_car/set_mode std_srvs/srv/SetBool "{data: false}"
```

## مراقبة الحالة

```bash
# شوف المود الحالي
ros2 topic echo /rc_car/current_mode

# شوف الأوامر اللي بتوصل للـ ESP32
ros2 topic echo /rc_car/motor_cmd

# شوف إشارة الـ RC
ros2 topic echo /rc_car/rc_cmd_vel

# شوف حالة الـ ESP32
ros2 topic echo /rc_car/esp32_status
```

## الـ Nav2 Integration

الـ package بيستقبل `/cmd_vel` اللي Nav2 بيبعت فيه تلقائياً.
لتشغيل Nav2 مع الـ package:

```bash
# 1. شغّل الـ package أول
ros2 launch rc_car_controller car_controller.launch.py

# 2. حوّل لـ AUTO mode
ros2 service call /rc_car/set_mode std_srvs/srv/SetBool "{data: true}"

# 3. شغّل Nav2 (بعدين بعت goal عادي)
ros2 launch nav2_bringup navigation_launch.py
```

في الـ Nav2 config (`nav2_params.yaml`)، تأكد إن controller server بيبعت على `/cmd_vel`:
```yaml
controller_server:
  ros__parameters:
    cmd_vel_topic: /cmd_vel   # ده الـ default
```

## ضبط الـ GPIO Pins

في `config/params.yaml`:
```yaml
rc_reader_node:
  ros__parameters:
    gpio_ch1_steering: 18   # ← غيّره لـ BCM pin بتاعك
    gpio_ch2_throttle: 23
    gpio_ch5_mode:     24   # قناة مفتاح المود (CH5 أو CH6)
```

## ضبط الـ ESP32 Firmware

في `esp32_firmware/esp32_car_controller.ino`:
```cpp
#define MOTOR_L_IN1   25   // ← غيّر الـ pins حسب توصيلك
#define MOTOR_L_IN2   26
#define MOTOR_L_PWM   32
// ...
```

## Troubleshooting

| المشكلة | الحل |
|---------|------|
| `pigpio daemon غير شغال` | `sudo pigpiod` |
| `فشل الاتصال بـ /dev/ttyUSB0` | جرّب `/dev/ttyACM0` أو شوف `ls /dev/tty*` |
| الموتورات مش بتتحرك | تأكد إن mode=AUTO وNav2 بيبعت /cmd_vel |
| RC مش بيشتغل | تحقق من GPIO pins في params.yaml |
