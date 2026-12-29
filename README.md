<img width="1536" height="2048" alt="image" src="https://github.com/user-attachments/assets/9ca0c820-6389-4371-a054-940238c78084" /># Điều khiển Robot Bánh Xích bằng Tay Cầm PS2 (Jetson Nano + 2x Arduino Nano I2C)

Bộ thư mục này kết hợp:
1. `ps2_driver/`: ROS1 Melodic driver đọc tay cầm PS2, publish `/joy` và `/ps2/status`.
2. `tracked_robot_i2c/`: Firmware cho 2 Arduino Nano điều khiển PID 2 bên bánh xích qua I2C (`slave_left` = `0x08`, `slave_right` = `0x09`).
3. `tracked_robot_teleop/`: ROS1 node cầu nối (`ps2_teleop_i2c.py`) nhận `/joy` & `/ps2/status` và gửi lệnh vận tốc I2C xuống 2 Arduino Nano.

---

## 1. Tải firmware và nạp cho 2 Arduino Nano (làm trên máy tính hoặc Jetson)

Clone repo firmware từ GitHub:
```bash
git clone https://github.com/DanHuyhcmus-embedded/tracked_robot_i2c.git
```

Mở Arduino IDE và nạp:
- `tracked_robot_i2c/slave_left/slave_left.ino` -> **Arduino bên trái** (địa chỉ I2C `0x08`).
- `tracked_robot_i2c/slave_right/slave_right.ino` -> **Arduino bên phải** (địa chỉ I2C `0x09`).

---

## 2. Tải code ROS từ GitHub về Jetson Nano

Mở terminal trên Jetson Nano và chạy các lệnh sau để tạo `catkin_ws` và clone 2 ROS package:

```bash
# 1. Tạo catkin workspace
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# 2. Clone 2 ROS package từ GitHub
git clone https://github.com/DanHuyhcmus-embedded/ps2_driver.git
git clone https://github.com/DanHuyhcmus-embedded/Tracked-robot-teleop.git tracked_robot_teleop

# 3. Cấp quyền thực thi cho script Python
chmod +x ~/catkin_ws/src/tracked_robot_teleop/scripts/ps2_teleop_i2c.py
```

## 3. Cài thư viện & phân quyền trên Jetson Nano (chỉ làm 1 lần)

```bash
# Cài công cụ kiểm tra I2C, joystick và thư viện smbus2 cho Python (ROS Melodic dùng Python 2)
sudo apt-get update
sudo apt-get install -y i2c-tools joystick python-pip
pip install smbus2

# Cấp quyền đọc tay cầm (/dev/input/js*) và bus I2C (/dev/i2c-1)
sudo usermod -aG input,i2c $USER
```

> **Lưu ý:** Sau khi chạy `usermod`, hãy **đăng xuất rồi đăng nhập lại** (hoặc `sudo reboot`) để quyền có hiệu lực.

---

## 4. Build ROS workspace

```bash
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

*(Nên thêm `source ~/catkin_ws/devel/setup.bash` vào cuối file `~/.bashrc` để không phải gõ lại mỗi lần mở terminal).*

---

## 5. Kiểm tra phần cứng trước khi chạy

1. **Kiểm tra I2C** (cắm 2 Arduino vào Jetson qua mạch chuyển mức logic):
   ```bash
   sudo i2cdetect -y -r 1
   ```
   Phải thấy cả `08` và `09`.

2. **Kiểm tra tay cầm PS2**:
   ```bash
   ls -l /dev/input/js*
   jstest /dev/input/js0
   ```

---

## 6. Chạy điều khiển robot

**Kê robot lên giá đỡ (nhấc bánh khỏi mặt đất) trước khi chạy thử lần đầu.**

Chạy cả hệ thống bằng 1 lệnh:
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch tracked_robot_teleop teleop.launch
```

### Tùy chọn tham số khi chạy
- Đổi cổng tay cầm nếu là `/dev/input/js1`:
  ```bash
  roslaunch tracked_robot_teleop teleop.launch device_path:=/dev/input/js1
  ```
- Tăng/giảm tốc độ tối đa (mặc định `1500` ticks/giây):
  ```bash
  roslaunch tracked_robot_teleop teleop.launch max_vel_ticks_s:=2000
  ```
- Đảo chiều xoay trái/phải nếu bị ngược:
  ```bash
  roslaunch tracked_robot_teleop teleop.launch invert_angular:=true
  ```

### Điều khiển trên tay cầm PS2
- **Cần gạt trái (lên/xuống)**: Tiến / Lùi.
- **Cần gạt phải (trái/phải)**: Xoay trái / Xoay phải.
- **Giữ nút X (Cross)**: Phanh khẩn cấp (dừng ngay 2 bánh).
- **Mất kết nối tay cầm hoặc tắt node**: Arduino tự dừng sau `500 ms` (watchdog an toàn).

---

## 7. Xử lý sự cố thường gặp

- **Kiểm tra dữ liệu tay cầm** (mở terminal mới):
  ```bash
  rostopic echo /ps2/status
  rostopic echo /joy
  ```
- **Bánh quay ngược chiều tiến/lùi**: Chỉnh `INVERT_ENC` / `INVERT_MOTOR` trong `tracked_robot_i2c/slave_left/config.h` hoặc `slave_right/config.h` rồi nạp lại Arduino.
- **Cần gạt tiến/lùi bị ngược**: Chỉnh `invert: true/false` trong `ps2_driver/config/ps2_driver.yaml`.
