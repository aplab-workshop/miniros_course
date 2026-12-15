# เริ่มใช้หุ่น miniROS ใน Gazebo (Sim Quickstart)

> [!abstract] หน้านี้ใช้ทำอะไร
> เปิดหุ่น miniROS จำลองบนสนาม APLab ใน Gazebo ดูข้อมูลใน RViz2 และขับด้วยคีย์บอร์ด
> หุ่นจำลองใช้ **ชื่อ topic, frame และขีดจำกัดความเร็วเหมือนหุ่นจริงทุกอย่าง** โค้ดที่เขียนกับ sim จึงใช้กับหุ่นจริงได้ทันที

---

## 1. ติดตั้งครั้งแรก

ต้องทำบทที่ 02–03 ก่อน (WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + Gazebo) จากนั้นใน Ubuntu:

```bash
cd ~
git clone https://github.com/aplab-workshop/miniros_course.git
cd ~/miniros_course
bash setup.sh
```

`setup.sh` จะ:

1. ตรวจว่ามี ROS 2 Jazzy
2. ติดตั้งแพ็กเกจที่ยังขาด (ถ้าขาดจะถามรหัสผ่าน Ubuntu)
3. สร้าง `~/.ros/fastdds_wsl.xml` ถ้ายังไม่มี
4. build `ros2_ws`
5. เพิ่มคำสั่งลัดลงใน `~/.bashrc`

รันซ้ำได้ ไม่เสียหาย

ติดตั้งเสร็จแล้ว**เปิด terminal ใหม่** (หรือพิมพ์ `source ~/.bashrc`)

| คำสั่งลัด | ทำอะไร |
|---|---|
| `sim` | เปิด Gazebo + RViz2 |
| `sim_lite` | เหมือน `sim` แต่ไม่เปิดหน้าต่าง Gazebo (เครื่องช้าใช้ตัวนี้) |
| `teleop` | ขับหุ่นด้วยคีย์บอร์ด |
| `use_robot N` | ให้แท็บนี้คุยกับหุ่นจริงหมายเลข N |
| `use_sim` | ให้แท็บนี้กลับมาคุยกับ sim |

> [!warning] ทุกแท็บใหม่เริ่มที่ sim เสมอ
> ต้องพิมพ์ `use_robot N` เองในทุกแท็บที่จะคุยกับหุ่นจริง เพื่อไม่ให้สั่งหุ่นจริงโดยไม่ตั้งใจ

---

## 2. เปิด sim

```bash
sim
```

ผลที่ควรเห็น:

- หน้าต่าง **Gazebo**: สนาม APLab และหุ่นจอดอยู่ในช่อง **P** หันหน้าออกจากปากตัว U
- หน้าต่าง **RViz2**: รูปหุ่น, ชื่อ frame, จุด LiDAR สีส้มรอบตัว, ภาพจากกล้อง และลูกศร odometry

เครื่องช้า (Gazebo กระตุก) ให้ปิดด้วย `Ctrl+C` แล้วใช้

```bash
sim_lite
```

ถ้าไม่ต้องการ RViz2 ให้ใช้คำสั่งเต็มแทน: `ros2 launch miniros_gazebo sim.launch.py rviz:=false`

### เลือกสนาม

มี 3 สนาม เลือกด้วย `world:=` ต่อท้าย `sim` หรือ `sim_lite`:

| สนาม | คำสั่ง | ขนาด | ใช้ฝึก |
|---|---|---|---|
| **สนามฝึก** | `sim world:=practice_arena` | 2.0 × 2.0 m | ขับหุ่นครั้งแรก, สคริปต์ขับตรง/เลี้ยว (เส้นขาวบนพื้นห่างกัน 0.5 m ไว้กะระยะ), หยุดก่อนชนกล่อง 3 ใบ · หุ่นเริ่มที่ช่องสีน้ำเงิน หันไปทางขวา ด้านหน้าโล่ง 1.5 m |
| **เขาวงกต** | `sim world:=maze` | 2.4 × 2.4 m | หลบสิ่งกีดขวางด้วย LiDAR, เดินเลียบผนัง · ทางเดินกว้างประมาณ 0.57 m · เริ่มที่ช่องสีน้ำเงิน (ล่างซ้าย) เส้นชัยคือช่องสีเขียว (บนขวา) |
| **สนาม APLab** | `sim` (ค่าเริ่มต้น) | 3.4 × 3.0 m | ภารกิจสุดท้าย, SLAM, Nav2 · ทางเดินกว้าง 0.56 m · หุ่นเริ่มที่ช่อง P |

ผนังทุกสนามสูง 20 cm (LiDAR มองเห็น) ส่วนเส้นและช่องสีบนพื้นเป็นแค่สี หุ่นวิ่งทับได้และ LiDAR มองไม่เห็น

---

## 3. ขับหุ่น

เปิด **terminal ที่ 2** แล้วพิมพ์:

```bash
teleop
```

(คำสั่งเต็ม: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_teleop -p speed:=0.15 -p turn:=0.8`)

กด `i` เดินหน้า, `,` ถอย, `j` / `l` หมุน, `k` หยุด ระหว่างกด ให้คลิกที่หน้าต่าง terminal นี้ไว้ (ไม่ใช่ Gazebo)

> [!note] ทำไมต้องเป็น `cmd_vel_teleop`
> คำสั่งขับไม่ได้ส่งถึงล้อโดยตรง แต่ผ่าน `cmd_vel_mux` ซึ่งเลือกว่าจะเชื่อคำสั่งจากไหน (คน หรือ Nav2) และ**หยุดหุ่นเองภายใน 0.5 วินาที**ถ้าไม่มีคำสั่งใหม่ เหมือนหุ่นจริง
> หุ่นวิ่งได้ไม่เกิน **0.20 m/s** และหมุนได้ไม่เกิน **1.0 rad/s** แม้จะสั่งมากกว่านั้น

---

## 4. Topic ที่ใช้ได้ (เหมือนหุ่นจริง)

| Topic | ชนิด | ความถี่ | หมายเหตุ |
|---|---|---|---|
| `/cmd_vel_teleop` | `geometry_msgs/Twist` | – | **คำสั่งขับจากคน** (เราส่ง) |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | – | คำสั่งขับจาก Nav2 |
| `/cmd_vel_source` | `std_msgs/String` | – | ตอนนี้ mux เชื่อใคร (`teleop` / `nav` / ว่าง = ไม่มี) |
| `/scan` | `sensor_msgs/LaserScan` | 5 Hz | 360 จุด, มุม 0 = หน้าหุ่น, ทวนเข็มนาฬิกา, 0.15–6 m |
| `/imu/data_raw` | `sensor_msgs/Imu` | 100 Hz | frame `imu_link` |
| `/odom_raw` | `nav_msgs/Odometry` | 50 Hz | จากล้อ |
| `/odometry/filtered` | `nav_msgs/Odometry` | 30 Hz | EKF รวมล้อ + IMU (**ใช้ตัวนี้**) |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | มุมล้อซ้าย/ขวา |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | 15 Hz | 640×480 JPEG |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 15 Hz | |
| `/robot_description` | `std_msgs/String` | ครั้งเดียว | URDF (RViz2 ต้องตั้ง Durability = Transient Local) |

ตรวจเองได้ด้วย `ros2 topic list` และ `ros2 topic hz /scan`

---

## 5. TF tree

```mermaid
graph TD
  odom -->|EKF| base_link
  base_link -->|URDF| base_footprint
  base_link -->|URDF| laser_link
  base_link -->|URDF| imu_link
  base_link -->|URDF| camera_link
  camera_link -->|URDF| camera_optical_link
  base_link -->|URDF + /joint_states| left_wheel_link
  base_link -->|URDF + /joint_states| right_wheel_link
  base_link -->|URDF| caster_link
```

- `odom → base_link` มาจาก **EKF ตัวเดียว** (ไม่ใช่ Gazebo) เหมือนหุ่นจริง
- ส่วนที่เหลือมาจาก `robot_state_publisher` (URDF)

ดูของจริงได้ด้วย:

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

---

## 6. แก้ปัญหาที่พบบ่อย

| อาการ | วิธีแก้ |
|---|---|
| Gazebo ช้า กระตุก พัดลมดัง | ปิด แล้วใช้ `sim_lite` |
| RViz2 ไม่เห็นข้อมูล หรือ `ros2 topic list` ค้าง | 1. `echo $FASTRTPS_DEFAULT_PROFILES_FILE` ต้องได้ `/home/<ชื่อ>/.ros/fastdds_wsl.xml` (ถ้าว่างให้รัน `bash ~/miniros_course/setup.sh` ใหม่แล้วเปิด terminal ใหม่)<br>2. `ros2 daemon stop` แล้วลองใหม่ (ถ้า `daemon stop` ค้าง ให้กด `Ctrl+C` แล้วพิมพ์ `pkill -f _ros2_daemon`) |
| RViz2 ไม่เห็นข้อมูล แต่ `ros2 topic list` เห็น | แท็บนี้อาจอยู่คนละ domain: `echo $ROS_DOMAIN_ID` ต้องเป็น `0` สำหรับ sim (พิมพ์ `use_sim`) |
| หุ่นไม่ขยับ | 1. `ros2 topic echo /cmd_vel_source` ขณะกดปุ่ม ต้องได้ `teleop`<br>2. คลิกที่หน้าต่าง teleop ก่อนกดปุ่ม<br>3. ใช้ `teleop` (ส่งไป `/cmd_vel_teleop`) ไม่ใช่ teleop แบบไม่ remap |
| หุ่นวิ่งชนผนังแล้วค้าง | ถอยด้วย `,` หรือปิด sim แล้วเปิดใหม่ (หุ่นกลับไปที่ช่อง P) |
| สั่งเร็วเท่าไรก็ไม่เกิน 0.2 m/s | ถูกต้อง เป็นขีดจำกัดเพื่อความปลอดภัย เหมือนหุ่นจริง |

---

## 7. (วิทยากร) ตรวจทั้งระบบ

เปิด `sim_lite` ไว้ แล้วในอีก terminal:

```bash
python3 ~/miniros_course/tools/sim_smoke_test.py
```

ผลที่ควรเห็น: **11 PASS, 0 FAIL** (หุ่นต้องอยู่ที่ช่อง P ตอนเริ่ม เพราะการทดสอบจะขับหุ่นออกมา)
