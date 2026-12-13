# miniROS Course Kit

ชุดเครื่องมือสำหรับหลักสูตร **Mini ROS Lab** (ROS 2 Jazzy + Gazebo Harmonic) ของ APLab
ใช้บน Windows 11 + WSL2 (Ubuntu 24.04)

## ติดตั้ง

ทำบทที่ 02–03 ให้เสร็จก่อน (WSL2, Ubuntu 24.04, ROS 2 Jazzy, Gazebo) จากนั้นใน Ubuntu:

```bash
cd ~
git clone https://github.com/aplab-workshop/miniros_course.git
cd ~/miniros_course
bash setup.sh
```

เปิด terminal ใหม่ แล้วพิมพ์ `sim` (เครื่องช้าใช้ `sim_lite`) และเปิดอีก terminal พิมพ์ `teleop` เพื่อขับหุ่น

อ่านต่อ: [docs/01_Sim_Quickstart.md](docs/01_Sim_Quickstart.md)

## มีอะไรบ้าง

```text
miniros_course/
├── setup.sh        สคริปต์ติดตั้ง (รันซ้ำได้)
├── labs/           ไฟล์โจทย์ของแต่ละบท
├── solutions/      เฉลย
├── rviz/           ไฟล์ตั้งค่า RViz2
├── media/          วิดีโอตัวอย่าง
├── docs/           คู่มือ
├── tools/          สคริปต์ตรวจระบบ (วิทยากร)
├── config/         ค่า Fast DDS สำหรับ WSL2
└── ros2_ws/src/
    ├── miniros_description   URDF ของหุ่น miniROS
    ├── miniros_gazebo        สนาม APLab + Gazebo + EKF
    └── miniros_base          cmd_vel_mux (และ serial bridge ของหุ่นจริง)
```

ไม่ต้องแก้ไฟล์ใน `ros2_ws/` ถ้าได้ไฟล์ชุดใหม่จากวิทยากร ให้รัน `git pull` แล้ว `bash setup.sh` อีกครั้ง

## License

Apache-2.0 (ดู [LICENSE](LICENSE))
