# RDK X5 杆球平衡控制系统

本仓库是电赛作品的**车内钢球平衡**软硬件工程：RDK X5 运行视觉识别（YOLO 粗定位 + OpenCV 轨道跟踪 + 卡尔曼滤波）与双环平衡控制器，通过 3.3V STEP/DIR/EN 控制 D36A 驱动器的步进电机抬落杆，控制钢球在水平杆上保持目标位置；Windows 上位机通过串口做只读监视，并可远程启动/停止采样或平衡试验。

> ⚠️ **安全提示：** 本代码会驱动电机（`servo_trial.py --arm`、`beam-home.service`、上位机“启动平衡”按钮等）。调试前先断开驱动器 12V 电源；运动或自动回零前确认钢球在轨、行程内无遮挡、手远离机构。软件限幅与定时不能代替机械挡球和断电开关。

## 仓库结构

```text
rdk电赛/
├── balance/                  RDK X5 板端控制软件（Python + 小型 C PWM 辅助库，含离线模型）
│   ├── servo.py              双环控制器：内环轴角伺服 + 外环钢球位置/速度环
│   ├── servo_trial.py        带日志与验收的平衡试验入口（--arm 才实际驱动）
│   ├── serial_control.py     板端串口命令服务：监视 / 平衡 / 序列 / 极速序列
│   ├── vision.py, vision_stream.py  YOLO11n 粗定位 + OpenCV 轨道跟踪混合视觉
│   ├── home.py, shaft.py, *motor.py, pulse_window.c  编码器读取、回零与 PWM 步进
│   ├── preview_mjpeg.py      HTTP MJPEG 摄像头预览（含识别标注）
│   ├── test_*.py, single_study.py, sequence_study.py 无硬件离线测试与仿真
│   └── README.md, return_study.md  算法说明、实测数据索引与参数
├── host/                     Windows 上位机（C++ Win32，免安装 exe）
│   ├── ball_monitor.cpp      监视界面、实时曲线、摄像头预览与控制按钮
│   ├── BallMonitor.exe       稳定版序列上位机
│   ├── BallMonitorFast.exe   极速序列上位机（默认关闭，勾选后才走极速参数）
│   └── README.md, build.bat  上位机用法与 MinGW 构建脚本
├── docs/
│   ├── 杆球平衡_开机自动回正变更说明_20261225.md  v1–v6.1 详细变更、参数与实验结论
│   ├── 杆球平衡_起滚实测与快速回中执行计划_20261226.docx  起滚实测与快速回中计划
│   └── 杆球平衡接口分配.md                        RDK X5 / D36A 引脚与供电
├── third_party/              驱动厂商提供的公开手册与教程（版权归原厂）
│   ├── D36A_User_Manual/     D36A 步进驱动手册、排查与电流参数表（教程视频只留本机）
│   └── MS42CG_User_Manual/   MS42CG 步进电机手册
└── evidence/                 ⚠️ 仅本机归档，已 .gitignore，不上传 GitHub
    ├── balance/              早期及详细试验 CSV/JPEG/EDGES 原始记录
    ├── tmp_analysis/         调参对比图（fast_review/hold_check/seq_review）
    └── work_logs/            工作记忆备份（可能含内网信息）
```

## 快速开始（板端 / RDK X5）

板端目录约定为 `/root/beam_balance`（服务文件 `beam-home.service`、`serial-control.service` 也指向该目录）。

首次部署先装依赖：`python3 -m pip install numpy opencv-python`（也可用系统包 `python3-opencv`；串口和相机使用 Linux/厂商原生接口）。将 `balance/` 内容同步到板端 `/root/beam_balance`（含模型、`*.c`、`.service`），再按需启用服务：

```sh
sudo cp balance/beam-home.service balance/serial-control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now serial-control.service   # 串口监视/控制服务（不开电机）
sudo systemctl enable beam-home.service             # 上电自动回零（会使能电机！）
```

注意：`beam-home.service` 和平衡试验共用 `/dev/gpiochip4` 与电机，运行带视觉的 `servo_trial.py` 前必须先 `sudo systemctl stop beam-home.service`；只读监视 `serial-control.service` 可与之并行，但不能同时运行其他编码器程序。服务文件里的 `ExecStart` 启动参数可按最终部署版本调整。

离线自检（不接触硬件、不需要摄像头）：

```sh
cd balance
python -B -m unittest discover
python -B test_servo.py
# 需要额外依赖时单独运行：python -B test_balance.py (numpy+opencv)
```

烧录/上板与完整参数、协议和实测数据见 [balance/README.md](balance/README.md) 和 [docs/变更说明](docs/杆球平衡_开机自动回正变更说明_20261225.md)。

## 上位机（Windows）

运行 `host/BallMonitorFast.exe`（或 `BallMonitor.exe`），串口默认 `COM3` @115200；板端 `/dev/ttyS0`。勾选摄像头预览可经 WiFi 拉取 `http://<板IP>:8765/stream.mjpg`，默认板 IP 在界面里改。详细按钮、串口协议和工作流程见 [host/README.md](host/README.md)。重新编译用 [host/build.bat](host/build.bat)（Dev-Cpp 自带 MinGW g++ 路径可按本机改）。

## 实测数据与本地归档

仓库保留最小可复跑数据：`test_*.py` 用到的标定/边界样本（回放、手调释放和回零测试用的 `home_*` / `release_*` 等 `.vision.csv` 与 `.edges` 压缩样本）、`balance/rolling_replay.csv` 回放样例、视觉模型和少量摘要 JSON。其他完整的原始记录、失败截图、`tmp_analysis` 对比图和早期分析只保留在本机 `evidence/`，不在版本控制内；如果需要复查某张图或某段轨迹，直接查看本地归档即可。板端 README 与变更说明中指向本地归档、或引用未随仓库公开的早期实验 CSV 的链接，在克隆后的公开仓库里可能无法打开，属于预期。

## 第三方资料与许可

`third_party/` 下驱动手册和参数表版权归厂商所有，仅作学习参考；两份 D36A 教程视频体积超过 GitHub 单文件限制，未纳入仓库、仅保留本机；仓库作者编写的代码未声明开源许可证，如要公开分发请自行添加 LICENSE。YOLO/Ultralytics、RDK X5 SDK、CanMV/K230 运行时等第三方组件归各自权利人所有。
