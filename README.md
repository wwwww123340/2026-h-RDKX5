# RDK X5 杆球平衡控制系统

本仓库是电赛作品的**车内钢球平衡**工程：RDK X5 负责视觉识别（YOLO11n 粗定位 + OpenCV 轨道跟踪 + 状态估计）与双环平衡控制，通过 D36A 步进驱动器控制杆的倾角；Windows 上位机通过串口监视并可远程启停试验。按功能分类后的源码位于 `src/`：

> 每个源码/数据/上位机文件的作用、板端命令与串口/上位机操作见 **[源码与使用说明](docs/源码与使用说明.md)**。

## 源码分类

| 分类 | 目录 | 主要文件 | 说明 |
| --- | --- | --- | --- |
| 控制算法 | `src/control/` | `servo.py`、`controller.py`、`cascade.py`、`handoff.py`、`recenter.py`、`tracking.py` | 内环轴角伺服、外环钢球位置/速度环、回中与状态估计；尽量不直接访问硬件 |
| 硬件访问 | `src/hardware/` | `motor.py`、`fast_motor.py`、`pulse_window.c/.py`、`shaft.py`、`home.py`、`encoder.c` | RDK X5 PWM/GPIO、D36A STEP/DIR/EN、编码器读取、步进窗口与上电回零 |
| 视觉感知 | `src/vision/` | `vision.py`、`vision_stream.py`、`x5_detector.py`、`observe.py`、`silver.py`、`preview_mjpeg.py` | 相机采集、YOLO11n 推理、轨道标线/钢球候选、混合跟踪、MJPEG 预览 |
| 板端入口 | `src/apps/` | `servo_trial.py`、`trial.py`、`serial_control.py`、`serial_report.py`、`measure.py`、`manual.py`、`release_capture.py` | 平衡试验、串口命令桥、只读监视和带日志的调试脚本 |
| 回放/评分工具 | `src/tools/` | `sequence_score.py`、`replay_guard.py`、`replay_tracking.py`、`replay_cascade.py`、`balance_report.py`、`release_report.py`、`compare_release.py`、`analyze.py` | 对已有视觉/控制记录做离线评分、回放和报告 |
| 离线分析仿真 | `src/analysis/` | `brake_study.py`、`sequence_study.py`、`src/control/single_study.py`、`simulate_return.py` | 不连接电机/相机的参数灵敏度对比与确定性仿真 |
| 离线测试 | `src/tests/` | `test_servo.py`、`test_home.py`、`test_handoff.py`、`test_balance.py` 等 10 个 | 使用模拟 GPIO/时钟或压缩样本，对控制、视觉故障判定、回零和序列做回归 |
| 上位机 | `upper_computer/` | `ball_monitor.cpp`、`BallMonitor.exe`、`BallMonitorFast.exe`、`build.bat` | Windows Win32 监控界面，串口兼摄像头 MJPEG 预览 |
| 服务与脚本 | `services/` | `beam-home.service`、`serial-control.service` | systemd 单元；板端约定部署到 `/root/beam_balance` |
| 数据与模型 | `data/` | `model/steel_ball_yolo11n_640_nv12.bin`、`fixtures/`、`reports/` | 模型、回归用压缩样本和摘要报告 |
| 文档 | `docs/` | `balance.md`、`return_study.md`、`design/*.md|*.docx`、`hardware/杆球平衡接口分配.md` | 设计变更、测试记录、接线与接口 |
| 驱动教程与手册 | 仅本机 `evidence/driver_tutorials/` | D36A 手册/教程视频、MS42CG 手册、参数表 | **不上传 GitHub**，`.gitignore` 排除；可从厂商获取 |
| 本地证据 | `evidence/` | `balance/`、`tmp_analysis/`、`work_logs/` | `.gitignore` 排除；保留实测曲线、日志、截图与分析图表，仅供本机复核 |

## 板端部署与运行

板端部署根目录约定为 `/root/beam_balance/`。将仓库中的 `src/`、`data/model/`、`src/hardware/libpulse_window.so`（板端用 gcc 编译 `pulse_window.c`，或按需保留）、`services/*.service` 等按原相对路径同步到该目录：

```sh
python3 -m pip install numpy opencv-python   # 也可使用系统 python3-opencv
# 例：把本仓库同步到 X5 的 /root/beam_balance，并确保以下路径存在
# /root/beam_balance/src/...、/root/beam_balance/data/model/steel_ball_yolo11n_640_nv12.bin
sudo cp services/*.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now serial-control.service   # 串口桥接和监视（不使能电机）
sudo systemctl enable beam-home.service             # 空杆上电自动回零（会使能电机）
```

服务文件中的 `ExecStart` 已指向 `src/hardware/home.py`、`src/apps/serial_control.py`，并设置 `PYTHONPATH=/root/beam_balance/src`。`beam-home.service` 和平衡试验共用 `/dev/gpiochip4` 与电机：运行带视觉的 `servo_trial.py` 前先 `sudo systemctl stop beam-home.service`。带 `--arm` 命令或点击上位机按钮才会实际驱动，调试前断开驱动器 12V，并确认机械挡球/行程安全。

服务命令示例（板端根目录）：`python3 -B src/apps/servo_trial.py --help`、`python3 -B src/hardware/home.py`（默认只读，不带 `--arm`）。

## 离线自检

在仓库根目录运行（不访问相机、电机或 GPIO）：

```sh
python -B -m unittest discover -s src/tests -t src
python -B src/tests/test_servo.py
python -B src/tools/replay_guard.py
```

`src/tests/test_balance.py` 需要额外安装 `numpy` 和 `opencv-python`。分类目录使用标准包导入，测试数据放在 `data/fixtures/`，服务模板在 `services/`。测试会用真实记录片段做回放，但其结果是确定性回归测试，不代表当前硬件的实时性能。

## 完整实测归档（仅本机）

`evidence/balance/` 和 `evidence/tmp_analysis/` 保存现场 CSV、步进/编码器遥测、历史截图、对比图和 HTML 图表。其中 `evidence/tmp_analysis/` **不是仿真程序**：它主要是真实试验产生的日志/截图及内嵌曲线的交互式对比页；仿真/参数复算代码是 `src/analysis/*.py` 和 `src/control/single_study.py`。`evidence/work_logs/` 是工作日志备份。`evidence/driver_tutorials/` 放两份超过 GitHub 单文件限制的 D36A 教程视频（约 54 MB 和 114 MB）。另外 `evidence/driver_tutorials/` 保存全部驱动厂商教程、视频、手册与参数表（约 184 MB），不属于仓库代码，`*.pdf`/`*.xlsx`/`*.mp4` 和整个 `evidence/` 均被 `.gitignore` 排除，**不会上传 GitHub**。

## 上位机（Windows）

运行 `upper_computer/BallMonitorFast.exe`（新、通过“极速模式”勾选启用）或 `BallMonitor.exe`（稳定版）。默认串口 `COM3` 115200，板端 `/dev/ttyS0`；预览地址 `http://<板IP>:8765/stream.mjpg`。按钮、协议与工作流见 [upper_computer/README.md](upper_computer/README.md)。重新编译用 `upper_computer/build.bat`（本机 MinGW 路径按需修改）。

## 文档与第三方许可

详细算法和测试见 [平衡控制说明](docs/balance.md)、[回中研究](docs/return_study.md)、[变更说明](docs/design/杆球平衡_开机自动回正变更说明_20261225.md) 与 [接口分配](docs/hardware/杆球平衡接口分配.md)。驱动手册与教程视频不纳入仓库（见 `evidence/driver_tutorials/` 本机归档，版权归原厂）；作者自写代码未声明许可证，公开发布前可按需要增加 LICENSE。YOLO/Ultralytics、RDK X5、CanMV/K230、D36A 等组件或商标归各自权利人所有。
