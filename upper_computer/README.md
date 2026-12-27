# 杆球平衡监控与控制上位机

[BallMonitorFast.exe](BallMonitorFast.exe) 在原版基础上增加了“极速模式”，每次打开默认关闭。勾选只改变序列选择，点击序列按钮才启动电机。极速序列固定发送 `BALL_CTL BALANCE FAST 25 50 -50`，需搭配 v6 板端。结束后显示 5 秒判定、稳定时间和最后微调时间。显示值经过舍入，更严格的计时请查[原始记录与评分说明](../docs/design/杆球平衡_开机自动回正变更说明_20261225.md#v6)。旧版 BallMonitor.exe 和新版未勾选时使用下文的稳定序列。

浅色卡片式监控台界面，显示钢球位置、离目标位置的偏差、球速、视觉状态、实时曲线，
以及经 WiFi 推送的板端摄像头画面（MJPEG 标注预览，默认 800×450、8 fps，含标线、钢球识别圈和状态）。
板端识别链路保持约 30 fps（实测开启预览时 camera_fps 30.01、inference_fps 30.08）。
上位机除监视外，还可以通过串口一键启动/停止板端的双环平衡试验（`servo_trial.py --arm`），
并把 **目标位置** 下发为任意平衡点（0 为中线，左负右正，单位 mm，与摄像头画面 `PREVIEW x=...` 同一坐标）。

## 使用步骤

1. 板端服务 `serial-control.service` 已启用（开机自启）：
   - 监听 `/dev/ttyS0` 上的命令；收到 `BALL_CTL START` 后启动
     `serial_report.py`（hybrid 视觉 + 串口 JSON + HTTP 预览）；
   - 收到 `BALL_CTL STOP` 或 5 秒无心跳后停止发送、停止正在运行的平衡试验并关闭摄像头/预览；
   - 收到 `BALL_CTL BALANCE START [秒数] [目标mm ...]` 后先停掉发送进程释放摄像头，再启动
     `servo_trial.py --arm --seconds <秒> [--target-mm <目标> | --targets "<t1>,<t2>..."] --start-max-mm 58 --guard-mm 60 --hybrid --profile medium --report-json --preview-port 8765`；
     试验结束后自动恢复发送进程（若上位机仍在线）；目标支持 -50～+50 mm（0 为中线，左负右正）。
     单个目标自动使用 `--smooth-single`。固定的 `50 -50` 序列使用下文的 `--smooth-return`。其他多目标序列（最多 6 个）沿用原参数
     `--arrive-mm 4.5 --stage-timeout 16 --touch-ahead 0 --deadband 6.5 --kp 15 --kd 2.2 --brake-accel 70 --brake-margin 1.5 --brake-near 6 --vmax-ball 45 --kv-ball 6 --roll-gain 1.8 --limit-deg 10.5 --ki 8 --bias-max 55 --kick-max 195`；
   - 收到 `BALL_CTL BALANCE STOP` 时给平衡进程发送 SIGINT，退出流程先把摆杆驱回水平零位再拉低 EN、释放 PWM/编码器；
   - 为独占调试串口，`serial-getty@ttyS0.service` 已停用；如需恢复串口登录，
     先停 `serial-control.service`，再 `systemctl enable --now serial-getty@ttyS0.service`。

2. 上位机双击 `BallMonitorFast.exe` 或原版 `BallMonitor.exe`：
   - 串口默认 `COM3`，板 IP 默认 `192.168.137.238`，勾选“视频预览”默认开启；
   - 点击 **连接**：板端开始发送串口数据，同时上位机连接
     `http://<板IP>:8765/stream.mjpg` 拉取摄像头画面；
   - **目标位置 mm（左负右正）**：默认 0.00，可填 -50～+50 之间的任意值（同一时刻的摄像头画面
     `PREVIEW x=+… mm` 数值可直接填入）；修改后立即更新偏差读数和曲线目标线，运行中锁定不可改；
   - **启动平衡**（连接后变为绿色可用）：
     * 启动前确认：钢珠在轨道上且静止（起点检查要求连续 8 帧位置波动 ≤0.8 mm、|x| ≤58 mm），
       摆杆在允许范围内（编码器偏离水平零位 ≤170 计数，约 ±15°），`beam-home.service` 未运行；
     * 点击后发送 `BALL_CTL BALANCE START <10|12> <目标mm>`（目标与当前球位相差 >3 mm 时自动用 12 秒，
       否则 10 秒保持），按钮变为“启动中”，板端确认后变为“停止平衡”；状态栏实时显示
       `平衡运行中 · 目标 +20.00 mm · 阶段 kick/drive/center · 目标角 ±X.XX° · 剩余 X.X s`；
     * 单目标模式每 10 ms 限制一次轴角指令变化。常规驱动目标上限为 9.5°。球停在目标区外时，
       控制器从当前指令逐步增加起滚补偿，最多 156 计数（约 13.71°）。起滚后由速度控制和近端 PD 接管。
       单次起滚持续超过 2.5 秒仍无进展会报错退出。轴角保护阈值为 200 计数（约 17.58°）。角度均指电机轴。
     * 进入目标 ±2 mm 且球位稳定后，保持固定的补偿角。球位相对保持点偏移超过 0.42 mm、
       目标误差超过 2.5 mm 或检测到明显运动时重新评估。计时结束后程序会尝试回平并释放电机，
       球可能再次滚动。评估定点精度应使用释放前的有效球位。
   - **序列 50→-50**（连接后变为蓝色可用）：
     * 点击发送 `BALL_CTL BALANCE START 25 50 -50`，执行固定 25 s 序列：球从当前位置（约 0 mm）出发，
       中途经过 +50 mm 附近即切换目标并反向前往 -50 mm，最后持续保持在 -50 mm 附近；
     * 板端使用 `--smooth-return`。右端连续两帧位于 +50 ±3 mm 内或越过标记即切换，保留当前轴角指令并平滑换向。16 秒内未触发则停止。
       返程巡航目标上限 38 mm/s，接近 −50 mm 时提前减速，进入 ±2 mm 并稳定后保持补偿角。25 秒结束后尝试回平并释放电机。
       [实测结果和参数说明](../docs/balance.md) 记录了三版序列的差异。
     * 状态栏显示 `序列平衡运行中 · 序列 1/2 · 目标 +50.00 mm · 控制 kick/drive/center · 目标角 ±X.XX° · 剩余 X.X s`，
       目标切换后自动变为 `序列 2/2 · 目标 -50.00 mm`；曲线目标线和偏差读数随当前序列目标更新；
       完成后提示 `序列完成 · 最终目标 -50.00 mm`；运行中点击 **启动平衡** 按钮（显示“停止平衡”）可安全停止；
     * 运行期间两个启动按钮互斥，序列按钮显示“启动中/序列运行中/停止中”且不可重复点击；
   - 点击 **断开** 或关闭窗口：板端停止发送/平衡、关闭摄像头与预览；
   - 未接板子时可勾选“演示数据”看界面（演示模式不显示摄像头画面，不能启动平衡）。

3. 常用板端检查命令：

   ```sh
   systemctl status serial-control.service
   journalctl -u serial-control.service -n 40 --no-pager
   # 最近一次平衡试验日志（servo_trial 的 stdout/stderr）
   cat /root/beam_balance/logs/serial_balance.log
   ```

## 接口说明

- 串口：PC → 板 `BALL_CTL START / STOP / PING / BALANCE START [3..60] [target ...] / BALANCE FAST 25 50 -50 / BALANCE STOP`；
  目标支持单点 `target` 或多点序列 `target1 target2 ...`（每个 -50..+50 mm，最多 6 个）；
  板 → PC `BALL {...}` JSON 行与 `BALANCE_EVT {...}` 事件行，115200 8N1，RDK X5 调试口 `/dev/ttyS0`。
- `BALL` 遥测：监视模式字段为 `seq,t,x,v,status`；平衡模式额外带
  `mode:"balance",phase,goal_deg,tilt_deg,target_mm,err_mm,stage,stages,aim_mm,bias`，`x` 为视觉球位、
  `v` 为外环估计球速；序列模式下 `target_mm` 随当前序列点变化，`stage/stages` 为当前序列序号/总数。
- `BALANCE_EVT` 事件：`{"state":"started","seconds":25,"target_mm":50.0,"targets":[50.0,-50.0],"stages":2}`、
  `{"state":"done","rc":0}`、`{"state":"stopped","rc":...}`、`{"state":"error","rc":...,"msg":"..."}`。
- 预览：监视时由 `serial_report.py`、平衡时由 `servo_trial.py` 在同端口
  `http://<板IP>:8765` 提供 `stream.mjpg` / `snapshot.jpg`，上位机自动重连；
  预览编码在独立线程中限速 8 fps，不阻塞 30 fps 识别主循环。
- 安全链：上位机断开/关窗发送 STOP；上位机每 1 秒发 PING，板端 5 秒收不到命令会同时停掉
  平衡试验（先回平再拉低 EN）和监视发送；平衡进程异常退出同样先回平再拉低 EN。
  球位保护为 ±60 mm（起点检查 |x|≤58 mm），视觉速度离群保护平衡模式下限 160 mm/s；
  `beam-home.service` 与平衡试验共用电机锁，不能同时运行。

## 编译

运行 `build.bat`，使用本机 Dev-Cpp 的 MinGW g++（静态链接 libstdc++/libgcc，
需链接 ws2_32、gdiplus、ole32、oleaut32）。
