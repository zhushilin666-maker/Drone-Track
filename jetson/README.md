# USB 无人机视觉跟踪与云台观测输出

相机安装在无刷伺服云台上，识别空中无人机并输出当前观测，单片机后续通过 RS485 控制伺服电机使目标居中。

已确认的硬件条件：USB 相机、电动变焦镜头（本阶段跟踪期间固定焦距）、驱动器支持实际角度与转速反馈。当前视觉端不设置镜头变焦，不发送电机指令，也尚未接收伺服反馈。归一化图像偏差不等同于云台转角；后续结合焦距标定、带时间戳的伺服反馈再考虑运动补偿。

## 运行

依赖沿用 Jetson 的 Ultralytics、OpenCV、NumPy、PySerial；模型类别为 `drone`。默认 USB 编号 0，请求分辨率 `640×480`、MJPEG 采集帧率 120（CSI 兼容入口默认 30），启动时打印设备实际报告值；最终尺寸以收到的图像为准。120 是相机采集上限，不代表每秒完成 120 次检测。远处小目标可比较更高采集分辨率，但固定 640 的推理尺寸仍会缩小图像，需一起评估推理尺寸与模型导出规格。

默认优先使用 `mode/7/best_fp16.engine`，文件不存在时使用原 `mode/7/best.engine`。FP16 引擎从同目录原 ONNX 构建，保持 640 输入尺寸，原模型未覆盖。`build_fp16_engine.py` 可重新构建独立引擎（默认输出已存在时拒绝覆盖，可用 `--output` 指定新文件）。

推理尺寸默认从引擎元数据读取，也支持 `--imgsz 640` 或 `--imgsz 480 640`（高、宽）。固定引擎与请求尺寸不一致时会在 GPU 初始化前报错。当前 Python 实际导入系统安装的 Ultralytics 8.3.77；仓库中的 Ultralytics 源码是 8.3.65，修改仓库源码前应先统一导入环境。

`--backend auto` 默认对 `.engine` 使用直接 TensorRT 路径，其他格式使用 Ultralytics。直接路径面向当前固定 batch=1、单类别、BCN 原始输出的 YOLO 检测引擎，已在 TensorRT 10.7 验证；使用独立 CUDA 流、固定输入输出缓冲区、锁页内存和 CPU 单类别 NMS，每帧下载后同步一次。其他引擎布局、多类别模型或原路径对照请显式使用 `--backend ultralytics`。

```bash
# 单片机尚未接入：USB 视觉显示 + 逐帧日志
python dete.py --no-serial --log output/vision.jsonl

# 开启默认串口 /dev/ttyTHS1，115200，8N1，新 DTRK v1 协议
python dete.py --log output/vision.jsonl

# USB 1，设置采集尺寸/请求帧率，保存标注视频
python drone_tracking.py --source 1 --width 640 --height 480 --fps 30 --no-serial --output output/drone.mp4

# 离线视频：逐帧处理，不丢帧，无窗口无串口
python drone_tracking.py --source flight.mp4 --no-serial --no-display --log output/replay.jsonl --output output/replay.mp4

# 对比原始观测：关闭位置平滑
python dete.py --no-serial --smooth-ms 0

# 减少预览刷新开销，检测仍全速执行
python dete.py --no-serial --display-fps 20

# 不显示窗口、不录视频的控制/测速运行
python dete.py --no-serial --no-display --log output/performance.jsonl

# PyTorch 权重替代 TensorRT
python dete.py --model mode/7/best.pt --no-serial

# 对比原 FP32 TensorRT 模型
python dete.py --model mode/7/best.engine --no-serial

# 同一模型切回原 Ultralytics 调用路径
python dete.py --backend ultralytics --no-serial

# 纯视觉性能基准，退出时显示 P50/P95；600 帧后自动结束
python dete.py --no-serial --no-display --max-frames 600 --log output/perf_baseline.jsonl
python analyze_performance.py output/perf_baseline.jsonl

# 导出独立矩形 FP16 引擎，需要 Jetson GPU；拒绝覆盖已有输出
python export_rect_engine.py
python dete.py --model mode/7/best_480x640_fp16.engine --no-serial --display-fps 20

# 对同一批验证图片交替测量两种引擎，包含固定阈值的标注匹配结果
python benchmark_models.py --models mode/7/best_fp16.engine mode/7/best_480x640_fp16.engine

# 同时核对两种执行路径的框、置信度与耗时
python benchmark_models.py --models mode/7/best_fp16.engine mode/7/best_480x640_fp16.engine --backends ultralytics tensorrt --output output/backend_comparison.json

# ByteTrack 工程适配版本，保留原 simple 路径用于对照
python dete.py --tracker bytetrack --no-serial --display-fps 20 --log-detections --log output/bytetrack_flight.jsonl
python dete.py --tracker simple --no-serial --display-fps 20

# 无相机/GPU的合成轨迹对照；输出已存在时需改 --output
python benchmark_tracking.py

# YOLO11n-P2 仅结构与兼容权重检查；不训练、不生成部署权重
python train_p2.py --check
```

`dete.py` 和 `drone_tracking.py` 默认使用 USB。原 `06.orange_camera_csi.py` 与 `06.drone_camera_csi.py` 保留为 CSI 兼容入口，使用同一套新逻辑，CSI 额外依赖 jetcam。

## 选择、锁定与漏检

- 启动时选择满足 `--conf` 的最高置信度候选，默认连续确认 2 帧才分配 ID。确认期间输出 SEARCHING/无效坐标；候选消失或明显换位时重新计数。锁定后不按每帧置信度切换。
- 鼠标左键点击灰色检测框可指定目标；重叠时选择面积较小的框。
- `r`：允许重新自动选择；`q`：退出。
- 默认 `--tracker simple` 使用上次真实检测框的中心距离、重叠和面积变化。门限为 `min(gate, max(0.015, scale_gate×框对角线) + 0.5×实测间隔秒数)`；限制小框可关联的距离，设 `--scale-gate 0` 恢复固定门限。两个候选评分过近时输出 HOLD/无效坐标；即使 `hold-ms=0` 或持续超过保留时间，也不会在歧义帧直接按最高置信度重选。
- `--tracker bytetrack` 使用独立的多目标轨迹池：先匹配高分检测，再以低分检测续跟上一帧仍活动的已确认轨迹，最后确认新轨迹。已丢失轨迹需要高分检测恢复。使用 XYWH 恒速 Kalman 状态和全局 Hungarian 分配，预测按真实采样间隔计算，空检测仍更新、超时按秒清理。小目标中心距离、协方差门限、强重叠机动恢复和歧义拒绝为本工程扩展。这是参考 [ByteTrack](https://arxiv.org/abs/2110.06864) 的独立工程适配，不调用上游固定帧步 BYTETracker，不安装 lap 或修改系统 Ultralytics。
- ByteTrack 的 `T` / `association_track_id` 表示轨迹池身份；画面 `ID` 和串口 `track_id` 仍是本次锁定编号。锁定管理只选择一个目标，不因其他轨迹置信度提高主动换目标。`--track-buffer-ms 1000` 只影响轨迹池缓存，不延长 `hold-ms` 或观测新鲜度。默认保留 simple，待现场交叉/遮挡视频对照后再决定默认算法。
- 默认 `--hold-ms 250`：短时漏检保留身份，期间不输出有效坐标；超时后自动进入新目标确认。`--hold-ms 0 --confirm-frames 1` 可恢复无歧义情况下的立即重选。所有无效观测的坐标、尺寸及置信度清零。
- 新目标至少达到 `--conf 0.25`；已锁定目标可用 `--track-conf 0.1` 以上的检测续跟。低分检测不能单独新建目标。两种阈值应结合现场误检与漏检调整。
- `--reacquire manual`：丢失超时后进入 WAITING，等待鼠标指定或按 `r`，防止自动换到其他无人机。相邻更新间隔超过 `max(250 ms, hold-ms)` 时重新确认，避免相机卡顿后静默沿用旧 ID。默认仍为自动重选。
- 相机画面中的速度含有云台运动，因此两个路径均不外推控制位置。ByteTrack 预测只参与关联，不作为有效串口位置。输出只对实测框使用按时间间隔计算的指数平滑：`alpha=1-exp(-dt/tau)`，默认 `tau=15 ms`，设 0 则关闭。漏检恢复、手动切换时重置平滑历史。目前均没有外观识别或伺服运动补偿。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `--tracker` | simple | simple 原关联；bytetrack 时间戳适配的多目标关联 |
| `--track-buffer-ms` | 1000 | ByteTrack 池内轨迹保留，下限为 hold-ms，不延长控制观测 |
| `--hold-ms` | 250 | 漏检后保留身份时长，0 表示立即允许重选 |
| `--confirm-frames` | 2 | 新目标连续确认帧数；鼠标指定不等待 |
| `--reacquire` | auto | 超时自动重选，或设 manual 等待人工选择 |
| `--smooth-ms` | 15 | 平滑时间常数，越大越平滑但滞后越明显 |
| `--gate` | 0.18 | 归一化图像坐标中的中心关联距离上限 |
| `--scale-gate` | 2.5 | 小目标距离门限的对角线倍数，0 关闭 |
| `--ambiguity` | 0.015 | 两个候选评分差低于此值则不关联，0 关闭此检查 |
| `--conf` | 0.25 | 新目标锁定置信度阈值 |
| `--track-conf` | 0.1 | 已有目标续跟最低置信度 |
| `--max-age-ms` | 150 | 主机取帧至发送前的有效时长上限 |
| `--display-fps` | 30 | 预览刷新上限，不限制检测频率；无窗口时完全跳过绘图 |

这里的默认参数是可调起点，尚未经过实际云台闭环标定。旧版 `--max-lost` 和预测状态含义已取消，不可用旧串口解析器读取新报文。

## 延迟、显示与日志

实时输入采用后台持续采集和单帧槽：新帧替换旧帧，推理后取最新帧，不排队处理积压画面。USB 明确使用 Linux V4L2 后端和 MJPG，避免自动选择 GStreamer 后相机设置不生效。驱动缓冲设置为 2：当前相机实测在 1 个驱动缓冲时供帧率减半，2 个时恢复请求帧率。驱动缓冲与应用层单帧槽不是同一层；后台持续读取仍只向推理提供最新帧。采集线程失败或 2 秒没有新帧时退出并尝试发送 `STOPPED`。

模型预热在打开相机之前完成。即便如此，实际单帧耗时仍可能波动；超过 `--max-age-ms` 的结果标为 `STALE`，不发送有效控制坐标。检测结果一次性从 GPU 拷贝到 CPU 后归一化，避免分别读取框、类别和置信度的多次传输。无窗口且不录像时不复制/绘制图像；预览默认最多刷新 30 次/秒，检测独立全速运行。

录像的复制、标注和编码在独立工作线程进行；JSON 序列化和磁盘写入也使用独立线程。实时输入的录像队列最多 2 帧，日志队列最多 256 条，满时丢弃最旧待处理任务；离线文件满时等待，保持完整输出。主循环和关闭阶段都会检查后台异常，输出失败会停止运行并尝试发送 STOPPED。退出先发送 STOPPED，再等待输出排空，单个工作线程关闭等待上限 5 秒。

画面绿色为当前有效平滑框与中心，紫色十字为原始检测中心，灰色为其他候选检测框。中心误差 `ex=2*cx-1`、`ey=2*cy-1`，右和下为正；中心为 0。误差不转换成角度。

- `LOOP FPS`：最近最多 30 个完整循环周期的吞吐率，包括取帧等待、推理、串口、标注、录像、显示和日志写入；显示值基于已完成周期，首帧为 0。
- `infer`：模型调用墙钟耗时，包含该调用中的预处理、推理和后处理。
- `age`：主机 `read()` 返回后至编码串口报文前的耗时，**不包含曝光、USB 传输、驱动队列、串口线传输或 MCU 执行延迟**，不是端到端延迟。
- `skipped`：被单帧槽替换而未处理的帧数。

`--log` 写入 JSONL，通常每个处理帧一行；实时输出过载时允许丢旧记录，`seq` 可识别中间缺口。日志包含原有观测字段，以及关联原因、采集等待、预处理、纯网络推理、后处理、结果拷贝、跟踪、串口写入、测距接收、预览绘图、窗口处理和录像入队耗时（均为毫秒）。`loop_ms` 截止日志入队前，`loop_period_ms` 是上一个完整循环周期，包含日志入队及统计开销；后台编码与写盘不计入主线程阶段耗时。`video_dropped` / `log_dropped` 为当时累计值，退出打印最终数量。`--log-detections` 可额外记录所有候选框。无效观测的框为全零，日志仍会覆盖同名文件；缓冲日志最多每秒刷新一次，正常关闭会排空并刷新。

日志中的 `tracker` 标记执行路径，`association_track_id` 标记当前选择的轨迹池 ID（simple 为 0）。ByteTrack 配合 `--log-detections` 时还记录所有池内轨迹的 `id/observed/confirmed/lost/raw_box/confidence`，用于区分检出失败、关联失败和目标切换；丢失轨迹的 raw_box 是历史观测，不是有效控制坐标。

运行结束打印处理吞吐、有效观测频率与 P50/P95；`--stats-skip 30` 默认跳过前 30 帧，仅影响统计。`analyze_performance.py` 支持旧日志、预热排除、处理帧率与日志缺口统计，耗时分位数使用最后最多 4096 条记录，状态计数覆盖所有预热后记录。有效观测频率仅在日志中间无缺口时计算。直接 TensorRT 的网络耗时来自 CUDA event，预处理含 CPU 和 GPU 时间，后处理含下载和 CPU NMS；与完整模型调用墙钟耗时之间还可能存在主机提交开销。降低 `max-age-ms` 只会拒绝更多旧观测，不能缩短处理耗时。

矩形引擎将 640×480 画面的输入面积从 640×640 减少 25%，实际速度和检测结果需要对照验证，不能据此承诺同等比例提速。`export_rect_engine.py` 从临时权重副本导出，保留原 PT/ONNX/engine。默认模型仍为原 FP16 引擎；使用矩形版本需显式指定 `--model`。减少推理分辨率、INT8、ROI 和 CUDA Graph 均需进一步精度与延迟对照后再采用。

录像保存处理过的标注帧，使用输入报告的固定 FPS。实时跳帧时回放时长可能短于现场时长；分析时间关系请使用 JSONL 的主机时间。视频回放关联/漏检时长使用帧号除以源 FPS，串口仍使用主机时间。当前不使用可变帧率视频的逐帧 PTS。

## 串口与单片机对接

详见 [SERIAL_PROTOCOL.md](SERIAL_PROTOCOL.md)。本版使用带版本号和 CRC16 的 ASCII 报文；同时发送原始中心与平滑中心，单片机可选择一种作为误差输入，避免多层强滤波。

只有 `status=1 AND valid=1` 且校验正确、序号更新的报文才是有效控制观测。其他状态均不应继续使用上次位置生成新的运动指令。单片机还需要本地通信超时机制，因为进程停止、相机卡住、断电或 UART 断开时无法保证持续发送无效帧。超时值应结合实测帧间隔、串口传输和控制需求确定。

未来接入伺服反馈时，需要约定轴方向、角度/速度单位和反馈采样时间。驱动器能读取角度/速度已满足继续设计反馈接口的前提；目前尚未实现同步或运动补偿。

## 文件与验证

| 文件 | 职责 |
| --- | --- |
| `drone_tracking.py` | 相机、模型、可视化、串口发送、逐帧日志 |
| `tracking_core.py` | 单目标状态机、关联、平滑、点击选择 |
| `byte_tracking.py` | 按真实时间预测的两阶段轨迹关联与单目标锁定适配 |
| `benchmark_tracking.py` | 合成轨迹身份保持与 CPU 更新耗时对照 |
| `models/yolo11n-p2.yaml` / `train_p2.py` | P2 实验结构、兼容权重检查与独立训练入口 |
| `latest_frame.py` | 实时输入单帧槽和主机取帧时间 |
| `drone_protocol.py` | DTRK v1 编码与参考解码 |
| `build_fp16_engine.py` | 从现有 ONNX 构建独立 FP16 TensorRT 引擎 |
| `async_outputs.py` | 有界后台录像、日志及异常传递 |
| `inference_config.py` | 推理尺寸解析与固定引擎校验 |
| `export_rect_engine.py` | 从 PT 副本导出独立矩形 FP16 引擎 |
| `performance.py` / `analyze_performance.py` | 在线与离线 P50/P95、吞吐统计 |
| `benchmark_models.py` | 同样本交替测量模型耗时、检测匹配与小目标召回 |
| `tensorrt_detector.py` | 固定单类别引擎直接推理、缓冲区复用、CPU NMS |
| `tests/` | 跟踪状态、协议、采集线程测试 |

```bash
python -m unittest discover -s tests -v
```

自动测试覆盖关联歧义、断帧重新确认、高低阈值分级、小目标距离门限、可选人工重选、输出队列过载与排空、后台失败、固定引擎尺寸校验、过期结果清零、推理异常时 STOPPED 和串口关闭。“历史记录”小节保留改造前的性能数据与合成回放。

### ByteTrack 与 P2 实验

当前 65 项自动测试通过，包含批量预测数值等价、交叉、反向运动、变间隔、空检测、预览滞后时鼠标选择以及串口过期观测与退出清理。

`benchmark_tracking.py` 使用固定合成轨迹，不执行目标检测。交叉加短时漏检序列的 61 帧中，simple 有 38 帧有效观测、11 帧错跟；ByteTrack 有 56 帧有效观测、0 帧错跟。微小目标变间隔序列两者均为 66/70 帧有效、0 错跟；运动反向序列两者均为 69/70 帧有效、0 错跟。这些结果只说明指定合成条件下的行为，不能推断实飞精度。

批量化预测和关联后，独立 CPU 测量中 simple 更新 P95 约 0.24–0.27 ms，ByteTrack 约 1.19–1.46 ms，见 [tracker_comparison_final.json](output/tracker_comparison_final.json)。ByteTrack 通过运动模型改善某些关联条件，同时增加 CPU 开销，建议结合现场数据比较 ID 切换、漏检恢复和完整链路 P95。原始未加入强重叠机动恢复的实验保留在 `output/tracker_comparison.json`，用于记录恒速模型在转向时可能出现的退化。

同一 180 帧图片回放，排除前 30 帧，使用原 640 FP16 引擎、直接 TensorRT、默认跟踪参数、无窗口无真实串口、开启 JSONL 的完整链路对照如下。图片之间的位置跳变会积累丢失轨迹，此回放用于检查开销和完整输出，不用于评估跟踪精度：

| 跟踪路径 | 无录像 FPS | 无录像 age P95 | 跟踪计算 P95 | 开启录像 FPS |
| --- | --- | --- | --- | --- |
| simple | 46.45 | 18.12 ms | 0.73 ms | 46.40 |
| bytetrack | 42.99 | 20.80 ms | 3.64 ms | 42.38 |

见 [bytetrack_pipeline_vectorized.json](output/bytetrack_pipeline_vectorized.json)。逐轨迹实现的初版曾在该回放中降到约 36 FPS；批量化后改善到约 43 FPS，但仍有额外关联开销。因此保留原关联为默认，新路径应显式启用后做现场对照。这轮与下节历史加速回放的参数和运行条件不同，不宜直接比较绝对 FPS。

P2 等现场数据准备好再训练。本轮只验证了 [yolo11n-p2.yaml](models/yolo11n-p2.yaml) 的步长 `[4,8,16,32]`、CPU 前向输出和兼容权重加载：2,666,820 参数，迁移 297/593 个兼容状态项，640 输入候选数为 34,000。报告 [p2_structure_check.json](output/p2_structure_check.json) 明确标记 `trained=false/deployment_ready=false`。新增检测头尚未训练，未保存或部署新 PT/engine。

现场数据准备并按视频/场景分组划分后，可手动运行以下命令。数据集必须是单类别 drone/uav/无人机，YAML 中的 path 建议指向现场数据的绝对根目录；正式训练必须显式指定 `--data`，已有训练目录拒绝覆盖：

```bash
python train_p2.py --data /绝对路径/现场数据集.yaml --name field_p2_v1 --epochs 100 --batch 8

# 完成训练与独立测试后，再导出新的引擎；保留现有 mode/7 模型
python export_rect_engine.py --weights runs/p2/field_p2_v1/weights/best.pt --imgsz 640 640 --output mode/p2/field_p2_fp16.engine
```

### 本次改造对照

本节为前一轮加速改造的记录（当时 48 项测试通过）。GPU 完整链路对照使用同一段 180 帧的 640×480 固定图片回放，排除前 30 帧，无窗口、无真实串口、开启 JSONL；为隔离执行路径差异，跟踪参数统一为 `conf=track-conf=0.25`、`hold-ms=0`、`confirm-frames=1`、`scale-gate=0`、`smooth-ms=0`。它不评价真实飞行跟踪精度，也不是现场 USB 帧率。

| 完整链路 | 无录像处理 FPS | 无录像 age P95 | 开启录像处理 FPS |
| --- | --- | --- | --- |
| 改造前，原 640 FP16 引擎 | 40.47 | 22.54 ms | 28.37 |
| 改造后，原引擎 + 直接 TensorRT | 59.43 | 14.32 ms | 59.79 |
| 改造后，矩形引擎 + 直接 TensorRT | 64.03 | 13.93 ms | 54.24 |

原引擎的模型调用中位数从 Ultralytics 路径的 19.95 ms 降至直接路径的 13.10 ms；矩形引擎的直接路径为 11.50 ms。绝对帧率在多轮测量中有波动，尤其受到 CPU 解码、录像竞争和运行状态影响；录像行不能理解为录像能加速检测。完整参数和阶段耗时见 [optimization_final_benchmark.json](output/optimization_final_benchmark.json)。

153 张标注图片、`conf=0.1` 的两路径一致性对照中，原引擎的 156 个框、矩形引擎的 157 个框各自全部匹配，最低 IoU 报告值均为 1.000000（六位小数），最大置信度差为 0。矩形与原引擎之间仍有少量检测变化：本轮 TP/FP/FN 从 150/6/7 变为 149/8/8，因此默认保留原模型，仅默认启用更快的执行路径。详见 [detection_consistency.json](output/detection_consistency.json)。固定阈值匹配结果不等同于完整 mAP 或现场性能。

另用 30 张图片、481×643 的源画面核对非整数缩放和不对称补边，两种引擎的两路径各自 29 个框全部匹配，最低 IoU 分别为 0.999995、0.999996，最大置信度差仍为 0，见 [detection_odd_size_consistency.json](output/detection_odd_size_consistency.json)。

### 历史记录

真实 FP16 引擎的 26 帧“样本→黑帧→样本”合成回放也已通过：黑帧期间发送 SEARCHING/无效坐标，目标再次出现后自动从编号 1 切换为编号 2；虚拟串口 CRC、状态与日志一致，标注录像正常输出。该回放验证流程，不代表现场飞行跟踪精度。

FP16 与原引擎在本地 153 张验证图片上对比（缩放到 640×480，推理 imgsz=640，conf=0.25、iou=0.45）：两者各检出 181 个框，全部匹配，匹配框最低 IoU 为 0.9690、中位数 0.9985，最大置信度差为 0.00249。模型调用中位耗时从 27.13 ms 降至 19.97 ms，内部 TensorRT 推理从 17.51 ms 降至 10.70 ms。这是样本输出一致性对比，不等同于完整精度评估或现场飞行验证。

最新 USB 对比使用同一版程序、640×480 / MJPEG / 120 FPS，每种引擎运行 150 帧，去掉前 30 帧后统计中位数；无窗口、无真实 UART、启用 JSONL 日志，两次均有 149 帧有效检测：

| 指标 | 原 best.engine | best_fp16.engine |
| --- | --- | --- |
| 完整循环 FPS | 31.87 | 45.03 |
| 模型调用耗时 | 28.96 ms | 20.55 ms |
| 主机取帧到报文编码前 age | 36.53 ms | 27.34 ms |

此场景完整处理帧率提高约 41%。真实串口、窗口、录像和场景变化会影响结果；默认预览上限 30 FPS 不代表检测只执行 30 次/秒。FP16 输入尺寸仍为 640，未通过缩小输入换取速度。

早期 USB 测试中，驱动报告 30 FPS，但实际采集和完整循环只有约 15 FPS。后续受控对比已定位到驱动缓冲设置：同样 `640×480 / MJPG / 30 FPS`、自动曝光，1 个缓冲约 15.01 FPS，2 个约 29.96 FPS，4 个约 29.98 FPS；改回 1 个又降到 15.01 FPS。手动短曝光未恢复帧率且画面明显变暗，因此已恢复原自动曝光，并将程序驱动缓冲修正为 2。2 个缓冲、请求 60 FPS 的纯采集测试约 59.78 FPS；这不代表模型处理能达到 60 FPS。

加速前的历史测试（100 帧，无窗口、无串口、未检出目标，启用 JSONL 日志）：请求 30 FPS 时完整循环中位数约 30.00 FPS；请求 60 FPS 时约 36.73 FPS、模型调用约 25.28 ms。当前默认采集已提高到 120 FPS；显示窗口、检测数量及现场情况会影响实际吞吐率。

这里的 age 不等于曝光到控制的端到端延迟。真实 UART、鼠标交互现场体验和云台闭环尚未联调。

原 `01`～`05` 是独立 YOLO 演示；旧 `06.orange_camera_usb.py` 和 `yolo+ukf.py` 保留为历史参考，不是本版入口。旧 UKF 将相机运动混入目标运动，并在预测时使用不一致的串口坐标字段，新入口不再调用它们。
# 激光测距显示（DRNG v1）

运行 `python3 dete.py`，画面右上角显示 `Range: 12.3 m`。接收复用视觉串口
（默认 `/dev/ttyTHS1`、115200、8N1），不需要另开 Jetson 串口。
F407 PA9 TX 接 Jetson RX，Jetson TX 接 F407 PA10 RX，并共地。
`--no-serial` 会同时禁用视觉发送和测距接收。

F407 上电只上报状态；请在 F407 USART6 调试口（PC6/PC7，115200）发送
`RANGE ON`，等待至少 250ms 后发送 `RANGE START`（连续）或 `RANGE SINGLE`（单次）。
这两个命令不是发给 Jetson 视觉串口的。

显示单位由毫米换算为米，保留一位小数，与传感器 0.1m 的原始分辨率一致。
关闭、等待首次结果、失败、测量过期或串口超过 1 秒无有效报文时显示 `-- m` 和对应状态。
新鲜度使用 F407 报告的 `age_ms` 加 Jetson 接收后的经过时间，不直接相减两端时钟。
CRC 校验失败的报文不会刷新数据。保存的标注视频也包含测距显示。
报文定义见 [RANGE_SERIAL_PROTOCOL.md](RANGE_SERIAL_PROTOCOL.md)。

