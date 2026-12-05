"""Build an editable ODP and a Chinese slide-by-slide briefing from local evidence.

No third-party Python packages are required. Convert the ODP using LibreOffice
to obtain the PowerPoint and PDF versions.
"""

from dataclasses import dataclass, field
from pathlib import Path
from xml.sax.saxutils import escape
import json
import zipfile


ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
STEM = "无人机视觉识别与跟踪_阶段汇报"
BG, CARD, TEXT, MUTED = "#0B1424", "#15253B", "#F0F5FF", "#ACBDD3"
TEAL, BLUE, GOLD, RED = "#42D5C6", "#74AAFF", "#FFCB78", "#FF9B9B"
FONT = "Noto Sans CJK SC"
styles = {}
slides = []


def st(family, attrs, children=""):
    key = (family, tuple(sorted(attrs.items())), children)
    if key not in styles:
        name = f"s{len(styles)}"
        at = " ".join(f'{k}="{escape(str(v))}"' for k, v in attrs.items())
        tag = {"graphic": "style:graphic-properties", "paragraph": "style:paragraph-properties"}[family]
        styles[key] = (name, f'<style:style style:name="{name}" style:family="{family}"><{tag} {at}/>{children}</style:style>')
    return styles[key][0]


def para(text, size=18, color=TEXT, bold=False, align="start"):
    props = (f'<style:text-properties fo:font-family="{FONT}" style:font-family-asian="{FONT}" '
             f'fo:font-size="{size}pt" style:font-size-asian="{size}pt" fo:color="{color}" '
             f'fo:font-weight="{"bold" if bold else "normal"}" style:font-weight-asian="{"bold" if bold else "normal"}"/>')
    name = st("paragraph", {"fo:text-align": align, "fo:margin-top": "0in", "fo:margin-bottom": "0.035in", "fo:line-height": "112%"}, props)
    return f'<text:p text:style-name="{name}">{escape(text)}</text:p>'


@dataclass
class Slide:
    title: str
    takeaway: str
    source: str
    notes: str
    xml: list = field(default_factory=list)
    content: list = field(default_factory=list)

    def rect(self, x, y, w, h, color=CARD, stroke=None, rounded=True):
        name = st("graphic", {"draw:fill": "solid", "draw:fill-color": color,
                              "draw:stroke": "solid" if stroke else "none", "svg:stroke-color": stroke or color,
                              "svg:stroke-width": "0.015in"})
        radius = ' draw:corner-radius="0.11in"' if rounded else ""
        self.xml.append(f'<draw:rect draw:style-name="{name}" svg:x="{x}in" svg:y="{y}in" svg:width="{w}in" svg:height="{h}in"{radius}/>')

    def text(self, x, y, w, h, text, size=18, color=TEXT, bold=False, align="start", record=True):
        name = st("graphic", {"draw:fill": "none", "draw:stroke": "none", "fo:padding": "0in", "draw:auto-grow-height": "true", "draw:textarea-vertical-align": "top"})
        ps = "".join(para(t, size, color, bold, align) for t in text.split("\n"))
        self.xml.append(f'<draw:frame draw:style-name="{name}" svg:x="{x}in" svg:y="{y}in" svg:width="{w}in" svg:height="{h}in"><draw:text-box>{ps}</draw:text-box></draw:frame>')
        if record:
            self.content.append(text)

    def card(self, x, y, w, h, title, body, accent=TEAL, size=18):
        self.rect(x, y, w, h)
        self.rect(x + 0.18, y + 0.21, 0.045, 0.27, accent, rounded=False)
        self.text(x + 0.34, y + 0.17, w - 0.54, 0.5, title, 20, accent, True)
        self.text(x + 0.25, y + 0.87, w - 0.5, h - 1, body, size)

    def banner(self, text, y=6.25, color=TEAL):
        self.rect(0.55, y, 12.23, 0.53, CARD)
        self.text(0.76, y + 0.09, 11.8, 0.4, text, 15, color)

    def table(self, headers, rows, widths, x=0.55, y=1.95, row_h=0.68, font=17):
        cursor = x
        for head, width in zip(headers, widths):
            self.rect(cursor, y, width - 0.035, row_h - 0.035, "#254061", rounded=False)
            self.text(cursor + 0.12, y + 0.14, width - 0.24, row_h - 0.12, head, font, TEAL, True)
            cursor += width
        for i, row in enumerate(rows):
            cursor = x
            for val, width in zip(row, widths):
                self.rect(cursor, y + (i + 1) * row_h, width - 0.035, row_h - 0.035, CARD if i % 2 == 0 else "#102035", rounded=False)
                self.text(cursor + 0.12, y + (i + 1) * row_h + 0.13, width - 0.24, row_h - 0.12, str(val), font)
                cursor += width

    def metric(self, x, y, w, value, label, detail, color=TEAL):
        self.rect(x, y, w, 1.75)
        self.text(x + 0.22, y + 0.14, w - 0.44, 0.65, value, 34, color, True)
        self.text(x + 0.22, y + 0.9, w - 0.44, 0.45, label, 17, TEXT, True)
        self.text(x + 0.22, y + 1.36, w - 0.44, 0.3, detail, 12, MUTED)


def new(title, takeaway, source, notes):
    s = Slide(title, takeaway, source, notes)
    s.rect(0, 0, 13.3333, 7.5, BG, rounded=False)
    s.text(0.55, 0.27, 10, 0.28, "无人机视觉系统  /  阶段汇报  /  2026.11.16", 10, TEAL, record=False)
    s.text(0.55, 0.76, 12.2, 0.65, title, 29, TEXT, True, record=False)
    s.text(0.57, 1.43, 12, 0.37, takeaway, 15, MUTED, record=False)
    s.rect(0.55, 7.03, 12.23, 0.012, "#294058", rounded=False)
    s.text(0.56, 7.12, 11.8, 0.22, "依据：" + source, 8.3, MUTED, record=False)
    s.text(12.1, 7.09, 0.65, 0.28, f"{len(slides)+1:02d}", 11, TEAL, align="end", record=False)
    slides.append(s)
    return s


def load(name):
    return json.loads((ROOT / "output" / name).read_text())


det = load("detection_consistency.json")
base = next(m for m in det["models"] if m["backend"] == "tensorrt" and m["imgsz"] == [640, 640])
rect = next(m for m in det["models"] if m["backend"] == "tensorrt" and m["imgsz"] == [480, 640])
track = load("tracker_comparison_final.json")["results"]
pipe = load("bytetrack_pipeline_vectorized.json")["pipeline_results"]
perf = load("optimization_final_benchmark.json")["pipeline_results"]

# 01
s = new("视觉识别与跟踪：阶段成果与改进路线", "当前已形成视觉观测链路；下一阶段重点是现场验证与云台闭环联调。", "README.md；drone_tracking.py；本地 benchmark JSON", "开场建议：本阶段完成了从相机采集、无人机检测、目标锁定到串口观测输出的视觉链路，并完成了推理和输出路径优化。现在要解决的重点是现场远距离小目标、多目标交叉和云台运动条件下的可靠性。现有数据分为本地标注图片、合成轨迹和离线性能回放，均不能直接代表实飞闭环效果。建议用12–15分钟讲完前16页，第17页留作问答证据索引。")
s.text(0.65, 2.16, 11.6, 1.15, "YOLO11n 检测\n+ 单目标锁定 / ByteTrack 可选", 33, TEXT, True)
s.card(0.55, 4.1, 3.96, 1.85, "已经实现", "采集 → 检测 → 锁定 → UART", TEAL, 16)
s.card(4.68, 4.1, 3.96, 1.85, "已经验证", "本地精度、合成关联、链路耗时", BLUE, 16)
s.card(8.81, 4.1, 3.96, 1.85, "仍待完成", "实飞评估、角度标定、伺服闭环", GOLD, 16)
s.banner("阶段定位：具备继续开展云台联调的视觉基础，现场效果仍需建立证据。")

# 02
s = new("任务边界：识别目标，并向控制端提供新鲜观测", "视觉端输出图像坐标与状态；单片机后续根据标定和伺服反馈完成云台控制。", "README.md；SERIAL_PROTOCOL.md；range_protocol.py", "相机装在无刷伺服云台上，本阶段跟踪时保持焦距固定。Jetson发送视觉观测到F407的UART，与F407到伺服驱动器的RS485是两条链路。代码已实现测距回传的接收、校验和画面显示，但还没有将测距、伺服角度及速度反馈融合进跟踪。硬件支持角度和转速反馈，视觉程序尚未接收这些反馈。不能把画面居中偏差直接当作云台转角。")
s.card(0.55, 2.05, 6.0, 3.7, "本阶段视觉端", "• USB 相机采集、无人机单类别检测\n• 自动/鼠标选取一个控制目标\n• 输出原始中心、平滑中心和有效状态\n• 接收激光测距并显示，保留日志/录像", TEAL, 19)
s.card(6.78, 2.05, 6.0, 3.7, "后续控制与融合", "• 相机内参、焦距和轴方向标定\n• 带采样时间的伺服角度/速度反馈\n• 图像偏差转角度、云台运动补偿\n• MCU 闭环、失效动作与实机验证", GOLD, 19)
s.banner("硬件可反馈 ≠ 视觉端已融合；测距已显示 ≠ 已实现目标三维定位。", color=GOLD)

# 03
s = new("系统流程：每次处理最新画面，只输出有效实测位置", "低延迟依赖整条链路：采集、推理、关联、时效检查和输出。", "dete.py；drone_tracking.py；latest_frame.py；async_outputs.py", "入口dete.py实际转入drone_tracking.py。实时输入由后台持续read，应用层只保留最新一帧，推理完成后不追赶旧画面；离线文件则逐帧处理。模型预热在开相机之前完成。检测框归一化后交给关联模块，只有当前帧匹配成功且未过期才输出有效坐标。录像和JSONL使用有界后台队列，预览独立限频。坐标定义为图像左上原点，右和下为正。")
nodes = [("USB 采集", "640×480 / MJPG"), ("最新帧槽", "新帧替换旧帧"), ("YOLO 检测", "FP16 / TensorRT"), ("关联与锁定", "simple / ByteTrack"), ("时效检查", "age ≤ 150 ms"), ("UART 输出", "DTRK v1 + CRC")]
for i, (title, body) in enumerate(nodes):
    x = 0.55 + i * 2.065
    s.rect(x, 2.45, 1.88, 1.62)
    s.text(x + 0.1, 2.68, 1.68, 0.45, title, 18, TEAL, True, "center")
    s.text(x + 0.08, 3.34, 1.72, 0.4, body, 11.5, MUTED, align="center")
    if i < 5:
        s.text(x + 1.86, 3.0, 0.22, 0.35, "→", 16, BLUE, record=False)
s.card(0.55, 4.48, 6.0, 1.45, "图像误差", "ex = 2cx − 1；ey = 2cy − 1；画面中心为 0", BLUE, 16)
s.card(6.78, 4.48, 6.0, 1.45, "并行输出", "录像 / 日志后台执行；预览默认最多 30 FPS", BLUE, 16)
s.banner("漏检、歧义、过期、等待和退出时：valid=0，坐标 / 尺寸 / 置信度清零。")

# 04
s = new("识别方案：无人机单类别 YOLO11n + FP16 部署", "默认保留 640×640 引擎，通过优化执行路径降低开销。", "mode/7/*.engine 元数据；drone_tracking.py；tensorrt_detector.py", "模型类型由引擎元数据确认：YOLO11n，单类别drone，固定batch=1，默认640×640输入。相机画面默认640×480，请求120FPS只是采集请求，不能写成检测120FPS。图像经letterbox保持比例后进入网络，再进行单类别NMS和坐标还原。检测保留低至0.1的候选，新目标使用0.25门槛，低分候选只用于续跟。直接TensorRT路径针对当前固定单类别原始BCN输出；换模型后需重新核对兼容性。")
s.card(0.55, 2.05, 6.0, 3.65, "当前默认配置", "• 模型：mode/7/best_fp16.engine\n• 输入：640×640；batch=1；类别 drone\n• 新目标 conf ≥ 0.25；续跟 conf ≥ 0.10\n• NMS IoU=0.45；最多保留 50 个候选", TEAL, 18)
s.card(6.78, 2.05, 6.0, 3.65, "部署实现", "• .engine 默认直接 TensorRT 执行\n• 独立 CUDA 流、缓冲区复用、锁页内存\n• 下载后同步一次，CPU 单类别 NMS\n• 原引擎和 Ultralytics 路径可回退对照", BLUE, 18)
s.banner("采集请求 120 FPS ≠ 检测 120 FPS；当前仍需依据完整链路实测报告性能。", color=GOLD)

# 05
s = new("识别证据：整体可用，微小目标仍需专项增强", "153 张本地标注图的固定阈值匹配结果；不能写成 mAP 或实飞准确率。", "output/detection_consistency.json；benchmark_models.py: small_masks", "本页口径：153张标注图片先缩放为640×480；置信度阈值0.1、NMS IoU0.45、预测与标注匹配IoU0.5。640引擎TP150、FP6、FN7，对应精确率150/156=96.15%、召回150/157=95.54%。项目将缩放后框任一边小于16像素记作微小目标，检出15/17，样本太少，不能代表全面小目标能力。矩形引擎这一批小目标相同，但整体多2个误检、少1个真阳性；不能宣称等精度替换。相同引擎在直接TensorRT和Ultralytics下的156/157个框分别全部匹配，一致性支持执行路径替换，不等于真实识别率100%。")
s.metric(0.55, 2.03, 3.96, "96.15%", "固定阈值精确率", "150 / (150 + 6)")
s.metric(4.68, 2.03, 3.96, "95.54%", "固定阈值召回率", "150 / (150 + 7)", BLUE)
s.metric(8.81, 2.03, 3.96, "15 / 17", "微小目标检出数", "任一边 <16 px；共 17 个标注", GOLD)
s.table(["输入引擎", "TP / FP / FN", "精确率", "召回率"], [
    ["640×640（默认）", f"{base['tp']} / {base['fp']} / {base['fn']}", "96.15%", "95.54%"],
    ["480×640（可选）", f"{rect['tp']} / {rect['fp']} / {rect['fn']}", "94.90%", "94.90%"]], [4.0, 3.15, 2.5, 2.58], y=4.08, row_h=0.57, font=16)
s.text(0.65, 5.92, 12.0, 0.28, "条件：conf=0.10；NMS IoU=0.45；匹配 IoU≥0.50；源图统一缩放到 640×480。", 12, MUTED)
s.banner("结论：默认保留 640 引擎；优先补充真实远距离样本，再评估分辨率和 P2。", y=6.38)

# 06
s = new("默认跟踪：轻量几何关联 + 单目标锁定状态机", "关联依据真实检测框的位置和尺寸变化，计算量较低。", "tracking_core.py；drone_tracking.py parser；SERIAL_PROTOCOL.md", "simple不是外观识别或物理身份识别。首次从达到0.25的候选中选择最高置信度目标，默认连续确认两帧才分配锁定ID。锁定后依据上次真实检测框的中心距离、IoU和面积比例进行关联，不随每帧最高置信度切换。小目标门限随框尺寸和真实时间间隔变化。评分接近则HOLD，本帧不给有效坐标。短时漏检保留身份250ms，超过后按自动或人工模式重新选取；持续歧义仍可能保持HOLD。输出只对实测框进行15ms时间常数的指数平滑，恢复时重置历史。")
state_nodes = [("SEARCHING", "连续确认 2 帧", BLUE), ("TRACKING", "当前实测匹配", TEAL), ("HOLD", "漏检 / 关联歧义", GOLD), ("重选 / WAITING", "自动或人工恢复", MUTED)]
for i, (name, label, color) in enumerate(state_nodes):
    x = 0.55 + i * 3.1
    s.rect(x, 2.1, 2.92, 1.32)
    s.text(x + 0.12, 2.32, 2.68, 0.4, name, 18, color, True, "center")
    s.text(x + 0.12, 2.91, 2.68, 0.3, label, 13, MUTED, align="center")
    if i < 3:
        s.text(x + 2.9, 2.6, 0.2, 0.35, "→", 15, BLUE, record=False)
s.card(0.55, 3.82, 6.0, 2.03, "如何防止乱跳", "锁定后不按最高分换目标\n小目标距离门限 + 面积变化限制 + 歧义拒绝", TEAL, 18)
s.card(6.78, 3.82, 6.0, 2.03, "如何平衡稳定与滞后", "短时保留身份 250 ms，漏检坐标无效\n仅实测位置指数平滑：τ=15 ms，可关闭", BLUE, 18)
s.banner("适用判断：优先作为低开销基线；交叉、长遮挡和相似目标身份仍需验证。")

# 07
s = new("可选跟踪：ByteTrack 思路的时间戳工程适配", "用多目标轨迹池辅助关联，最终仍只锁定一个目标输出。", "byte_tracking.py；README.md「ByteTrack 与 P2 实验」", "这里是独立工程实现，参考ByteTrack两阶段关联思路，不是调用上游固定帧步BYTETracker。状态为cx、cy、w、h及其速度，恒速Kalman按真实dt预测，Hungarian进行全局分配。高分检测先关联，低分只续跟此前仍活动的已确认轨迹；已丢失轨迹恢复需高分。加入了小目标中心和协方差门限、强重叠机动恢复、歧义拒绝以及批量计算。这些改动适配实际帧间隔，但没有外观特征和伺服运动补偿。画面T是轨迹池ID，串口track_id是锁定次数编号，两者都不等于物理无人机身份。")
s.card(0.55, 2.08, 4.0, 3.88, "关联流程", "1. 按真实 Δt 预测轨迹\n2. 高分检测优先匹配\n3. 低分检测辅助续跟\n4. 新轨迹确认与超时清理", TEAL, 18)
s.card(4.74, 2.08, 3.94, 3.88, "工程适配", "• XYWH 恒速 Kalman\n• Hungarian 全局分配\n• 小目标 / 协方差门限\n• 机动恢复、歧义拒绝", BLUE, 18)
s.card(8.87, 2.08, 3.91, 3.88, "输出边界", "• 轨迹池缓存默认 1 s\n• 锁定身份保留仍为 250 ms\n• 预测仅参与关联\n• 漏检仍无有效位置输出", GOLD, 17)
s.banner("当前为显式可选：--tracker bytetrack；待真实连续视频对照后再决定默认方案。")

# 08
s = new("跟踪证据：交叉漏检场景改善，但仍是合成测试", "算法比较必须同时看有效观测、错跟和计算开销。", "output/tracker_comparison_final.json；benchmark_tracking.py", "固定合成轨迹不调用检测器，结论只对设定的几何运动、漏检和时间间隔成立。61帧交叉加短时漏检中，simple有效38帧，其中11帧错跟；ByteTrack有效56帧，错跟0帧。错跟计数是有效观测中的子集，不能把有效帧数当作正确帧数。微小目标变间隔两者66/70有效且0错跟，运动反向两者69/70有效且0错跟，说明新算法的优势并非所有场景都存在。独立CPU更新P95约0.24–0.27ms对1.19–1.46ms；与完整链路跟踪阶段耗时是两组测量，不能混为一谈。")
s.table(["合成条件", "simple 有效 / 错跟", "ByteTrack 有效 / 错跟"], [
    ["交叉 + 短时漏检（61 帧）", "38 / 11", "56 / 0"],
    ["微小目标 + 变间隔（70 帧）", "66 / 0", "66 / 0"],
    ["运动反向（70 帧）", "69 / 0", "69 / 0"]], [5.1, 3.55, 3.58], y=2.02, row_h=0.66, font=16)
s.text(0.65, 4.95, 3.0, 0.4, "独立 CPU 更新 P95", 19, TEXT, True)
s.text(4.05, 4.95, 3.9, 0.4, "simple：0.24–0.27 ms", 19, BLUE)
s.text(8.25, 4.95, 4.2, 0.4, "ByteTrack：1.19–1.46 ms", 18, TEAL)
s.text(0.65, 5.64, 11.9, 0.36, "“有效”仅表示输出有效位置，其中仍可能错跟；错跟数包含在有效帧数之内。", 13, MUTED)
s.banner("结论：存在改善关联的潜力；实飞身份保持、遮挡恢复和急转弯效果仍待评估。", color=GOLD)

# 09
s = new("已解决的问题：优化推理路径和阻塞输出", "同一受控回放中，默认尺寸引擎的完整链路处理吞吐提高约 47%。", "output/optimization_final_benchmark.json；README.md「本次改造对照」", "本页属于历史加速对照，180帧固定图片回放、去前30帧，无窗口、无真实UART、开JSONL。为隔离执行差异，跟踪参数统一为conf=track-conf=0.25、hold=0、confirm=1、scale-gate=0、smooth=0。相同640 FP16引擎从改造前40.47FPS到直接TensorRT59.43FPS，约提升46.9%，age P95从22.54到14.32ms。矩形引擎64.03FPS仍有精度变化，且录像时性能可能下降，因此不默认替换。本页与默认跟踪参数的下一页条件不同。age仅为主机read返回到编码前的时间，不含曝光、USB、串口线和电机响应。")
s.table(["同一受控离线回放", "处理 FPS", "age P95", "录像时 FPS"], [
    ["改造前，640 FP16", "40.47", "22.54 ms", "28.37"],
    ["改造后，640 + 直接 TensorRT", "59.43", "14.32 ms", "59.79"],
    ["可选矩形引擎 + 直接 TensorRT", "64.03", "13.93 ms", "54.24"]], [5.9, 1.95, 2.2, 2.18], y=2.02, row_h=0.65, font=16)
s.text(0.65, 4.94, 11.9, 0.7, "措施：FP16、缓冲区复用、减少 GPU 同步；预览限频；录像 / 日志移到后台。", 17)
s.text(0.65, 5.63, 11.9, 0.37, "条件：180 帧回放，去前 30 帧，无窗口 / 真实串口；使用统一对照参数，非当前默认参数。", 12, MUTED)
s.banner("这里的 FPS 是处理吞吐；age 是主机内耗时，两者都不能代替实机端到端测量。", color=GOLD)

# 10
s = new("当前默认参数下：ByteTrack 稳定性与开销需权衡", "相同 640 FP16 引擎、直接 TensorRT、同一 180 帧图片回放。", "output/bytetrack_pipeline_vectorized.json", "本页使用默认跟踪参数。simple无录像46.446FPS，age P95 18.119ms，跟踪阶段P95 0.727ms；ByteTrack42.989FPS，20.801ms和3.640ms。ByteTrack处理吞吐下降约7.4%，age P95增加约2.68ms。图片回放包含相邻图片的位置跳变，会积累丢失轨迹，因此适合看开销和输出完整性，不适合评估连续跟踪效果。回放中的有效观测频率也不能作为现场成功率。不要把本页46FPS与上一页59FPS解释成同条件性能退化。现阶段保留simple默认，并用现场数据决定算法是否切换。")
s.table(["跟踪路径", "无录像 FPS", "age P95", "跟踪计算 P95", "录像 FPS"], [
    ["simple（默认）", "46.45", "18.12 ms", "0.73 ms", "46.40"],
    ["ByteTrack（可选）", "42.99", "20.80 ms", "3.64 ms", "42.38"]], [3.1, 2.25, 2.35, 2.6, 1.93], y=2.05, row_h=0.74, font=16)
s.card(0.55, 4.62, 6.0, 1.38, "开销变化", "吞吐约 −7.4%；age P95 约 +2.68 ms", GOLD, 17)
s.card(6.78, 4.62, 6.0, 1.38, "当前选择", "保留 simple 默认，现场对照后再决定", TEAL, 17)
s.banner("这组图片间存在位置跳变：只评价开销与输出完整性，不评价真实连续跟踪准确性。", color=GOLD)

# 11
s = new("识别与关联问题：补数据，再比较算法收益", "下表区分已有证据与待现场确认的风险，避免把推测写成已发生故障。", "detection_consistency.json；tracker_comparison_final.json；tracking_core.py；byte_tracking.py", "远距离小目标问题有本地15/17检出的证据，但还没有距离分层的现场指标。模型训练来源在元数据中是target.yaml，当前目录未见足以审查场景覆盖和数据划分的训练报告，不能判断泛化覆盖。建议采集远距离、逆光、复杂背景、模糊和鸟类等负样本，按视频或场景分组划分，防止相邻帧泄漏。相似无人机交叉的风险来自几何关联能力边界和合成对照，ByteTrack提供运动信息但不解决全部外观身份问题。云台运动混入图像运动是明确的几何限制，因此旧UKF不用于输出预测位置；补偿方案需标定和时间对齐。")
s.table(["问题 / 证据", "原因或边界", "解决方法", "验证方式"], [
    ["微小目标漏检\n本地 15/17", "像素少；现场覆盖待审查", "补现场小目标 / 负样本\n对照分辨率与 P2", "尺寸 / 场景分层召回\n同时统计误检"],
    ["交叉可能串目标\n合成对照已见", "simple 主要依赖几何\n缺少外观身份信息", "ByteTrack 对照\n必要时评估外观特征", "错跟时长、ID 切换\n遮挡恢复率"],
    ["云台运动影响关联\n代码边界", "图像运动含相机运动\n恒速模型有假设", "时间同步 + 内参标定\n融合伺服角度 / 速度", "转台与实飞回放\n误差和关联稳定性"]], [2.7, 3.15, 3.38, 3.0], y=2.04, row_h=0.97, font=14)
s.banner("处理顺序：先定位“没检出”还是“检出但没关联”，再决定补数据、调门限或换模型。")

# 12
s = new("实时与闭环问题：降低积压，并补齐反馈和测量", "已做主机内优化；控制效果还取决于曝光、通信、标定与电机响应。", "latest_frame.py；async_outputs.py；README.md；SERIAL_PROTOCOL.md", "已定位的USB问题是1个驱动缓冲导致请求30但实际约15FPS，2个缓冲恢复约29.96FPS，应用层仍只保留最新帧。这是当前相机的实测结论，不应推广到所有设备。异步输出和预览限频处理了阻塞风险，但实际串口、GUI和负载仍需现场测量。平滑时间常数越大越滞后，当前仅轻量平滑，可对照smooth-ms=0并避免控制端叠加强滤波。max-age-ms=150是默认拒绝阈值而非实测延迟或已经标定的控制指标。MCU应落实无效帧和通信超时的失效动作；本仓库未实现MCU闭环。")
s.table(["问题", "已采用措施", "仍需解决 / 验证"], [
    ["相机供帧减半 / 旧帧积压", "V4L2 + MJPG；驱动缓冲 2\n后台持续采集 + 最新帧槽", "按真实负载核对供帧、跳帧\n曝光时间与模糊需现场权衡"],
    ["显示、录像和写盘阻塞", "预览独立限频\n录像 / 日志有界后台队列", "测带 GUI、录像、真实串口时 P95\n记录日志缺口和输出丢帧"],
    ["位置抖动与滤波滞后", "按时间间隔轻量平滑 τ=15ms\n漏检恢复时重置", "对照原始 / 平滑误差\n联合控制端避免过度滤波"],
    ["尚无闭环和端到端证据", "valid / STALE / CRC / 序号\n当前代码拒绝过期观测", "实现 MCU 超时策略、角度反馈\n测曝光到电机响应的完整延迟"]], [3.35, 4.2, 4.68], y=1.99, row_h=0.83, font=14)
s.banner("max-age-ms=150 是拒绝旧观测的起点参数；调小阈值本身不会缩短处理耗时。", color=GOLD)

# 13
s = new("小目标改进：P2 已完成结构检查，训练效果待验证", "把模型改进作为可回退实验，先建立真实数据，再报告收益。", "models/yolo11n-p2.yaml；train_p2.py；output/p2_structure_check.json", "当前YOLO11n-P2只验证结构、CPU前向和兼容权重加载，未训练、未生成部署模型。结构步长4/8/16/32，参数2666820，640输入候选34000。兼容迁移297/593是state_dict状态项数量，不是参数比例或模型已训练百分比。增加P2的设计意图是保留更细的空间信息，小目标收益和更多候选带来的推理后处理开销都需要训练后实测。正式训练必须指定现场单类别数据集并使用新目录，不覆盖现有mode/7模型。还应对照更高采集分辨率和推理分辨率，固定640输入时仅提高采集分辨率不保证小目标获得更多有效像素。")
s.metric(0.55, 2.05, 3.96, "4 / 8 / 16 / 32", "已验证检测步长", "P2 为步长 4 的新增检测尺度", BLUE)
s.metric(4.68, 2.05, 3.96, "2.67 M", "结构参数量", "2,666,820；不代表已训练", TEAL)
s.metric(8.81, 2.05, 3.96, "34,000", "640 输入候选数", "推理和后处理开销需重测", GOLD)
s.text(0.72, 4.25, 11.9, 0.5, "现场数据 → 分组划分 → 独立训练 → 精度 / 延迟对照 → 导出新引擎", 21, TEXT, True)
s.text(0.72, 5.25, 11.8, 0.55, "检查报告明确：trained=false；deployment_ready=false。\n兼容权重迁移 297/593 个状态项，新增检测头尚未训练。", 16, MUTED)
s.banner("待验证假设：更细尺度可能改善微小目标；只有独立测试才能确定收益与代价。", color=GOLD)

# 14
s = new("下一阶段路线：先现场基线，再闭环，最后做模型升级", "以下为建议优先级与交付物；具体阈值由现场基线和控制需求确定。", "依据当前代码边界与现有测试设计的实施建议", "P0先统一运行环境，因为当前Python导入系统Ultralytics8.3.77，仓库源码是8.3.65，直接改仓库可能不生效；固定环境、模型和参数，同时采集有人工身份真值的现场连续视频。P1在同一检测输出和时间戳上回放simple与ByteTrack，先确定关联收益；再在Jetson上跑完整链路看开销。P2并行补相机内参、固定焦距标定和伺服时间戳反馈，进行有保护措施的实机联调。P3再对照训练后的P2或分辨率方案，以独立测试集和完整链路P95选择部署版本。优先级表达的是依赖关系，不承诺具体周数和性能目标。")
s.table(["优先级", "重点工作", "交付物 / 判断依据"], [
    ["P0  建立现场基线", "固定环境 / 模型 / 参数\n采集真实连续视频并标注", "分场景数据集、失败样例清单\n可复现的检测与跟踪基线"],
    ["P1  选择跟踪方案", "同一检测输出和时间戳\n对照 simple / ByteTrack", "错跟、ID 切换、恢复耗时\n完整链路 P95 与有效观测频率"],
    ["P2  完成云台闭环", "标定内参与轴方向\n接入带时间戳的伺服反馈", "居中误差、超调、稳定时间\n丢失 / 断链后的预定动作"],
    ["P3  优化小目标模型", "现场数据训练 P2\n对照分辨率 / 矩形引擎", "尺寸分层召回 + 误检\n精度、延迟、资源共同选型"]], [2.8, 4.5, 4.93], y=2.0, row_h=0.82, font=14)
s.banner("P0 同时统一 Ultralytics 导入环境：系统 8.3.77 与仓库 8.3.65 当前不一致。", color=GOLD)

# 15
s = new("验证方法：分别评价“看见、跟对、够快、控稳”", "不同指标回答不同问题，采用同一数据、参数和时间口径做对照。", "benchmark_models.py；benchmark_tracking.py；performance.py；建议验证方案", "检测测试要使用独立场景并分目标像素尺寸统计精确率召回率，完整mAP需要另行标准评测；跟踪测试必须是连续视频，人工标注物理身份，记录错跟持续时间和恢复时间，不用随机图片拼接视频评判关联。重放同一候选框可以隔离跟踪器差异，再跑完整链路核对CPU/GPU和串口开销。实时性应同时记录吞吐、有效新鲜观测频率、主机age分位数和曝光到执行的端到端延迟。闭环先在可控目标和云台条件下测量误差、稳定时间、超调及失效动作，避免只凭画面看起来稳定做结论。所有改动都要保留基线，并记录模型hash、设备模式、曝光、焦距、参数和软件版本。")
s.card(0.55, 2.02, 6.0, 1.83, "看见：检测能力", "精确率 / 召回率；像素尺寸与场景分层\n单独统计鸟类、复杂背景等负样本误报", TEAL, 17)
s.card(6.78, 2.02, 6.0, 1.83, "跟对：身份稳定", "人工标注身份的连续视频\n错跟时长、ID 切换、漏检恢复时间", BLUE, 17)
s.card(0.55, 4.08, 6.0, 1.83, "够快：完整链路", "处理 / 有效观测频率；age P50/P95\n另测曝光 → UART → 控制执行延迟", BLUE, 17)
s.card(6.78, 4.08, 6.0, 1.83, "控稳：闭环效果", "居中误差、稳定时间、超调\n漏检、过期、断串口、进程退出的动作", GOLD, 17)
s.banner("现场工况至少覆盖：远近尺度、逆光、复杂背景、交叉遮挡、机动、云台转动。")

# 16
s = new("汇报结论：视觉链路已有基础，接下来补现场证据", "阶段成果、当前限制和下一步行动可以用这三句话收束。", "README.md；本地 benchmark JSON；本次 unittest（65 项通过）", "建议结尾原话：第一，我们完成了YOLO11n检测、单目标锁定、时效控制及UART观测输出，并通过FP16和直接TensorRT等优化降低了链路开销。第二，默认轻量方案与可选ByteTrack已经可对照，但真实飞行中的小目标召回、身份稳定和云台闭环仍缺少系统验证，P2只是结构实验。第三，下一步先采集并标注现场连续视频，用统一指标选择跟踪方案，同时完成标定、伺服反馈和MCU失效策略，再推进P2训练。本次重新运行65项自动测试全部通过，覆盖软件逻辑；本次没有重新执行GPU性能基准、相机实拍或电机联调。")
for y, title, body, color in [
        (2.1, "成果", "已实现：YOLO11n 检测、单目标锁定、UART 有效观测输出和链路优化。", TEAL),
        (3.48, "限制", "待验证：真实远距离小目标、交叉遮挡身份保持、完整控制链路效果。", GOLD),
        (4.86, "行动", "先建现场基线，再完成标定与反馈闭环；P2 训练作为独立改进实验。", BLUE)]:
    s.rect(0.55, y, 12.23, 1.12)
    s.text(0.83, y + 0.33, 1.2, 0.5, title, 25, color, True)
    s.text(2.25, y + 0.23, 10.15, 0.7, body, 18)
s.banner("软件验证：本次 65 项自动测试通过；性能数字引用已有报告，未新增实飞或闭环结论。")

# 17
s = new("附录：数据来源与答辩口径", "需要追问细节时，按测试类型定位证据。", "以下列出的本地文件；全部来源随项目保存", "常见问题答复：为什么不用旧UKF？相机在运动，图像速度混入云台运动，旧实现还有预测坐标语义不一致；当前不把预测位置作为控制观测。ByteTrack是不是已经上默认？没有，simple仍为默认。是否已经120FPS？没有，120是采集请求；回放处理FPS需附条件。96.15%是否准确率或mAP？它是153张本地图片conf0.1条件下的精确率。是否能保证物理身份不丢？不能，锁定ID和轨迹池ID都不是外观身份识别。能否直接角度控制？还需内参、焦距、轴方向标定和时间对齐的伺服反馈。补充文档一致性事项：RANGE_SERIAL_PROTOCOL.md开头仍写Jetson接收待对接，而range_protocol.py与主循环已经实现接收显示；以当前代码和README为准，后续应同步协议文档。")
s.table(["证据类型", "文件", "允许得出的结论"], [
    ["实现方案", "drone_tracking.py / tracking_core.py\nbyte_tracking.py / tensorrt_detector.py", "当前默认行为、可选能力与边界"],
    ["识别固定阈值匹配", "output/detection_consistency.json", "本地样本 precision / recall\n执行路径一致性"],
    ["合成跟踪对照", "output/tracker_comparison_final.json", "设定运动条件下的关联行为\n独立 CPU 更新开销"],
    ["历史加速 / 默认参数开销", "optimization_final_benchmark.json\nbytetrack_pipeline_vectorized.json", "各自测试条件下的处理吞吐\n主机 age 和计算耗时"],
    ["P2 与软件逻辑", "output/p2_structure_check.json\ntests/：65 项自动测试通过", "结构可加载、软件行为符合测试\n不证明实飞性能或控制效果"]], [2.6, 5.7, 3.93], y=1.95, row_h=0.72, font=12.8)
s.banner("口径底线：本地精确率 ≠ mAP；合成错跟 ≠ 实飞精度；主机 age ≠ 端到端延迟。", y=6.45, color=GOLD)


def write_odp():
    pages = []
    for i, s in enumerate(slides, 1):
        notes = (f'<presentation:notes><draw:frame presentation:class="notes" svg:x="0.6in" svg:y="0.6in" '
                 f'svg:width="7in" svg:height="8in"><draw:text-box>{para(s.notes, 12, "#000000")}</draw:text-box></draw:frame></presentation:notes>')
        pages.append(f'<draw:page draw:name="Slide{i}" draw:master-page-name="Master">{"".join(s.xml)}{notes}</draw:page>')
    namespaces = 'xmlns:office="urn:oasis:names:tc:opendocument:xmlns:office:1.0" xmlns:style="urn:oasis:names:tc:opendocument:xmlns:style:1.0" xmlns:text="urn:oasis:names:tc:opendocument:xmlns:text:1.0" xmlns:draw="urn:oasis:names:tc:opendocument:xmlns:drawing:1.0" xmlns:fo="urn:oasis:names:tc:opendocument:xmlns:xsl-fo-compatible:1.0" xmlns:svg="urn:oasis:names:tc:opendocument:xmlns:svg-compatible:1.0" xmlns:presentation="urn:oasis:names:tc:opendocument:xmlns:presentation:1.0"'
    content = (f'<?xml version="1.0" encoding="UTF-8"?><office:document-content {namespaces} office:version="1.2">'
               f'<office:automatic-styles>{"".join(v[1] for v in styles.values())}</office:automatic-styles>'
               f'<office:body><office:presentation>{"".join(pages)}</office:presentation></office:body></office:document-content>')
    style_doc = (f'<?xml version="1.0" encoding="UTF-8"?><office:document-styles {namespaces} office:version="1.2">'
                 '<office:styles/><office:automatic-styles><style:page-layout style:name="PageLayout">'
                 '<style:page-layout-properties fo:page-width="13.3333in" fo:page-height="7.5in" style:print-orientation="landscape"/>'
                 '</style:page-layout></office:automatic-styles><office:master-styles>'
                 '<style:master-page style:name="Master" style:page-layout-name="PageLayout"/>'
                 '</office:master-styles></office:document-styles>')
    manifest = ('<?xml version="1.0" encoding="UTF-8"?><manifest:manifest xmlns:manifest="urn:oasis:names:tc:opendocument:xmlns:manifest:1.0" manifest:version="1.2">'
                '<manifest:file-entry manifest:full-path="/" manifest:media-type="application/vnd.oasis.opendocument.presentation"/>'
                '<manifest:file-entry manifest:full-path="content.xml" manifest:media-type="text/xml"/>'
                '<manifest:file-entry manifest:full-path="styles.xml" manifest:media-type="text/xml"/>'
                '</manifest:manifest>')
    with zipfile.ZipFile(OUT / f"{STEM}.odp", "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("mimetype", "application/vnd.oasis.opendocument.presentation", compress_type=zipfile.ZIP_STORED)
        z.writestr("content.xml", content)
        z.writestr("styles.xml", style_doc)
        z.writestr("META-INF/manifest.xml", manifest)


def write_briefing():
    lines = [f"# {STEM}", "", "整理日期：2026-11-16。建议汇报时长：12–15 分钟，前 16 页为主体，第 17 页为附录。", "",
             "本文依据当前代码、模型元数据与已有本地测试报告整理。本次重新运行了 65 项自动测试，全部通过；未重新采集相机画面、测试 GPU 性能或联调云台。下述改进方向为建议，效果须经现场验证。", "",
             "## 可直接使用的汇报主线", "", "已完成视觉检测、锁定、有效观测输出及链路优化 → 本地证据支持当前方案的可用性 → 小目标、身份关联和运动补偿仍有限制 → 下一阶段用现场数据选算法、补标定与反馈闭环。", ""]
    for i, s in enumerate(slides, 1):
        lines += [f"## 第 {i} 页｜{s.title}", "", f"**本页结论：**{s.takeaway}", "", "**上屏内容：**", ""]
        for text in s.content:
            lines += ["- " + text.replace("\n", "；").removeprefix("• ")]
        lines += ["", "**讲解稿与限定条件：**", "", s.notes, "", f"**证据：** `{s.source}`", ""]
    lines += ["## 问题与方法汇总", "", "| 问题 | 当前状态与依据 | 建议处理 | 验证指标 |", "| --- | --- | --- | --- |",
              "| 远距离微小目标 | 本地微小标注检出 15/17；现场分层数据不足 | 补现场数据与负样本；评估推理尺寸和训练后的 P2 | 尺寸分层召回、误检、完整链路耗时 |",
              "| 交叉与遮挡串目标 | 合成交叉序列 simple 有 11 帧错跟；ByteTrack 为 0 | 保留双路径，用真实连续视频对照；必要时评估外观特征 | 错跟时长、ID 切换、恢复时间、P95 |",
              "| 云台运动混入目标运动 | 尚未接收角度 / 速度反馈，尚无运动补偿 | 标定内参和轴方向；建立反馈时间对齐后融合 | 云台转动条件下的关联与居中误差 |",
              "| 供帧减半与旧帧积压 | 当前相机 1 个驱动缓冲供帧减半已定位 | 采用 2 个驱动缓冲 + 应用最新帧槽 | 真实采集率、跳帧、主机 age |",
              "| 显示录像阻塞 | 已使用限频预览与后台有界输出 | 现场负载下测量，检查丢帧与日志缺口 | 完整循环 P95、有效新鲜观测频率 |",
              "| 抖动与平滑滞后 | 已有 15 ms 指数平滑，可关闭 | 对照原始 / 平滑；与 MCU 避免叠加强滤波 | 抖动、响应滞后、闭环超调 |",
              "| 无法直接形成角度闭环 | 图像归一化误差尚未做角度标定 | 标定焦距 / 内参，接入反馈，实现 MCU 控制 | 居中误差、稳定时间、失效动作 |",
              "| 端到端延迟未知 | age 仅覆盖主机 read 返回至报文编码前 | 对齐采样时间并测曝光到电机响应 | 端到端 P50 / P95，通信超时 |",
              "| 环境与文档不一致 | 系统 Ultralytics 8.3.77、仓库 8.3.65；测距协议文档开头滞后于代码 | 统一导入环境和依赖；同步测距接收现状文档 | 环境清单、导入路径、实机协议核对 |", "",
              "## 量化证据与复核入口", "",
              "- [默认识别与跟踪说明](../../README.md)",
              "- [主循环与默认参数](../../drone_tracking.py)",
              "- [simple 跟踪实现](../../tracking_core.py)",
              "- [ByteTrack 工程适配](../../byte_tracking.py)",
              "- [153 张图片固定阈值匹配](../detection_consistency.json)",
              "- [非整尺寸缩放的路径一致性](../detection_odd_size_consistency.json)",
              "- [合成轨迹跟踪对照](../tracker_comparison_final.json)",
              "- [默认跟踪参数的完整链路开销](../bytetrack_pipeline_vectorized.json)",
              "- [历史加速改造对照](../optimization_final_benchmark.json)",
              "- [P2 结构检查：未训练、不可部署](../p2_structure_check.json)",
              "- [视觉观测串口协议](../../SERIAL_PROTOCOL.md)", "",
              "复核软件逻辑命令：`python -m unittest discover -s tests -q`。", "",
              "### 汇报时避免的表述", "",
              "- 不写“识别准确率 96.15%”：应写“153 张本地图片、conf=0.1 条件下精确率 96.15%”。",
              "- 不写“ByteTrack 实飞零错跟”：0 错跟仅来自指定合成轨迹。",
              "- 不写“检测 120 FPS”：120 是相机采集请求。",
              "- 不写“端到端延迟 14 ms”：已有 age 只覆盖部分主机链路。",
              "- 不写“P2 已改善小目标”：当前仅验证结构，尚未训练。",
              "- 不写“云台已闭环 / 已有运动补偿”：本仓库视觉端尚未完成相应反馈融合。", ""]
    (OUT / "逐页讲稿与问题整理.md").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    write_odp()
    write_briefing()
    print(f"Generated {len(slides)} slides and briefing in {OUT}")
