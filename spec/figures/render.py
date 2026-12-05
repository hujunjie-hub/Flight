"""Render the specification diagrams as PNGs. Run with Python and Pillow."""

from pathlib import Path
from functools import lru_cache
from math import atan2, cos, sin
from os import environ

from PIL import Image, ImageDraw, ImageFont


HERE = Path(__file__).resolve().parent
FONT_DIR = Path(environ.get("WINDIR", "C:/Windows")) / "Fonts"
REGULAR = environ.get("FLIGHT_DIAGRAM_FONT", str(FONT_DIR / "msyh.ttc"))
BOLD = environ.get("FLIGHT_DIAGRAM_FONT_BOLD", str(FONT_DIR / "msyhbd.ttc"))
INK, MUTED = "#14243b", "#435970"
MAIN, FEEDBACK, POLICY, FAULT = "#234979", "#107969", "#965b15", "#a13843"
COLORS = {
    "main": ("#edf4fc", "#acc3e0", MAIN),
    "feedback": ("#e6f5f0", "#9bc9bc", FEEDBACK),
    "policy": ("#fff3dd", "#d8b171", POLICY),
    "fault": ("#fcecef", "#dbacb3", FAULT),
    "neutral": ("#f1f4f8", "#c2cbd7", MUTED),
}
SCALE = 2


@lru_cache
def font(size, bold):
    return ImageFont.truetype(BOLD if bold else REGULAR, size * SCALE)


def px(values):
    return tuple(round(v * SCALE) for v in values)


class Diagram:
    def __init__(self, title, subtitle, height, *, title_size=27, subtitle_size=16):
        self.image = Image.new("RGB", px((1080, height)), "white")
        self.draw = ImageDraw.Draw(self.image)
        self.draw.rectangle(px((0, 0, 1080, 98)), fill="#f3f7fb")
        self.draw.rectangle(px((0, 0, 7, 98)), fill=MAIN)
        self.text(37, 33, title, title_size, bold=True, anchor="lm")
        self.text(37, 70, subtitle, subtitle_size, color=MUTED, anchor="lm")

    def text(self, x, y, value, size=18, color=INK, bold=False, anchor="mm"):
        self.draw.text(px((x, y)), value, font=font(size, bold), fill=color,
                       anchor=anchor)

    def signal(self, x, y, symbol, subscript="", superscript="", color=MAIN, *, size=18):
        suffix_size = round(size * .72)
        base = font(size, True)
        small = font(suffix_size, True)
        width = base.getlength(symbol) / SCALE
        suffix = max(small.getlength(subscript), small.getlength(superscript)) / SCALE
        left = x - (width + suffix) / 2
        self.text(left, y, symbol, size, color, True, "lm")
        self.text(left + width, y + 5, subscript, suffix_size, color, True, "lm")
        self.text(left + width, y - 7, superscript, suffix_size, color, True, "lm")

    def box(self, x, y, w, h, title, detail="", tone="main", *, title_size=20, detail_size=15):
        fill, border, color = COLORS[tone]
        self.draw.rounded_rectangle(px((x, y, x + w, y + h)), radius=11 * SCALE,
                                    fill=fill, outline=border, width=2 * SCALE)
        offset = 13 if detail else 0
        self.text(x + w / 2, y + h / 2 - offset, title, title_size, color, True)
        if detail:
            self.text(x + w / 2, y + h / 2 + 15, detail, detail_size, MUTED)

    def line(self, *points, color=MAIN, dash=False, end=True):
        if dash:
            for (ax, ay), (bx, by) in zip(points, points[1:]):
                length = ((bx - ax) ** 2 + (by - ay) ** 2) ** .5
                for start in range(0, int(length), 12):
                    stop = min(start + 7, length)
                    a, b = start / length, stop / length
                    self.draw.line([px((ax + a*(bx-ax), ay + a*(by-ay))),
                                    px((ax + b*(bx-ax), ay + b*(by-ay)))],
                                   fill=color, width=2*SCALE)
        else:
            self.draw.line([px(p) for p in points], fill=color,
                           width=2*SCALE, joint="curve")
        if end:
            (ax, ay), (bx, by) = points[-2:]
            angle = atan2(by - ay, bx - ax)
            head = [px((bx, by))]
            for offset in (-.5, .5):
                head.append(px((bx-11*cos(angle+offset), by-11*sin(angle+offset))))
            self.draw.polygon(head, fill=color)

    def dot(self, x, y, color=MAIN):
        self.draw.ellipse(px((x-3.8, y-3.8, x+3.8, y+3.8)), fill=color)

    def sum(self, x, y, rotation=False):
        self.draw.ellipse(px((x-18, y-18, x+18, y+18)), fill="white",
                          outline=MAIN, width=2*SCALE)
        self.text(x, y, "Log" if rotation else "Σ", 13 if rotation else 20,
                  MAIN, True)
        if not rotation:
            self.text(x-25, y-15, "+", 15, MAIN)
            self.text(x-15, y+27, "−", 15, MAIN)

    def diamond(self, x, y, title, w=214, h=70):
        fill, border, color = COLORS["policy"]
        points = [(x-w/2, y), (x, y-h/2), (x+w/2, y), (x, y+h/2)]
        self.draw.polygon([px(p) for p in points], fill=fill)
        self.draw.line([px(p) for p in [*points, points[0]]], fill=border,
                       width=2*SCALE)
        self.text(x, y, title, 16, color, True)

    def save(self, name):
        self.image.save(HERE / f"{name}.png", optimize=True)


def control_overview():
    d = Diagram("四旋翼控制主链", "从 FMS 指令到电机输出 · 测量、推力与许可在对应节点接入", 323,
                title_size=32, subtitle_size=21)
    left = 22
    gap = 18
    stage_y, stage_height = 146, 84
    y = stage_y + stage_height / 2
    stages = [
        (107, "FMS", "模式 · 包线", "policy"),
        (106, "M5 制导", "轨迹预览", "main"),
        (111, "NMPC", "50 Hz 计划", "main"),
        (135, "推力与姿态", "接纳计划 / PD", "main"),
        (150, "姿态快环", "SO(3) · PID/ESO", "main"),
        (112, "X4 分配", "四路推力", "main"),
        (108, "M7 守卫", "复核许可", "policy"),
        (82, "ESC", "机体", "neutral"),
    ]
    signal_labels = [
        ("指令", ""), ("预览", ""), ("计划", ""), ("R", "d"),
        ("τ", "req"), ("f", "alloc"), ("", ""),
    ]
    centers = []
    for i, (w, title, detail, tone) in enumerate(stages):
        d.box(left, stage_y, w, stage_height, title, detail, tone, title_size=24, detail_size=18)
        centers.append(left + w / 2)
        if i < len(signal_labels):
            d.line((left + w, y), (left + w + gap, y))
            label, subscript = signal_labels[i]
            midpoint = left + w + gap / 2
            if subscript:
                d.signal(midpoint, 123, label, subscript, size=22)
            elif label:
                d.text(midpoint, 124, label, 20, MAIN)
        left += w + gap

    bottom = stage_y + stage_height
    fms, _, nmpc, mapping, attitude, allocator, guard, esc = centers
    for x, label, color in [
        (fms, "NMPC 可行性", POLICY),
        (nmpc - 31, "M3 状态", FEEDBACK),
        (mapping, "M5 航向", MAIN),
        (attitude, "M3 姿态 / 角速", FEEDBACK),
        (guard, "M4 许可", POLICY),
    ]:
        d.line((x, bottom+21), (x, bottom), color=color, dash=color == POLICY)
        d.text(x, bottom+34, label, 19, color)
    d.line((nmpc+38, bottom), (nmpc+38, bottom+21), color=POLICY, dash=True)
    d.text(nmpc+42, bottom+34, "可行性", 19, POLICY)
    d.line((allocator, 283), (allocator, bottom))
    d.signal(allocator+24, 256, "T", "d", size=22)
    d.text(allocator, 301, "轨迹推力 / 定高补偿", 20, MAIN)
    d.line((esc, bottom), (esc, bottom+21), color=FEEDBACK)
    d.text(esc-7, bottom+34, "传感器 → M3", 18, FEEDBACK)
    d.save("control-cascade")


def control():
    control_overview()

    d = Diagram("角速度轴的单拍控制律", "以第 k 拍为例 · 延时块输出上一拍保存的分配力矩", 580)
    d.sum(138, 207)
    d.sum(464, 207)
    d.box(210, 169, 154, 76, "PID", "比例 + 积分 − 微分", "main")
    d.box(560, 169, 170, 76, "X4 分配", "四路推力与反算", "main")
    d.box(855, 169, 184, 76, "M7 → 被控对象", "设备提交与机体运动", "neutral")
    d.line((38,207),(120,207))
    d.signal(74,187,"ω","k", "sp")
    d.line((156,207),(210,207))
    d.signal(182,187,"e","k")
    d.line((364,207),(446,207))
    d.signal(401,187,"τ","k","PID")
    d.line((482,207),(560,207))
    d.signal(521,187,"τ","k","req")
    d.line((730,207),(855,207))
    d.signal(792,187,"f","k","alloc")
    d.box(398, 325, 132, 74, "ESO", "预测角速度和扰动", "feedback")
    d.line((464,325),(464,225), color=FEEDBACK)
    d.signal(508,279,"d","k+1","est",FEEDBACK)
    d.box(600, 325, 115, 74, "", "上一拍力矩", "feedback")
    d.signal(657,349,"z",superscript="−1",color=FEEDBACK)
    d.line((650,245),(650,325), color=FEEDBACK)
    d.signal(687,281,"τ","k","alloc",FEEDBACK)
    d.line((600,362),(530,362), color=FEEDBACK)
    d.line((650,169),(650,135),(286,135),(286,169), color=POLICY, dash=True)
    d.line((947,169),(947,135),(650,135), color=POLICY, dash=True)
    d.dot(650,135,POLICY)
    d.text(468,119,"分配残差回算积分 · 下一拍使用",15,POLICY)
    d.text(789,119,"M7 匹配回执可修正残差",15,POLICY)
    d.box(831, 438, 182, 65, "M3 角速度估计", "以 State Time 采样", "feedback")
    d.line((947,245),(947,438), color=FEEDBACK)
    d.line((831,470),(138,470),(138,225), color=FEEDBACK)
    d.line((416,470),(416,399), color=FEEDBACK)
    d.dot(416,470,FEEDBACK)
    d.line((138,424),(186,424),(186,270),(254,270),(254,245), color=FEEDBACK)
    d.dot(138,424,FEEDBACK)
    d.text(269,285,"测量差分",15,FEEDBACK)
    d.signal(153,492,"ω","k", color=FEEDBACK)
    d.text(36, 541, "测量角速度同时进入误差求和、PID 的测量微分和 ESO。回执描述命令提交。",16,
           color=MUTED, anchor="lm")
    d.save("rate-feedback")

    d = Diagram("NMPC 与任务要求的反馈", "快速回退与慢速调整分属不同模块 · 下图反馈影响下一份参考", 340)
    for x, title, detail, tone in [
        (48,"M4 飞行管理","根据连续结果更新包线","policy"),
        (310,"M5 制导","按当前包线生成参考","main"),
        (572,"M6 NMPC","按状态和包线求解","main"),
        (834,"M6 快环","有效计划或受限 PD","feedback"),
    ]:
        d.box(x, 150, 198, 74, title, detail, tone)
    for x, label in [(246,"包线"),(508,"参考"),(770,"计划")]:
        d.line((x,187),(x+64,187))
        d.text(x+32,169,label,15,MAIN)
    d.line((672,224),(672,283),(147,283),(147,224), color=POLICY,dash=True)
    d.text(410,303,"带序号、版本和期限的可行性反馈",16,POLICY)
    d.save("nmpc-supervision")


def lane(name, title, subtitle, steps):
    d = Diagram(title, subtitle, 285)
    n = len(steps)
    gap, left, right = 34, 40, 1040
    w = (right-left-(n-1)*gap)/n
    for index, (heading, detail, tone) in enumerate(steps):
        x = left+index*(w+gap)
        d.text(x+8, 147, f"{index+1:02}", 17, COLORS[tone][2], True, "lm")
        d.box(x, 169, w, 72, heading, detail, tone)
        if index:
            d.line((x-gap,205),(x,205))
    d.save(name)


def decision(name, title, subtitle, steps, terminal, end_tone="feedback"):
    height = 229 + 100*len(steps)
    d = Diagram(title, subtitle, height)
    for i, (condition, forward, branch, result, tone) in enumerate(steps):
        y = 164+100*i
        d.diamond(295, y, condition, w=265)
        d.line((428,y),(670,y),color=COLORS[tone][2])
        d.text(548,y-19,branch,16,COLORS[tone][2])
        d.box(670,y-31,341,62,result,tone=tone)
        d.line((295,y+35),(295,y+65),color=MAIN)
        d.text(311,y+50,forward,16,MAIN,anchor="lm")
    y = 164+100*(len(steps)-1)+65
    d.box(140,y,310,65,terminal,tone=end_tone)
    d.save(name)


def architecture():
    d = Diagram("从测量到执行的系统结构", "同一导航快照驱动决策、参考生成与控制 · 许可交接独立于推力请求", 494)
    for x, title, detail in [
        (48,"四源 / HIL","原始观测"),
        (309,"M2 采集","校准、时刻与质量"),
        (570,"M3 导航","惯导传播、融合与回放"),
        (831,"导航快照","状态、能力、原点"),
    ]:
        d.box(x, 129, 200, 70, title, detail, "feedback")
    for x in (248,509,770):
        d.line((x,164),(x+61,164),color=FEEDBACK)
    for x, title, detail, tone in [
        (48,"M4 FMS","模式、权限及包线","policy"),
        (309,"M5 制导","授权参考 / 规划状态","main"),
        (570,"M6 控制","NMPC / 快环 / 分配","main"),
        (831,"M7 输出","帧边界校验／有限提交","policy"),
    ]:
        d.box(x, 303, 200, 72, title, detail, tone)
    for x in (248,509,770):
        d.line((x,339),(x+61,339))
    d.line((930,199),(930,252),(148,252),(148,303),color=FEEDBACK)
    for x in (409,670):
        d.line((x,252),(x,303),color=FEEDBACK)
        d.dot(x,252,FEEDBACK)
    d.text(505,232,"状态、时刻与能力",16,FEEDBACK)
    d.line((148,375),(148,428),(930,428),(930,375),color=POLICY,dash=True)
    d.text(540,450,"M4 许可或撤销",16,POLICY)
    d.save("system-architecture")


def timeline():
    d = Diagram("从物理时刻到消费截止", "四个时刻都在 FCU 单调时间轴上 · 业务期限还可进一步缩短可消费窗口", 267)
    xs = [115,380,650,935]
    d.line((55,173),(1032,173))
    for x, title, detail in zip(xs, ["状态时刻","发布时刻","评估时刻","到期时刻"],
                                ["物理样本或状态","下游可见","检查当时是否有效","自此拒绝"]):
        d.dot(x,173)
        d.text(x,143,title,20,MAIN,True)
        d.text(x,205,detail,16,MUTED)
    d.save("message-time")


def fusion():
    d = Diagram("四源时间基准与导航输入", "每路保留独立物理时刻 · 辅助观测异步进入导航", 453)
    routes = [
        ("ADIS16505","TIM2_CH4 捕获 DRDY","扣除固定管线延迟","IMU 增量"),
        ("UM982","PPS + RECTIMEA","定位历元映射到单调时间","GNSS 位置 / 速度"),
        ("BMP585","DRDY / 受控测时窗","气压转换与时间不确定度","气压高度"),
        ("BMM350","独立 DRDY","本地捕获后完成标定","机体磁场"),
    ]
    for i,(sensor, source, mapped, value) in enumerate(routes):
        y=119+i*80
        d.box(39,y,150,58,sensor,tone="neutral")
        d.box(234,y,240,58,source,tone="main")
        d.box(519,y,260,58,mapped,tone="main")
        d.box(824,y,217,58,value,tone="feedback")
        for x, target in [(189,234),(474,519),(779,824)]:
            d.line((x,y+29),(target,y+29))
    d.save("sensor-time")

    d = Diagram("误差状态滤波递推", "名义状态与协方差共同传播 · 辅助观测在自身历元更新并反馈名义状态", 451)
    d.box(43,153,153,69,"IMU 增量","相邻样本积分","neutral")
    d.box(271,153,166,69,"惯导传播","更新名义状态")
    d.box(271,281,166,69,"误差传播","更新协方差")
    d.box(525,184,191,84,"创新与门限","预报观测、残差、NIS","policy")
    d.box(822,184,199,84,"校正与反馈","更新协方差、注入误差","feedback")
    d.box(525,319,191,60,"对应历元观测","GNSS / 气压 / 磁场","neutral")
    d.line((196,187),(271,187))
    d.line((233,187),(233,315),(271,315))
    d.dot(233,187)
    d.line((437,187),(484,187),(484,208),(525,208))
    d.line((437,315),(484,315),(484,242),(525,242))
    d.line((621,319),(621,268))
    d.line((716,226),(822,226),color=FEEDBACK)
    d.text(769,207,"通过",16,FEEDBACK)
    d.line((921,184),(921,126),(354,126),(354,153),color=FEEDBACK)
    d.text(680,113,"更新后的名义状态用于下一步传播",16,FEEDBACK)
    d.line((920,268),(920,402),(354,402),(354,350),color=FEEDBACK)
    d.text(710,426,"更新后的协方差用于下一步误差传播",16,FEEDBACK)
    d.save("eskf-recursion")

    d = Diagram("延迟观测的回放与提交", "活动状态继续推进 · 影子候选追到已完成边界才能交换", 462)
    for x, title, detail in [(44,"选择检查点","恢复名义状态和协方差"),
                             (374,"限额回放","按历元重放 IMU 与观测"),
                             (704,"验证提交条件","版本、日志及已完成边界")]:
        d.box(x,148,270,73,title,detail)
    for x in (314,644):
        d.line((x,184),(x+60,184))
    d.line((839,221),(839,280),(185,280),end=False)
    for x,title,detail,condition,tone in [
        (185,"交换活动状态","刷新覆盖的检查点","版本一致且日志闭合","feedback"),
        (510,"延后或重选基点","保持当前活动状态","日志或边界变化","neutral"),
        (839,"记录放弃原因","保持当前活动状态","超期或不可恢复","fault"),
    ]:
        d.line((x,280),(x,358),color=COLORS[tone][2])
        d.text(x+10,317,condition,16,COLORS[tone][2],anchor="lm")
        d.box(x-128,358,256,70,title,detail,tone)
    d.save("fusion-replay")


def sequence(name, title, subtitle, actors, events, notes=()):
    height = 211+68*len(events)
    d = Diagram(title, subtitle, height)
    xs = [170,540,910]
    for x, actor in zip(xs,actors):
        d.box(x-107,115,214,50,actor,tone="neutral")
        d.line((x,165),(x,height-40),color="#a4b3c3",dash=True,end=False)
    for i,(a,b,label,tone,dash) in enumerate(events):
        x,y = xs[a],xs[b]
        level = 214+68*i
        d.line((x,level),(y,level),color=COLORS[tone][2],dash=dash)
        d.text((x+y)/2,level-21,label,17,COLORS[tone][2],True)
    for j,note in enumerate(notes):
        d.text(37,height-26-j*20,note,15,MUTED,anchor="lm")
    d.save(name)


def lifecycle():
    d = Diagram("启动事务与资源所有权", "BSP 先就绪，Runtime 按依赖取得资源，随后才能启动消费任务", 338)
    for x,title,detail in [(40,"BSP","时钟 / 板级设备"),(298,"Runtime","配置 / IPC / 算法"),
                           (556,"启动任务","按依赖启动消费者"),(814,"RUNNING","所有权已登记")]:
        d.box(x,140,224,72,title,detail,"feedback" if x==814 else "main")
        if x!=40:
            d.line((x-34,176),(x,176))
    d.line((410,212),(410,258),(664,258),color=FAULT)
    d.line((668,212),(668,242),color=FAULT,end=False)
    d.box(664,242,374,65,"初始化 / 启动失败 → 停止与回滚",tone="fault")
    d.save("runtime-start")
    decision("runtime-stop","停机事务与线程回收","STOPPING · 抑制和撤销优先 · 通知任务退出并等待 idle 接管",
             [("抑制与退出均确认？","确认","失败或超时","保持 STOPPING，主线程重试","fault")],
             "释放设备、算法和 IPC")


def fms():
    lane("fms-cycle","FMS 周期与快照交接","Mission 线程按周期消费证据，先向守卫交接许可",
         [("读入证据","链路、导航和请求","neutral"),("更新状态","接地、Home、能力","main"),
          ("仲裁与转换","权限、故障、任务","main"),("发布结果","许可、预检与回执","feedback")])
    decision("fms-arm","解锁状态转换","DISARMED 收到 ARM 请求 · ARMED 后另有首参考期限",
             [("预检及模式通过？","进入 ARMING","拒绝","保持 DISARMED","fault"),
              ("Home 和输出可用？","通过","失败","回到 DISARMED","fault")],"进入 ARMED")
    d = Diagram("航点推进与参考绑定", "从已加载的任务显式启动 · 每周期按有效导航计算距离、速度和停留时间", 352)
    d.box(44,145,188,70,"LOADED","已提交任务","neutral")
    d.box(292,145,188,70,"RUNNING","授权当前航点")
    d.line((232,180),(292,180))
    d.line((480,180),(543,180))
    d.diamond(660,180,"到达判据满足？",w=234)
    d.line((777,180),(829,180))
    d.text(803,158,"是",15,MAIN)
    d.box(829,145,200,70,"推进任务","换航点或 COMPLETED","feedback")
    d.line((660,215),(660,263),color=MUTED)
    d.text(682,241,"否",15,MUTED)
    d.box(530,263,260,61,"保持当前航点","下一周期继续评估","neutral")
    d.save("fms-waypoint")
    decision("fms-failsafe","故障动作优先顺序","ACTION_REQUIRED · 自上而下执行首个可用动作",
             [("已有可行的降落？","否","是","继续降落","feedback"),
              ("失联且可返航？","否","是","AUTO_RETURN","feedback"),
              ("可自动降落？","否","是","AUTO_LAND","feedback"),
              ("飞手可控姿？","否","是","MANUAL_ATTITUDE","feedback")],
             "锁存 TERMINAL","fault")
    sequence("fms-permit","参考许可与执行器提交","M4 核查上周期 READY 参考 · M7 在实际帧边界复核授权",
             ["Mission · M4 / M5","M7 输出守卫","M6 控制"],
             [(0,1,"更新 Permit 或撤销","policy",True),(0,2,"发布匹配的控制计划","main",False),
              (2,1,"提交同绑定的推力需求","main",False),(1,2,"已完成帧的提交回执","feedback",True)])


def hardware():
    sequence("dshot-timing","DShot 帧提交与完成回执","常规输出由 M7 提交 · 定频台架可由 TIM2_CH1 触发 · TIM2_CH2 超时关断",
             ["M7 / 适配器","TIM1 驱动","DMA Burst"],
             [(0,1,"复核许可并提交四路码","policy",True),
              (1,2,"首位已预装，搬运后续 15 位及零尾","main",False),
              (2,1,"最后一组比较计数已写入","feedback",True),
              (1,0,"零尾结束，完成计数增加","feedback",True)],
             ["撤销会取消当前回执事务，新许可仍可独立提交和确认。"])
    decision("config-restore","校准恢复与默认值","启动先加载编译默认值 · NOR 候选须匹配芯片 UID、Profile、校验和提交标记",
             [("有有效的校准记录？","有","无","保留编译默认值","neutral")],"恢复最新有效代次")


if __name__ == "__main__":
    control()
    architecture()
    timeline()
    fusion()
    lifecycle()
    fms()
    hardware()
