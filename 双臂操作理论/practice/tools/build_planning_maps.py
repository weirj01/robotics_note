"""Explicit semantic graphs for chapter maps; arrows are authored individually."""

from pathlib import Path
from html import escape

OUT = Path(__file__).resolve().parents[2] / "assets/figures/03_closed_chain_planning"
COLORS = {
    "input": ("#e4effe", "#2053a0"),
    "calc": ("#def3e8", "#087755"),
    "decision": ("#fff0dc", "#965514"),
    "output": ("#eee8fa", "#6940a0"),
}


class Diagram:
    def __init__(self, name, title, subtitle, height=1000, width=1200):
        self.name, self.width, self.height = name, width, height
        self.nodes, self.edges = [], []
        self.title, self.subtitle = title, subtitle

    def box(self, key, x, y, title, *lines, w=340, h=100, kind="calc"):
        self.nodes.append((key, x, y, w, h, title, lines, kind))
        return self

    def arrow(self, start, end, label="", points=None, label_position=None):
        self.edges.append((start, end, label, points, label_position))
        return self

    def save(self):
        pieces = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" viewBox="0 0 {self.width} {self.height}" font-family="Noto Sans CJK SC, sans-serif">',
            '<defs><marker id="arrow" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0 0L8 4L0 8Z" fill="#64748b"/></marker></defs>',
            '<rect width="100%" height="100%" fill="white"/>',
            f'<text x="{self.width/2}" y="34" text-anchor="middle" font-size="25" font-weight="bold" fill="#26384d">{escape(self.title)}</text>',
            f'<text x="{self.width/2}" y="64" text-anchor="middle" font-size="17" fill="#475569">{escape(self.subtitle)}</text>',
        ]
        nodes = {n[0]: n for n in self.nodes}
        for a, b, label, points, label_position in self.edges:
            A, B = nodes[a], nodes[b]
            if points is None:
                start = (A[1] + A[3] / 2, A[2] + A[4])
                end = (B[1] + B[3] / 2, B[2])
                middle = (start[1] + end[1]) / 2
                points = [start, (start[0], middle), (end[0], middle), end]
            path = "M" + " L".join(f"{x},{y}" for x, y in points)
            pieces.append(
                f'<path d="{path}" fill="none" stroke="#64748b" stroke-width="2" marker-end="url(#arrow)"/>'
            )
            if label:
                x, y = points[len(points) // 2]
                if len(points) == 2:
                    x, y = (points[0][0] + points[1][0]) / 2, (points[0][1] + points[1][1]) / 2
                x, y = label_position if label_position else (min(x + 8, self.width - 150), y - 7)
                anchor = "middle" if label_position else "start"
                label_width = 16 * len(label) + 12
                left = x-label_width/2 if anchor == "middle" else x-5
                pieces.append(f'<rect x="{left}" y="{y-18}" width="{label_width}" height="24" rx="3" fill="white"/>')
                pieces.append(
                    f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="16" fill="#7c4510">{escape(label)}</text>'
                )
        for _, x, y, w, h, title, lines, kind in self.nodes:
            fill, stroke = COLORS[kind]
            pieces.append(
                f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{fill}" stroke="{stroke}"/>'
            )
            pieces.append(
                f'<text x="{x+w/2}" y="{y+28}" text-anchor="middle" font-size="20" font-weight="bold" fill="{stroke}">{escape(title)}</text>'
            )
            for i, line in enumerate(lines):
                pieces.append(
                    f'<text x="{x+w/2}" y="{y+54+23*i}" text-anchor="middle" font-size="16" fill="#26384d">{escape(line)}</text>'
                )
        pieces.append("</svg>")
        (OUT / self.name).write_text("\n".join(pieces) + "\n")


def build():
    d = Diagram(
        "map_ch1.svg",
        "三种规划入口与各自的计算链",
        "固定抓取下三条均保持闭链；左列是本章主线，详细流程见§2.2",
        790,
    )
    d.box("in", 430, 90, "固定抓取与任务输入", "起终要求、C_L / C_R、障碍环境", kind="input")
    for key, x, title, line in [
        ("o", 40, "物体位姿入口", "§2.3 构造物体路径与选择取样步长"),
        ("l", 430, "主臂构型入口", "先给 q_L(s)：主臂路径"),
        ("j", 820, "联合关节空间入口", "搜索 q=(q_L,q_R)，显式闭链"),
    ]:
        d.box(key, x, 250, title, line, kind="input").arrow("in", key, "备选")
    d.box("ot", 40, 400, "§2.2 物体生成双臂目标", "T_L=T_O C_L；T_R=T_O C_R")
    d.box("lt", 430, 400, "主臂 FK 生成从臂目标", "T_L=FK_L(q_L)；T_R=T_L T_rel*")
    d.box("jt", 820, 400, "约束扩展与局部连接", "采样引导 → 校正/参数化 → 合法边", "第5–6章展开")
    d.box("oi", 40, 540, "§2.4 连续双臂IK与局部连接", "保留分支；实际连接须通过验证")
    d.box("li", 430, 540, "只求从臂连续 IK", "保留已给定的主臂路径")
    d.box(
        "v",
        430,
        680,
        "第4章 验证：联合状态与实际边",
        "目标、闭链、限位、碰撞；失败诊断",
        h=85,
        kind="output",
    )
    for a, b in [
        ("o", "ot"),
        ("ot", "oi"),
        ("l", "lt"),
        ("lt", "li"),
        ("j", "jt"),
        ("oi", "v"),
        ("li", "v"),
        ("jt", "v"),
    ]:
        d.arrow(
            a, b, points=[(990, 500), (990, 660), (600, 660), (600, 680)] if a == "jt" else None
        )
    d.save()

    d = Diagram(
        "map_ch1_detail.svg",
        "物体中心式路径生成：从关键位姿到已验证的实际边",
        "按区间顺序求解；验证嵌入循环；可选物体粗查不替代完整验证",
        1450, width=1500,
    )
    d.box("input", 450, 100, "输入与路径准备（§2.3）",
          "关键位姿、抓取变换、起始构型、模型与环境",
          "规定连续物体曲线和取样位置；设置有限细分预算",
          w=600, h=110, kind="input")
    d.box("start", 450, 255, "起始构型有效且达到首目标？",
          "§2.4 初始化已验证前缀及待处理目标区间",
          w=600, h=95, kind="decision")
    d.box("badstart", 30, 255, "起点检查失败",
          "返回失败原因，不生成执行路径", w=350, h=95, kind="output")
    d.box("pending", 450, 405, "还有待处理的目标区间？",
          "仅在上一区间已通过后推进", w=600, h=95, kind="decision")
    d.box("success", 30, 405, "全部区间完成：返回成功",
          "输出实际边、曲线及验证等级", w=350, h=95, kind="output")
    d.box("target", 450, 550, "取下一目标，生成左右夹爪目标（§2.2）",
          "沿§2.3规定的物体曲线求位姿；结合固定抓取变换",
          "使用前缀末构型作为连续IK种子", w=600, h=110)
    d.box("ik", 450, 710, "连续求解双臂IK（§2.4）",
          "候选关节构型，或IK失败", w=600, h=95)
    d.box("state", 450, 855, "检查目标、状态和关节跳变（§2.4 / 第4章）",
          "先检查IK输出格式与目标达成；再检查闭链、限位、碰撞",
          "目标或输出错误直接失败；合法状态还须满足跳变阈值",
          w=600, h=110, kind="decision")
    d.box("edge", 450, 1015, "构造并验证实际局部边（§2.4 / 第4章）",
          "保留规定的物体曲线与IK分支；检查中间状态及验证等级",
          "仅接受已声明通过的实际连接，未知不算通过",
          w=600, h=110, kind="decision")
    d.box("save", 450, 1175, "保存实际边，更新已验证前缀",
          "保留曲线求值器；完成当前区间后继续下一待处理区间",
          w=600, h=100)
    d.box("classify", 1130, 710, "失败分类与重试判定",
          "接口错误或细分上限：退出",
          "可重试且未达上限：细分",
          w=340, h=125, kind="decision")
    d.box("split", 1130, 1015, "按原目标曲线二分区间",
          "更新深度，保留已验证前缀",
          "先处理前半，再处理后半",
          w=340, h=110)
    d.box("fail", 1130, 1305, "失败退出并报告原因",
          "契约异常按接口约定抛出",
          "已验证前缀不算任务成功",
          w=340, h=110, kind="output")
    d.arrow("input", "start")
    d.arrow("start", "pending", "是", label_position=(775, 385))
    d.arrow("start", "badstart", "否", points=[(450,300),(380,300)], label_position=(415,285))
    d.arrow("pending", "success", "否", points=[(450,450),(380,450)], label_position=(415,435))
    d.arrow("pending", "target", "是", label_position=(775, 530))
    d.arrow("target", "ik")
    d.arrow("ik", "state", "有候选", label_position=(790, 840))
    d.arrow("ik", "classify", "失败", points=[(1050,755),(1130,755)], label_position=(1090,740))
    d.arrow("state", "edge", "通过", label_position=(780, 995))
    d.arrow("state", "classify", "未通过", points=[(1050,910),(1090,910),(1090,800),(1130,800)], label_position=(1090,890))
    d.arrow("edge", "save", "通过", label_position=(780, 1155))
    d.arrow("edge", "classify", "未通过", points=[(1050,1070),(1110,1070),(1110,820),(1130,820)], label_position=(1090,1110))
    d.arrow("classify", "split", "允许细分", label_position=(1310, 945))
    d.arrow("classify", "fail", "不可重试 / 上限", points=[(1470,775),(1485,775),(1485,1350),(1470,1350)], label_position=(1380,1285))
    d.arrow("save", "pending", "继续", points=[(450,1225),(410,1225),(410,475),(450,475)], label_position=(410,1195))
    d.arrow("split", "pending", "按顺序重试", points=[(1300,1125),(1300,1290),(390,1290),(390,515),(1070,515),(1070,450),(1050,450)], label_position=(1210,1275))
    d.save()

    d = Diagram(
        "map_ch2.svg",
        "先定作用域，再选约束表示与接口",
        "路径要求贯穿实际边；目标要求只用于采样或终点判定",
        770,
    )
    d.box("task", 430, 90, "任务需求与抓取几何", "分别标 path / goal、等式 / 不等式", kind="input")
    d.box("p", 80, 250, "路径要求", "闭链等式；水平要求或姿态容差", w=450)
    d.box("g", 670, 250, "目标要求", "可接受物体位姿区域或构型集合", w=450)
    d.arrow("task", "p", "作用域").arrow("task", "g", "作用域")
    d.box(
        "pm",
        80,
        410,
        "约束模型与状态/边验证",
        "等式：phi、Jacobian、投影",
        "区间：TSR坐标判定或不等式处理",
        w=450,
        h=110,
    )
    d.box(
        "gm",
        670,
        410,
        "目标表示与合法目标采样",
        "TSR / TSR Chain → 位姿 → IK",
        "闭链、限位、碰撞及区域复验",
        w=450,
        h=110,
    )
    d.arrow("p", "pm").arrow("g", "gm")
    d.box(
        "planner",
        330,
        640,
        "规划器契约",
        "实际边满足路径要求；终点落入合法目标集合",
        w=540,
        kind="output",
    )
    d.arrow("pm", "planner", "验证实际路径", label_position=(305, 570)).arrow(
        "gm", "planner", "目标根 / 目标判定", label_position=(895, 570)
    )
    d.save()

    d = Diagram(
        "map_ch3.svg",
        "共用几何、备选遍历策略与最终合法边",
        "切向预测可与策略组合；不是与 Atlas / TB 互斥的第四类",
        850,
    )
    d.box("math", 430, 90, "共用数学与模型", "phi、J_phi、法向校正、切空间 Z", kind="input")
    d.box("p", 40, 270, "Projection 遍历", "小步预测 → 非线性投影", "可选切向引导")
    d.box("a", 430, 270, "Atlas 遍历", "chart 低维坐标 → 非线性逆映射", "有效域、重叠与图切换")
    d.box("t", 820, 270, "Tangent Bundle 遍历", "局部切空间近似；按需校正", "允许内部近似候选")
    for k in ["p", "a", "t"]:
        d.arrow("math", k, "备选实现")
    d.box("pv", 40, 450, "约束路径生成", "逐步校正与进度检查")
    d.box("av", 430, 450, "真实流形局部遍历", "保持局部坐标并管理 chart")
    d.box("tv", 820, 450, "输出前重建真实路径", "校正失败 → 拒绝 / 继续搜索", kind="decision")
    for a, b in [("p", "pv"), ("a", "av"), ("t", "tv")]:
        d.arrow(a, b)
    d.box(
        "v",
        430,
        650,
        "统一验收与接口输出",
        "状态、闭链、实际边碰撞、终点桥接",
        "合法边 / 合法前缀 / 失败原因",
        h=110,
        kind="output",
    )
    for k in ["pv", "av", "tv"]:
        d.arrow(k, "v")
    d.save()

    d = Diagram(
        "map_ch4.svg",
        "双向约束搜索：成功、继续与预算退出",
        "EXTEND 到达随机引导目标，不等于两棵树已连接",
        1130,
    )
    d.box(
        "init", 430, 90, "初始化合法起点树与目标树", "保存根身份、父指针及真实局部边", kind="input"
    )
    d.box("budget", 430, 230, "是否还有搜索预算？", "是：继续；否：TIMEOUT", kind="decision")
    d.box("fail", 830, 230, "失败退出", "保留诊断，不返回伪成功", kind="output")
    d.box("ext", 430, 380, "Sample → Nearest → EXTEND(A)", "生成并验证一段约束局部边")
    d.box(
        "status",
        430,
        520,
        "A 是否有合法进展？",
        "TRAPPED：否；ADVANCED/REACHED：是",
        kind="decision",
    )
    d.box("swap", 40, 690, "交换搜索角色，继续", "保留已有合法节点与边")
    d.box("conn", 430, 690, "CONNECT(B, A的新节点)", "多次 EXTEND；直到停滞、到达或预算")
    d.box("reach", 430, 840, "B 是否真正 REACHED？", "并已验证实际桥接", kind="decision")
    d.box(
        "ok",
        430,
        1000,
        "按起点/目标根恢复真实边",
        "几何问题允许反转时拼接；输出可行路径",
        kind="output",
    )
    d.arrow("init", "budget").arrow("budget", "fail", "否", [(770, 280), (830, 280)])
    d.arrow("budget", "ext", "是").arrow("ext", "status").arrow("status", "conn", "是")
    d.arrow("status", "swap", "否", [(430, 570), (210, 570), (210, 690)])
    d.arrow("conn", "reach").arrow("reach", "ok", "是")
    d.arrow("reach", "swap", "否", [(430, 890), (390, 890), (390, 740), (380, 740)])
    d.arrow("swap", "budget", "下一轮", [(40, 740), (15, 740), (15, 280), (430, 280)])
    d.save()

    d = Diagram(
        "map_ch5.svg",
        "几何查询是验证器的能力，不是全部合法性",
        "状态检查与实际运动验证有不同输入；CCD 必须匹配实际运动模型",
        850,
    )
    d.box("geom", 40, 100, "几何模型与碰撞对", "FK、附着物、环境、ACM", kind="input")
    d.box("rules", 820, 100, "闭链与关节/任务要求", "残差、阈值、限位和区域", kind="input")
    d.box("query", 40, 290, "距离 / 碰撞查询", "宽相筛选 → 窄相查询", "返回距离、最近点或布尔值")
    d.arrow("geom", "query")
    d.box("state", 430, 460, "state_valid(q)", "结合规则与该构型的几何查询")
    d.arrow("query", "state", "查询结果", label_position=(260, 415)).arrow(
        "rules",
        "state",
        "规则",
        [(820, 150), (790, 150), (790, 425), (600, 425), (600, 460)],
        label_position=(790, 410),
    )
    d.box("motion", 820, 290, "实际局部边或控制器插值", "曲线模型、区间、位移界", kind="input")
    d.box(
        "edge",
        820,
        630,
        "edge_valid(edge)",
        "沿实际曲线调用状态/距离查询",
        "或使用适配的 CCD / 保守细分",
        h=110,
    )
    d.arrow(
        "motion",
        "edge",
        "运动输入",
        [(1160, 340), (1180, 340), (1180, 685), (1160, 685)],
        label_position=(1100, 550),
    )
    d.arrow("state", "edge", "多次查询")
    d.box(
        "result",
        300,
        770,
        "输出验证级别",
        "sampled_pass / certified / fail / unknown",
        w=600,
        h=65,
        kind="output",
    )
    d.arrow("edge", "result")
    d.save()

    d = Diagram(
        "map_ch6.svg",
        "闭链路径 SQP：构造、试探、复验与迭代",
        "协同项为可选软代价；失败保留有效路径，接受后重建非线性模型",
        1250,
    )
    d.box("in", 430, 90, "初始合法路径与固定端点", "Q、参考路径、代价权重、容差", kind="input")
    d.box(
        "model",
        430,
        240,
        "当前迭代重新装配",
        "差分/协同目标；闭链与距离线性化",
        "内点变量、梯度、PSD Hessian近似",
        h=110,
    )
    d.box("qp", 430, 410, "求信赖域 QP 增量", "在线性约束与增量界内求解")
    d.box("solved", 430, 550, "子问题有可用解？", "是：构造候选；否：保留Q并缩步", kind="decision")
    d.box("trial", 430, 700, "候选校正与实际边重建", "重算目标、非线性闭链、距离与限位")
    d.box("accept", 430, 850, "合法且最终代价下降？", "是：接受Q；否：拒绝候选", kind="decision")
    d.box("shrink", 40, 850, "保留旧Q，缩小信赖域", "不执行或返回非法候选")
    d.box(
        "stop", 430, 1000, "达到本例迭代预算？", "否：以当前Q重新装配；是：退出", kind="decision"
    )
    d.box(
        "out",
        430,
        1160,
        "最后一条有效路径与日志",
        "不能用投影前代价代替最终改善",
        h=65,
        kind="output",
    )
    for a, b in [
        ("in", "model"),
        ("model", "qp"),
        ("qp", "solved"),
        ("solved", "trial"),
        ("trial", "accept"),
    ]:
        d.arrow(a, b, "是" if a == "solved" else "")
    d.arrow("solved", "shrink", "否", [(430, 600), (210, 600), (210, 850)])
    d.arrow("accept", "shrink", "否", [(430, 900), (380, 900)])
    d.arrow("accept", "stop", "是：接受", label_position=(650, 980))
    d.arrow(
        "shrink",
        "stop",
        "缩步后判断",
        [(210, 950), (210, 1025), (430, 1025)],
        label_position=(305, 1015),
    )
    d.arrow("stop", "out", "是")
    d.arrow("stop", "model", "否：下一轮", [(770, 1050), (1130, 1050), (1130, 295), (770, 295)])
    d.save()

    d = Diagram(
        "map_ch7.svg",
        "同一闭链几何路径的两条时标路线",
        "共性：共同进度、链式法则、关节限制；不是所有路线都要反向传播",
        840,
    )
    d.box("q", 430, 90, "合法连续路径 q(s)", "闭链插值、路径导数、两臂统一关节限制", kind="input")
    d.box(
        "chain",
        430,
        240,
        "共用链式法则",
        "dq/dt = q′(s) · ds/dt",
        "d²q/dt² = q″(s) · (ds/dt)²",
        "+ q′(s) · d²s/dt²",
        h=125,
    )
    d.box(
        "base",
        70,
        450,
        "保守基线：共同五次函数",
        "先选轮廓，再按路径导数确定/缩放时长",
        "连接处可停稳，便于保持 C2",
        w=490,
        h=110,
    )
    d.box(
        "ra",
        640,
        450,
        "时间优化：TOPP-RA 分支",
        "x=(ds/dt)^2，u=d2s/dt2",
        "反向可控集合 → 正向速度传播",
        w=490,
        h=110,
    )
    d.arrow("q", "chain").arrow("chain", "base", "备选").arrow("chain", "ra", "备选")
    d.box(
        "validate",
        330,
        670,
        "共同轨迹 q(s(t)) 与输出复验",
        "几何、速度/加速度、插值与同步",
        "动力学/硬件未验证时标未知",
        w=540,
        h=110,
        kind="output",
    )
    d.arrow("base", "validate").arrow("ra", "validate")
    d.save()

    d = Diagram(
        "map_ch8.svg",
        "系统数据流与实现证据分开阅读",
        "上半部是模块契约；下半部是当前证据，不是运行流程的分支",
        940,
    )
    d.box("geo", 40, 100, "模型与验证器", "FK、抓取、闭链、距离、实际边", kind="input")
    d.box("plan", 430, 100, "生成合法几何路径", "基线或搜索；可选 Shortcut / SQP")
    d.box(
        "time", 820, 100, "共同时间轨迹与复验", "输入同一几何曲线；导数、时标、指标", kind="output"
    )
    d.arrow("geo", "plan", "接口", [(380, 150), (430, 150)], label_position=(405, 140))
    d.arrow("plan", "time", "同一路径", [(770, 150), (820, 150)], label_position=(800, 225))
    d.box(
        "l1",
        40,
        350,
        "平面教学模型：现有贯通项目",
        "搜索 → 优化 → 约束曲线 → 五次时标",
        "碰撞与运动限制：采样复验",
        w=1120,
        h=110,
        kind="calc",
    )
    d.box(
        "l2",
        40,
        510,
        "三维合成模型：有限局部迁移",
        "固定 IK 锚点 → 实际曲线 → 共同五次时标",
        "胶囊—球采样；未含自碰/互碰、动力学与真实反馈",
        w=1120,
        h=110,
        kind="decision",
    )
    d.box(
        "l3",
        40,
        670,
        "真实 URDF / 仿真 / 真机：待接入",
        "现有适配步骤与接口片段；未作系统运行验收",
        "动力学、实际同步、腕力等指标仍未知",
        w=1120,
        h=110,
        kind="decision",
    )
    d.box(
        "note",
        40,
        830,
        "证据矩阵的含义",
        "三维模型不等于所有验证更充分；未验证指标不得从其它模型继承",
        w=1120,
        h=80,
        kind="output",
    )
    d.save()

    d = Diagram(
        "map_book.svg",
        "第三册：知识依赖与工程数据流",
        "箭头标明依赖或数据传递；优化是可选步骤，验证贯穿各模块",
        970,
    )
    d.box(
        "pre",
        430,
        90,
        "前置：公共数学与协同运动学",
        "抓取、残差、Jacobian、投影、协同能力",
        kind="input",
    )
    d.box("first", 40, 270, "第1章：规划入口与路径生成", "物体中心 / 主从 / 联合关节空间")
    d.box("task", 430, 270, "第2章：任务与目标集合", "作用域、等式/区间、TSR")
    d.box("valid", 820, 270, "第5章：验证器内部", "状态、实际边、距离与认证边界")
    for k in ["first", "task", "valid"]:
        d.arrow("pre", k, "前置")
    d.box("local", 40, 460, "第3章：约束局部能力", "采样、遍历、合法边")
    d.box("search", 430, 460, "第4章：全局搜索", "调用局部能力与验证器")
    d.box("opt", 820, 460, "第6章：可选路径优化", "SQP、协同能力与非线性复验")
    d.arrow("first", "local", "基线之后进阶").arrow("task", "search", "任务/目标接口")
    d.arrow("local", "search", "", [(380, 510), (430, 510)])
    d.arrow(
        "search", "opt", "可行路径（可选）", [(770, 510), (820, 510)], label_position=(800, 440)
    )
    d.box("time", 430, 670, "第7章：同一路径的共同时间轴", "基线或TOPP-RA；实际曲线及导数")
    d.arrow("first", "time", "基线路径可直接时标", [(40, 320), (15, 320), (15, 720), (430, 720)])
    d.arrow("opt", "time", "改进路径",label_position=(990,605)).arrow("search", "time", "可行路径",label_position=(650,595))
    d.box(
        "eng",
        430,
        850,
        "第8章：同模型贯通与证据",
        "接口联调、失败任务、指标和迁移条件",
        kind="output",
    )
    d.arrow("time", "eng", "轨迹与验证结果")
    d.arrow(
        "valid",
        "eng",
        "验证能力供各模块使用",
        [(1160, 320), (1180, 320), (1180, 900), (770, 900)],
        label_position=(1000, 850),
    )
    d.save()


if __name__ == "__main__":
    build()
    print("Chapter/book maps and object-centric detail map updated")
