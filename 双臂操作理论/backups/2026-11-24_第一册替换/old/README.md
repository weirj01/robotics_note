# 双臂操作理论｜知识地图与入门教材

这套入门教程参考本仓库的 `Robotics_Tutorial` 机械臂资料，围绕刚性共持搬运、闭链运动规划和接触柔顺控制组织知识。贯穿案例为双臂 EU 箱搬运与嵌合；精细操作阶段假设底盘固定。

目录整理日期：2026-11-24。当前包含知识地图和第 1–3 册完整文档，以及配套图示、离线交互实验和 Python 教学代码。原教材中第 4–7 册属于预定路线，当前没有对应正文文件。

## 从哪里开始

| 顺序 | 正文入口 | 主要内容 | 配套实验 |
|---|---|---|---|
| 00 | [知识地图与公式速查](00_知识地图与公式速查.md) | 阅读路线、分册索引、公式、共用接口和问题反查 | 课程总览 |
| 01 | [第 1 册：公共数学基础](01_公共数学基础.md) | SE(3)、Twist、Jacobian、Wrench、动力学、阻抗／导纳预习、伪逆与 QP | [离线交互](practice/demos/01_math_foundations.html)、[Python](practice/math_foundations.py) |
| 02 | [第 2 册：双臂协同运动学](02_双臂协同运动学.md) | 刚性闭链、相对 Jacobian、协同任务空间 CTS、约束 IK 与流形投影 | [离线交互](practice/demos/02_cooperative_kinematics.html)、[Python](practice/cooperative_kinematics.py) |
| 03 | [第 3 册：双臂闭链运动规划](03_双臂闭链运动规划.md) | Object-centric、约束采样、Projected RRT／CBiRRT、SQP、碰撞与联合时间参数化 | [离线交互](practice/demos/03_closed_chain_planning.html)、[Python](practice/closed_chain_planning.py) |

第一次学习可先看 00 的路线与知识依赖，再按 01 → 02 → 03 阅读。已有数学基础时，可以从第 2 册切入，遇到速度、力和约束求解问题再回查第 1 册。复习时从 00 的公式库和问题索引定位对应正文。

Python 依赖、运行命令和实验边界见 [practice/README.md](practice/README.md)。离线交互页面可直接用浏览器打开。

## 与 Robotics_Tutorial 的关系

本目录是重新组织的入门教学资料，不与原教程的章节编号一一对应，也不替代其完整推导和工程专题。需要深入时可回查：

| 本课程主题 | 原教程入口 |
|---|---|
| 数学、操作空间与力控基础 | [F02 数学基础](../Robotics_Tutorial/05_运动控制/20_机械臂/F02_数学基础.md) |
| 任务分类、协调运动学与闭链 | [D01 导论与双臂任务分类](../Robotics_Tutorial/05_运动控制/20_机械臂/D01_导论_双臂任务分类.md) |
| 约束规划、碰撞与同步 | [D02 双臂协调规划](../Robotics_Tutorial/05_运动控制/20_机械臂/D02_双臂协调规划.md) |
| 抓取矩阵、内力与协调力控 | [D03 双臂协调力控](../Robotics_Tutorial/05_运动控制/20_机械臂/D03_双臂协调力控.md) |
| 后续深入阻抗与导纳实现 | [F04 笛卡尔阻抗控制](../Robotics_Tutorial/05_运动控制/20_机械臂/F04_笛卡尔阻抗控制.md)、[F05 导纳控制与 ROS2 工程](../Robotics_Tutorial/05_运动控制/20_机械臂/F05_导纳控制与ROS2工程.md) |

当前第 1 册和第 2 册包含受力与柔顺的基础桥梁，但独立的单臂力控、双臂力控和规划控制融合分册尚未提供。第 3 册的平面铰接杆实验也不等同于完整六维刚性共持模型，具体假设以正文和代码说明为准。

## 文件组织与命名

参照 [RL 理论课程](../../RL/rl_theory_course/README.md) 的组织方式：

- 根目录直接维护知识地图与各册完整正文，文件名采用 `两位序号_主题.md`，不在文件名中保留册名目录、版本或教学轮次。
- `README.md` 作为课程入口，不再承担某一册的完整正文。
- 图片集中于 `assets/figures/两位序号_英文主题/`。保留现有 SVG 文件名，便于核对原图。
- Python 实验集中于 `practice/`，按主题命名，避免多个 `core.py` 混淆；交互页面位于 `practice/demos/`，结果位于 `practice/results/`。
- 正文保留原有章号、公式编号及教学内容；第一册的章、节标题已调整层级，使每份文档只有一个一级标题。
- 行内数学使用 `$...$`，独立公式使用 `$$...$$`。公式、图示与实验均在各自源文件维护，没有额外的合并或分册生成步骤。

```text
双臂操作理论/
├── README.md
├── 00_知识地图与公式速查.md
├── 01_公共数学基础.md
├── 02_双臂协同运动学.md
├── 03_双臂闭链运动规划.md
├── assets/
│   └── figures/
│       ├── 00_knowledge_map/          # 3 张 SVG
│       ├── 01_math_foundations/       # 15 张 SVG
│       ├── 02_cooperative_kinematics/ # 21 张 SVG
│       └── 03_closed_chain_planning/  # 13 张 SVG
└── practice/
    ├── README.md
    ├── math_foundations.py
    ├── cooperative_kinematics.py
    ├── closed_chain_planning.py
    ├── demos/
    │   ├── 01_math_foundations.html
    │   ├── 02_cooperative_kinematics.html
    │   └── 03_closed_chain_planning.html
    └── results/
        └── 03_closed_chain_planning.npz
```

## 原目录与新入口对照

| 原资料包 | 新正文 | 配图归档 | 原 `examples/core.py` 的新位置 |
|---|---|---|---|
| 全课程导航与复习手册／`dual_arm_review` | [00_知识地图与公式速查.md](00_知识地图与公式速查.md) | `assets/figures/00_knowledge_map/` | 无 |
| 第一册／`dual_arm_vol1` | [01_公共数学基础.md](01_公共数学基础.md) | `assets/figures/01_math_foundations/` | [practice/math_foundations.py](practice/math_foundations.py) |
| 第二册／`dual_arm_vol2` | [02_双臂协同运动学.md](02_双臂协同运动学.md) | `assets/figures/02_cooperative_kinematics/` | [practice/cooperative_kinematics.py](practice/cooperative_kinematics.py) |
| 第三册／`dual_arm_vol3` | [03_双臂闭链运动规划.md](03_双臂闭链运动规划.md) | `assets/figures/03_closed_chain_planning/` | [practice/closed_chain_planning.py](practice/closed_chain_planning.py) |

原 `demos/index.html` 分别迁入上方同序号交互页面。原第三册 `examples/result.npz` 保留为 `practice/results/03_closed_chain_planning.npz`，脚本重新运行时会覆盖该结果文件；输出位置与命令启动目录无关。
