# 双臂操作理论：教学实验与运行说明

返回[课程入口](../README.md)。本目录维护三册实验及公共基础模型；第一册新增基础建模模块，后两册沿用其合成串联模型。

当前局部校订及统一验证边界见[课程状态](../README.md#current-status)。2026-12-01仅修订第二册速度单元的讲解/任务和静态地图，教学Python未改动、未运行；地图维护新增[build_velocity_qp_map.py](tools/build_velocity_qp_map.py)，可单独生成II.3图，完整地图生成器也调用同一入口。试学包已固定待用版本，目前无独立试学人员。

2026-12-02继续校订II.4及任务C1/C2，明确投影器的二范数、15次严格下降回溯及与公共内核的差别，补C1的最终碰撞谓词模型。现有教学Python保持不变，新增场景及调用仍未执行；独立几何/代数核算与两张静态图的实际检查见[本批交付](../审阅记录/2026-12-02_构型求解单元_交付记录.md)。

## 当前补充：解释链修订与有限试学

本次增加II.3的完整速度QP入口及任务C3；[试学包](试学_I4_1至4_3/README.md)提供新输入任务、分开的参考判据和真实读者记录办法。独立数学核算与受影响SVG渲染见[交付记录](../审阅记录/2026-11-30_全教程修订与有限单元试验_交付记录.md)。未运行教学程序或作业评分，也未招募真实读者，下面原重组的运行状态继续保留。

## 2026-11-30重组后的入口与状态

| 资源 | 正文位置与责任 | 本轮状态 |
|---|---|---|
| [course_nonlinear_solvers.py](course_nonlinear_solvers.py) | I.3/4小QP与有界残差求解、2R数值IK；II.4六维联合任务完整外层 | 新增，未运行 |
| [cooperative_velocity_qp.py](cooperative_velocity_qp.py) | II.3受限速度QP装配、后端调用、原始残差验收与失败返回 | 新增，未运行；见任务C3 |
| [closed_chain_chart_edges.py](closed_chain_chart_edges.py) | III.5多图局部遍历、TB延迟校正及保持原chart参数的实际边重建 | 新增，未运行 |
| [学习任务](分册学习任务与参考解答.md) | 保留并拆分A～F，补A2/A3/C2/C3/G/H/I/J/K | 题目与参考判据已补；未执行任务 |
| [新增任务空接口](coursework_reorganization_template.py) | 学生独立实现起点，非核心参考实现 | 有意未实现；旧评分器不支持全部新任务 |

新增模块从`practice`目录导入；依赖沿用NumPy/SciPy，无新依赖。原重组阶段仅重编文件与阅读核对，未运行教学模块、数值/行为检查、评分或HTML/SVG渲染；本次后续修订的独立核算和SVG检查按上方链接另记。下文历史环境与结果只支持其当时版本。代码与文件尚未运行验证的状态不能被旧结果覆盖。

旧实验E编号和文件名保持稳定，章号按当前[总览](../00_知识地图与公式速查.md)定位。数学公共部分已集中I，双臂专用装配在II，III调用相同接口。本轮新图为`reorg_*.svg`，原生SVG维护入口为[build_reorganized_maps.py](tools/build_reorganized_maps.py)；本轮解释图及II.4条件分支由[build_review_figures.py](tools/build_review_figures.py)维护，只生成静态文件，不运行算法或渲染。旧地图构建脚本只维护旧图，不生成新重组地图。

## 2026-11-29教学链新增入口

| 文件 | 学习任务与边界 |
|---|---|
| [math_foundations_models.py](math_foundations_models.py) | 第一册串联FK/J、2R几何与能量/动力学；后两册6R包装器复用 |
| [分册学习任务与参考解答](分册学习任务与参考解答.md) | A–F分级任务、参数变式、失败诊断与独立设计，参考解答分开 |
| [coursework_template.py](coursework_template.py) / [coursework_reference.py](coursework_reference.py) | 空接口与教师参考；空接口应失败，不冒充已实现练习 |
| [course_progression_checks.py](course_progression_checks.py) | 独立能量/导数/物理性质、局部求解失败、六维实际边；可评分读者模块 |
| [closed_chain_spatial_pipeline.py](closed_chain_spatial_pipeline.py) | 合成6R固定抓取的局部连续曲线、胶囊—球采样、隐式导数与共同定时 |

从课程目录运行`python -B practice/course_progression_checks.py`；独立作业运行`python -B practice/course_progression_checks.py --submission practice/my_coursework.py`。第一次从空模板开始，后者必须自行补完接口。新增参考验证环境为Python 3.12.5、NumPy 2.5.5、SciPy 1.18.1；下文3.10环境及旧结果保留其历史语境。

新结果为`results/course_progression_checks.json`、`coursework_reference_grade.json`及`03_spatial_pipeline.json/.npz`。六维项目是给定小幅物体路径的局部提升；场景查询未含自碰/互碰，未作连续碰撞证书、动力学或硬件验证。参考评分通过不等于真人独立学习通过。

## 文件对应

| 原资料包位置 | 当前文件 | 用途 |
|---|---|---|
| 第二册 `examples/core.py` | [cooperative_kinematics.py](cooperative_kinematics.py) | SE(3)、闭链残差、相对 Jacobian、CTS、投影与基本测试 |
| 第二册 `examples/spatial_demo.py` | [cooperative_kinematics_spatial.py](cooperative_kinematics_spatial.py) | 合成双 6R 数学验证 |
| 第二册 `examples/advanced.py` | [cooperative_kinematics_advanced.py](cooperative_kinematics_advanced.py) | 非零残差 Jacobian、约束 QP 与操作度 |
| 第二册 `examples/pinocchio_adapter.py` | [cooperative_kinematics_pinocchio.py](cooperative_kinematics_pinocchio.py) | 可选 URDF 适配接口 |
| 第三册 `examples/core.py` | [closed_chain_planning.py](closed_chain_planning.py) | 平面闭链搜索、局部连接、Shortcut、优化及标量时标 |
| 第三册 `examples/object_centric.py` | [closed_chain_object_centric.py](closed_chain_object_centric.py) | 物体路径提升 |
| 第三册 `examples/manifold.py` | [closed_chain_manifold.py](closed_chain_manifold.py) | 投影、切空间、chart 与约束步进 |
| 第三册 `examples/optimization_demo.py` | [closed_chain_optimization.py](closed_chain_optimization.py) | 圆上 SQP 与差分矩阵 |
| 第三册 `examples/time_parameterization.py` | [closed_chain_timing.py](closed_chain_timing.py) | 多关节采样 LP 时标与整体缩放 |
| 第三册 `examples/spatial/` | `closed_chain_spatial_*.py` | 独立保留来源包的三维数学模块与新增路径提升，统一使用主题文件名 |

三维模块包括 [core](closed_chain_spatial_core.py)、[model](closed_chain_spatial_model.py)、[advanced](closed_chain_spatial_advanced.py)、[path](closed_chain_spatial_path.py)、[Pinocchio 适配](closed_chain_spatial_pinocchio.py)。第二、三册原先重复的模块分别保留，导入名已区分。

## 第三册2026-11-27修订新增入口

| 文件 | 教学用途 |
|---|---|
| [closed_chain_checks.py](closed_chain_checks.py) | 明确成功/失败任务：目标、状态、边、跳变、细分、主从、步长、导数及零预算 |
| [closed_chain_pipeline.py](closed_chain_pipeline.py) | 同一平面避障路径→约束几何曲线→隐式导数→共同五次时标→输出复验 |
| [closed_chain_singularity.py](closed_chain_singularity.py) | 同一三节点路径，有无协同奇异性软代价的对照 |
| [closed_chain_benchmark.py](closed_chain_benchmark.py) | 固定场景，种子0–29、800轮预算，普通/切向预测双组比较 |
| [tools/build_planning_maps.py](tools/build_planning_maps.py) | 显式维护地图节点和连线；不使用自动行间汇合作为算法逻辑 |

`tools/plot_pipeline.py`可从同一NPZ重建第10章验证图，额外需要Matplotlib，仅用于重绘图，不是数值项目依赖。

路径提升接口有明确变更：连接器与目标检查、细分插值现为必需关键字参数；返回信息保留`LocalEdge.at(s)`及分类失败原因。旧审阅脚本针对旧接口，保留其历史快照，不把它当作当前验收入口。完整调用见第三册§2.4。

## 依赖与运行

以下命令从本 `practice/` 目录执行，也可以从任意位置给出脚本的完整路径。输出文件按脚本位置定位。

```bash
python -m pip install -r requirements.txt
python -B cooperative_kinematics.py
python -B cooperative_kinematics_spatial.py
python -B cooperative_kinematics_advanced.py
python -B closed_chain_object_centric.py
python -B closed_chain_manifold.py
OPENBLAS_NUM_THREADS=1 python -B closed_chain_planning.py
python -B closed_chain_optimization.py
python -B closed_chain_timing.py
python -B closed_chain_spatial_model.py
python -B closed_chain_spatial_advanced.py
python -B closed_chain_spatial_path.py
python -B closed_chain_checks.py
OPENBLAS_NUM_THREADS=1 python -B closed_chain_pipeline.py
python -B closed_chain_singularity.py
OPENBLAS_NUM_THREADS=1 python -B closed_chain_benchmark.py
```

核心运行依赖为NumPy、SciPy。原参考版本实际测试Python 3.10.12、NumPy 1.21.5、SciPy 1.8.0；不宣称所有版本均已验证。CPU密集示例设置`OPENBLAS_NUM_THREADS=1`，随机参数在源码和JSON中固定。可选稀疏QP适配需要额外OSQP，本次未安装或运行；其稀疏矩阵构造已单独验证。两个 Pinocchio 适配文件需要额外安装 Pinocchio、提供真实双臂 URDF 和 TCP 名称，未纳入本次运行检查。

## 离线页面与结果

直接用浏览器打开 [第二册 14 项实验](demos/02_cooperative_kinematics.html)或[第三册 25 项实验](demos/03_closed_chain_planning.html)，无需启动服务器。

`results/02_cooperative_kinematics_source.txt`、`03_closed_chain_planning_source.txt`、`03_browser_source.txt` 是资料包附带日志，保持来源记录的原貌，其中可能保留迁移前文件名。`results/02_cooperative_kinematics.txt` 和 `03_closed_chain_planning.txt` 为本次迁移后的 Python 运行输出。

运行规划主程序会覆盖 [results/03_closed_chain_planning.npz](results/03_closed_chain_planning.npz)，不依赖命令启动目录。其中 `raw` 是 Shortcut 后的路径，`optimized` 是优化及加密后的路径；`t`、`v` 是独立标量时标实验，不能视为前述避障路径的完整执行轨迹。

新贯通项目输出`results/03_closed_chain_pipeline.npz`和同名JSON：`raw,optimized`与`t,q,qd,qdd`属于同一条处理后的路径，后者带`vmax,amax`；旧规划NPZ的独立标量`t,v`不作此解释。项目保存杆中心/角度插值与固定分支IK的几何定义，每个连接点停稳，轨迹为C2、非jerk连续。导数301点估计，1001点/段复验；当前8001样本、8段、约7.81128秒。不是连续碰撞证书或动力学轨迹。

`03_closed_chain_checks.json`保存失败/边界及独立差分结果；`03_closed_chain_singularity.json`保存协同项对照；`03_closed_chain_benchmark.json`及`_paths.npz`保存60次单场景运行与成功路径。重跑会更新对应结果，计时可能变化。当前没有真实URDF或硬件输出。

平面例只约束铰接杆长度，碰撞为有限采样检查；原三维例为局部提升，新增六维迁移另接简化场景与时标，仍未集成真实机器人碰撞与动力学。适用边界见正文；旧来源审核不作为本轮新增结果的证据。

2026-11-26 迁移检查：12 个无需 URDF 的 Python 入口均运行通过；99 张 SVG 通过 XML 解析，本地 Markdown 链接与显式锚点通过检查。两份 HTML 共 39 个实验通过脚本渲染回调检查（默认值与单项参数边界，共 285 组），未进行真实浏览器操作验收。
