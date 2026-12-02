# 双臂操作理论：教学实验与运行说明

本目录集中维护第 1–3 册的 Python 示例、浏览器交互实验和规划结果。返回[课程入口](../README.md)。这些是教学简化模型，不是可直接部署的真机控制器；数学和物理假设见各册正文。

## 实验对应关系

| 正文 | Python 示例 | 离线交互页面 | 主要检查 |
|---|---|---|---|
| [第 1 册：公共数学基础](../01_公共数学基础.md) | [math_foundations.py](math_foundations.py) | [01_math_foundations.html](demos/01_math_foundations.html) | 抓取矩阵与内力、标量导纳、零空间投影；依赖齐备时检查 QP |
| [第 2 册：双臂协同运动学](../02_双臂协同运动学.md) | [cooperative_kinematics.py](cooperative_kinematics.py) | [02_cooperative_kinematics.html](demos/02_cooperative_kinematics.html) | SE(3)、相对 Jacobian 数值对照、CTS 功率对偶、内力及流形投影 |
| [第 3 册：双臂闭链运动规划](../03_双臂闭链运动规划.md) | [closed_chain_planning.py](closed_chain_planning.py) | [03_closed_chain_planning.html](demos/03_closed_chain_planning.html) | 平面闭链规划、Shortcut、局部优化与独立的标量 TOPP 实验 |

## Python 依赖与运行

三个示例使用 NumPy；第 2、3 册还使用 SciPy。第 1 册 QP 示例需要 SciPy 和 OSQP，缺少时脚本会提示跳过该项，不代表 QP 已经验证。

在仓库根目录安装依赖并运行：

```bash
python -m pip install numpy scipy osqp
python robotics/双臂操作理论/practice/math_foundations.py
python robotics/双臂操作理论/practice/cooperative_kinematics.py
python robotics/双臂操作理论/practice/closed_chain_planning.py
```

第 3 册的较小矩阵优化可按需要限制 BLAS 线程数。在 Bash 中使用：

```bash
OPENBLAS_NUM_THREADS=1 python robotics/双臂操作理论/practice/closed_chain_planning.py
```

也可以进入本目录后执行 `python math_foundations.py`、`python cooperative_kinematics.py`、`python closed_chain_planning.py`。脚本之间没有新增互相导入关系。

## 交互页面与结果

`demos/` 下的三个 HTML 页面为原离线页面，直接用浏览器打开即可，无需启动服务器或安装 Python 依赖。

第 1、2 册脚本只输出检查结果。第 3 册运行后将结果写入 [results/03_closed_chain_planning.npz](results/03_closed_chain_planning.npz)，输出路径固定相对于脚本目录，缺少结果目录时自动创建。现有文件来自迁移前的运行快照，重跑会覆盖它。

结果字段：

- `raw`：经过 Shortcut 的路径，不是最初搜索树提取的原始路径。
- `optimized`：局部优化及加密后的路径。
- `t`、`v`：独立标量 TOPP 示例的时间与速度，不是上面避障路径的完整执行轨迹。

第 3 册只约束平面铰接杆的杆长，未实现完整双六轴刚性抓持、自碰／互碰或连续碰撞安全证明。示例运行通过不能替代完整机器人的模型、载荷和执行验证。

## 维护约定

正文、图示和示例直接维护在各自文件中。移动或分享课程时，保留根目录正文、`assets/` 和 `practice/` 的相对结构。新增分册可沿用两位数字正文名和同序号的资源主题目录；更新图片和脚本路径时同步正文与本说明。
