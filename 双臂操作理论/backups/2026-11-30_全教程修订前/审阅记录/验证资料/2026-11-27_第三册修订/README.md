# 第三册修订验证资料

返回[修订记录](../../2026-11-27_第三册教学修订与复验.md)。本目录为2026-11-27当前版本的验证，不覆盖历史审阅证据。

| 文件 | 内容 |
|---|---|
| [复验.py](复验.py) | 当前12个入口运行、同NPZ指标独立复算、连接点与插值反例、地图渲染、链接与版本记录 |
| [复验结果.json](复验结果.json) | 当前哈希、实际返回码、同轨迹独立指标及资源检查 |
| [运行日志.txt](运行日志.txt) | 本次当前入口命令及标准输出/错误 |
| [九张地图.png](九张地图.png) | 全册及八章地图的实际渲染拼图；原SVG用于查看细节 |
| [交互复验.mjs](交互复验.mjs) | Node VM回调检查与E02/E03共同输入核对 |
| [交互复验.json](交互复验.json) | 实际回调数与跨载体算例结果；不是浏览器DOM验收 |

从仓库根目录执行：

```bash
OPENBLAS_NUM_THREADS=1 python -B robotics/双臂操作理论/审阅记录/验证资料/2026-11-27_第三册修订/复验.py
node robotics/双臂操作理论/审阅记录/验证资料/2026-11-27_第三册修订/交互复验.mjs
```

Python验证环境为3.10.12、NumPy 1.21.5、SciPy 1.8.0；渲染额外使用环境已有PyGObject/librsvg/Pycairo（不属于教学算法依赖）。Node脚本在本轮通过工具提供的Node运行时执行，shell未安装node命令。脚本会更新当前验证目录，并运行教学入口更新各自`practice/results`结果。

60次基准另通过`OPENBLAS_NUM_THREADS=1 python -B robotics/双臂操作理论/practice/closed_chain_benchmark.py`实际运行，输出为[基准JSON](../../../practice/results/03_closed_chain_benchmark.json)及[路径NPZ](../../../practice/results/03_closed_chain_benchmark_paths.npz)。运行耗时受环境影响，不固定成跨机器合格线。

本资料不宣称全量原文审计、真实浏览器交互、真实读者试学、OSQP适配或硬件验收。

仅修改正文、地图或链接后，可用同一Python命令加`--resources-only`重做资源检查并复用已验证且哈希未变的教学源码运行结果；若源码变化，该模式会拒绝复用。
