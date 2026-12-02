# 第一册替换备份（2026-11-24）

本目录保存第一册由原版知识总结替换为完整教学讲义之前的文件，以及新版来源包。活动讲义位于[01_公共数学基础.md](../../01_公共数学基础.md)，日常阅读从该文件或[课程入口](../../README.md)开始。

- [原版正文](old/01_公共数学基础.md)：替换前的 440 行版本，字节内容保持不变。
- `old/assets/figures/01_math_foundations/`：原版 15 张 SVG。
- [原版 Python 示例](old/practice/math_foundations.py)与[原版 5 个交互实验](old/practice/demos/01_math_foundations.html)。
- `old/README.md`、`old/00_知识地图与公式速查.md`、`old/practice/README.md`：修改前的入口和索引快照。
- [新版来源包](source.zip)：完整保存用户提供的 `dual_arm_vol1_full`，包括分章原文、旧版复习材料、覆盖说明、参考资料、图片、代码、交互页面及来源测试记录。
- [manifest.json](manifest.json)：原版 21 个文件与新版来源包 36 个文件的 SHA-256 校验摘要。

`old/` 按替换前的相对路径保存，主要用于版本比较与回退，并非一套独立课程；其中指向其他分册或仓库参考资料的链接仍保留历史路径。回退时可将原版正文、第一册图片、脚本和交互页面复制回课程根目录的对应位置；入口与索引快照应按实际需要恢复，以免覆盖后续维护。

新版活动资源对应位置：

| 来源包内容 | 活动位置 |
|---|---|
| `README.md`、`chapters/01.md`–`05.md`、`references.md` | [第一册完整讲义](../../01_公共数学基础.md) |
| `coverage.md` | [教学覆盖与验收说明](../../assets/01_教学覆盖与验收说明.md) |
| `figures/` | `../../assets/figures/01_math_foundations/` |
| `demos/index.html` | [10 个离线交互实验](../../practice/demos/01_math_foundations.html) |
| `examples/core.py`、`extended.py` | [基础代码](../../practice/math_foundations.py)、[扩展代码](../../practice/math_foundations_extended.py) |
| `tests/test_math.py` | [数学测试](../../practice/tests/test_math_foundations.py) |
| `tests/results.txt` | [来源包附带测试记录](../../practice/results/01_math_foundations_source.txt) |

来源包中的 `review.md` 是旧版总结性资料，不重复加入新版正文，仍完整保存在 `source.zip` 中。迁移后测试记录另存于[当前测试记录](../../practice/results/01_math_foundations.txt)，不覆盖来源包的历史输出。
