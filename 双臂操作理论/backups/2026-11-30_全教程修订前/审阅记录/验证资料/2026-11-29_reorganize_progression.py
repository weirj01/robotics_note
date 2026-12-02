"""One-time relocation preserving the exact worked circle calculation."""
from pathlib import Path

base = Path(__file__).resolve().parents[2]
second = base / '02_双臂协同运动学.md'
third = base / '03_双臂闭链运动规划.md'
s2, s3 = second.read_text(encoding='utf-8'), third.read_text(encoding='utf-8')
anchor = '<a id="circle-projection-reference"></a>'
if anchor in s2:
    raise SystemExit('already relocated; no files changed')
start = s3.index('**手算：圆上的 Newton 校正。**')
end = s3.index('**完整采样算法与实现。**', start)
worked = s3[start:end]
replacement = (
    '**先核对调用的投影器，再评价采样器。** 圆上$(1.2,0.4)$的Newton中间量、'
    '径向收敛与圆心停滞，完整复算统一在'
    '[第二册§4.4](02_双臂协同运动学.md#circle-projection-reference)。'
    '本节新增的任务是：多次采样中哪些调用失败、哪些收敛后因状态无效被拒绝、'
    '成功分支覆盖如何变化。先用那组共同输入确认下层回调，再固定随机序列比较'
    '不同候选分布；一次投影收敛不能代替采样覆盖与实际边验证。\n\n'
)
s2 = s2.replace('### 4.5 切空间预测与非线性校正',
    anchor+'\n\n**供第三册采样器回查的共同输入。** 以下保留原第三册的完整数值推演，'
    '集中维护投影器的机制与复算。第三册只回顾其结果并新增采样任务。\n\n'+worked+
    '### 4.5 切空间预测与非线性校正', 1)
s3 = s3[:start]+replacement+s3[end:]
assert worked in s2 and worked not in s3
second.write_text(s2, encoding='utf-8')
third.write_text(s3, encoding='utf-8')
print('relocated circle worked example without changing its calculation')
