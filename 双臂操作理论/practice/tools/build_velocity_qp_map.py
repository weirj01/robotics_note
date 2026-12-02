"""Build one native SVG knowledge map; no teaching algorithms are imported."""
from html import escape
from pathlib import Path


def velocity_qp_map():
    parts = ['''<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="1120" viewBox="0 0 1200 1120" role="img">
<title>合法速度与纠偏：选择等式后联合求解</title>
<desc>当前模型分为保持或纠偏两种等式选择，与目标及共同边界汇合为QP。求解和线性验收后区分速度接受与失败；接受后还需检查实际运动。</desc>
<defs><marker id="arrow" markerWidth="9" markerHeight="8" refX="8" refY="4" orient="auto"><path d="M0 0L9 4L0 8Z" fill="#526580"/></marker></defs>
<rect width="1200" height="1120" fill="#f7f9fc"/>
<g font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif" fill="#172c46">
<text x="40" y="43" font-size="27">第3章：选择闭链等式，联合求一次速度</text>''']

    def edge(path):
        parts.append(f'<path d="{path}" fill="none" stroke="#526580" stroke-width="2.5" marker-end="url(#arrow)"/>')

    def box(x, y, w, h, color, lines):
        parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="13" fill="{color}" stroke="#9baac0"/>')
        for i, line in enumerate(lines):
            parts.append(f'<text x="{x+20}" y="{y+34+30*i}" font-size="21">{escape(line)}</text>')

    edge('M600 175 L600 205 L297.5 205 L297.5 235')
    edge('M600 175 L600 205 L902.5 205 L902.5 235')
    edge('M297.5 355 L297.5 395 L430 395 L430 440')
    edge('M902.5 355 L902.5 395 L770 395 L770 440')
    edge('M600 560 L600 615')
    edge('M600 735 L600 765 L297.5 765 L297.5 820')
    edge('M600 735 L600 765 L902.5 765 L902.5 820')
    edge('M297.5 930 L297.5 975')
    box(200, 75, 800, 100, '#e5efff', [
        '当前构型与模型：q、φ、Jφ、Jc、JO',
        '上层运动意图、位置/速度界、局部碰撞行及周期 dt'])
    box(35, 235, 525, 120, '#e4f5ee', [
        '保持：当前构型合法，坐标条件适用',
        'Jc q̇ = 0（或相应的 Jφ q̇ = 0）',
        '只要求瞬时保持，不消除已有位姿误差'])
    box(640, 235, 525, 120, '#f9efd9', [
        '纠偏：位姿残差非零，局部模型适用',
        'Jφ q̇ = −Kc φ',
        '要求的纠偏方向还须与边界共同可行'])
    parts.append('<text x="600" y="420" text-anchor="middle" font-size="20">按任务选择一种等式</text>')
    box(200, 440, 800, 120, '#eee8fc', [
        '联合QP：J_eq q_dot = b_eq、同步边界、局部碰撞行',
        '软目标：尽量保留候选速度，或尽量跟踪物体速度',
        '整体/相对任务的堆叠是可组合表示，不是第三种目标'])
    box(200, 615, 800, 120, '#e2f3f6', [
        '后端求解，并用原始等式/不等式/边界重算违反量',
        '检查有限性与已声明尺度下的容差',
        '参数/状态错误、边界冲突或求解未接受均不得下发'])
    parts.append('<text x="35" y="800" font-size="19">求解与线性验收均接受</text>')
    parts.append('<text x="640" y="800" font-size="19">未获得可接受速度</text>')
    box(35, 820, 525, 110, '#e4f5ee', [
        '速度出口：qd 与原始残差指标',
        '只接受当前冻结的线性速度问题',
        '跟踪误差可以非零'])
    box(640, 820, 525, 110, '#fbe9e6', [
        '失败出口：原因 / 异常，无可执行速度',
        '后端失败本身不证明物理任务无解',
        '依据原因修正输入、任务或安全处置'])
    box(35, 975, 525, 100, '#e5efff', [
        '实际积分/运动另查非线性残差与距离',
        '更新后重新计算模型；有限路径另行验证'])
    parts.append('<text x="640" y="1010" font-size="19">图示一次速度问题的依赖与出口，</text>')
    parts.append('<text x="640" y="1040" font-size="19">不代表完整闭环或硬件验收。</text>')
    parts.append('</g></svg>')
    return '\n'.join(parts)


if __name__ == '__main__':
    target = Path(__file__).resolve().parents[2] / 'assets/figures/02_cooperative_kinematics/reorg_ch3.svg'
    target.write_text(velocity_qp_map())
    print(target)
