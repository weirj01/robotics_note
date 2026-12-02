"""Native SVGs for the 2026-11-30 explanation-chain revision; no teaching runs."""
from pathlib import Path
from html import escape
R = Path(__file__).resolve().parents[2] / 'assets' / 'figures'
FONT = 'Noto Sans CJK SC, sans-serif'


def start(title, w, h):
    return [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="{FONT}"><title>{escape(title)}</title>',
            '<defs><marker id="arr" markerWidth="9" markerHeight="8" refX="8" refY="4" orient="auto"><path d="M0 0L8 4L0 8Z" fill="#536981"/></marker></defs>',
            f'<rect width="{w}" height="{h}" fill="#f8fafc"/>',
            f'<text x="30" y="43" font-size="26" fill="#18314b" font-weight="bold">{escape(title)}</text>']


def txt(a, x, y, text, size=20, color='#253b52', anchor='start'):
    a.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" text-anchor="{anchor}">{escape(text)}</text>')


def box(a, x, y, w, title, lines=(), h=100, fill='#e3eefc'):
    a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{fill}" stroke="#94a8c0"/>')
    txt(a, x+w/2, y+32, title, 21, anchor='middle')
    for i, t in enumerate(lines):
        txt(a, x+w/2, y+62+i*26, t, 18, anchor='middle')


def arrow(a, points, label=None, xy=None):
    d = 'M'+' L'.join(f'{x} {y}' for x,y in points)
    a.append(f'<path d="{d}" fill="none" stroke="#536981" stroke-width="2.2" marker-end="url(#arr)"/>')
    if label:
        txt(a, *xy, label, 17)


def finish(a):
    return '\n'.join(a+['</svg>'])+'\n'


def ik_routes():
    a=start('构型求解：按输入分别建问题与验收',1200,850)
    box(a,350,80,500,'输入：抓取、共同限制与种子',('给定物体目标 / 主臂构型 / 仅候选构型？',),h=110)
    box(a,20,280,360,'给定物体目标',('A 分别IK / B 联合末端残差', 'C 物体任务 + 显式闭链', '须达到物体目标'),h=180)
    box(a,420,280,360,'给定主臂构型',('保留 q_L，以 FK 生成右目标', '只求相容从臂 q_R', '组合后检查联合状态'),h=180,fill='#eee9fa')
    box(a,820,280,360,'仅给候选构型',('不指定物体目标或固定主臂', '闭链投影恢复 φ=0', '允许物体位姿改变'),h=180,fill='#e5f4eb')
    arrow(a,[(480,190),(480,230),(200,230),(200,280)])
    arrow(a,[(600,190),(600,280)])
    arrow(a,[(720,190),(720,230),(1000,230),(1000,280)])
    box(a,70,580,1060,'重算并按输入分别验收，返回对应构型或失败原因',('物体入口：目标、闭链、共同限制；主臂入口：原主臂、从臂目标、联合有效性', '仅投影入口：闭链与最终状态，不凭此声称达到物体目标', '局部失败不证明全局无解；三种构型成功均不证明种子到结果的路径有效'),h=170,fill='#fff0de')
    arrow(a,[(200,460),(200,520),(300,520),(300,580)])
    arrow(a,[(600,460),(600,580)])
    arrow(a,[(1000,460),(1000,520),(900,520),(900,580)])
    return finish(a)


def build():
    a=start('位姿：用 E 的轴方向和原点位置构造变换',1150,540)
    # Top view: world B and frame E rotated +90 degrees, p=(1,0).
    arrow(a,[(110,400),(220,400)])
    arrow(a,[(110,400),(110,260)])
    txt(a,218,430,'X_B');txt(a,80,246,'Y_B');txt(a,75,432,'B')
    arrow(a,[(350,400),(350,250)])
    arrow(a,[(350,400),(250,400)])
    txt(a,365,253,'X_E');txt(a,245,380,'Y_E');txt(a,360,428,'E')
    a.append('<path d="M110 444L350 444" stroke="#9b6b28" stroke-width="2" stroke-dasharray="6 4" marker-end="url(#arr)"/>')
    txt(a,160,476,'p：E 原点在 B 中的位置',18,'#805a22')
    a.append('<circle cx="350" cy="280" r="6" fill="#258a62"/>')
    txt(a,365,290,'同一物理点 P',19,'#176345')
    txt(a,40,105,'俯视：两系Z轴均朝向纸面外，E绕Z正转90°',18)
    box(a,560,140,550,'R 的三列 = E 三轴在 B 中的坐标',('e_x = (0,1,0)；e_y = (−1,0,0)', 'e_z = (0,0,1)；p = (1,0,0) m'),h=140)
    box(a,560,330,550,'点坐标变换：p_B = R p_E + p',('例：p_E=(0.5,0,0) m', '同一点在B中为 (1,0.5,0) m'),h=140,fill='#e5f4eb')
    (R/'01_math_foundations/se3_frames.svg').write_text(finish(a))
    a=start('2R位置IK：同一目标，两种肘分支',1100,540)
    a.append('<path d="M140 390L340 190" stroke="#94a3b8" stroke-width="2" stroke-dasharray="7 5"/>')
    a.append('<path d="M140 390L340 390L340 190" fill="none" stroke="#3478c4" stroke-width="9" stroke-linejoin="round"/>')
    a.append('<path d="M140 390L140 190L340 190" fill="none" stroke="#ce8528" stroke-width="9" stroke-linejoin="round"/>')
    for x,y in [(140,390),(340,190),(140,190),(340,390)]:
        a.append(f'<circle cx="{x}" cy="{y}" r="7" fill="#253b52"/>')
    txt(a,60,430,'基座 (0,0)');txt(a,352,185,'目标 (0.5,0.5) m',18)
    txt(a,170,372,'正支肘点 (0.5,0)',18,'#2462a0')
    txt(a,35,155,'负支肘点 (0,0.5)',18,'#98611c')
    txt(a,210,285,'γ = 45°',18)
    box(a,570,125,490,'几何关系：γ = q₁ + β',('β 是总端点向量相对第一杆的偏角', 'β = atan2(l₂ sin q₂, l₁+l₂ cos q₂)'),h=145)
    box(a,570,315,490,'本例 l₁=l₂=0.5 m',('正支：(q₁,q₂)=(0°,90°)', '负支：(q₁,q₂)=(90°,−90°)'),h=140,fill='#e5f4eb')
    txt(a,40,500,'分支区分构型几何；两支位置相同，但总朝向分别为90°和0°。',20)
    (R/'01_math_foundations/ik_branches.svg').write_text(finish(a))
    a=start('双臂任务：耦合关系与环境状态分别说明',1150,480)
    box(a,30,100,340,'独立',('无持续共同操作关系', '仍需处理互碰与共享空间'),h=140)
    box(a,405,100,340,'松耦合',('任务步骤、时序或阶段性配合', '不要求全程固定相对位姿'),h=140)
    box(a,780,100,340,'紧耦合',('持续相对关系', '本册：刚性固定抓取 φ=0'),h=140)
    box(a,70,310,1010,'另一个维度：自由空间 / 接触建立 / 持续接触 / 释放',('同一紧耦合持箱任务可经历全部这些环境状态；接触不是第四个耦合等级',),h=110,fill='#fff0de')
    (R/'02_cooperative_kinematics/02_tasks.svg').write_text(finish(a))
    a=start('物体中心式：共同目标 → 联合曲线验收 → 定时',1200,840)
    box(a,400,80,400,'连续物体路径 T_O(s)',('固定抓取 C_L、C_R',),h=100)
    box(a,60,250,460,'左目标 T_L(s)=T_O(s) C_L',('同一物体位姿和左抓取变换',),h=100)
    box(a,680,250,460,'右目标 T_R(s)=T_O(s) C_R',('同一物体位姿和右抓取变换',),h=100)
    arrow(a,[(500,180),(500,210),(290,210),(290,250)])
    arrow(a,[(700,180),(700,210),(910,210),(910,250)])
    box(a,320,420,560,'连续选解并保存实际关节曲线',('连续IK / 分支管理；保持规定物体曲线',),h=100)
    arrow(a,[(290,350),(290,390),(450,390),(450,420)])
    arrow(a,[(910,350),(910,390),(750,390),(750,420)])
    box(a,320,580,560,'验收目标、状态和实际边',('闭链、限位、碰撞；证据等级按实际检查',),h=100,fill='#e5f4eb')
    arrow(a,[(600,520),(600,580)])
    box(a,40,730,360,'失败：有限重试或更改路线',(),h=70,fill='#fff0de')
    box(a,650,730,490,'通过后：统一定时与执行接口',(),h=70,fill='#e5f4eb')
    arrow(a,[(450,680),(450,705),(220,705),(220,730)],'拒绝/未知',(275,700))
    arrow(a,[(750,680),(750,705),(895,705),(895,730)],'通过',(800,700))
    (R/'01_math_foundations/object_centric.svg').write_text(finish(a))
    a=start('虚拟单轴模型：同一质量上的弹簧、阻尼与外力',1150,600)
    txt(a,35,100,'x 相对固定平衡参考，向右为正；F = F_ext − F_ref，按同一方向计量',19)
    a.append('<path d="M110 150V420" stroke="#536981" stroke-width="7"/>')
    for y in range(160,421,25):
        a.append(f'<path d="M110 {y}L85 {y+18}" stroke="#94a3b8" stroke-width="2"/>')
    a.append('<path d="M110 220H200L220 200L250 240L280 200L310 240L340 200L370 240L390 220H680" stroke="#8959c4" stroke-width="4" fill="none"/>')
    txt(a,270,178,'K_d',22,'#7044a6')
    a.append('<path d="M110 360H300 M300 335V385H430V335H300 M360 335V385 M360 360H680" stroke="#b27c26" stroke-width="4" fill="none"/>')
    txt(a,320,416,'D_d',22,'#94631d')
    a.append('<path d="M680 220V360" stroke="#536981" stroke-width="3"/>')
    box(a,680,240,160,'M_d',(),h=110,fill='#e3eefc')
    arrow(a,[(840,295),(1040,295)])
    txt(a,920,268,'F',24,'#2462a0')
    arrow(a,[(680,445),(950,445)])
    txt(a,970,452,'+x',23)
    txt(a,575,515,'M_d ẍ + D_d ẋ + K_d x = F',26,anchor='middle')
    txt(a,575,562,'虚拟参数规定期望响应；它们不必等于机器人的真实惯性、阻尼和刚度。',19,anchor='middle')
    (R/'01_math_foundations/mass_spring_damper.svg').write_text(finish(a))
    (R/'02_cooperative_kinematics/reorg_ch4.svg').write_text(ik_routes())
    print('generated 5 semantic SVGs; rendering is a separate check')


if __name__ == '__main__':
    build()
