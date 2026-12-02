"""Regenerate the native SVG knowledge maps and textual-contract flowchart."""
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[2]
FIG = ROOT / 'assets' / 'figures'
COLORS = [('#e0edff', '#245ba1'), ('#e1f4e9', '#23734e'),
          ('#fff0db', '#975d16'), ('#eee8fa', '#6145a0')]


def draw(path, title, caption, nodes, edges, footer, height=810):
    # node = (id, x, y, width, title, detail lines, color)
    # edge = (source, target, SVG path, label, label x, label y, dashed)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="{height}" viewBox="0 0 1100 {height}">',
             f'<title>{escape(title)}</title>',
             '<defs><marker id="a" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0 0 L8 4 L0 8Z" fill="#64748b"/></marker></defs>',
             f'<rect width="1100" height="{height}" rx="16" fill="white"/>',
             '<g font-family="Microsoft YaHei,Noto Sans CJK SC,sans-serif" text-anchor="middle">',
             f'<text x="550" y="38" font-size="25" font-weight="bold" fill="#20344e">{escape(title)}</text>',
             f'<text x="550" y="70" font-size="17" fill="#64748b">{escape(caption)}</text>']
    for key, x, y, w, label, lines, role in nodes:
        bg, fg = COLORS[role]
        parts += [f'<g id="{key}"><rect x="{x}" y="{y}" width="{w}" height="105" rx="12" fill="{bg}" stroke="{fg}"/>',
                  f'<text x="{x+w/2}" y="{y+29}" font-size="21" font-weight="bold" fill="{fg}">{escape(label)}</text>']
        for i, line in enumerate(lines):
            parts.append(f'<text x="{x+w/2}" y="{y+58+i*26}" font-size="18" fill="#34465b">{escape(line)}</text>')
        parts.append('</g>')
    for start, end, d, label, x, y, dashed in edges:
        dash = ' stroke-dasharray="7 5"' if dashed else ''
        parts.append(f'<path data-from="{start}" data-to="{end}" d="{d}" fill="none" stroke="#64748b" stroke-width="2"{dash} marker-end="url(#a)"/>')
        if label:
            parts.append(f'<text x="{x}" y="{y}" font-size="16" fill="#475569">{escape(label)}</text>')
    parts.append(f'<text x="550" y="{height-24}" font-size="17" fill="#475569">{escape(footer)}</text></g></svg>')
    path.write_text('\n'.join(parts) + '\n', encoding='utf-8')


def n(key, x, y, label, lines, color=0, width=420):
    return key, x, y, width, label, lines, color


def e(a, b, path, label='', x=550, y=0, dashed=False):
    return a, b, path, label, x, y, dashed


def main():
    # All chapter maps use explicit, local dependencies; none is a directory listing.
    maps = [
        ('第1章：坐标变换到固定抓取关系', '两路输出服务不同求解入口，不要求依次执行', [
            n('a',340,110,'统一坐标系与齐次变换',['R ∈ SO(3)，T ∈ SE(3)','前置：矩阵乘法；定义 B、O、L、R']),
            n('b',340,275,'复合变换与固定抓取',['T_i = T_O C_i，C_i 固定','变换方向按坐标系相消']),
            n('c',80,440,'消去物体位姿',['T_L⁻¹ T_R = C_L⁻¹ C_R','得到固定相对关系']),
            n('d',600,440,'给定物体目标',['T_i_des = T_O_des C_i','生成相容的两臂目标']),
            n('f',80,605,'显式向量残差',['φ = Log(E)∨，φ = 0','为第2章求导与第二册IK建模'],1),
            n('g',600,605,'后续构型与路径求解',['连续IK、联合状态与实际边验证','第二、三册展开；非自动可执行'],1)],
         [e('a','b','M550 215 V275'),e('b','c','M450 380 V410 H290 V440','消元',355,404),e('b','d','M650 380 V410 H810 V440','目标生成',745,404),e('c','f','M290 545 V605'),e('d','g','M810 545 V605')],
         '本章产出：固定抓取的位姿关系及目标 / 残差表示；Log微分在第二册展开。'),
        ('第2章：速度表达与两种闭链描述', '先统一参考点、表达轴及速度定义，再建立保持与纠偏关系', [
            n('a',340,110,'位姿微分与几何速度',['V = J q̇，V = [v; ω]','前置：第1章、导数']),
            n('b',80,275,'物体速度到抓取点',['V_i = A_i V_O','B_i = A_i⁻¹ J_i']),
            n('c',600,275,'位姿残差求导',['φ(q) → J_φ = ∂φ/∂q','Lie Twist与Log导数须对应']),
            n('d',80,440,'共同刚体速度一致性',['J_c = [B_L, −B_R]','J_c q̇ = 0'],1),
            n('f',600,440,'残差保持与纠偏',['J_φ q̇ = 0 或 −K_c φ','J_c与J_φ不必逐元素相同'],1),
            n('g',340,605,'求解与有限步验证',['第5章伪逆 / 零空间 / QP','瞬时合法不保证积分后仍合法'],3)],
         [e('a','b','M450 215 V245 H290 V275'),e('a','c','M650 215 V245 H810 V275'),e('b','d','M290 380 V440'),e('c','f','M810 380 V440'),e('d','g','M290 545 V575 H450 V605'),e('f','g','M810 545 V575 H650 V605')],
         '两种描述对应同一合法速度集合；需要计算时按§2.3入口回读§5.2–5.5。'),
        ('第3章：功率对偶、合载荷与内力', '速度和Wrench采用匹配的参考点、表达轴与向量排列', [
            n('a',340,110,'速度映射与六维受力',['第2章：V_P = A V_O，V = J q̇','本章：F = [f; m]']),
            n('b',340,275,'虚功与瞬时功率',['FᵀV = τᵀq̇','由配对关系确定力的映射'],2),
            n('c',80,440,'末端到关节',['τ = JᵀF','作用方向决定命令正负号'],2),
            n('d',600,440,'抓取点到物体',['V_g = H V_O → G = Hᵀ','F_O = G F_g'],2),
            n('f',80,605,'后续动力学',['第4章：广义外力进入动力学','力映射不是完整控制律'],1),
            n('g',600,605,'特解与零空间内力',['F_g = G† F_O + F_int','G F_int = 0；特解为最小范数'],1)],
         [e('a','b','M550 215 V275'),e('b','c','M450 380 V410 H290 V440'),e('b','d','M650 380 V410 H810 V440'),e('c','f','M290 545 V605'),e('d','g','M810 545 V605','第5章伪逆工具',700,583)],
         '内力不改变物体合Wrench，但仍使结构承载；实际抓取还需摩擦与载荷限制。'),
        ('第4章：动力学计算与虚拟柔顺', '计算方向、任务表达与期望受力行为是可组合的不同层次', [
            n('a',80,110,'机器人动力学模型',['M q̈ + h = τ + JᵀF_ext','前置：第2–3章速度与受力']),
            n('b',600,110,'期望受力行为',['虚拟 M_d、D_d、K_d','不等于机器人的真实惯性参数'],2),
            n('c',80,275,'正 / 逆动力学',['力矩→加速度；运动→所需力矩','按模型与外力计算']),
            n('d',600,275,'连续虚拟柔顺关系',['M_d ẍ + D_d ẋ + K_d x = F','阻抗与导纳区分接口因果方向'],2),
            n('f',80,440,'计算力矩 / 操作空间表达',['前者服务跟踪，后者描述任务响应','闭链还需联立加速度约束'],1),
            n('g',600,440,'离散导纳模块',['半隐式欧拉；按参数限制步长','独立正参数轴：K h² + 2D h < 4M'],1),
            n('h',340,605,'双臂协同与接触应用',['协调物体级柔顺及内部载荷','机器人内环、时延与接触需另验'],3)],
         [e('a','c','M290 215 V275'),e('b','d','M810 215 V275'),e('c','f','M290 380 V440'),e('d','g','M810 380 V440'),e('f','h','M290 545 V575 H450 V605'),e('g','h','M810 545 V575 H650 V605')],
         '离散条件仅针对常系数独立轴模块，不能替代含机器人与环境的闭环稳定分析。'),
        ('第5章：解析工具到联合约束求解', 'SVD解释方向增益；正则化、冗余与限制处理各有作用', [
            n('a',340,110,'线性任务与关节速度',['J q̇ = V；可达性与最小范数','前置：线性代数；第2章任务动机']),
            n('b',340,275,'伪逆与SVD',['J = U Σ Wᵀ，非零增益取倒数','弱方向解释求逆放大'],3),
            n('c',80,440,'阻尼最小二乘',['增益 σ / (σ² + λ²)','用跟踪误差换取有限速度'],3),
            n('d',600,440,'精确零空间与次任务',['N = I − J†J，JN = 0','阻尼版本不保证严格零空间'],3),
            n('f',340,605,'联立目标与硬限制的QP',['另加入闭链、边界及距离约束','不可行需处理；不代替全局规划'],1)],
         [e('a','b','M550 215 V275'),e('b','c','M450 380 V410 H290 V440'),e('b','d','M650 380 V410 H810 V440'),e('c','f','M290 545 V575 H450 V605'),e('d','f','M810 545 V575 H650 V605')],
         '分支是工具的不同作用，可按问题组合；HQP在本册仅作扩展概念。'),
        ('第6章：正则约束、切向预测与非线性校正', '本章建立局部几何；完整投影器和实际边生成在后两册', [
            n('a',340,110,'构型空间与等式集合',['q ∈ Q；C = {q | φ(q) = 0}','前置：Jacobian、零空间']),
            n('b',340,275,'光滑正则点的局部几何',['rank(J_φ) = m → 维数 n − m','切空间为核；法空间为行空间']),
            n('c',80,440,'一阶合法方向',['J_φ Δq = 0；P_T = I − J_φ†J_φ','有限步仍有曲率误差'],1),
            n('d',600,440,'邻近构型的局部校正',['J_φ Δq = −φ','重算残差；不保证全局最近'],1),
            n('f',340,605,'后续算法输入',['第二册IK / 投影；第三册局部边','合法点和方向不等于合法路径'],3)],
         [e('a','b','M550 215 V275'),e('b','c','M450 380 V410 H290 V440'),e('b','d','M650 380 V410 H810 V440'),e('c','f','M290 545 V575 H450 V605'),e('d','f','M810 545 V575 H650 V605')],
         '降秩时不能从额外线性零空间推断真实自由度；需先检查约束正则性。')]
    for i, (title, caption, nodes, edges, footer) in enumerate(maps, 1):
        draw(FIG/'01_math_foundations'/f'map_ch{i}.svg',title,caption,nodes,edges,footer)

    draw(FIG/'01_math_foundations/book_map.svg', '第一册：知识依赖与建议阅读顺序',
         '实线：知识依赖；虚线：顺读安排；数值工具不依赖完整动力学课程', [
        n('geometry',80,110,'第1章 位姿与固定抓取',['坐标复合、物体目标、闭链残差']),
        n('tools',600,110,'第5章 共用数值工具',['伪逆、SVD、DLS、零空间、QP','前置：线性代数；速度任务作动机'],3),
        n('velocity',80,275,'第2章 速度与闭链微分',['几何速度、Adjoint、合法速度']),
        n('manifold',600,275,'第6章 构型与约束流形',['切向方向、有限步误差、局部校正'],1),
        n('force',80,440,'第3章 功率、合力与内力',['力矩映射、抓取矩阵、零空间'],2),
        n('dynamics',80,605,'第4章 动力学与虚拟柔顺',['机器人响应、控制表达、离散导纳'],2),
        n('next',600,605,'后续学习',['第二册协同建模；第三册路径规划','后续接触控制'],1)], [
        e('geometry','velocity','M290 215 V275'),e('velocity','force','M290 380 V440'),e('force','dynamics','M290 545 V605'),
        e('tools','velocity','M600 163 H550 V328 H500','逆解 / 投影',550,250),
        e('tools','manifold','M810 215 V275'),e('velocity','manifold','M500 355 H600','微分约束',550,402),
        e('tools','force','M1020 163 H1050 V415 H550 V493 H500','内力求解',850,408),
        e('manifold','next','M810 380 V605','规划几何',870,525),
        e('dynamics','next','M500 658 H600','接触控制',550,720),
        e('dynamics','tools','M80 658 H35 V95 H810 V110','顺读时回顾工具',250,90,True)],
        '首次遇到求逆：由§2.3转读§5.2–5.5，再返回；附录B保留任务编号。')

    draw(FIG/'02_cooperative_kinematics/20_solver.svg','通用流形投影器：循环、验收与失败出口',
         '按正文契约表达；不声明已对随附代码逐行核验', [
        n('seed',70,110,'种子、尺度和参数有效？',['构型维度 / 有限性 / 初始限位','正尺度、步长与预算'],width=500),
        n('residual',70,275,'重算当前残差并归一化',['检查非有限值；e = φ / scale'],width=500),
        n('converged',70,440,'残差已在声明容差内？',['包括无需更新的合法种子'],width=500),
        n('budget',70,605,'还有更新预算？',['未收敛才尝试下一次数值更新'],width=500),
        n('update',70,770,'求有界DLS步并回溯',['重算导数；检查数值和关节范围','要求残差下降；否则返回失败'],width=500),
        n('valid',650,440,'最终构型有效？',['物理误差 / 限位 / 碰撞','按模型声明验收'],1,width=390),
        n('success',650,605,'返回成功构型与诊断',['不证明从种子到结果的边有效'],1,width=390),
        n('failure',650,110,'返回失败与诊断',['非法种子 / 非有限值 / 无下降','预算耗尽 / 最终状态无效'],2,width=390)], [
        e('seed','residual','M320 215 V275','是',350,252),e('seed','failure','M570 162 H650','否',610,153),
        e('residual','converged','M320 380 V440','数值正常',385,418),e('residual','failure','M570 327 H610 V185 H650','异常',610,305),
        e('converged','valid','M570 492 H650','是',610,480),e('converged','budget','M320 545 V605','否',350,583),
        e('valid','success','M845 545 V605','是',880,583),e('valid','failure','M1040 492 H1070 V162 H1040','否',1055,350),
        e('budget','update','M320 710 V770','是',350,748),e('budget','failure','M570 657 H625 V200 H650','否',600,640),
        e('update','failure','M570 822 H1085 V130 H1040','失败',1000,813),
        e('update','residual','M70 822 H30 V327 H70','接受更新后继续',190,920)],
        '失败候选仅供诊断；预算计数由具体求解器声明；实际边由局部连接器验证。',990)

    dep = FIG/'00_knowledge_map/dependency.svg'
    text = dep.read_text(encoding='utf-8')
    dep.write_text(text.replace('蓝/绿/紫为已完成，橙为待学习。',
        '蓝/绿/紫为已有正文，橙为预定正文；颜色不表示验收等级。'),encoding='utf-8')


if __name__ == '__main__':
    main()
