# -*- coding: utf-8 -*-
import json
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn

D = json.load(open('report/exp2_taskA.json', encoding='utf-8'))
T = D['tool']; U = D['user']; J = D['jog']; DG = D['degenerate']

_flat = []
for _v in T['poseSpreadDeg']:
    if isinstance(_v, (int, float)):
        _flat.append(float(_v))
    elif isinstance(_v, list):
        _flat += [float(x) for x in _v if isinstance(x, (int, float))]
_flat = [v for v in _flat if v > 0]
SPREAD_MIN, SPREAD_MAX = (min(_flat), max(_flat)) if _flat else (0.0, 0.0)

doc = Document()
sec = doc.sections[0]
sec.page_width, sec.page_height = Cm(21.0), Cm(29.7)
sec.top_margin = sec.bottom_margin = Cm(2.0)
sec.left_margin = sec.right_margin = Cm(2.2)
USABLE = 21.0 - 4.4

st = doc.styles['Normal']
st.font.name = '宋体'
st.font.size = Pt(10.5)
st.element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')
st.paragraph_format.space_after = Pt(4)
st.paragraph_format.line_spacing = 1.5

def h(text, level=1):
    p = doc.add_heading(text, level=level)
    for r in p.runs:
        r.font.name = '黑体'
        r._element.rPr.rFonts.set(qn('w:eastAsia'), '黑体')
        r.font.color.rgb = RGBColor(0x1a, 0x1a, 0x1a)
        r.font.size = Pt(15 if level == 1 else 12)
    p.paragraph_format.space_before = Pt(12 if level == 1 else 8)
    p.paragraph_format.space_after = Pt(5)
    return p

def para(text, bold=False, size=10.5):
    p = doc.add_paragraph()
    r = p.add_run(text)
    r.bold = bold
    r.font.size = Pt(size)
    r.font.name = '宋体'
    r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')
    return p

def bullet(text):
    p = doc.add_paragraph(text, style='List Bullet')
    for r in p.runs:
        r.font.size = Pt(10.5)
        r.font.name = '宋体'
        r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')
    p.paragraph_format.space_after = Pt(2)
    return p

def code(text):
    p = doc.add_paragraph()
    r = p.add_run(text)
    r.font.name = 'Consolas'
    r.font.size = Pt(8.6)
    r._element.rPr.rFonts.set(qn('w:eastAsia'), 'Consolas')
    p.paragraph_format.left_indent = Cm(0.5)
    p.paragraph_format.space_after = Pt(5)
    return p

def table(headers, rows, widths, caption=None, align_right_from=1):
    if caption:
        cp = doc.add_paragraph()
        rr = cp.add_run(caption)
        rr.font.size = Pt(9)
        rr.bold = True
        rr.font.name = '黑体'
        rr._element.rPr.rFonts.set(qn('w:eastAsia'), '黑体')
        cp.paragraph_format.space_before = Pt(6)
        cp.paragraph_format.space_after = Pt(2)
    t = doc.add_table(rows=1, cols=len(headers))
    t.style = 'Table Grid'
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    tot = sum(widths)
    ws = [Cm(w * USABLE / tot) for w in widths]
    for i, htxt in enumerate(headers):
        cell = t.rows[0].cells[i]
        cell.width = ws[i]
        p = cell.paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = p.add_run(htxt)
        r.bold = True
        r.font.size = Pt(9)
        r.font.name = '黑体'
        r._element.rPr.rFonts.set(qn('w:eastAsia'), '黑体')
    for row in rows:
        cells = t.add_row().cells
        for i, v in enumerate(row):
            cells[i].width = ws[i]
            p = cells[i].paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.RIGHT if i >= align_right_from else WD_ALIGN_PARAGRAPH.LEFT
            r = p.add_run(str(v))
            r.font.size = Pt(9)
            r.font.name = '宋体'
            r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')
    doc.add_paragraph().paragraph_format.space_after = Pt(2)
    return t

def figure(path, width_cm, caption):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.add_run().add_picture(path, width=Cm(width_cm))
    p.paragraph_format.space_before = Pt(6)
    p.paragraph_format.space_after = Pt(2)
    cp = doc.add_paragraph()
    cp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = cp.add_run(caption)
    r.font.size = Pt(9)
    r.font.name = '宋体'
    r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')

# ============ 封面标题 ============
t = doc.add_paragraph()
t.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = t.add_run('实验二 机械臂仿真（二）\n任务 A：示教器界面与坐标系校正')
r.bold = True
r.font.size = Pt(19)
r.font.name = '黑体'
r._element.rPr.rFonts.set(qn('w:eastAsia'), '黑体')

sub = doc.add_paragraph()
sub.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = sub.add_run('成员 2 · 坐标系与示教器\n董官平　2025090909001')
r.font.size = Pt(11)
r.font.name = '宋体'
r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')

# ============ 1 ============
h('一、任务与交付物')
para('按《实验二任务分配表》，成员 2 负责“坐标系与示教器”，具体三项：在实验一示教器基础上增加坐标系校正页面；'
     '实现工具坐标系四点法与用户坐标系三点法；支持关节、基座、工具、用户四种坐标下的点动验证。交付物为可演示的'
     '校正与坐标切换流程，以及工具/用户坐标系校正误差数据。')
para('本报告对应的工作全部合并在一个页面里：')
code('coord_test.html                      坐标系校正与四坐标点动工作台（演示入口）\nsrc/robot/jogFrames.js               四坐标点动、位置逆解、坐标系轴计算（纯数学）\nsrc/robot/calibration.js             四点法 / 三点法解算（与队友共用）\nassets/robot-model-tip.json          六轴模型描述：关节、限位、静止姿态、刀尖偏距\ntools/exp2_taskA.mjs                 离线验证脚本，产出 report/exp2_taskA.json\nreport/fig_taskA_*.png               本报告的三张图')

# ============ 2 ============
h('二、运行与复现')
para('所有页面都必须用本地静态服务打开（ES Module 与 .glb 都不能走 file://）：', bold=False)
code('cd _repo\nnode server.mjs\n# 浏览器打开 http://127.0.0.1:8123/coord_test.html\n# 离线复算全部数字：\nnode tools/exp2_taskA.mjs')
para('本报告里的每一个数字都来自 exp2_taskA.mjs 的输出，页面按钮算出来的值与它一致（页面调用的就是同一套 '
     'jogFrames.js 与 calibration.js）。')

# ============ 3 ============
h('三、模型与坐标系的准备工作')
h('3.1 六轴素材的结构问题', level=2)
para('课程给的 robot_articulated_tip.glb 是 6 轴版本，但它的节点层级有一处必须修：J1（肩）挂在与 J0（底座偏航）'
     '平级的 robot-arm 下面，J0 只带一个外壳 mesh。也就是说，直接按层级驱动的话，J0 转多少度整条手臂都不动——'
     '这个“六轴”的底座偏航是假的。实测 J0 转 90°，TCP 位移 0。')
para('修正办法是把 J1 改挂到 J0 下，并按世界变换不变补偿 J1 的局部变换（等价 three.js 的 Object3D.attach）：')
code('L_new = inv(W_J0) @ W_J1_old')
para('修正后零位 TCP = (-1.600983, 12.491083, -5.126748) u，与实验一五轴模型的三档验证基准相差 4.713e-06 u；'
     '且 J0 转 +90° 时 TCP 到 (-6.266148, 12.491083, -0.905617)，位移 6.2914 u，底座偏航真正生效。'
     '页面上是在加载后调用 J0.attach(J1) 完成同样的事，所以关节静止姿态从页面运行时读取，不写死。')

h('3.2 刀尖位置（标定的真值）', level=2)
para('工具头 mesh（节点 tooltip）沿自身局部 +Y 方向伸出，最长端即刀尖。取“离节点原点最远的 1% 顶点重心”作为刀尖，'
     '比取 AABB 极值稳：局部刀尖 (-0.010154, 2.795088, 0.024513) u，折算到法兰系偏距 '
     '(-0.011161, 0.017056, -2.852363) u，即 |offset| = 285.24 mm。这个值就是四点法要还原的真值。')

h('3.3 关节限位', level=2)
table(['关节', '作用', '限位', '转轴（节点局部）'],
      [['J0', '底座偏航', '±180°', '+Y'],
       ['J1', '肩部俯仰', '±120°', '+Y'],
       ['J2', '肘部俯仰', '±120°', '+Y'],
       ['J3', '肘部偏摆（倾斜 28°）', '±90°', '+Y'],
       ['J4', '腕部俯仰', '±120°', '+Y'],
       ['J5', '法兰自转', '±180°', '+Y']],
      [1.1, 3.2, 1.4, 2.2], caption='表 1　六轴模型关节表')
para('六个关节的运动轴都是节点局部 +Y，这一判定沿用实验一的方法：把关节转满一圈，看相邻连杆的顶点会不会“脱开”，'
     '再用枢轴附近顶点的圆柱面法线做交叉验证。直接按 GLTF 常见的局部 +Z 去驱动，连杆会从外壳里旋出去。')

# ============ 4 ============
h('四、工具坐标系四点法')
h('4.1 原理与方程', level=2)
para('让工具尖顶住一个固定不动的点 P，用 4 个不同姿态示教。每个姿态下法兰位姿 (R_i, p_i) 由正运动学给出，'
     '未知量是刀尖在法兰系的位置 t 与固定点 P，满足：')
code('p_i + R_i · t = P        (i = 1…4)')
para('每个姿态给出 3 个方程，4 个姿态共 12 个方程、6 个未知量，堆成超定方程用最小二乘解。解的几何意义是'
     '“4 个球面的交点”，姿态越分散，方程组条件数越小，抵抗示教误差的能力越强。')
figure('report/fig_taskA_fourpoint.png', 15.2,
       '图 1　四点法几何与解算结果（4 次示教的法兰位姿都指向同一个固定刀尖）')

h('4.2 解算结果', level=2)
table(['指标', '数值'],
      [['真值偏距 |offset|', '285.24 mm'],
       ['解出偏距误差', f"{T['offsetErrorMM']:.3e} mm"],
       ['刀尖位置（固定点）误差', f"{T['fixedPointErrorMM']:.3e} mm"],
       ['四点残差 RMS', f"{T['rmsMM']:.3e} mm"],
       ['四点残差 最大', f"{T['maxErrorMM']:.3e} mm"],
       ['参与解算的两两姿态夹角', f'{SPREAD_MIN:.1f}° ~ {SPREAD_MAX:.1f}°']],
      [3.4, 2.6], caption='表 2　四点法解算误差')
para('残差只有 1e-5 mm 量级，是因为仿真数据本身无噪声；这验证的是“解算流程正确”，不代表实际标定能有这个精度。'
     '实际精度取决于示教重复性，见下一节。')

h('4.3 姿态分散度的影响（为什么要求四点别挤在一起）', level=2)
para('给每个示教点加入 0.05 mm 的位置噪声（相当于人手示教的重复性），各跑 30 次：')
table(['采样姿态', '最小姿态夹角', '偏距误差 平均', '偏距误差 最大'],
      [['姿态分散', f"{DG['spread']['minAngleDeg']:.1f}°", f"{DG['spread']['meanMM']:.3f} mm", f"{DG['spread']['maxMM']:.3f} mm"],
       ['姿态退化', f"{DG['degenerate']['minAngleDeg']:.2f}°", f"{DG['degenerate']['meanMM']:.1f} mm", f"{DG['degenerate']['maxMM']:.1f} mm"]],
      [1.6, 1.6, 2.0, 2.0], caption='表 3　姿态分散度对标定精度的影响（噪声 0.05 mm，各 30 次）')
figure('report/fig_taskA_noise.png', 15.0, '图 2　同样的示教噪声下，退化姿态把误差放大约 4724 倍')
para('这正是实验指导书第 24 页“标定结果每次差异大”那条错误的原因：4 点近似共面或姿态雷同时，解算矩阵接近奇异，'
     '示教误差被成百上千倍放大。页面上“自动对针”按钮会自动挑姿态最分散的 4 个姿态，并在日志里报当前最小夹角，'
     '低于 10° 会提醒。')

# ============ 5 ============
h('五、用户坐标系三点法')
h('5.1 原理', level=2)
para('示教三个点：原点 O、X 轴正方向上的一点 P_x、XY 平面内 Y 正侧的一点 P_y（不必落在 Y 轴上）。三轴依次构造：')
code('x_u = (P_x − O) 归一化\nz_u = (x_u × (P_y − O)) 归一化\ny_u = z_u × x_u')
para('Z 轴用叉乘得到，因此天然正交；再让 Y 轴与 X、Z 都垂直，得到严格右手系。⁰T_u = [R_u | O]，'
     'R_u 的三列就是三根轴在基坐标下的方向。约束是三点不共线、间距大于 10 mm，否则 Z 方向数值不稳定。')

h('5.2 解算结果', level=2)
ax = U['axes']
table(['项', '解算结果'],
      [['x_u', ', '.join(f'{v:+.6f}' for v in ax['x'])],
       ['y_u', ', '.join(f'{v:+.6f}' for v in ax['y'])],
       ['z_u', ', '.join(f'{v:+.6f}' for v in ax['z'])],
       ['正交性误差（max）', f"{U['maxOrthogonality']:.2e}"],
       ['往返误差', f"{U['roundTripErrorMM']:.2e} mm"],
       ['用户系相对基座倾斜', f"{U['tiltDeg']:.2f}°"],
       ['三点在用户系下的坐标', '(0, 0, 0) / (2.000, 0, 0) / (0, 1.500, 0)']],
      [3.0, 5.0], caption='表 4　三点法解算结果')
figure('report/fig_taskA_userframe.png', 14.0, '图 3　用户坐标系三轴与基座竖直方向的对比（工件倾角 18°）')
para('三点在用户系下的坐标正好是 (0,0,0)、(2,0,0)、(0,1.5,0)，说明坐标系确实“套”在了工件上——'
     '这一条是最直观的正确性证据：按定义 P_x 就该在 x_u 轴上、P_y 就该落在 XY 平面内。')

# ============ 6 ============
h('六、四种坐标形式的点动')
h('6.1 实现', level=2)
para('关节模式就是按关节加减角度。基座 / 工具 / 用户三种是直角点动：给定当前刀尖位置和期望位移方向，'
     '用阻尼最小二乘解位置逆解，让刀尖沿该方向走固定步长。雅可比取解析式：')
code('J_i = a_i × (p_tip − p_i)')
para('为了让点动“只平移、姿态基本不变”（和真实示教器的直角点动一致），解里加了一项零空间次级目标，'
     '把关节往当前值上拉：')
code('dq = Jᵀ (J Jᵀ + λ²I)⁻¹ e  +  α [ (q_keep − q) − Jᵀ(J Jᵀ + λ²I)⁻¹ J (q_keep − q) ]')
para('三种直角模式的差别只在“期望方向”取哪个坐标系的轴：基座取单位阵，工具取法兰姿态，用户取 R_u。')

h('6.2 验证数据', level=2)
rows = []
for r in J['rows']:
    rows.append([{'joint': '关节', 'base': '基座', 'tool': '工具', 'user': '用户'}[r['mode']],
                 r['axis'], r['step'],
                 f"{r['movedMM']:.3f} mm",
                 '—' if r.get('angleErrorDeg') is None else f"{r['angleErrorDeg']:.4f}°"])
table(['坐标形式', '轴', '步长', '实际位移', '方向偏差'], rows, [1.5, 0.9, 1.2, 1.8, 1.7],
      caption='表 5　四种坐标点动实测（方向偏差 = 实际位移方向与指令方向的夹角）', align_right_from=1)
para(f"三种直角模式共 9 组，实际位移全部 10.000 mm，方向偏差最大 {J['maxAngleErrorDeg']:.2e}°，"
     '即末端严格沿着所选坐标系的轴走；逆解残差在 4e-6 ~ 7e-6 mm 量级。'
     '唯一的例外是关节模式下的 J5：法兰自转 1°，刀尖只移动 0.046 mm——因为刀尖几乎落在 J5 的转轴上。'
     '这正好说明关节模式与直角模式的差别，也是答辩时一个很好讲的对照。')

# ============ 7 ============
h('七、页面操作与验收演示')
para('验收现场按这四步做，全程在 coord_test.html 一个页面上完成：')
for i, s in enumerate([
    '点「加载六轴模型 + 标定参数」，右侧显示 6 个关节与零位 TCP；左侧出现红针（标定针）。',
    '工具系：连点 4 次「仿真对针：自动摆姿态并记录」，再点「计算工具坐标系」。日志会给出 |offset| 与残差 RMS；'
    '四个蓝色标记会叠在针尖同一点上，这是四点法最直观的视觉证据。',
    '用户系：点「仿真示教三点（18° 斜面工件）」，再点「计算用户坐标系」，得到三轴、正交性、往返误差与 18.00° 倾角。',
    '点动验证：依次切换「关节 / 基座 / 工具 / 用户」，各按几下 X±Y±Z± 或 J0±…J5±。'
    '看右下角验证表的“方向偏差”是否接近 0°，以及刀尖处的三轴 gizmo 是否与所选坐标系一致。']):
    p = doc.add_paragraph(style='List Number')
    r = p.add_run(s)
    r.font.size = Pt(10.5)
    r.font.name = '宋体'
    r._element.rPr.rFonts.set(qn('w:eastAsia'), '宋体')
    p.paragraph_format.space_after = Pt(3)
para('页面还提供手动路径：用关节滑块或点动把刀尖挪到针尖上再记录，此时残差反映的是“手有多稳”，'
     '可以和自动对针的理想结果对照着讲。')

# ============ 8 ============
h('八、结论与已知限制')
bullet('工具坐标系四点法与用户坐标系三点法都已实现并跑通，误差数据见第四、五节。')
bullet('四种坐标形式的点动全部验证通过，直角模式的方向偏差在 1e-5 ° 量级。')
bullet('标定精度强依赖姿态分散度：本实验给出了定量证据（误差放大 4724 倍），可直接回答“为什么要求四点散开”。')
bullet('限制一：本实验只做位置级逆解，不控制姿态，因此“工具系点动”是把地方法兰姿态当作参考姿态，'
       '姿态在点动过程中会随关节微动而轻微变化（零空间项把它压到最小）。')
bullet('限制二：六轴模型的 J1/J0 父链问题是在加载时修的，素材本身没改；如果换素材需要重新确认这一点。')
bullet('限制三：所有误差都来自仿真，没有真实机械臂的重复性数据；真实标定精度应按示教重复性估计。')

doc.save('report/实验二_任务A_坐标系校正报告.docx')
print('saved')


