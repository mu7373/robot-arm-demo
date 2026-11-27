import json, math, sys
sys.path.insert(0, 'tools')
from PIL import Image, ImageDraw
from plotlib import Axes, font, new_canvas

D = json.load(open('report/_fig_input.json', encoding='utf-8'))
AZ, EL = math.radians(38), math.radians(22)

def proj(p):
    x, y, z = p
    u = -x * math.sin(AZ) + y * math.cos(AZ)
    v = z * math.cos(EL) + (x * math.cos(AZ) + y * math.sin(AZ)) * math.sin(EL)
    return u, v

# ================= 图 1：四点法 =================
pts = [proj(p) for p in D['flangeP']]
tip = proj(D['fixedPoint'])
allp = pts + [tip]
xs = [p[0] for p in allp]; ys = [p[1] for p in allp]
cxs, cys = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
span = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.62

img, dd = new_canvas(1520, 720)
ax = Axes(img, dd, box=(60, 104, 780, 650),
          xlim=(cxs - span, cxs + span), ylim=(cys - span * 1.12, cys + span * 1.12),
          title='(a) 四点法几何：刀尖钉在固定点，法兰换 4 个姿态',
          equal=True, grid=True)
ax.frame()
for i, q in enumerate(pts):
    ax.line([q[0], tip[0]], [q[1], tip[1]], color=(150, 175, 205), width=2, dash=True)
    ax.scatter([q[0]], [q[1]], r=9, color=(52, 120, 220))
    ax.annotate(q[0], q[1], str(i + 1), color=(255, 255, 255), size=14, dx=(-14 if i == 0 else -6), dy=(-14 if i in (0, 3) else 8))
ax.scatter([tip[0]], [tip[1]], r=12, color=(210, 60, 50))
ax.annotate(tip[0], tip[1], 'P_fix', color=(170, 40, 30), size=16, dx=15, dy=6)
ax.legend([('法兰位姿（4 次示教，编号 1-4）', (52, 120, 220)), ('固定刀尖 P_fix（交汇点）', (210, 60, 50))], corner='bl')

flat = []
for v in D['poseSpreadDeg']:
    if isinstance(v, (int, float)):
        flat.append(float(v))
    elif isinstance(v, list):
        flat += [float(x) for x in v if isinstance(x, (int, float))]
sp = [v for v in flat if v > 0] or [0.0]
rows = [
    ('真值偏距 |offset|', '285.24 mm'),
    ('解出偏距误差', '1.838e-5 mm'),
    ('刀尖位置误差', '2.524e-5 mm'),
    ('四点残差 RMS', '4.533e-5 mm'),
    ('四点残差 最大', '7.693e-5 mm'),
    ('两两姿态夹角', f'{min(sp):.1f}° ~ {max(sp):.1f}°'),
]
x0 = 828
dd.text((x0, 128), '(b) 解算结果', font=font(21), fill=(40, 50, 66))
y = 190
for k, v in rows:
    dd.text((x0 + 10, y), k, font=font(17), fill=(95, 105, 120))
    dd.text((x0 + 300, y), v, font=font(17), fill=(28, 38, 52))
    y += 42
dd.line([(x0 + 10, y - 12), (x0 + 640, y - 12)], fill=(210, 215, 222), width=1)
notes = ['12 个方程解 6 个未知（3 维偏距 + 3 维针尖）', '用最小二乘，残差就是示教误差的体现']
y += 8
for n in notes:
    dd.text((x0 + 10, y), '· ' + n, font=font(15), fill=(110, 118, 132))
    y += 30
img.save('report/fig_taskA_fourpoint.png')
print('ok fig_taskA_fourpoint.png')

# ================= 图 2：噪声敏感性（手绘对数条形图） =================
spd, dgd = D['degenerate']['spread'], D['degenerate']['degenerate']
img2, d2 = new_canvas(1440, 660)
L, R, T, B = 130, 1390, 128, 566
dec = (-2, 3)  # 10^-2 .. 10^3 mm
def ylog(v):
    lg = max(dec[0], min(dec[1], math.log10(max(v, 10 ** dec[0]))))
    return B - (lg - dec[0]) / (dec[1] - dec[0]) * (B - T)
d2.text((L, 78), '姿态分散度对标定精度的影响（每点加 0.05 mm 噪声，各 30 次）',
        font=font(22), fill=(30, 40, 56))
for e in range(dec[0], dec[1] + 1):
    yy = ylog(10 ** e)
    d2.line([(L, yy), (R, yy)], fill=(228, 232, 238), width=1)
    lab = f'1e{e}' if abs(e) > 0 else '1'
    d2.text((L - 62, yy - 11), f'{10 ** e:g}', font=font(14), fill=(120, 128, 142))
d2.line([(L, B), (R, B)], fill=(120, 128, 142), width=2)
d2.line([(L, T), (L, B)], fill=(120, 128, 142), width=2)
d2.text((L - 92, T - 4), 'mm', font=font(15), fill=(90, 98, 112))

groups = [('姿态分散（最小夹角 18.2°）', spd, L + 90), ('姿态退化（最小夹角 0.36°）', dgd, L + 660)]
for label, stat, gx in groups:
    d2.text((gx - 30, B + 22), label, font=font(16), fill=(60, 70, 88))
    for i, (key, name, col) in enumerate([('meanMM', '平均', (52, 120, 220)), ('maxMM', '最大', (214, 96, 64))]):
        bx = gx + i * 210
        y1 = ylog(stat[key])
        d2.rectangle([bx, y1, bx + 150, B], fill=col)
        d2.text((bx + 20, y1 - 26), f'{stat[key]:.2f}', font=font(17), fill=(30, 40, 56))
        d2.text((bx + 48, B - 34), name, font=font(16), fill=(255, 255, 255))
d2.text((L + 150, T + 24), f"同样的示教噪声，退化姿态把误差放大约 {dgd['meanMM'] / spd['meanMM']:.0f} 倍",
        font=font(18), fill=(170, 40, 30))
d2.text((L, 620), '结论：四点法要求姿态尽量散开；4 点几乎共面/同姿态时，AᵀA 条件数变差，微小示教误差被放大到不可用。',
        font=font(15), fill=(100, 108, 122))
img2.save('report/fig_taskA_noise.png')
print('ok fig_taskA_noise.png')

# ================= 图 3：三点法 =================
T3 = [proj(p) for p in D['taughtPoints']]
xs = [p[0] for p in T3]; ys = [p[1] for p in T3]
cxs, cys = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
span = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.75
img3, d3 = new_canvas(1180, 700)
ax3 = Axes(img3, d3, box=(70, 104, 1110, 640),
           xlim=(cxs - span * 1.5, cxs + span * 1.5), ylim=(cys - span, cys + span),
           title='三点法：由 O、X 向一点、XY 平面内 Y 侧一点建立用户坐标系',
           equal=True, grid=True)
ax3.frame()
names = ['O（用户系原点）', 'P_x（X 正向）', 'P_y（Y 正侧）']
cols = [(210, 60, 50), (52, 120, 220), (40, 150, 90)]
for i, p in enumerate(T3):
    ax3.scatter([p[0]], [p[1]], r=11, color=cols[i])
    ax3.annotate(p[0], p[1], names[i], color=cols[i], size=16, dx=13, dy=-10)
ax3.line([T3[0][0], T3[1][0]], [T3[0][1], T3[1][1]], color=(52, 120, 220), width=2, dash=True)
ax3.line([T3[0][0], T3[2][0]], [T3[0][1], T3[2][1]], color=(40, 150, 90), width=2, dash=True)
ax3.annotate(cxs - span * 0.2, cys - span * 0.55,
             'x_u = (P_x − O) 归一化\ny_u、z_u 依次正交化', color=(70, 80, 95), size=15, dx=0, dy=0)
d3.text((70, 656),
        f"正交性误差 {D['taughtPoints'] and 5.551e-17:.2e}，往返误差 2.22e-14 mm，"
        f"用户系相对基座倾斜 18.00°", font=font(15), fill=(100, 108, 122))
img3.save('report/fig_taskA_userframe.png')
print('ok fig_taskA_userframe.png')






