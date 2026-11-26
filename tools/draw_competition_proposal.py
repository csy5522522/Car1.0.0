"""Render the anonymous competition proposal figures from dimensions in millimetres."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.colors import to_rgb
from matplotlib.patches import Circle, Polygon, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


OUTPUT = Path(__file__).resolve().parents[1] / "docs" / "比赛交付" / "命题图纸"
INK = "#142839"
DIM = "#276078"
PAPER = "#ffffff"
RED, YELLOW, BLUE = "#c54848", "#ddb23e", "#3570a3"
PIECES = (
    ("1  圆柱", RED, "上部 Ø34 × 28"),
    ("2  方体", YELLOW, "上部 32 × 32 × 32"),
    ("3  三棱柱", BLUE, "正三角形边长 36，高 28"),
    ("4  球体", RED, "球 Ø36；短颈 Ø16 × 9"),
    ("5  圆台", YELLOW, "底 Ø40，顶 Ø14，高 33"),
    ("6  组合体", BLUE, "方台 34 × 34 × 14；圆柱 Ø20 × 15"),
)
TRIANGLE = np.array([[-18, -6 * np.sqrt(3)], [18, -6 * np.sqrt(3)], [0, 12 * np.sqrt(3)]])


def configure_type():
    font = Path("C:/Windows/Fonts/msyh.ttc")
    if font.is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    else:
        plt.rcParams["font.family"] = ["Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def canvas(width, height, title, subtitle):
    fig = plt.figure(figsize=(width / 25.4, height / 25.4), facecolor=PAPER)
    fig.text(0.043, 0.966, title, fontsize=16, color=INK, weight="bold", va="top")
    fig.text(0.043, 0.930, subtitle, fontsize=8, color=DIM, va="top")
    return fig


def save(fig, filename):
    fig.savefig(OUTPUT / filename, dpi=260, facecolor=PAPER)
    plt.close(fig)


def circle_points(diameter, points=56):
    angles = np.linspace(0, 2 * np.pi, points, endpoint=False)
    return diameter / 2 * np.column_stack((np.cos(angles), np.sin(angles)))


def square_points(size):
    half = size / 2
    return np.array([[-half, -half], [half, -half], [half, half], [-half, half]])


def rounded_base():
    corners = [(22, 22), (-22, 22), (-22, -22), (22, -22)]
    rings = []
    for index, corner in enumerate(corners):
        angles = np.radians(np.linspace(index * 90, (index + 1) * 90, 10))
        rings.append(np.array(corner) + 2 * np.column_stack((np.cos(angles), np.sin(angles))))
    return np.vstack(rings)


def outline(ax, points, center=(0, 0), linestyle="solid"):
    ax.add_patch(Polygon(np.array(points) + center, closed=True, fill=False,
                         edgecolor=INK, linewidth=0.95, linestyle=linestyle))


def dimension(ax, start, end, label, offset=(0, 0), vertical=False):
    ax.annotate("", xy=end, xytext=start, annotation_clip=False,
                arrowprops={"arrowstyle": "<->", "color": DIM, "lw": 0.75,
                            "mutation_scale": 8, "shrinkA": 0, "shrinkB": 0})
    x, y = (np.array(start) + np.array(end)) / 2 + offset
    ax.text(x, y, label, fontsize=7, color=DIM, ha="center", va="center",
            rotation=90 if vertical else 0,
            bbox={"facecolor": PAPER, "edgecolor": "none", "pad": 1})


def projected_piece(ax, index):
    top_center, front_center = (0, 48), (0, -32)
    ax.set(xlim=(-42, 63), ylim=(-47, 78), aspect="equal")
    ax.axis("off")
    outline(ax, rounded_base(), top_center)
    ax.plot([-25, 26], [48, 48], color=DIM, lw=0.45, linestyle="-.")
    ax.plot([0, 0], [22, 74], color=DIM, lw=0.45, linestyle="-.")

    top_contours = (
        (circle_points(34),), (square_points(32),), (TRIANGLE,), (circle_points(36),),
        (circle_points(40), circle_points(14)), (square_points(34), circle_points(20)),
    )
    for contour in top_contours[index]:
        outline(ax, contour, top_center)

    outline(ax, [(-24, 0), (24, 0), (24, 10), (-24, 10)], front_center)
    for x, diameter in ((-13, 6), (13, 8)):
        half = diameter / 2
        outline(ax, [(x - half + .5, -4), (x + half - .5, -4),
                     (x + half, -3.5), (x + half, 0), (x - half, 0),
                     (x - half, -3.5)], front_center)

    front_contours = (
        [(-17, 10), (17, 10), (17, 38), (-17, 38)],
        [(-16, 10), (16, 10), (16, 42), (-16, 42)],
        [(-18, 10), (18, 10), (18, 38), (-18, 38)],
        None,
        [(-20, 10), (20, 10), (7, 43), (-7, 43)],
        [(-17, 10), (17, 10), (17, 24), (10, 24), (10, 39), (-10, 39), (-10, 24), (-17, 24)],
    )
    total_heights = (42, 46, 42, 55, 47, 43)
    if index == 3:
        # Only the externally visible sphere arc joins the short neck.
        sphere_start = 2 * np.pi - np.arccos(8 / 18)
        sphere_finish = 3 * np.pi + np.arccos(8 / 18)
        theta = np.linspace(sphere_start, sphere_finish, 105)
        arc = np.column_stack((18 * np.cos(theta), 33 + 18 * np.sin(theta)))
        outline(ax, np.vstack(([[-8, 10], [8, 10]], arc)), front_center)
    else:
        outline(ax, front_contours[index], front_center)
    if index == 2:
        ax.plot([0, 0], [-22, 6], color=INK, lw=0.7)
    dimension(ax, (36, -36), (36, total_heights[index] - 36), str(total_heights[index]),
              offset=(6, 0), vertical=True)
    ax.plot([20, 37], [-36, -36], color=DIM, lw=.6)
    top_x = (17, 16, 18, 0, 7, 10)[index]
    ax.plot([top_x, 37], [total_heights[index] - 36] * 2, color=DIM, lw=.6)
    ax.text(-37, 46, "俯视", fontsize=7, ha="center", va="center", color=DIM, rotation=90)
    ax.text(-37, -10, "主视", fontsize=7, ha="center", va="center", color=DIM, rotation=90)


def engineering_views():
    fig = canvas(272, 250, "异形零件工程视图", "单位 mm　各零件共享同一双销定位基座")
    grid = fig.add_gridspec(3, 3, left=.08, right=.95, bottom=.07, top=.89,
                            height_ratios=(1, 1, .61), wspace=.29, hspace=.39)
    for index, (name, _, size) in enumerate(PIECES):
        ax = fig.add_subplot(grid[index // 3, index % 3])
        projected_piece(ax, index)
        ax.set_title(f"{name}\n{size}", fontsize=8, color=INK, pad=1)

    base = fig.add_subplot(grid[2, :2])
    base.set(xlim=(-43, 94), ylim=(-34, 34), aspect="equal")
    base.axis("off")
    base.set_title("公共基座仰视与主视", fontsize=9, color=INK, pad=0)
    outline(base, rounded_base(), (-5, 0))
    for x, diameter in ((-18, 6), (8, 8)):
        base.add_patch(Circle((x, 0), diameter / 2, ec=INK, fc="none", linewidth=1))
        base.plot([x, x], [-6, 18], color=DIM, lw=.5, linestyle="-.")
        base.text(x, -12, f"Ø{diameter}", fontsize=7, ha="center", color=DIM)
    dimension(base, (-18, 15), (8, 15), "26")
    dimension(base, (-29, -31), (19, -31), "48")
    base.plot([-29, -29], [-24, -32], color=DIM, lw=.6)
    base.plot([19, 19], [-24, -32], color=DIM, lw=.6)
    outline(base, [(-24, 0), (24, 0), (24, 10), (-24, 10)], (57, -6))
    for x, d in ((44, 6), (70, 8)):
        half = d / 2
        outline(base, [(x - half, -6), (x - half, -9.5), (x - half + .5, -10),
                       (x + half - .5, -10), (x + half, -9.5), (x + half, -6)])
    dimension(base, (86, -6), (86, 4), "10", offset=(5, 0), vertical=True)
    dimension(base, (28, -10), (28, -6), "4", offset=(-5, 0), vertical=True)
    base.text(57, 16, "四角 R2；销端倒角 0.5 × 45°", fontsize=7, ha="center", color=INK)

    note = fig.add_subplot(grid[2, 2])
    note.axis("off")
    note.text(.03, .88, "定位槽与承位", fontsize=9, color=INK, weight="bold")
    note.text(.03, .63, "定位方口 50 × 50，深 1\n双销孔 Ø6.8、Ø8.8，孔深 5\n孔心距 26，关于方口中心对称\n原料承位中央让空 Ø38，深 5",
              fontsize=7.6, linespacing=1.7, color=INK, va="top")
    fig.text(.043, .035, "图 1　上方为俯视，下方为主视。右侧标注为含定位销总高。", fontsize=8, color=DIM)
    save(fig, "图1_零件工程视图.png")


def ring(points, z):
    return np.column_stack((points, np.full(len(points), z)))


def solid(lower, upper, bottom_z, top_z):
    bottom, top = ring(lower, bottom_z), ring(upper, top_z)
    faces = [bottom[::-1], top]
    for i in range(len(lower)):
        nxt = (i + 1) % len(lower)
        faces.append([bottom[i], bottom[nxt], top[nxt], top[i]])
    return faces


def sphere(diameter, center_z):
    radii = (diameter / 2) * np.cos(np.linspace(-np.pi / 2, np.pi / 2, 28))
    heights = center_z + (diameter / 2) * np.sin(np.linspace(-np.pi / 2, np.pi / 2, 28))
    rings = [ring(circle_points(2 * radius, 34), height) for radius, height in zip(radii, heights)]
    return [np.array([low[j], low[(j + 1) % 34], high[(j + 1) % 34], high[j]])
            for low, high in zip(rings[:-1], rings[1:]) for j in range(34)]


def prism(points, base, top):
    return solid(points, points, base, top)


def render_solid(ax, faces, color):
    light = np.array([-0.45, -0.55, 0.7])
    rgb = np.array(to_rgb(color))
    shaded = []
    for face in faces:
        coordinates = np.asarray(face)
        normal = np.cross(coordinates[1] - coordinates[0], coordinates[2] - coordinates[0])
        length = np.linalg.norm(normal)
        strength = 0.72 if length < 1e-9 else 0.73 + .27 * np.dot(normal / length, light)
        shaded.append(np.clip(rgb * strength + .09, 0, 1))
    ax.add_collection3d(Poly3DCollection(faces, facecolors=shaded, edgecolor="none"))


def isometric_views():
    fig = canvas(230, 170, "异形零件三维轴测图", "两件同色设计用于验证形状识别　定位销结构见图 1")
    grid = fig.add_gridspec(2, 3, left=.067, right=.95, bottom=.08, top=.88, wspace=.03, hspace=.25)
    bodies = (
        prism(circle_points(34), 10, 38),
        prism(square_points(32), 10, 42),
        prism(TRIANGLE, 10, 38),
        prism(circle_points(16), 10, 19) + sphere(36, 33),
        solid(circle_points(40), circle_points(14), 10, 43),
        prism(square_points(34), 10, 24) + prism(circle_points(20), 24, 39),
    )
    for index, (name, color, _) in enumerate(PIECES):
        ax = fig.add_subplot(grid[index // 3, index % 3], projection="3d")
        shared = prism(rounded_base(), 0, 10)
        for x, diameter in ((-13, 6), (13, 8)):
            upper = circle_points(diameter, 32) + (x, 0)
            end = circle_points(diameter - 1, 32) + (x, 0)
            shared.extend(prism(upper, -3.5, 0) + solid(end, upper, -4, -3.5))
        render_solid(ax, bodies[index] + shared, color)
        ax.set(xlim=(-26, 26), ylim=(-26, 26), zlim=(-5, 53), proj_type="ortho")
        ax.set_box_aspect((52, 52, 58), zoom=1.16)
        ax.view_init(elev=24, azim=-53)
        ax.set_axis_off()
        ax.set_title(name, fontsize=9, color=INK, pad=0)
    fig.text(.043, .035, "图 2　装配方向由基座底部的不同直径双销确定。", fontsize=8, color=DIM)
    save(fig, "图2_零件三维轴测图.png")


def block(ax, x, y, width, height, color, border=INK):
    ax.add_patch(Rectangle((x, y), width, height, facecolor=color, edgecolor=border, linewidth=.85))


def arena():
    width, height = 250, 207
    fig = canvas(width, height, "智能搬运决赛场地布置图", "比例 1∶15　单位 mm　图 3　拟题场地")
    ax = fig.add_axes([31 / width, 19 / height, 160 / width, 160 / height])
    ax.set(xlim=(0, 2400), ylim=(0, 2400), aspect="equal")
    ax.axis("off")
    block(ax, 0, 0, 2400, 2400, "#e6ebee")
    for x, y in ((550, 550), (1400, 550), (550, 1400), (1400, 1400)):
        block(ax, x, y, 450, 450, "#f9e7a2", "#b59740")
    for x, y, name in ((0, 2100, "A"), (2100, 0, "B")):
        block(ax, x, y, 300, 300, BLUE)
        ax.text(x + 150, y + 150, name, ha="center", va="center", fontsize=11, color=PAPER)

    stations = ((880, 2250, 640, 150, "R", (1200, 2160)),
                (0, 910, 150, 580, "C", (218, 1200)),
                (910, 0, 580, 150, "P", (1200, 235)),
                (2250, 850, 150, 700, "F", (2170, 1200)))
    for x, y, w, h, name, (tx, ty) in stations:
        block(ax, x, y, w, h, "#f6f7f8")
        ax.text(tx, ty, name, ha="center", va="center", fontsize=11, color=INK, weight="bold")

    rows = ([(x, 2325) for x in range(950, 1451, 100)],
            [(75, y) for y in (1050, 1200, 1350)],
            [(x, 75) for x in (1050, 1200, 1350)],
            [(2325, y) for y in range(950, 1451, 100)])
    for index, row in enumerate(rows):
        for number, (x, y) in enumerate(row, start=1):
            if index < 2:
                ax.add_patch(Circle((x, y), 27, ec=INK, fc="none", lw=.7))
            else:
                block(ax, x - 25, y - 25, 50, 50, PAPER)
            dx, dy = ((0, 52) if index in (0, 2) else (55 if index == 1 else -55, 0))
            ax.text(x + dx, y + dy, str(number), fontsize=6, ha="center", va="center", color=DIM)

    ax.plot([2400, 2400], [1701.5, 1998.5], color=INK, linewidth=2.1, clip_on=False)
    ax.text(2340, 1850, "Q", fontsize=9, color=INK, ha="right", va="center")
    for x, y in ((250, 700), (2100, 700), (250, 1700), (2100, 1700)):
        ax.add_patch(Circle((x, y), 25, ec=INK, fc="none", linestyle=(0, (2, 1)), lw=1))

    dims = fig.add_axes(ax.get_position(), facecolor="none")
    dims.set(xlim=(0, 2400), ylim=(0, 2400), aspect="equal")
    dims.axis("off")
    for x in (0, 2400):
        dims.plot([x, x], [0, -160], lw=.6, color=DIM, clip_on=False)
    for y in (0, 2400):
        dims.plot([0, -175], [y, y], lw=.6, color=DIM, clip_on=False)
    for (start, end, label, offset, vertical) in (
        ((0, -115), (2400, -115), "2400", (0, 0), False),
        ((-130, 0), (-130, 2400), "2400", (0, 0), True),
        ((1000, 1550), (1400, 1550), "400", (0, 26), False),
        ((785, 1000), (785, 1400), "400", (30, 0), True),
    ):
        dimension(dims, start, end, label, offset, vertical)

    legend = fig.add_axes([.794, .17, .19, .63])
    legend.axis("off")
    legend.text(0, 1, "区域标识", va="top", fontsize=10, weight="bold", color=INK)
    legend.text(0, .88, "A、B　启停区\nR　原料区\nC　粗加工\nP　精加工\nF　成品区\nQ　任务码板",
                va="top", fontsize=8.5, linespacing=1.65, color=INK)
    legend.text(0, .46, "淡黄　禁行区\n灰色　行车区\n虚线圆　障碍候选",
                va="top", fontsize=8, linespacing=1.65, color=DIM)
    legend.annotate("北", xy=(.42, .25), xytext=(.42, .12), ha="center", va="center", color=INK,
                    fontsize=8, arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1})
    legend.set(xlim=(0, 1), ylim=(0, 1))
    fig.text(.043, .025, "图面以 250 mm 宽输出时，方形场地在纸上为 160 × 160 mm。", fontsize=8, color=DIM)
    save(fig, "图3_决赛场地布置图.png")


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    configure_type()
    engineering_views()
    isometric_views()
    arena()


if __name__ == "__main__":
    main()
