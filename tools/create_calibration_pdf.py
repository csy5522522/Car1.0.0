"""Build vector, metric A4 calibration targets for printing at actual size."""
import argparse
from pathlib import Path
import shutil

from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas


PAGE_W, PAGE_H = landscape(A4)
FONT = 'CalibrationCJK'


def text(c, x, y, value, size=10, align='left'):
    """Page coordinates are in millimetres, measured from the top left."""
    c.setFillColorRGB(0, 0, 0)
    c.setFont(FONT, size)
    draw = c.drawCentredString if align == 'center' else c.drawString
    draw(x*mm, PAGE_H-y*mm, value)


def line(c, x1, y1, x2, y2, width=.2):
    c.setStrokeColorRGB(0, 0, 0)
    c.setLineWidth(width*mm)
    c.line(x1*mm, PAGE_H-y1*mm, x2*mm, PAGE_H-y2*mm)


def header(c, title, subtitle, page):
    text(c, 14, 13, title, 18)
    text(c, 14, 22, subtitle, 10)
    text(c, 282, 13, f'{page}/2', 10)
    text(c, 14, 29, '打印选择“实际大小 / 100%”；关闭“适合页面”，使用 A4 横向。', 9)


def rulers(c):
    # Independent physical scale checks on both printer axes.
    line(c, 98.5, 189, 198.5, 189, .3)
    for x in (98.5, 198.5):
        line(c, x, 186.5, x, 191.5, .3)
    text(c, 148.5, 199, '横向端线中心距：100.00 mm', 9, 'center')
    line(c, 270, 55, 270, 155, .3)
    for y in (55, 155):
        line(c, 267.5, y, 272.5, y, .3)
    c.saveState()
    c.translate(279*mm, PAGE_H-105*mm)
    c.rotate(90)
    c.setFont(FONT, 9)
    c.drawCentredString(0, 0, '竖向端线中心距：100.00 mm')
    c.restoreState()


def point(c, x, y, label, dx=3, dy=-3):
    c.setFillColorRGB(0, 0, 0)
    c.setStrokeColorRGB(0, 0, 0)
    c.setLineWidth(.18*mm)
    c.circle(x*mm, PAGE_H-y*mm, 1.5*mm, stroke=1, fill=0)
    c.circle(x*mm, PAGE_H-y*mm, .45*mm, stroke=0, fill=1)
    line(c, x-2.2, y, x+2.2, y, .12)
    line(c, x, y-2.2, x, y+2.2, .12)
    text(c, x+dx, y+dy, label, 11)


def build(destination, font_path):
    pdfmetrics.registerFont(TTFont(FONT, str(font_path), subfontIndex=0))
    destination.parent.mkdir(parents=True, exist_ok=True)
    c = canvas.Canvas(str(destination), pagesize=(PAGE_W, PAGE_H), pageCompression=1)
    c.setTitle('工创视觉标定板 - A4横向 - 20mm棋盘与100x60mm平面')
    c.setAuthor('Car Vision')

    header(c, '相机内参标定板', '9列 x 6行内角点；10列 x 7行方格；每格边长 20.00 mm。', 1)
    for row in range(7):
        for col in range(10):
            if (row+col) % 2 == 0:
                c.setFillColorRGB(0, 0, 0)
                c.rect((48.5+col*20)*mm, PAGE_H-(35+(row+1)*20)*mm,
                       20*mm, 20*mm, stroke=0, fill=1)
    rulers(c)
    text(c, 14, 203, '先用尺核对两条100mm标线，再贴平整硬板。拍摄时让完整棋盘和白边入镜。', 8)
    c.showPage()

    header(c, '工作平面标定与独立验证', 'A-B-C-D 点心距构成 100.00 x 60.00 mm 矩形；本页保持平放。', 2)
    text(c, 14, 51, '点坐标 / mm', 10)
    entries = [('A', 0, 0), ('B', 100, 0), ('C', 100, 60), ('D', 0, 60),
               ('E', 25, 15), ('F', 75, 15), ('G', 50, 45)]
    for i, (label, x, y) in enumerate(entries):
        text(c, 14, 63+i*10, f'{label}    ({x}, {y})', 10)
    for x1, y1, x2, y2 in [(98.5,70,198.5,70), (198.5,70,198.5,130),
                            (198.5,130,98.5,130), (98.5,130,98.5,70)]:
        line(c, x1, y1, x2, y2)
    for label, x, y in entries:
        point(c, 98.5+x, 70+y, label,
              dx=-6 if label in {'A','D'} else 3,
              dy=6 if label in {'C','D'} else -3)
    line(c, 98.5, 145, 198.5, 145)
    line(c, 98.5, 142.5, 98.5, 147.5)
    line(c, 198.5, 142.5, 198.5, 147.5)
    text(c, 148.5, 153, '100.00 mm 点心距', 9, 'center')
    line(c, 216, 70, 216, 130)
    line(c, 213.5, 70, 218.5, 70)
    line(c, 213.5, 130, 218.5, 130)
    c.saveState()
    c.translate(225*mm, PAGE_H-100*mm)
    c.rotate(90)
    c.setFont(FONT, 9)
    c.drawCentredString(0, 0, '60.00 mm 点心距')
    c.restoreState()
    text(c, 14, 166, '先点 A、B、C、D 拟合，再点 E、F、G 作独立验证；坐标 X 向右，Y 向下。', 10)
    text(c, 14, 175, '在实际工作高度使用；取料面、桌面和码垛顶面分别处理，之后另做车体/夹爪外参。', 9)
    rulers(c)
    text(c, 14, 203, '顺序：相机内参 → 工作平面 → 独立误差验证。实际精度要用实拍与量具检查。', 8)
    c.save()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path,
        default=Path('output/pdf/工创视觉标定板_A4_横向_20mm.pdf'))
    parser.add_argument('--font', type=Path, default=Path('C:/Windows/Fonts/msyh.ttc'))
    parser.add_argument('--web-asset', type=Path,
        default=Path('源码/vision_robot/assets/calibration-target-A4.pdf'))
    args = parser.parse_args()
    build(args.output, args.font)
    args.web_asset.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(args.output, args.web_asset)
    print(args.output.resolve())
