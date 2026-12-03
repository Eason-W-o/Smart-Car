# -*- coding: utf-8 -*-
"""Required comparison montage: 出口口 frames vs 入口口 frames (Chinese labels)."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from common import *

OUT = r"C:\Users\33728\AppData\Local\Temp\ring_mouth_compare.png"
CJK = r"C:\Windows\Fonts\msyh.ttc"
CJKB = r"C:\Windows\Fonts\msyhbd.ttc"
S = 2.0
F = ImageFont.truetype(CJK, 13)
FB = ImageFont.truetype(CJKB, 16)
FH = ImageFont.truetype(CJKB, 20)
FN = ImageFont.truetype(CJK, 14)

ROWS = [
    ("出口口 - 开阔全白型  (run187, 先经过、之后未触发)", (255, 130, 130), [
        (187, 23140), (187, 23440), (187, 23580)]),
    ("出口口 - 顶部/远段全黑型  (run177 出环后经过 15.95s, run185 10.9s)", (255, 130, 130), [
        (177, 15180), (177, 15340), (185, 10770), (185, 10930)]),
    ("入口口 A - 顶部仍有远白带 + 岛被前后两条白带夹住  (run177 11.5s, run185 5.2s, run184 21.9s)",
     (130, 255, 140), [
         (177, 11390), (177, 11550), (185, 4870), (185, 5050),
         (184, 21780), (184, 21940)]),
    ("入口口 B - 转弯进环型：正前方被岛/场外占满，顶部留白，随后 1~2 帧整幅转白并出现闭合黑岛  (run187)",
     (130, 255, 140), [
         (187, 24500), (187, 24740), (187, 25040), (187, 25200), (187, 25340)]),
]


def tile(num, ms):
    imgs = dict(load_images(num))
    a = load_img(imgs[ms])
    f = frame_features(a)
    im = Image.fromarray(a).convert("RGB").resize((int(188 * S), int(120 * S)), Image.NEAREST)
    d = ImageDraw.Draw(im)
    for y in range(0, 120, 20):
        d.line([(0, y * S), (im.width, y * S)], fill=(0, 70, 160), width=1)
    for x in range(0, 188, 47):
        d.line([(x * S, 0), (x * S, im.height)], fill=(0, 70, 160), width=1)
    d.text((3, 2), f"{num}/{ms}", fill=(255, 255, 0), font=F)
    canvas = Image.new("RGB", (im.width + 6, im.height + 34), (25, 25, 25))
    canvas.paste(im, (3, 3))
    d2 = ImageDraw.Draw(canvas)
    d2.text((4, im.height + 5),
            f"白{f['white_frac']:.2f} 中黑{f['ctr_black']:.2f} 前黑{f['front_black']:.2f} "
            f"远黑{f['far_black']:.2f} 顶白{f['topstrip_white']:.2f} 竖孔{f['vhole_cols']} 岛{int(f['isl_area'])}",
            fill=(205, 215, 255), font=F)
    return canvas


def main():
    tiles = {r[0]: [tile(n, m) for n, m in r[2]] for r in ROWS}
    tw = max(t.size[0] for r in ROWS for t in tiles[r[0]])
    th = max(t.size[1] for r in ROWS for t in tiles[r[0]])
    W = 14 + tw * 6 + 10
    H = 100 + sum(th + 52 for _ in ROWS) + 76
    sheet = Image.new("RGB", (W, H), (10, 10, 10))
    d = ImageDraw.Draw(sheet)
    d.text((14, 8), "环岛入口口 / 出口口 图像特征对比拼图   (188x120 二值图：白=赛道路面，黑=背景/环岛岛)",
           fill=(255, 255, 120), font=FH)
    d.text((14, 34), "行内蓝线=图像行号（每20行），竖线=x=47/94/141。图中数值：白=整幅白占比, 中黑=中央(x40~147,y25~104)黑占比, "
                     "前黑=正前方(x70~117,y25~69)黑占比,", fill=(185, 185, 185), font=FN)
    d.text((14, 54), "远黑=远段(y15~51)黑占比, 顶白=顶部(y0~11)白占比, 竖孔=出现『白-黑-白』竖向结构的列数（岛被两条白路夹住=向前分叉）。",
           fill=(185, 185, 185), font=FN)
    y = 84
    for title, color, frames in ROWS:
        d.text((14, y + 2), title, fill=color, font=FB)
        for i, t in enumerate(tiles[title]):
            sheet.paste(t, (14 + i * tw, y + 24))
        y += th + 52
    d.text((14, y + 6), "结论：出口口两种形态的共同点 = 顶部/远段被黑占满（到不了环岛对面的白路）或整幅开阔全白；"
                        "入口口两种形态的共同点 = 顶部有远白带（能看到环岛对面）或正前方被岛占满后在 1~2 帧内整幅转白并出现闭合黑岛。",
           fill=(255, 255, 200), font=FN)
    sheet.save(OUT)
    print(OUT, sheet.size)
    d.text((14, y + 6), "结论：出口口两种形态的共同点 = 顶部/远段被黑占满（到不了环岛对面的白路）或整幅开阔全白；"
                        "入口口两种形态的共同点 = 顶部有远白带（能看到环岛对面）或正前方被岛占满后在 1~2 帧内整幅转白并出现闭合黑岛。",
           fill=(255, 255, 200), font=FN)
    sheet.save(OUT)
    print(OUT, sheet.size)


if __name__ == "__main__":
    main()
