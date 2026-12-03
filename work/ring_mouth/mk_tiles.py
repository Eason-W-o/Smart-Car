# -*- coding: utf-8 -*-
"""Big labelled tiles with row/col guides for close inspection."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from common import *

num = int(sys.argv[1])
mss = [int(x) for x in sys.argv[2].split(",")]
tag = sys.argv[3] if len(sys.argv) > 3 else "tiles"
S = 3
imgs = {ms: p for ms, p in load_images(num)}
tel = load_telemetry(num)
tiles = []
try:
    font = ImageFont.truetype("arial.ttf", 14)
except Exception:
    font = ImageFont.load_default()
for ms in mss:
    a = load_img(imgs[ms])
    im = Image.fromarray(a).convert("RGB").resize((188 * S, 120 * S), Image.NEAREST)
    d = ImageDraw.Draw(im)
    for y in range(0, 120, 20):
        d.line([(0, y * S), (188 * S, y * S)], fill=(0, 120, 255), width=1)
        d.text((2, y * S + 1), str(y), fill=(0, 255, 0), font=font)
    for x in range(0, 188, 40):
        d.line([(x * S, 0), (x * S, 120 * S)], fill=(0, 120, 255), width=1)
    bot = Image.new("RGB", (im.width, 20), (0, 0, 0))
    ImageDraw.Draw(bot).text((2, 2), f"ms={ms}", fill=(255, 255, 0), font=font)
    tile = Image.new("RGB", (im.width, im.height + 20), (0, 0, 0))
    tile.paste(im, (0, 0)); tile.paste(bot, (0, im.height))
    tiles.append(tile)
cols = 4
rows = (len(tiles) + cols - 1) // cols
tw, th = tiles[0].size
sheet = Image.new("RGB", (cols * tw, rows * th), (0, 0, 0))
for i, t in enumerate(tiles):
    sheet.paste(t, ((i % cols) * tw, (i // cols) * th))
outp = os.path.join(WORK, f"tiles_{num}_{tag}.png")
sheet.save(outp)
print(outp, sheet.size)
