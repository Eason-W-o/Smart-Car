from pathlib import Path
from pypdf import PdfReader
from PIL import Image, ImageOps, ImageDraw
import openpyxl
root = Path(__file__).resolve().parents[1]
out = root/'work'/'inspection'
doc = PdfReader(root/'智能车校赛规则 .pdf')
thumbs=[]
for i,p in enumerate(doc.pages):
    imgs=list(p.images)
    print('RULE PAGE', i+1, 'images', len(imgs))
    for j,img in enumerate(imgs):
        name=out/f'rules_p{i+1}_{j}.png'
        im=img.image.convert('RGB');im.save(name)
        thumb=ImageOps.contain(im,(420,600))
        tile=Image.new('RGB',(440,630),'#ddd'); tile.paste(thumb,((440-thumb.width)//2,25))
        ImageDraw.Draw(tile).text((10,5),f'Page {i+1}', fill='black')
        thumbs.append(tile)
for start in range(0,len(thumbs),9):
    canvas=Image.new('RGB',(1320,630*((min(9,len(thumbs)-start)+2)//3)),'white')
    for n,t in enumerate(thumbs[start:start+9]): canvas.paste(t,((n%3)*440,(n//3)*630))
    canvas.save(out/f'rules_contact_{start//9}.jpg')
book=openpyxl.load_workbook(root/'器件租借与购买建议清单.xlsx',data_only=True)
lines=[]
for s in book:
    lines.append('SHEET '+s.title)
    for row in s:
        vals=[f'{c.column_letter}: {c.value}' for c in row if c.value is not None]
        if vals: lines.append(' | '.join(vals))
(out/'parts.txt').write_text('\n'.join(lines),encoding='utf-8')
print('\n'.join(lines))
