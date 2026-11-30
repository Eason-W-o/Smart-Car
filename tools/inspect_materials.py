from pathlib import Path
import zipfile, re, xml.etree.ElementTree as ET
from pypdf import PdfReader

root = Path(__file__).resolve().parents[1]
out = root / 'work' / 'inspection'
out.mkdir(parents=True, exist_ok=True)
for path in root.iterdir():
    text = []
    if path.suffix == '.pdf':
        doc = PdfReader(path)
        for i, page in enumerate(doc.pages):
            text.append(f'--- PAGE {i+1} ---\n{page.extract_text()}')
    elif path.suffix in ('.pptx', '.docx'):
        with zipfile.ZipFile(path) as z:
            names = ([n for n in z.namelist() if re.fullmatch(r'ppt/slides/slide\d+\.xml', n)] if path.suffix == '.pptx' else ['word/document.xml'])
            names.sort(key=lambda n: int(re.search(r'(\d+)\.xml', n).group(1)) if path.suffix == '.pptx' else 0)
            for n in names:
                el = ET.fromstring(z.read(n))
                text.append(f'--- {n} ---\n' + '\n'.join(e.text for e in el.iter() if e.tag.split('}')[-1] == 't' and e.text))
            for n in z.namelist():
                if n.endswith('.rels'):
                    for e in ET.fromstring(z.read(n)):
                        if e.attrib.get('TargetMode') == 'External':
                            text.append('LINK: ' + e.attrib.get('Target', ''))
    if text:
        (out / (path.stem + '.txt')).write_text('\n'.join(text), encoding='utf-8')
        print(path.name, '->', len('\n'.join(text)), 'characters')

dest = root / 'camera_car'
dest.mkdir(exist_ok=True)
with zipfile.ZipFile(root / '镜头组例程.zip') as z:
    for entry in z.infolist():
        name = entry.filename
        if not entry.flag_bits & 0x800:
            try: name = name.encode('cp437').decode('gbk')
            except (UnicodeError, LookupError): pass
        target = (dest / name).resolve()
        if not target.is_relative_to(dest.resolve()):
            raise ValueError(name)
        if entry.is_dir(): target.mkdir(parents=True, exist_ok=True)
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            if not target.exists(): target.write_bytes(z.read(entry))
print('Camera example extracted:', dest)
