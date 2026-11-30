"""Generate the recorder's firmware ID and save its source snapshot before a build."""
from pathlib import Path
import hashlib
import json
import re
import shutil

PROJECT = Path(__file__).resolve().parent.parent
RECORDER = PROJECT.parent / '无线串口项目' / 'camera_car' / 'tools' / 'run_recorder'
PROFILE_ROOT = RECORDER / 'firmware_profiles'
if not RECORDER.is_dir():
    raise SystemExit('Run recorder directory not found: ' + str(RECORDER))

sources = sorted((PROJECT / 'demo/user').rglob('*.c')) + sorted((PROJECT / 'demo/user').rglob('*.h'))
sources = [p for p in sources if p.name != 'run_log_build.h']
sources += [PROJECT / 'libraries/zf_device' / n for n in (
    'zf_device_wireless_uart.h', 'zf_device_wireless_uart.c', 'zf_device_mt9v03x.h')]
sources += [PROJECT / 'demo/mdk/rt1064.uvprojx', Path(__file__).resolve()]
digest = hashlib.sha256()
for source in sources:
    digest.update(source.relative_to(PROJECT).as_posix().encode('utf-8'))
    digest.update(source.read_bytes())
build_id = digest.hexdigest()
header = PROJECT / 'demo/user/inc/run_log_build.h'
header_data = '#ifndef RUN_LOG_BUILD_H\n#define RUN_LOG_BUILD_H\n#define RUN_LOG_BUILD_ID "' + build_id + '"\n#endif\n'
if not header.exists() or header.read_text(encoding='ascii') != header_data:
    header.write_text(header_data, encoding='ascii', newline='\n')
profile = PROFILE_ROOT / build_id
profile.mkdir(parents=True, exist_ok=True)
parameters = {}
for path in [PROJECT/'demo/user/inc/car_config.h', PROJECT/'libraries/zf_device/zf_device_wireless_uart.h', PROJECT/'libraries/zf_device/zf_device_mt9v03x.h']:
    text = path.read_bytes().decode('utf-8', errors='replace')
    for key,value in re.findall(r'^#define\s+((?:CAR_|MT9V03X_|WIRELESS_UART_)\w+)\s+(.+)$', text, re.M):
        parameters[key] = re.split(r'/\*|//', value)[0].strip()
for source in sources:
    target = profile / 'source' / source.relative_to(PROJECT)
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)
(profile / 'profile.json').write_text(json.dumps({'build_id': build_id, 'parameters': parameters,
    'note': 'Speed units are encoder counts per 10 ms; ring diagnostics are not available in this firmware.'},
    ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('Recorder firmware profile:', build_id)
