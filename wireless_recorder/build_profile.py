"""Run before firmware build; bind log records to immutable source snapshots."""
from pathlib import Path
import hashlib
import json
import re
import shutil

BASE=Path(__file__).resolve().parent
PROJECT=BASE.parent.parent
sources=sorted((PROJECT/'demo/user').rglob('*.c'))+sorted((PROJECT/'demo/user').rglob('*.h'))
sources=[p for p in sources if p.name!='run_log_build.h']
sources += [PROJECT/'libraries/zf_device'/f for f in ['zf_device_wireless_uart.h','zf_device_wireless_uart.c','zf_device_mt9v03x.h']]
digest=hashlib.sha256()
for p in sources:
    digest.update(str(p.relative_to(PROJECT)).replace('\\','/').encode());digest.update(p.read_bytes())
build_id=digest.hexdigest()
(PROJECT/'demo/user/inc/run_log_build.h').write_text('#ifndef RUN_LOG_BUILD_H\n#define RUN_LOG_BUILD_H\n#define RUN_LOG_BUILD_ID "'+build_id+'"\n#endif\n',encoding='ascii')
profile=BASE/'firmware_profiles'/build_id;profile.mkdir(parents=True,exist_ok=True)
params={}
for p in [PROJECT/'demo/user/inc/car_config.h',PROJECT/'libraries/zf_device/zf_device_wireless_uart.h',PROJECT/'libraries/zf_device/zf_device_mt9v03x.h']:
    text=p.read_bytes().decode('utf-8',errors='replace')
    for key,value in re.findall(r'^#define\s+((?:CAR_|MT9V03X_|WIRELESS_UART_)\w+)\s+(.+)$',text,re.M):
        params[key]=re.split(r'/\*|//',value)[0].strip()
for p in sources:
    target=profile/'source'/p.relative_to(PROJECT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
(profile/'profile.json').write_text(json.dumps(dict(build_id=build_id,parameters=params,
    note='Parameters are C macro expressions; speed units are encoder counts per 10ms.'),ensure_ascii=False,indent=2),encoding='utf-8')
print(build_id)
