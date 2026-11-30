from pathlib import Path
import re, shutil
root=Path(__file__).resolve().parents[1]
mdk=root/'camera_car/demo/mdk'
p=mdk/'rt1064.uvprojx'
s=p.read_text(encoding='utf-8-sig')
s=s.replace('6070000::V6.7', '6210000::V6.21')
s=s.replace('NXP.MIMXRT1064_DFP.17.0.0', 'NXP.MIMXRT1064_DFP.26.09.00')
s=s.replace('<CreateHexFile>0</CreateHexFile>', '<CreateHexFile>1</CreateHexFile>')
s=s.replace('$$Device:MIMXRT1064DVL6A$fsl_device_registers.h','$$Device:MIMXRT1064DVL6A$devices\\MIMXRT1064\\fsl_device_registers.h')
s=s.replace('$$Device:MIMXRT1064DVL6A$MIMXRT1064.xml','$$Device:MIMXRT1064DVL6A$devices\\MIMXRT1064\\MIMXRT1064.xml')
p.write_text(s,encoding='utf-8')
p=mdk/'rt1064.uvoptx'
s=p.read_text(encoding='utf-8-sig')
s=s.replace('-X"SEEKFREE CMSIS-DAP V1" -USF-1411492933537 ', '')
s=s.replace('-U20780101 ', '')
p.write_text(s,encoding='utf-8')
print('Configured AC6.21, installed NXP pack 26.09.00, HEX output and generic CMSIS-DAP.')
