# Smart Car (RT1064 · Camera Group)

基于 **逐飞 RT1064 核心板 + MT9V03X 摄像头** 的摄像头组智能车工程。

## 目录结构
| 目录 | 内容 |
|---|---|
| `camera_car/demo/user/` | 应用层代码（巡线、元素识别、电机/舵机控制、遥测） |
| `camera_car/libraries/` | 逐飞 SeekFree 库 + NXP SDK |
| `camera_car/demo/mdk/` | Keil MDK 工程（`rt1064.uvprojx`） |
| `camera_car/tools/` | 编译辅助脚本 |
| `tools/run_analyzer/` | 跑车记录（CRLG 遥测）离线分析脚本 |
| `wireless_recorder/` | 无线跑车记录器（Python 源码，UART 遥测/图像接收） |
| `work/` | 调车分析与文档 |

## 编译
用 Keil uVision 打开 `camera_car/demo/mdk/rt1064.uvprojx`，目标 `nor_sdram_zf_dtcm`，编译生成 `Objects/rt1064.hex`。

命令行：
```powershell
UV4.exe -b camera_car\demo\mdk\rt1064.uvprojx -j0 -o build.log
```

## 主要功能
- 摄像头二值化 + 逐行白段扫描，前瞻加权中线巡线
- 速度环（编码器反馈 + PWM 前馈）、弯道按误差降速
- 元素：十字（锁存直行）、斑马线、环岛（识别调试中）
- 跑车记录器：UART 无线遥测（CRLG-1 协议），记录采样/图像/实时诊断

## 调参说明
所有可调参数集中在 `camera_car/demo/user/inc/car_config.h`，关键项：
- 速度：`CAR_SPEED_DEFAULT`、`CAR_SPEED_TURN_FACTOR`、`CAR_SPEED_CROSS_FACTOR`
- 转向：`CAR_STEER_KP/KD`、`CAR_STEER_SLEW_US`
- 环岛：`CAR_RING_*`（当前 `CAR_RING_ENABLE=0`）

## 文档
- [跑车调试上下文（2026-11-30）](docs/跑车调试上下文_20261130.md)：当前固件逻辑、遥测/记录系统、已确认结论、待解决问题与优先级（接手调试先看这份）。
- [队友使用说明](camera_car/队友使用说明.md)：VSCode + Keil 编译/烧录环境说明。
- [166~169 次数据分析报告](work/data_analysis_166_169.md)：弯道/直道/十字/接收质量实测。
