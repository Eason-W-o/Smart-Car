# run_analyzer —— CRLG-1 跑车记录分析器

把「智能车跑车记录器 V3」自动归档的跑车记录（目录或 `.zip`）解析成一份 Markdown 分析报告，
并**独立重算** `summary.json` 里的关键字段做交叉核对。只用 Python 标准库，不依赖第三方包，
不占用串口，不修改归档。

## 1. 运行

```powershell
# 推荐：项目自带的 Python（3.12）
& 'D:\智能车\tools\pyocd-env\Scripts\python.exe' D:\智能车\tools\run_analyzer\analyze_run.py `
    'D:\智能车\无线串口项目\camera_car\跑车记录\第001次_20261117_212253_已完成'

# 系统 Python 3.8+ 也可以（脚本兼容 3.8，实测 3.12 / 3.14）
python D:\智能车\tools\run_analyzer\analyze_run.py 第001次_xxx_已完成.zip

# 一次分析多个归档（例如刚跑完 3 次），支持通配符展开后的多个路径
python analyze_run.py 第001次_*_已完成 第002次_*_已完成

# 指定报告输出目录（默认 <本脚本>/../../work/跑车分析）
python analyze_run.py 某个归档 --out D:\智能车\work\跑车分析
```

- 输入可以是归档目录，也可以是同名 `.zip`（zip 会解压到系统临时目录，分析完即删除）。
- 直接传「跑车记录」根目录时，如果其中只有一个归档会自动进入；多个归档请指明具体目录。
- 终端会打印摘要；Markdown 报告写到 `--out` 目录下的 `<归档名>_分析.md`。
- **不会写归档目录**：归档带 `SHA256.json`，任何写入都会破坏校验。报告固定输出到 `work/跑车分析/`。

## 2. 输入文件（按需读取，缺文件会降级而不是崩溃）

| 文件 | 是否必需 | 用途 |
|---|---|---|
| `telemetry.csv` | 必需 | 车端 20 ms 采样（主数据） |
| `summary.json` | 可选 | 记录器汇总，用于核对 |
| `run.json` / `status.json` | 可选 | 建档元信息、停车原因 |
| `events.jsonl` | 可选 | mode 切换/归档事件，用于时间线交叉核对 |
| `raw_protocol.bin` | 可选 | 原始 CRLG 流：独立解包、CRC/包序统计、图像分片重组 |
| `images/index.json` + `images/` | 可选 | 完整图像清单与时间戳 |
| `ring_diag.csv` | 可选 | type=4 环岛诊断（本固件没有） |
| `firmware_profile/` | 可选 | 固件 build_id + car_config 参数快照 |

## 3. 报告结构（`<归档名>_分析.md`）

| 节 | 内容 |
|---|---|
| 0 摘要 | 覆盖时长、RUN 时长、error/丢线/舵机饱和/采样缺口/固定 PWM/停车原因 |
| 1 自动提示 | 本次最值得先看的异常（固定 PWM、大缺口、饱和、故障码、图像间隔等） |
| 2 时间线 | 各 mode 段（WAIT/COUNTDOWN/RUN/FINISH/FAULT）起止 ms、帧数；events.jsonl 对照 |
| 3 识别元素 | element 分段统计（帧数/占比/累计时长/ms 区间）+ 最长的连续段 |
| 4 丢线 | `valid=0` 帧数与分段、confidence/threshold 统计 |
| 5 循迹偏差 | error 的 max/min/mean/std、`|error|>20/40/60` 帧数与分段、**未限幅的舵机需求** |
| 6 执行机构 | 舵机限幅统计与饱和段、斜率限幅次数、PWM（固定 PWM 判定）、编码器速度与 distance |
| 7 采样与传输完整性 | sample_seq 跳号表、>100 ms 时间间隙、`dropped` 计数、缺口成因、raw 独立解析、流量估算 |
| 8 固件与参数快照 | build_id 重算校验、car_config 关键参数表 |
| 9 summary.json 核对 | 逐字段比对表（✓/✗）与汇总；warnings 集合比较 |
| 10 已知限制 | 判读注意事项 |

## 4. telemetry.csv 字段

| 列 | 含义 |
|---|---|
| `ms` | 车端 `car_ms`（10 ms 控制中断累加），时间轴以它为准 |
| `run_id` | 每次按 C15 发车 +1；WAIT 阶段沿用上一次值 |
| `sample_seq` | 车端采样序号，**先自增再判队列满**（见下） |
| `frame_at` | 最近一帧摄像头出图时的 `car_ms`；`ms-frame_at` 即相机数据年龄 |
| `distance` | `car_distance`，左右轮计数绝对值均值的累加（未标定） |
| `dropped` | 车端累计丢样计数（发送队列溢出次数） |
| `mode` | 0 WAIT / 1 COUNTDOWN / 2 RUN / 3 FINISH / 4 FAULT |
| `fault` | 0 NONE / 1 CAMERA / 2 LINE / 3 ENCODER / 4 STALL / 5 DIRECTION / 6 FINISH_TIMEOUT |
| `element` | 0 普通道路 / 1 十字 / 2 左环岛内 / 3 右环岛内 / 4 左侧障碍 / 5 右侧障碍 / 6 斑马线 / 7 丢线（8–11 为带 type=4 固件预留，本固件不出现） |
| `valid` | 本帧视觉是否有效（0 = 丢线/图像不可靠） |
| `threshold` / `confidence` / `zebra` | 自动阈值、前瞻行有效行占比（0–100）、斑马线标志 |
| `fixed_pwm` | `CAR_FIXED_PWM_TEST`；=1 时 PWM 固定，速度闭环不控制实际油门 |
| `error` | 前瞻行中心偏差（像素，**已按 `CAR_CENTER_FILTER` 低通平滑**） |
| `speed_factor` / `speed_setting` / `target` / `target_l` / `target_r` | 弯道降速系数、目标速度设置、速度 PID 目标（固定 PWM 时 target 为 0） |
| `speed_l` / `speed_r` | 左右编码器计数 / 10 ms |
| `pwm_l` / `pwm_r` | 电机 PWM（0..10000） |
| `servo_us` | 舵机脉宽（us），已按 `CAR_SERVO_MIN_US/MAX_US` 限幅并受 `CAR_STEER_SLEW_US` 斜率限制 |
| `derivative` | 误差变化率（带 `CAR_STEER_D_FILTER` 滤波） |
| `host_time` / `phase` | PC 写入 CSV 的时间；`pre`/`run`/`post`（run = mode 1/2） |

单位以 `run.json/summary.json` 的 `units` 为准：speed = counts/10ms，pwm = 0..10000，
servo = us，error = 像素，time = ms。

## 5. CRLG-1 协议要点（分析时依赖的事实）

包格式：`b'CRLG'` + `ver(1)|kind(1)|seq(4)|len(2)` + payload + `crc32(body)`（小端）。

| type | payload | 说明 |
|---|---|---|
| 1 | 80 B `run_log_sample_t` | `<6I8B12f`，即上表前 26 列 |
| 2 | 20 B 头 + ≤192 B 分片 | `<5I`：run_id, image_id, ms, total(8880), offset |
| 3 | 64 B ASCII | 固件 build_id，约 1 包/秒 |
| 4 | 26 B `<II10BII` | 环岛诊断（本精简固件没有） |

关键语义（都已在 `camera_car/demo/user/src/run_log.c` 与 `recorder_core.py` 中确认）：

- 采样周期 20 ms：控制中断里 `!transition && ms%20` 直接 return，所以每个 20 ms 边界入队一条；
  mode 切换时额外补一条。
- 发送队列 `QUEUE_SIZE=64`，满则 `dropped++` 并丢样；`sample_seq` 已先自增。
  **所以 `sample_seq` 跳号条数 == `dropped` 增量 == 设备端主动丢弃数**，与无线误码无关。
- 发送优先级：固件标识（1 包/秒）> 样本 > 图像分片；图像每片最多 192 B，
  受无线模块 RTS 反压时整条链路会停住，队列先满、样本先丢。
- `raw_protocol.bin` = 建档瞬间回填最近 2 秒（最多 1000 个包）的原始包 + 之后的全部原始包。
  因此 raw 比 CSV 可能多出 1–2 条更早的 pre 样本，也可能少若干条 pre 样本
  （1000 包上限被图像包挤占），但**行驶段（run）raw 与 CSV 必须逐条一致**。
- 图像 8880 B/张，配置 `CAR_RUN_LOG_IMAGE_MS=350` 只是“最快间隔”；
  实际一张图传输就要上百 ms，实测完整图像间隔常为 0.5–3.5 s，图像时间分辨率远低于遥测。
- 记录器口径：`samples` = CSV 全部行；`run_samples` = `phase=='run'`（mode 1+2，含 1.5 s 倒计时）；
  `missing_samples` = 全表 sample_seq 跳号之和；`max_abs_error`/`max_camera_age_ms` 只统计 run 段。

## 6. summary.json 核对项

脚本会用 CSV/raw 独立重算并与 `summary.json` 比对，报告第 9 节逐项列出 ✓/✗：

`samples`、`run_samples`、`complete_images`、`missing_samples`、`max_image_gap_ms`、
`max_sample_gap_ms`、`max_abs_error`、`max_camera_age_ms`、`basic_analysis_ready`；
`receiver_stats.crc_errors/discarded_bytes/packet_gaps/packets`（从触发样本处切窗重算）；
`schema/run_id/profile_id/started_ms/started_host/connected_mid_run`（与 run.json 比）；
`stop_reason`（与 status.json 比）；`warnings`（按 recorder_core.finish 的规则重算集合）；
以及 `firmware_profile` 快照重算 build_id、raw 重组图像与 `images/index.json` 一致等。

其中 `receiver_stats.incomplete_images` 依赖记录器内部重组状态（含建档前的在途图像），
无法仅从 raw 精确重算，报告只作参考。

另外脚本会自动用归档自带的 `SHA256.json` 校验全部归档文件（第 001 次为 91 个文件），
报告头会写“全部一致”，用来证明分析过程没有改动归档；终端也会打印一行校验结论。

## 7. 已知限制

- **编码器单位未标定**：speed 是“计数/10 ms”，distance 是计数累加，都不能当 m/s / cm；
  需要轮径和减速比标定后才能换算。
- `error` 是低通后的值，单帧突变会被平滑；需要看原始偏差时要改固件或调小 `CAR_CENTER_FILTER`。
- `host_time` 是 PC 写入时间，受接收线程/反压影响可抖动到秒级，不要用它算车速或时序。
- 采样缺失段不能当“车没动”，也不能线性插值；报告会把缺口位置和成因列出来。
- 本固件没有 type=4 环岛诊断包：环岛只能看到 `element` 是否处于环岛状态，看不到 P1 votes 等证据。
- `CAR_FIXED_PWM_TEST=1` 时速度闭环/PID/目标速度都不影响油门，所有“调速度”的结论无效。
- 报告里的“时长”是采样跨度，缺口处为下限；停车动作可能落在缺口内。
- 归档目录只读；如果归档仍在写入（`_进行中`），请等记录器完成归档后再分析。

## 8. 第 001 次样例（2026-11-17 21:22:53）

- 归档：`第001次_20261117_212253_已完成`（`telemetry.csv` 939 条数据 + 表头 1 行）。
- mode 段：WAIT 8220–10200 ms → COUNTDOWN 10220–11700 → RUN 11720–24720（13.000 s）→ WAIT 25880–28340；
  `stop_reason=stop_button`，1.160 s 缺口内停车。
- RUN：647 帧；`|error|` 最大 91.67 px，mean +6.43；`|error|>20` 71.7%、`>40` 48.4%。
- 丢线 87 帧（13.4%，5 段，最长 0.58 s）。
- 舵机：1344 us 下限 205 帧、1711 us 上限 165 帧，合计 370/647（57.2%）；未限幅需求越界 60.9%。
- PWM 恒为 2500（`CAR_FIXED_PWM_TEST=1`）；distance 累计 157586 counts。
- 采样缺口 69 条（3 处：7 / 4 / 58），与 `dropped` 计数 0→69 完全一致；CRC 错误 0、包序缺口 0。
- 图像 15 张，最大间隔 3560 ms（配置 350 ms）；raw 重组图像 ms 集合与 `images/index.json` 完全一致。
- `summary.json` 31 项核对全部一致。

这些数字可以作为脚本回归测试的基准（换分析逻辑后先跑第 001 次看是否仍一致）。

## 9. 维护

- 协议常量集中在脚本顶部（`SAMPLE`/`FIELDS`/`IMAGE_SIZE`/`RING` 等）。若记录器或固件升级
  `run_log_sample_t` 或包格式，需同步修改这里；`recorder_core.py` 仍是权威实现。
- 新增分析项时，保持“归档只读”“独立重算”“缺文件降级”三条原则。
- 若归档结构全新（例如新 schema），脚本会用默认值降级，并在报告里提示缺失文件。
