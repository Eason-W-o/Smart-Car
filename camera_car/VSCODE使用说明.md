# 用 VS Code 写 / 编译 / 烧录 RT1064 摄像头组工程

这份说明对应 `camera_car` 这个工程目录，配置在 `.vscode/` 里，2026-11-30 生成。

## 0. 怎么打开

VS Code → **文件 → 打开文件夹** → 选到这一层：

```
...\智能车 (2)\智能车\camera_car     ← 选这个（里面有 demo、libraries、.vscode）
```

不要打开上层的 `智能车` 或 `智能车 (2)`，否则 IntelliSense 的 include 路径和任务里的 `${workspaceFolder}` 都会指错。
也可以直接双击打开 `demo/mdk/camera_car.code-workspace`（它指向同一层目录）。

> 注意：`demo/mdk/.vscode/` 里还留着一份 2026-11-25 由 Keil Assistant 自动生成的 `c_cpp_properties.json`，里面是旧电脑的 `d:\智能车\...` 路径。只要按上面方式打开 `camera_car`，生效的是 `camera_car/.vscode` 这份新配置，旧的不会影响你。

## 1. 本次配置了什么

| 文件 | 作用 |
|---|---|
| `.vscode/tasks.json` | VS Code 任务：编译 / 重新编译 / 烧录 / 编译并烧录 / 清理 / 归档 HEX / 环境自检 / 打开 Keil |
| `.vscode/build-keil.ps1` | 实际调用 `UV4.exe`，把编译日志整理成「绝对路径(行号): error: 信息」，错误可在「问题」面板点击跳转 |
| `.vscode/c_cpp_properties.json` | C/C++ IntelliSense：头文件路径、宏定义、`armclang` 编译器路径 |
| `.vscode/settings.json` | 编码 UTF-8、Keil Assistant 的 UV4 路径、排除 Listings 等噪音目录 |
| `.vscode/extensions.json` | 推荐安装 `ms-vscode.cpptools`（已有）、`cl.keil-assistant`（已有） |

## 2. 日常操作

| 想做的事 | 怎么做 |
|---|---|
| 编译 | `Ctrl+Shift+B`（默认任务就是「Keil: 编译 RT1064」） |
| 全量重新编译 | `Ctrl+Shift+P` → `Tasks: Run Task` → `RT1064: 重新编译` |
| 烧录到小车 | `Ctrl+Shift+P` → `Tasks: Run Task` → `RT1064: 烧录` |
| 编译 + 烧录一起 | `Tasks: Run Task` → `RT1064: 编译并烧录` |
| 留一份 hex 存档 | `Tasks: Run Task` → `RT1064: 归档当前 HEX`（生成 `demo/mdk/rt1064_年月日_时分秒.hex`） |
| 改芯片/编译器/调试器选项 | `Tasks: Run Task` → `RT1064: 打开 Keil 工程` |
| 编译前排查环境 | `Tasks: Run Task` → `RT1064: 环境自检` |

装了 **Keil Assistant** 插件的话，左侧活动栏会出现 Keil 图标，里面也有 Build / Rebuild / Download 按钮（`C:\Keil_v5\UV4` 路径已写好）。
两条路走的是同一个 `UV4.exe`，选一个用就行。

编译日志在 `.vscode/logs/keil_<动作>_<时间>.log`；编译出错时不用切回 Keil，直接在 VS Code 里点错误跳转。

## 3. 前提条件与本机现状

2026-11-30 在实际机器上自检的结果：

| 项目 | 状态 |
|---|---|
| Keil MDK 5.39（`C:\Keil_v5\UV4\UV4.exe`） | ✔ 已装 |
| Arm Compiler | ✔ AC6 **6.21**（工程文件里记录的是 **6.24**，那是另一台机器上的版本） |
| 器件包 `NXP.MIMXRT1064_DFP` | ✔ **19.0.0**，包根目录 `D:\car\keil`（工程文件里记录的是 17.0.0） |
| **Arm 许可证** | ✘ **失效**：`armclang` 报 "cached license information has expired"，μVision 因此报 "Device ... is not supported by Toolchain"，编译被拒绝 |
| 当前固件 | `demo/mdk/Objects/rt1064.hex`，186,368 字节，2026-11-25 构建 |

补充：`demo/mdk/.vscode/uv4.log` 里留着 2026-11-25 22:27 的一次成功下载记录（当时在旧电脑 `D:\智能车` 上）：`Load rt1064.axf → Erase Done → Programming Done → Verify OK → Application running`。说明下载器接线和这套"编译→下载"流程本身是通的，换到本机只差许可证。

**结论：在许可证修好之前，Keil 图形界面和 VS Code 都没法编译/烧录**——它们调的是同一个 `UV4.exe`，报错会一模一样。这不是 VS Code 配置的问题。

### 修许可证（需要你本人操作，大约 2 分钟）

1. 在 VS Code 里跑任务 `RT1064: 打开 Keil 工程`（或直接开 Keil 打开 `demo/mdk/rt1064.uvprojx`）。
2. Keil 菜单 **File → License Management**。
3. 联网用 Arm 账号登录 / 激活（本机 `TOOLS.INI` 里登记的是 `lvmengxuan@126.com`；非商业用途可以申请 MDK Community Edition，它没有 32 KB 代码限制，本项目 Code≈50 KB）。
4. 激活成功后关掉 Keil，回 VS Code 按 `Ctrl+Shift+B` 重试。首次激活后许可证需要定期联网续期。

### 如果编译时提示编译器版本不对

工程里记的是 AC6 **6.24**，本机只有 **6.21**。许可证修好后如果 Keil 提示找不到 6.24：

- 任务 `RT1064: 打开 Keil 工程` → **Options for Target → Target → ARM Compiler** 选本机已装的 6.21 并保存；或
- 在 Keil 里安装 AC6 6.24（Arm 官网的 Arm Compiler 包）后再选。

（6.21 编译这份代码通常没问题，只是版本不同。）

### 如果烧录提示找不到器件/Flash 算法

工程里器件的 PackID 是 17.0.0，本机装的是 19.0.0。任务 `RT1064: 打开 Keil 工程` → **Project → Manage → Pack Installer** 确认 `NXP::MIMXRT1064_DFP` 已安装并"Resolve"，或者在 **Options for Target → Device** 里重新点一次设备再确定。

## 4. 烧录前要确认的硬件

- 工程 `.uvoptx` 里选的是 **CMSIS-DAP** 调试器（`nTsel=3`），Flash 算法是 `MIMXRT1064_QSPI_4KB_SEC.FLM`（QSPI 0x70000000）。
- 2026-11-30 检测时**没有插着小车**（系统里只有 6 个蓝牙虚拟串口 COM3–COM8，没有 DAP 设备/盘符），所以「烧录」任务这次没法实测。
- 把小车的下载器插上后，建议先在 Keil 里点一次 Download 确认能连上，之后 VS Code 的「烧录」任务就是同样的操作。

## 5. IntelliSense 说明

- 头文件路径、宏（`CPU_MIMXRT1064DVL6A`、`XIP_*`、`SD_ENABLED` 等）已经按 Keil 工程配好，`demo/user/inc/car_config.h` 里改参数、`demo/user/src/*.c` 里写逻辑都能正常补全。
- 如果某些宏或 `#include` 被标红但 `Ctrl+Shift+B` 能编过，说明是 IntelliSense 与 Keil 的差异，可以忽略（或在 `c_cpp_properties.json` 的 `defines` 里补）。
- 如果 C/C++ 插件提示 `armclang` 不可用，把 `c_cpp_properties.json` 里的 `compilerPath` 改成 `""`（改用内置解析器），includePath 和 defines 仍然有效。

## 6. 常见问题

| 现象 | 处理 |
|---|---|
| `Device 'NXP::MIMXRT1064DVL6A' is not supported by Toolchain` | 先按 §3 修 Arm 许可证；再看 Options → Target 里编译器版本 |
| `Cannot open project file` / 编译卡住 | 可能另一个 Keil 窗口开着同一工程，关掉它再编译 |
| 烧录失败 / 连不上 | 查 DAP 线、Keil 的 Options → Debug/Utilities 里的 CMSIS-DAP 是否选中 |
| 任务面板没有这些任务 | 确认打开的是 `camera_car` 目录（能看到 `.vscode/tasks.json`） |
| 中文输出乱码 | 本工程统一 UTF-8；`.ps1` 带 BOM，别去掉 BOM |
| 想直接命令行跑 | `powershell -NoProfile -ExecutionPolicy Bypass -File .vscode\build-keil.ps1 -Action build` |

## 7. 团队仓库与交接文档

- 仓库：<https://github.com/Eason-W-o/Smart-Car>（main，最新提交 `dc2219d`，2026-11-30 21:29）
- **接手前先读**仓库里的 `docs/跑车调试上下文_20261130.md`（当前固件逻辑、遥测/记录系统、已确认结论、P0/P1/P2 待办）。`README.md` 和 `camera_car/队友使用说明.md` 也要看。
- 本目录的固件源码与仓库 `camera_car/demo/user/**` **逐字节一致**（2026-11-30 用 git blob SHA 校验 16 个文件全部通过）。差异只有：本机 `.vscode/`（比仓库版多了烧录/自检任务）、`.gitignore` 多一行 `/.vscode/logs/`。
- 文档里写的编译任务名是 **`Keil: 编译 RT1064`**，本机已按这个标签对齐（默认 `Ctrl+Shift+B`）。
- 日志目录：本机脚本写 `.vscode/logs/`；仓库自带脚本写 `build_logs/`，两者不冲突。

## 8. 注意

- 不要一边在 Keil 图形界面里开着这个工程、一边跑 VS Code 的编译任务，`UV4` 可能互相占用工程文件。
- 这些任务只调用 `UV4.exe` 的 `-b / -r / -c / -f`，不会改动源码；`清理` 会删 `Objects/`、`Listings/` 里的中间文件（包括当前 hex，清理前想留就用「归档当前 HEX」）。
