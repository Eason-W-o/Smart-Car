#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H /* 防止配置头文件被重复包含 */

/* RT1064 V3.0.1.2 + official camera-group package.
 * 可调参数集中在本文件。改完后需在 Keil 重新编译并烧录。
 * 当前 CAR_FIXED_PWM_TEST=1：电机实际输出由 CAR_FIXED_MOTOR_PWM 固定，
 * C12/C13、速度目标、速度 PID 和弯道降速参数不会改变当前电机 PWM。
 * 引脚和图像尺寸与板卡/官方摄像头驱动绑定，除非硬件或驱动变化不要改。
 */

/* 一、底盘、电机和编码器。拓扑/极性只在硬件接法不匹配时调整。 */
#define CAR_DIFFERENTIAL_ONLY       0       /* 底盘类型：0=双电机+舵机；1=差速转向 */
#define CAR_SINGLE_MOTOR            0       /* 电机数：0=左右双电机；1=仅左电机（旧B车） */
#define CAR_ENCODER_DIRECTION_MODE  0       /* 编码器接法：0=A/B正交；1=脉冲+方向 */
#define CAR_ENCODER_LEFT_SIGN       (-1)    /* 左编码器计数方向：前进应为正；反了改为 +1 */
#define CAR_ENCODER_RIGHT_SIGN      (+1)    /* 右编码器计数方向：前进应为正；反了改为 -1 */
#define CAR_LEFT_FORWARD_LEVEL      0       /* 左电机前进时方向脚电平：0=低，1=高；当前按反接修正 */
#define CAR_RIGHT_FORWARD_LEVEL     0       /* 右电机前进时方向脚电平：0=低，1=高；当前按反接修正 */
#define CAR_MOTOR_PWM_HZ            17000   /* 电机 PWM 频率，Hz；一般保持驱动器要求的频率 */
#define CAR_PWM_MAX                 3400.0f /* 闭环 PWM 上限；目标 150 时前馈≈2940，留 8% 余量给弱电池 */
#define CAR_FIXED_PWM_TEST          0       /* 速度模式：0=编码器闭环（当前）；1=固定PWM开环 */
#define CAR_FIXED_MOTOR_PWM         3000.0f /* 固定测试 PWM（0..10000）；2750 实测平均速度 135→158，脱线率明显上升，先退回 2500 */

/* 二、速度目标与电机速度闭环。固定 PWM 测试模式开启时不控制实际电机输出。 */
#define CAR_SPEED_DEFAULT           142.0f  /* 直道目标速度；140 时误差摆动 ±30px、S 弯频繁丢线，降到 132 */
#define CAR_SPEED_MIN               100.0f   /* 丢线/下限速度：80→90，丢线瞬间掉速幅度更小 */
#define CAR_SPEED_MAX               190.0f  /* 速度目标上限，计数/10 ms（实测 p90≈180） */
#define CAR_SPEED_STEP              5.0f    /* 每次按 C13/C12 改变的目标速度，计数/10 ms */
#define CAR_SPEED_RAMP              3.0f    /* 目标速度每 10ms 最大上升量；降目标时限幅是它的2倍=600计数/s，减速指令更早到位 */
#define CAR_SPEED_TURN_FACTOR       0.70f   /* 弯道最低速度比例：140×0.68≈95，S 弯少丢线 */
#define CAR_SPEED_SPECIAL_FACTOR    0.70f   /* 环岛/其它元素速度比例（暂不用环岛） */
#define CAR_SPEED_TURN_RANGE_PX     75.0f   /* 误差到 70px 就降到最低比例；比 110 更早开始减速（识别晚 + 惯性大的补偿） */
#define CAR_SPEED_FACTOR_FILTER     0.40f   /* 速度比例低通（0..1）：避免误差抖动导致油门目标忽高忽低（顿挫感） */
#define CAR_SPEED_CROSS_FACTOR      0.90f   /* 十字直行段速度比例：140×0.86≈120 */
#define CAR_SPEED_ZEBRA_FACTOR      0.65f   /* 起终点斑马线速度比例 */
#define CAR_SPEED_KP_LEFT           12.0f   /* 左轮速度环 P：每 1 计数/10ms 误差对应 PWM（整车增益≈14 PWM/计数，取近似倒数避免振荡） */
#define CAR_SPEED_KI_LEFT           40.0f   /* 左轮速度环 I：给电池电压差异留出补偿能力（14 路 PWM/计数） */
#define CAR_SPEED_KD_LEFT           0.0f    /* 左轮速度 PID 微分增益；通常先保持 0 */
#define CAR_SPEED_KP_RIGHT          12.0f   /* 右轮速度环 P（与左轮一致） */
#define CAR_SPEED_KI_RIGHT          40.0f   /* 右轮速度环 I（与左轮一致） */
#define CAR_SPEED_KD_RIGHT          0.0f    /* 右轮速度 PID 微分增益 */
#define CAR_SPEED_IMAX              80.0f   /* 积分项 clamp（Σe·s）；KI·IMAX≈3200 PWM，给弱电池留足补偿 */
#define CAR_SPEED_FF                14.6f   /* PWM 前馈：略高于标称（14.2），让目标 150 时前馈≈2940，弱电池也不容易顶到 PWM_MAX */
#define CAR_SPEED_FF_OFFSET         750.0f  /* 前馈死区补偿：拟合零速截距对应 PWM≈748，用来抵消电机静摩擦 */
#define CAR_SPEED_PID_FILTER        0.5f    /* 测速一阶低通系数（0..1）：编码器噪声 10ms 相邻帧差 p90≈15，滤波后再进 PID */
#define CAR_DIFFERENTIAL_GAIN       0.00f   /* 舵机车不做差速转向，置 0（如需要可 0.02~0.05 微调） */
#define CAR_F_STEERING_GAIN         0.45f   /* F型差速转向增益；仅差速模式使用 */

/* 三、舵机转向。转向不足可增加 KP；抖动/过敏可减小 KP 或增加滤波。 */
#define CAR_SERVO_HZ                50      /* 舵机 PWM 频率，Hz */
#define CAR_SERVO_CENTER_US         1528.0f /* 直行舵机脉宽，微秒；车轮直行时校准 */
#define CAR_SERVO_MIN_US            1354.0f /* 舵机脉宽下限，微秒；需避免机械顶死 */
#define CAR_SERVO_MAX_US            1702.0f /* 舵机脉宽上限，微秒；需避免机械顶死 */
#define CAR_SERVO_SIGN              (-1.0f) /* 转向方向：若画面偏右却向左修正，改符号 */
#define CAR_STEER_KP                2.95f    /* 转向 P：3.2 在 132 速度下仍来回摆（误差 ±30），降到 2.6 */
#define CAR_STEER_KD                0.14f   /* 转向 D：保留中等阻尼，D 太大在 50Hz 噪声下会抖 */
#define CAR_STEER_D_FILTER          0.16f   /* 微分低通滤波系数，0..1；越小越平滑但响应慢 */
#define CAR_STEER_SLEW_US           46.0f   /* 舵机每 10 ms 最大脉宽变化，微秒；太小连续弯来不及换向 */
#define CAR_STEER_ERR_LIMIT_PX      75.0f   /* 转向误差限幅，像素；75×KP 覆盖满行程，脱线时能满舵救回 */
#define CAR_STEER_BOOST_ERR_PX      30.0f   /* 非线性增益拐点：20→30px，小弯不再放大增益（摆动的主因） */
#define CAR_STEER_BOOST_GAIN        0.6f    /* 大误差额外增益：1.0→0.6，保留救弯能力但不过激 */
#define CAR_STEER_CURV_FF           0.0f    /* 弯道前馈已取消（转弯过早）：0=不用远端-近端差值前馈 */
#define CAR_STEER_CURV_LIMIT_PX     40.0f   /* 弯道前馈限幅，像素，防止直道噪声放大 */
#define CAR_CURV_FAR_TOP            46      /* 远端中线统计带（远） */
#define CAR_CURV_FAR_BOTTOM         58
#define CAR_CURV_NEAR_TOP           80      /* 近端中线统计带（近） */
#define CAR_CURV_NEAR_BOTTOM        95
#define CAR_CROSS_LATCH_MAX_PX      6.0f    /* 进十字前锁存的最大偏差，像素；十字里按锁存值直行 */
#define CAR_CROSS_SLEW_PX           3.0f    /* 十字里锁存偏差每帧向 0 收敛的步长，像素 */
#define CAR_STEER_DEADBAND_PX       1.5f    /* 转向死区，像素；小偏差不动作，减少直道神经质修正 */

/* 四、摄像头和赛道识别。图像尺寸必须与 MT9V03X 驱动保持 188x120。 */
#define CAR_IMAGE_W                 188     /* 图像宽度，像素；需与摄像头驱动一致 */
#define CAR_IMAGE_H                 120     /* 图像高度，像素；需与摄像头驱动一致 */
#define CAR_IMAGE_MIRROR_X          0       /* 左右镜像：0=关闭，1=开启；画面左右反时调整 */
#define CAR_IMAGE_FLIP_Y            0       /* 上下翻转：0=关闭，1=开启；画面上下反时调整 */
#define CAR_CAMERA_EXPOSURE         300     /* 摄像头曝光参数（越大越亮）；512 时 30~60% 像素饱和、蓝底灰度 150+，降到 300 提对比度 */
#define CAR_THRESHOLD_MIN           35      /* 自动阈值下限，灰度 0..255 */
#define CAR_THRESHOLD_MAX           220     /* 自动阈值上限，灰度 0..255 */
#define CAR_THRESHOLD_OFFSET        0       /* 自动阈值偏移；白路被漏检时可小幅负调，噪点多则正调 */
#define CAR_MIN_CONTRAST            35      /* 最低灰度对比度，低于此值认为图像不可靠 */
#define CAR_SCAN_TOP                32      /* 图像扫描上边界行，像素；行号从图像顶部 0 开始 */
#define CAR_SCAN_BOTTOM             114     /* 图像扫描下边界行，像素；需小于图像高度 */
#define CAR_LOOKAHEAD_ROW           64      /* 前瞻行：58→64（看近一点），减少长弯里的过度提前打角引起的摆动 */
#define CAR_LOOKAHEAD_HALF_WINDOW   10      /* 前瞻行上下参与平均的半窗口，像素行数 */
#define CAR_WIDTH_NEAR              176.0f  /* 近处道路白色区域初始宽度，像素；按 006 次归档图像实测行宽标定 */
#define CAR_WIDTH_FAR               88.0f   /* 远处道路白色区域初始宽度，像素；按 006 次归档图像实测行宽标定 */
#define CAR_MIN_WHITE_RUN           6       /* 单行最短白色连续段，像素；增大可滤掉小噪声 */
#define CAR_MIN_VALID_ROWS          12      /* 前瞻窗口中至少有效的行数，否则认为丢线 */
#define CAR_CENTER_FILTER           0.38f   /* 路中心误差平滑系数，0..1；小=平滑慢，大=跟随快 */
#define CAR_LOST_HOLD_FRAMES        4u      /* 丢线后保持原打角帧数：10→4（200ms→80ms），避免满舵被"锁死"半秒 */
#define CAR_LOST_ERROR_DECAY        0.80f   /* 丢线后误差衰减：0.94→0.80，回正更快，避免长时间满舵拖行 */

/* 五、环岛、十字、障碍和斑马线识别/状态保持。 */
/* 环岛改为左右对称的新检测：连续直道时记录左右边线基准，进环口时一侧
 * 边线相对基准明显外扩（开口）+ 另一侧仍可见 + 开口上下夹着一段内缩的
 * “岛”边线（缺口），确认后向环岛侧开环打角固定时长，之后交回普通循迹。 */
#define CAR_ELEMENT_CONFIRM_FRAMES  3       /* 元素连续确认帧数；增大更抗误检但识别更迟 */
#define CAR_CROSS_WIDE_ROWS         18      /* 十字判据：白路横贯整幅的行数下限（12 太松，一直误判十字） */
#define CAR_CROSS_MIN_ROWS          6       /* 十字退出阈值：横贯行数低于此值且能正常巡线就退出 */
#define CAR_CROSS_ENABLE            1       /* 十字识别：1=启用（用户反馈十字已能正常通过） */
#define CAR_CROSS_MAX_MS            550     /* 十字状态最长保持时间，毫秒；太长会卡直、错过十字后的弯 */
#define CAR_RING_REPAIR_ALGO        0     /* 补线算法选择：0=现有ring_guide（默认） 1=新算法 */
#define CAR_RING_ENABLE             1       /* 环岛识别：1=启用（黑岛+单侧丢线组合触发，见 track.c ring_update）；0=只显示/记录不控制 */
#define CAR_RING_CONFIRM_FRAMES     3       /* 强判据（开口≥STRONG_OPEN 且 对侧贴合≥STRONG_MATCH）连续帧数 */
#define CAR_RING_MEDIUM_CONFIRM_FRAMES 2    /* 触发确认帧数：黑岛+单侧丢线同时成立连续 2 帧即触发（约 40ms）；误触发就改回 4 */
#define CAR_RING_STRONG_OPEN        45      /* 强判据：开口行数（实测真环岛口 47~61 行） */
#define CAR_RING_STRONG_MATCH       55      /* 强判据：对侧贴合直道基准行数（实测真口 66~79 行） */
#define CAR_RING_COOLDOWN_MS        3000u   /* 一次环岛状态结束后冷却，防止原地重复触发 */
#define CAR_RING_REF_MAX_MS         2000u   /* 直道边线基准的有效时间，超过就作废 */
#define CAR_RING_REF_MIN_ROWS       12      /* 记录直道基准至少需要的完整行数 */
/* 逐飞官方思路的环岛检测参数：中段扫描带内统计左右边线 */
#define CAR_RING_SCAN_TOP           44      /* 边线统计带上界（远） */
#define CAR_RING_SCAN_BOTTOM        88      /* 下界（近），避开近处白路占满画面的行 */
#define CAR_RING_EDGE_MIN_ROWS      12      /* 该侧可见行数达到多少算“能看到这条边线” */
#define CAR_RING_EDGE_LOST_ROWS     5       /* 该侧可见行数低于多少算“边线丢失” */
#define CAR_RING_EDGE_HIST          8       /* 边线历史帧数：另一侧在最近 8 帧内波动 <= 阈值算“稳定” */
#define CAR_RING_EDGE_STABLE_PX     8.0f    /* “另一侧稳定”的允许波动，像素；弯道会远超这个值 */
#define CAR_RING_STRAIGHT_DRIFT_PX  8.0f    /* 判定直道：远近中线横向差上限，像素 */
#define CAR_RING_STRAIGHT_OFFSET_PX 22.0f   /* 判定直道：路中心离图像中心的上限，像素 */
#define CAR_RING_OPEN_JUMP_PX       28      /* 一侧边线相对直道基准外扩/丢失超过此值算“开口”行（旧工程 16） */
#define CAR_RING_BAND_TOP           50      /* 环岛口检测带的上界（远） */
#define CAR_RING_BAND_BOTTOM        95      /* 下界（近） */
#define CAR_RING_OPEN_MIN_ROWS      12       /* 检测带内“开口且对侧贴合”的总行数下限（旧工程 6） */
#define CAR_RING_BORDER_MIN_ROWS    16      /* 开口侧必须真的丢到画面外（贴边）的行数下限；防误触发的核心 */
#define CAR_RING_OPEN_RUN_ROWS      6       /* 开口至少连续这么多行（旧工程 4） */
#define CAR_RING_OPPOSITE_MIN_ROWS  30      /* （旧判据保留）对侧可见行数下限 */
#define CAR_RING_OPP_MATCH_ROWS     20      /* （旧判据保留） */
#define CAR_RING_OPP_DRIFT_PX       7       /* 对侧边线相对直道基准的允许偏移（旧工程 8） */
#define CAR_RING_FAR_OPEN_MIN_ROWS  10      /* （旧判据保留）开口必须有一部分在“前瞻行以上” */
#define CAR_RING_LEFT_FAR_OPEN_MIN_ROWS 6   /* （旧判据保留） */
#define CAR_RING_SPLIT_MIN_ROWS     8       /* （旧判据保留）岛把白路切成两段的行数下限 */
/* ---- 环岛/十字几何判据（用户实车经验）----
 * 环岛：只丢一侧边线 + 正前方仍有直行路段；
 * 普通弯道：丢一侧边线，但前方没有直行路段（前方是拐过来的边线）；
 * 十字：两侧都丢线 + 前方有直行路段。 */
#define CAR_RING_LOST_TOP           45      /* 统计“一侧丢线”的图像行范围上界 */
#define CAR_RING_LOST_BOTTOM        95      /* 下界 */
#define CAR_RING_LOST_MIN_ROWS      10      /* 一侧丢线至少这么多行 → 判“到环岛口/哪一侧是环”（组合触发与十字仲裁都用它） */
#define CAR_RING_OTHER_LOST_MAX_ROWS 10     /* 另一侧丢线行数上限（超过就不算单侧口，即不是环岛口） */
#define CAR_RING_AHEAD_TOP          42      /* “前方直行路段”检测带的上界（远） */
#define CAR_RING_AHEAD_BOTTOM       72      /* 下界 */
#define CAR_RING_AHEAD_MIN_ROWS     8       /* 检测带内“白路有界且宽度合理”的行数下限 */
#define CAR_RING_AHEAD_STRAIGHT_PX  10      /* 检测带内中线随行号的最大漂移；超过说明前方是弯的 */
#define CAR_RING_NOTCH_PX           12      /* 一侧边线相对基准内缩超过此值算“岛/缺口”行（仅诊断用） */
#define CAR_RING_NOTCH_MIN_ROWS     8       /* 缺口行数下限（仅诊断用） */
#define CAR_RING_OPEN_ABOVE_ROWS    6       /* 缺口上方开口行数下限 */
#define CAR_RING_OPEN_BELOW_ROWS    4       /* 缺口下方开口行数下限 */
#define CAR_RING_ENTER_MS           700u    /* 进环开环兜底打角时长（补线失败时用），毫秒 */
#define CAR_RING_ENTER_MIN_MS       300u    /* ENTER 阶段最少满舵时间：先保证车头真的拐进去，再谈补线 */
#define CAR_RING_ENTER_MAX_MS       900u    /* ENTER 阶段最长等待时间（等岛边线出现），超时强制进 INSIDE */
#define CAR_RING_ENTER_READY_FRAMES  2      /* ENTER 阶段连续看到岛边线这么多帧 → 进 INSIDE 开始按岛边线拐进环 */
#define CAR_RING_PEAK_FALL_PX       3.0f    /* 信边线从峰值回落超过该值 → 认为已过环岛口，开始补线走中线（3px 更容易满足） */
#define CAR_RING_ENTER_BIAS_PX      45.0f

/* ---- P0-b 入环（按材料：报告4.3 + 专利三角形/角点 + 4.4.3 + 5.3.2 的 60°）---- */
#define CAR_RING_COUNTS_360         27000u  /* 编码器计数/360°：v3 实测 24000~30000，取中值 */
#define CAR_RING_ENTER_ANGLE_DEG    60u     /* 入环补线结束角度（材料 5.3.2：>60° 入环补线结束） */
#define CAR_RING_ENTER_DELAY_COUNTS 600u    /* 开口结束后再向前走的 counts（报告4.3“先向前走”） */
#define CAR_RING_ENTER_ESC_STEP     0.35f   /* 进不去逐级加大打角（材料 4.4.3） */
#define CAR_RING_ENTER_ESC_MAX      1.8f    /* 打角放大上限 */
   /* ENTER 阶段朝环岛的固定打角（等效误差 px，方向=ring.side）；45×2.95≈133us。环岛口靠补线算方向会反/直行，必须靠它主动拐进去 */
#define CAR_RING_MIN_SPEED_SUM      40      /* 触发环岛要求左右轮速度之和下限（计数/10ms）；静止摆放时画面同样满足判据，必须用运动门控 */
#define CAR_RING_INSIDE_COUNTS      15000u  /* 触发→200°（5.3.2：>200° 开始识别出环） */  /* 触发→出环口的编码器计数：v3 实测整段环岛 24000~30000 计数，取 24000 进 EXIT */
#define CAR_RING_INSIDE_MAX_MS      4000u   /* INSIDE 安全超时（计数走满前防卡死） */
#define CAR_RING_EXIT_COUNTS        11625u  /* 200°→355°：355° 出环完成（5.3.2） */  /* EXIT 里程：环内速度约 100 计数/10ms → 21000≈2100ms（和 EXIT_MS 对齐） */   /* EXIT 阶段继续走这么多计数把出环弧线走完 */
#define CAR_RING_EXIT_BIAS_PX       20.0f   /* EXIT 阶段朝环侧的偏置（等效误差 px） */
#define CAR_RING_EXIT_MS            1300u   /* 出环阶段时长，按时间算约 2100ms */   /* EXIT 安全超时 */
#define CAR_RING_INSIDE_BIAS_MS     800u    /* 进环后继续向环内维持打角的时间，毫秒；防止打角时间一到就回正 */
#define CAR_RING_INSIDE_BIAS_PX     24.0f   /* 环内继续向环侧的附加偏差，像素 */
#define CAR_RING_GUIDE_MIN_WEIGHT   8       /* （旧）环内重建中线权重下限 */

/* ---- P0-a 入环观测（2026-12-04）：只计算/记录，不参与任何控制判断 ---- */
#define CAR_RING_MOUTH_LOG_ONLY     0       /* 1=P0-a 只观测（算口特征/岛面积写日志）；0=关闭观测 */
#define CAR_RING_MOUTH_VHOLE_COLS   45      /* 口模板 A：白-黑-白列数下限（实测真口 45+） */
#define CAR_RING_MOUTH_TOPS_MIN     22      /* 口模板 A：顶端白带占比下限（%） */
#define CAR_RING_MOUTH_TOPS_B_MIN   20      /* 口模板 B：顶端白带占比下限（%） */
#define CAR_RING_MOUTH_TOPSBLACK    8       /* 顶白带与主路之间黑隔断（px，仅诊断） */
#define CAR_RING_ISLAND_HIST        8       /* 岛面积历史帧数（50Hz 下 8 帧=160ms） */
#define CAR_RING_ISLAND_GROW_FRAMES 6       /* 与多少帧前比较面积增长（6 帧≈120ms） */
#define CAR_RING_ISLAND_GROW_PCT    20      /* 面积增长百分比阈值（%） */
#define CAR_RING_IMU_SELFCHECK      0       /* 上电只读自检 ICM20602（只显示+写日志，不参与控制） */

/* ---- P0-a2 入环几何观测（2026-12-04）：只记录，不参与任何控制判断 ---- */
#define CAR_RING_MOUTH_LOG_ONLY     0       /* P0-a2 关闭 P0-a 的 vhole/口模板观测（节省 CPU） */
#define CAR_RING_GEOM_LOG_ONLY      1
#define CAR_RING_GEOM_CORNER_JUMP   6.0f    /* 拐点：相邻行边线跳变 px/行 */
#define CAR_RING_GEOM_CORNER_TOP    40
#define CAR_RING_GEOM_CORNER_BOT    100
#define CAR_RING_GEOM_FAR_TOP       35      /* 分叉：远段拟合窗口 */
#define CAR_RING_GEOM_FAR_BOT       60
#define CAR_RING_GEOM_NEAR_TOP      70      /* 分叉：近段拟合窗口 */
#define CAR_RING_GEOM_NEAR_BOT      95
#define CAR_RING_GEOM_FORK_ANGLE_DEG 10.0f  /* 分叉：两段边线夹角下限（度） */
#define CAR_RING_GEOM_APEX_TOP      55      /* 分叉：顶点必须在图像上部（y<=55） */
#define CAR_RING_GEOM_OPP_SLOPE_MAX 0.25f   /* 对侧直道：斜率上限 */
#define CAR_RING_GEOM_OPP_MIN_ROWS  12      /* 对侧直道：可见行数下限 */
#define CAR_RING_GEOM_STRAIGHT_HIST 15      /* 直道记忆帧数（50Hz 下 15 帧=300ms） */
#define CAR_RING_GEOM_CONFIRM_FRAMES 15     /* 角点确认窗口（50Hz 下 15 帧=300ms） */
#define CAR_RING_VOTE_WINDOW        15      /* 触发确认窗口（50Hz 下 15 帧=300ms）内满足 >=2 帧 */
#define CAR_RING_VOTE_MIN           2
#define CAR_RING_GEOM_SIDE_HIST     8       /* 侧向多数票（50Hz 下 8 帧=160ms） */
#define CAR_RING_GEOM_FORK_WINDOW  25

/* ================= Ring V2（交接书阶段0，默认全部关闭） ================= */
#define CAR_RING_V2_ENABLE           0   /* 1=启用 V2 状态机（阶段5才打开）；0=旧逻辑 */
#define CAR_RING_DETECT_MODE         1   /* 0=旧投票 1=事件 2=事件+黑岛校验 */
#define CAR_RING_PHASE_SOURCE        0   /* 0=编码器 1=IMU yaw */
#define CAR_RING_EVENT_LOST_ROWS     10  /* 事件1：单侧丢线行数 */
#define CAR_RING_EVENT_REAPPEAR_ROWS 8   /* 事件2：该侧重现（最长有效行） */
#define CAR_RING_EVENT_LOST2_ROWS    8   /* 事件3：该侧再次丢线行数 */
#define CAR_RING_EVENT_WINDOW_FRAMES 20  /* 事件窗口（50Hz 下 400ms） */
#define CAR_RING_YAW_ENTER_DEG       60.0f
#define CAR_RING_YAW_EXIT_CHECK_DEG  200.0f
#define CAR_RING_YAW_EXIT_FORCE_DEG  250.0f
#define CAR_RING_YAW_DONE_DEG        355.0f
#define CAR_RING_REPAIR_WINDOW_ROWS  25
#define CAR_RING_REPAIR_MIN_POINTS   4
#define CAR_RING_REPAIR_MAX_SLOPE    1.5f
#define CAR_RING_AVG_ERR_DEG0        100.0f
#define CAR_RING_AVG_ERR_DEG1        225.0f
#define CAR_RING_SPEED_INSIDE        0.80f
#define CAR_IMU_YAW_SIGN             1
      /* 三角形/分叉窗口（50Hz 下 25 帧=500ms） */
#define CAR_OBSTACLE_ENABLE         0       /* 障碍/断路分支识别：1=启用，0=关闭（本阶段关闭） */
#define CAR_OBSTACLE_SIDE           0       /* 绕行方向：0=自动选较宽白色分支；-1=左；+1=右 */
#define CAR_OBSTACLE_HOLD_MS        650     /* 障碍绕行状态最短保持时间，毫秒 */
#define CAR_ZEBRA_TRANSITIONS       8       /* 一行内黑白跳变次数门槛；越大越不易误判斑马线 */
#define CAR_ZEBRA_CONFIRM_FRAMES    3       /* 斑马线连续确认帧数 */
#define CAR_ZEBRA_CLEAR_MS          1000    /* 斑马线通过后解除锁存的清除时间，毫秒 */
#define CAR_LAP_MIN_MS              8000    /* 允许确认下一圈前的最短计时，毫秒 */
#define CAR_LAP_MIN_COUNTS          5000u   /* 允许确认下一圈前的最小编码器累计计数 */
#define CAR_FINISH_PASS_COUNTS      600u    /* 终点线后继续前进的编码器计数；按摄像头到车轴距离校准 */
#define CAR_FINISH_MAX_MS           2500u   /* 终点后继续行驶的最长时间，超时保护，毫秒 */

/* 六、启动、故障保护和显示。 */
#define CAR_START_DELAY_MS          1500u   /* 按 C15 后倒计时，毫秒 */
#define CAR_START_VALID_FRAMES      5u      /* 允许启动前要求连续获得的有效摄像头帧数 */
#define CAR_LOST_LINE_MS            1500u   /* 持续丢线停车时间：1000→1500ms，S 弯瞬时丢线不再直接判死 */
#define CAR_CAMERA_TIMEOUT_MS       700u    /* 摄像头多久无新帧后报故障停车，毫秒 */
#define CAR_STALL_PWM               1200.0f /* PWM 高于此值且编码器不动时开始堵转计时 */
#define CAR_STALL_MS                1200u   /* 堵转持续时间门槛，毫秒；闭环起步/低速时避免误触发 */
#define CAR_WRONG_DIRECTION_MS      200u    /* 编码器方向持续错误多久后停车，毫秒 */
#define CAR_ENCODER_MAX_COUNTS      800     /* 单次采样允许的最大编码器计数；超出视为异常 */
#define CAR_DISPLAY_ENABLE          1       /* 板载屏显示：1=开启，0=关闭 */
#define CAR_DISPLAY_PERIOD_MS       100u    /* 屏幕刷新周期，毫秒 */
#define CAR_ASSISTANT_IMAGE_ENABLE  0       /* SeekFree Assistant V1 grayscale camera stream */
#define CAR_ASSISTANT_WIRELESS      1       /* Use the UART8 wireless module */
#define CAR_RUN_LOG_ENABLE          1       /* Automatic run recorder over UART8 */
#define CAR_RUN_LOG_IMAGE_MS        100u   /* 图像采样间隔，毫秒；图像占链路大头，放慢到 1200ms 保遥测不丢样 */
#if CAR_RUN_LOG_ENABLE && (CAR_ASSISTANT_IMAGE_ENABLE || !CAR_ASSISTANT_WIRELESS)
#error "Run recorder and assistant image require separate UART streams"
#endif
#define CAR_TELEMETRY_ENABLE        0       /* 串口遥测：1=开启，0=关闭 */
#define CAR_TELEMETRY_PERIOD_MS     100u    /* 串口遥测输出周期，毫秒 */

/* 七、硬件引脚映射。它们是接线配置，不是常规调参项；改动需匹配实车线路。 */
#define CAR_LEFT_PWM                PWM2_MODULE0_CHA_C6   /* 左电机 PWM */
#define CAR_LEFT_DIR                C7                     /* 左电机方向 */
#define CAR_RIGHT_PWM               PWM2_MODULE1_CHA_C8   /* 右电机 PWM */
#define CAR_RIGHT_DIR               C9                     /* 右电机方向 */
#define CAR_LEFT_ENCODER            QTIMER1_ENCODER1        /* 左编码器定时器 */
#define CAR_LEFT_ENCODER_A          QTIMER1_ENCODER1_CH1_C0 /* 左编码器 A 相 */
#define CAR_LEFT_ENCODER_B          QTIMER1_ENCODER1_CH2_C1 /* 左编码器 B 相 */
#define CAR_RIGHT_ENCODER           QTIMER1_ENCODER2        /* 右编码器定时器 */
#define CAR_RIGHT_ENCODER_A         QTIMER1_ENCODER2_CH1_C2 /* 右编码器 A 相 */
#define CAR_RIGHT_ENCODER_B         QTIMER1_ENCODER2_CH2_C24 /* 右编码器 B 相 */
#define CAR_SERVO_PWM               PWM4_MODULE2_CHA_C30   /* 舵机 PWM */
#define CAR_KEY_START               C15                    /* 启动键 */
#define CAR_KEY_STOP                C14                    /* 停止/故障复位键 */
#define CAR_KEY_FASTER              C13                    /* 速度增加键（固定 PWM 测试时只改显示目标值） */
#define CAR_KEY_SLOWER              C12                    /* 速度减小键（固定 PWM 测试时只改显示目标值） */

#if CAR_IMAGE_W != 188 || CAR_IMAGE_H != 120
#error "Change camera driver dimensions and tracker together"
#endif
#if CAR_DIFFERENTIAL_ONLY && CAR_SINGLE_MOTOR
#error "Differential steering needs two independent motors"
#endif
#endif

/* ---- 蜂鸣器（RT1064 主板板载，BEEP 经三极管，控制脚 B11） ---- */
#define CAR_BUZZER_ENABLE           1
#define CAR_BUZZER_PIN              B11
#define CAR_BUZZER_ACTIVE_HIGH      1       /* 1=高电平响；反了改 0 */
#define CAR_BUZZER_ON_MS            80      /* 只看到黑岛：短响 80ms */
#define CAR_BUZZER_OFF_MS           80
