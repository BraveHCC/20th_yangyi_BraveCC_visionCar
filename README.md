# 20th_yangyi_BraveCC_vision

第二十届全国大学生智能汽车竞赛 · **室内视觉组（阿克曼转向）** 循迹小车控制代码。

一辆前轮舵机转向、后轮双电机驱动的阿克曼小车，用 MT9V03X 灰度摄像头做视觉循迹：图像 → 全局 Otsu 阈值 → 自适应阈值爬线提取左右边线 → 逆透视变换到车体坐标 → 滤波 / 等距采样 / 局部角度率 + 非极大抑制 → 找 L 角点识别十字（圆环、车库留有完整实现）→ 生成中线 → 纯跟踪（Pure Pursuit）算期望转角 → PID → 舵机占空比。

- 主控平台：Infineon AURIX **TC264D**（双核 TriCore）
- 底层库：逐飞（SEEKFREE）TC264 开源库 **V3.3.0** + Infineon iLLD
- 开发环境：AURIX Development Studio（ADS，工程模板头注释为 v1.8.0 / v1.9.20），Tasking 编译器
- 工程名称：`run_demo0`（逐飞 TC264 模板工程改名而来）
- 代码语言：C（C99），应用层代码写于 2024 年 10～11 月

> 本仓库根目录是一个 **ADS 工作区**：`run_demo0/` 是工程本体，`.metadata/` 是 Eclipse 工作区缓存（约 56 MB，含本机绝对路径，已在 `.gitignore` 中排除）。

---

## 一、系统结构

```
   ┌───────────────┐  8bit 并行 + VSYNC/PCLK
   │ MT9V03X 摄像头│ ──────────────┐
   └───────────────┘   PCLK→ERU→DMA │
                                   ▼
                          ┌─────────────────┐         PWM 50 Hz      ┌──────────┐
   ┌───────────────┐      │                 │ ────────────────────► │ 转向舵机 │
   │ IPS200 显示屏 │ ◄─── │   AURIX TC264D  │                       └──────────┘
   └───────────────┘ 并口8│                 │         PWM 17 kHz ×2   ┌──────────┐
                          │  CPU0：主循环   │ ────────────────────► │ 左/右电机 │
                          │  CPU1：空       │                       └──────────┘
                          └─────────────────┘
```

| 项目 | 配置 |
| --- | --- |
| 舵机 | `ATOM0_CH5` / `P21_7`，50 Hz，中值占空比 730（对应 0°），满量程 0～10000 |
| 左/右驱动电机 | `PH1 = ATOM0_CH0` / `P21_2`、`PH2 = ATOM0_CH2` / `P21_4`，17 kHz |
| 摄像头 | MT9V03X（总钻风），188×120 灰度，VSYNC 走 `ERU_CH3`（`P02_0`），PCLK 走 ERU 触发 DMA 搬图 |
| 显示屏 | IPS200 并口 8 位（`IPS200_TYPE_PARALLEL8`） |
| 摄像头配置串口 | `UART1` |
| 调试串口 | `UART0` |
| 无线串口 | `UART2`（模块回调已接，业务未使用） |
| GNSS 串口 | `UART3`（库回调已接，室内组未使用） |
| ToF 模块 | `ERU_CH1` / `P14_3`（中断已接，防撞逻辑当前走图像判断） |

**核心分工**：CPU0 跑 `core0_main()`，每来一帧（`mt9v03x_finish_flag`）就执行一次完整图像处理与控制 `run()`；CPU1 只做看门狗关闭、开全局中断后空转。**算法全部在主循环里串行执行，没有把图像处理放进定时中断**。

| 中断 | 周期/触发 | 服务核 | 处理内容 |
| --- | --- | --- | --- |
| `CCU60_CH0` | 10 ms | CPU0 | `pwm_set_duty(STEER, t_steer)`——把主循环算好的舵机占空比输出 |
| `CCU60_CH1` | 20 ms | CPU0 | `pwm_set_duty(PH1/PH2, 2000)`——两路电机固定占空比 |
| `ERU_CH3` | 摄像头 VSYNC | CPU0 | `camera_vsync_handler()` 启动一帧采集 |
| `DMA_CH5` | DMA 完成 | CPU0 | `camera_dma_handler()` 置采集完成标志 |
| `UART1 RX` | 字节 | CPU0 | `camera_uart_handler()` 摄像头参数配置 |
| `UART2 RX` | 字节 | CPU0 | `wireless_module_uart_handler()` 无线模块 |
| `UART3 RX` | 字节 | CPU0 | `gnss_uart_callback()` |
| `ERU_CH1` | 外部 | CPU0 | `tof_module_exti_handler()` ToF 更新 |

> `CCU61_CH0` / `CCU61_CH1` 的中断函数在 `isr.c` 里保留着，但 `all_pit_init()` 只启动了 CCU60 的两路，因此目前不起作用。

**速度是开环的**：两路电机在 20 ms 中断里被写死 `2000` 占空比，没有编码器、没有速度闭环，车速只靠这一常量决定。

---

## 二、视觉与控制链路

```
摄像头一帧 (188×120)
   │
   ├─ OtsuAlgThreshold()          全局大津法求阈值 thres
   │
   ├─ findline_lefthand_adaptive() / findline_righthand_adaptive()
   │     从种子点 (begin_x=16, begin_y=70) 出发，在 block_size=7 的邻域内
   │     "当前像素 vs 邻域均值 − clip_value(2)" 做自适应二值化，按方向跟踪爬完整条边线
   │
   ├─ 逆透视变换：rpts[i] = map_x[y][x], map_y[y][x]   （离线查表，见 param.c）
   │
   ├─ blur_points(kernel=7)                      边线滑动平均滤波
   ├─ resample_points(sample_dist=0.02 m)        等距重采样
   ├─ local_angle_points(angle_dist=0.2 m)       局部角度变化率
   ├─ nms_angle()                                角度率非极大抑制
   └─ find_corners()                             找 L 角点（转折置信度 45°~110°）
        │
        ├─ check_cross() → CROSS_BEGIN：双 L 角点即十字，截断近线、预瞄距离缩到 0.4 m
        │        → CROSS_IN：近线太短则切"远线"，cross_farline() 从角点向上重新爬线并再走一遍
        │          变换/滤波/采样/角点流程，用远线生成中线（丢线 2 次后双线恢复即退出）
        │
        └─ 中线生成（左中线 rptsc0 / 右中线 rptsc1，按 track_type 选跟踪方向）
              │
              ├─ 把车头位置 (map 查表得到的 cx, cy) 作为中线首点，找最近点作为起点
              ├─ 归一化 + 等距重采样 (rptsn)
              ├─ 取预瞄点 aim_distance ≈ 0.58 m
              └─ 纯跟踪：pure_angle = −atan(P·2·0.2·dx / dn²)/π·180 / SMOTOR_RATE
                    → pid_solve()（位置式 PID，D 项带 0.8 低通）→ 限幅 ±14.5°
                    → servp_duty(86.45 + angle) → t_steer → 10 ms 中断下发
```

几何标定参数（`code/define.c`）：`pixel_per_meter = 102` px/m、`ROAD_WIDTH = 0.45 m`、`K = 2.65`（中线宽度修正系数）、`SMOTOR_RATE = 2.4`（前轮转角传动比近似）、舵机换算 `duty = angle × 5.5555 + 730`（即 730 为中值、约 180 duty/度）。

---

## 三、目录结构

```
workplace00/                 ← 仓库根（ADS 工作区）
├── run_demo0/               ← 工程本体
│   ├── code/                ← 应用层（全部自研代码都在这一个目录里，无子目录）
│   │   ├── control.c/.h     ← 主流程 run()：图像→元素→中线→纯跟踪→PID→舵机
│   │   ├── process.c/.h     ← 图像处理与几何工具（Otsu、自适应爬线、滤波、重采样、角度率、NMS、防撞）
│   │   ├── cross.c/.h       ← 十字：双 L 角点识别、近线截断、远线控制
│   │   ├── circle.c/.h      ← 圆环：入环/环内/出环状态机（当前未接入主流程）
│   │   ├── define.c/.h      ← 全局参数、图像结构体、边线/中线缓存、PID 结构、元素枚举
│   │   ├── param.c/.h       ← 离线生成的逆透视查找表 map_x/map_y[120][188] 与单应矩阵 H_inv
│   │   ├── draw.c/.h        ← IPS200 上的原图 / 斜视图 / 中线 / 预瞄点绘制，世界坐标反查屏幕坐标
│   │   ├── Init.c/.h        ← 摄像头+屏、PWM、PIT 初始化；引脚宏（STEER / PH1 / PH2）
│   │   ├── pid.c/.h         ← 位置式 PID（D 项一阶低通、积分限幅）
│   │   └── function.c/.h    ← clip() 等小工具
│   ├── user/                ← 双核主函数、中断服务函数与优先级配置
│   ├── libraries/           ← 逐飞 TC264 开源库 + Infineon iLLD
│   ├── Lcf_Tasking_Tricore_Tc.lsl、.cproject、.project
│   ├── 推荐IO分配.txt / 尽量不要使用的引脚.txt（逐飞参考文档）
│   └── 删除临时文件.bat
└── README.md
```

---

## 四、各模块说明

| 文件 | 职责与要点 |
| --- | --- |
| `control.c/.h` | 唯一的总调度 `run()`：取图 → `process_image()` 提边线 → `find_corners()` 找角点 → 按边线点数自动切换巡线方向（单侧线过少时切外向线）→ 元素识别 → 生成中线 → 找最近点 → 归一化等距采样 → 取远预瞄点 → 纯跟踪角度 → `pid_solve()` → `servp_duty()` → `pwm_set_duty`。注释里保留了车库、圆环的调用位置。 |
| `process.c/.h` | 视觉算法库：`OtsuAlgThreshold()` 全局大津法；`findline_lefthand_adaptive()`/`findline_righthand_adaptive()` 基于 `block_size` 邻域均值 + `clip_value` 的自适应阈值八邻域爬线（带转弯计数与边界保护）；`blur_points()`、`resample_points()`、`local_angle_points()`、`nms_angle()`、`track_leftline()`/`track_rightline()`（由单边线 + 路宽推中线）；`hit_protect()` 图像防撞——在 (94,70) 附近横向 20 像素内黑点 ≥16 个即 `pwm_all_channel_close()` 并死循环停车（当前调用被注释）。 |
| `cross.c/.h` | 十字三态机：`check_cross()` 双 L 角点即 `CROSS_BEGIN`；`run_cross()` 用角点 id 截断近线、把预瞄缩到 0.4 m，角点太近则转 `CROSS_IN`；`cross_farline()` 从角点沿列向上"先白后黑"找边界，再跑一遍完整边线流程得到**远线**，并按丢线计数与远线角点情况切换跟踪方向，双线恢复即退出。 |
| `circle.c/.h` | 圆环状态机：`check_circle()` 判"单侧 L 角点 + 另一侧长直道"，`run_circle()` 按"入环前寻外直道 → 入环寻内圆 → 环内 → 出环"分状态切换 `track_type`（代码完整，主流程中调用被注释）。 |
| `param.c/.h` | 182 KB 的**离线标定数据**：`map_x[120][188]`、`map_y[120][188]` 是"像素 → 车体坐标（毫米级）"的逆透视查找表，运行时直接查表免算矩阵；`H_inv` 为对应的 3×3 单应矩阵；另含 8 邻域方向常量表 `dir_front/dir_frontleft/dir_frontright`。换镜头、改安装高度或俯仰角必须重新生成此表。 |
| `define.c/.h` | 全局参数与缓存：种子点、块大小、滤波核、采样与角度窗口、`pixel_per_meter`、`K`、`ROAD_WIDTH`、预瞄距离；边线/远线/中线各级缓存数组；`pid_param_t` 与 `PID_CREATE` 宏；`track_type_e`、`garage_type_e`、`cross_type_e`、`circle_type_e` 四套元素状态枚举。 |
| `draw.c/.h` | 调试可视化的核心：`draw_ori_line()` 在原图叠加边线，`draw_line()` 画斜视图，`draw_aim()` 标预瞄点，`Get_X()/Get_Y()` 把车体坐标反算回屏幕像素（`RATIO=3`、图宽 188）。 |
| `Init.c/.h` | `camera_ips_init()` 摄像头与屏初始化（失败会在屏上提示并重试），`all_pwm_init()` 舵机 50 Hz + 双电机 17 kHz，`all_pit_init()` 启动 10 ms / 20 ms 两路 PIT。引脚宏集中在此。 |
| `pid.c/.h` | `pid_solve()` 位置式 PID：误差 → P 项 → 积分累加并按 `i_max` 限幅 → 微分项用"本次误差与上次输出之差"经 `low_pass=0.8` 一阶低通，避免微分噪声。默认 `Kp=1.0, Kd=1.0, Ki=0`。 |
| `user/cpu0_main.c` | 时钟/调试串口/外设初始化 → `cpu_wait_event_ready()` → 主循环：`mt9v03x_finish_flag` 置位就跑一次 `run()`，清标志。屏上各调试量的打印语句以注释形式保留，按需打开。 |
| `user/cpu1_main.c` | 关看门狗、开全局中断后空转（图像与控制在 CPU0 上串行完成）。 |
| `user/isr.c` / `isr_config.h` | 全部中断服务函数与"服务核 + 优先级"配置；TC 系列默认不支持中断嵌套，每个 ISR 首行用 `interrupt_global_enable(0)` 主动打开。 |

---

## 五、编译与烧录

1. 安装 **AURIX Development Studio**（含 Tasking 编译器）。
2. `File → Import → General → Existing Projects into Workspace`，**工作区目录选本仓库根目录**，导入工程 `run_demo0`。
3. 导入后右键工程 `Refresh` 再 `Build`（模板要求），首次编译会在 `run_demo0/` 下生成 `Debug/`（已被 `.gitignore` 排除）。
4. 连接 DAP miniWiggler，`Run → Debug` 下载调试。
5. 上车前确认：摄像头镜头焦距/高度与 `param.c` 查找表匹配，否则逆透视会整体失真；舵机中值 730 与机械中位对齐。

## 六、说明与注意事项

- **速度开环**：两路电机固定 `2000` 占空比（20 ms 中断里写死），没有编码器反馈；要提速或做速度闭环需要自行加编码器与 PID。
- **未接入的功能**：圆环 `check_circle()/run_circle()`、车库 `check_garage()/run_garage()`、图像防撞 `hit_protect()` 在主流程中均被注释；`CCU61_CH0/CH1` 中断未启动；无线串口与 GNSS 只接了库回调，没有业务代码。
- **`param.c` 必须随机械结构重新标定**：它是逆透视查找表，改摄像头安装或分辨率后需重新生成，否则 `map_x/map_y` 与像素坐标不再对应。
- **源码编码**：工程默认 GBK（`.settings` 未见编码例外项），**不要整目录批量转码**。
- **第三方库**：`libraries/zf_*` 为成都逐飞科技 TC264 开源库（GPL3.0，`libraries/LICENSE`），`libraries/infineon_libraries` 为 Infineon iLLD，修改时请保留原始版权声明。
- **`.metadata/`** 为 Eclipse 工作区缓存，不入库；换机器重新 Import 即可。
