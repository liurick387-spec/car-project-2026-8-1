# 2026 8.1 car project — TI MSPM0G3507 红外循迹小车工程

基于 **TI MSPM0G3507**（WHEELTEC 底盘代码改造）的独立红外循迹小车工程，支持 **CCS** 与 **Keil MDK** 开发环境。

## 运行模式

通过板载按键 **长按** 切换模式，**BLS 短按松开** 触发启动：

| 模式 | 宏定义 | 启动方式 | 运行速度与说明 |
| --- | --- | --- | --- |
| 模式 1 | `RUN_MODE_FIXED_CAPSULE` | BLS 短按后延时约 **25 秒**（`5000 × 5ms`）启动 | 150 mm/s 定速巡线，独立运行 |
| 模式 2 | `RUN_MODE_APP` | 蓝牙 APP 遥控 | 保留原有 `bt_control()` 遥控功能 |
| 模式 3 | `RUN_MODE_VARIABLE_CAPSULE` | BLS 短按后**立即启动** | 150 mm/s 定速巡线，与模式 1 共享相同循迹参数与控制逻辑 |

> 说明：模式 1 与模式 3 已剔除早先小车与无人机之间的 AA/BB 串口任务通信与等待逻辑。

## 硬件与外设要点

- **四路红外循迹**：`PB17`、`PB16`、`PA12`、`PA27`（`Hardware/IR_Module.c`）
- **电机与编码器**：增量式 PI 速度闭环控制，200 Hz（5 ms 周期）
- **终点停车逻辑**：确认 D 点且完成 D 点恢复后，离开 D 点至少 `900 mm` 或运行至少 `6 s` 开启终点识别窗口；连续 `50 ms` 检测到三黑/四黑认定返回 A 点，执行 `100 ms` 闭环制动后关闭 PWM
- **外接状态 LED（`PA8`）**：
  - 接线：`J5 PA8 -> 470Ω~1kΩ 电阻 -> LED(+) -> LED(-) -> J5 GND`（勿直连 5V）
  - 逻辑：上电默认熄灭；模式 1/3 经 BLS 短按确认启动后常亮；长按切模式熄灭；到达 A 点自动停车后保持常亮
- **板载心跳灯**：`PB9`（保持不变）
- **其他外设**：OLED 显示屏、ADC 电池电压采集、按键消抖

## 目录结构

```text
2026 8.1 car project/
├── Control/              # 速度控制、PI 闭环、OLED 显示、串口回调与 DataScope
├── Hardware/             # 红外模块、电机、编码器、OLED、按键、LED、ADC 驱动
├── ccs/                  # TI CCS 工程配置文件（shaolu4_D_recovery_CCS.projectspec）
├── keil/                 # Keil MDK 工程配置文件（empty_LP_MSPM0G3507_nortos_keil.uvprojx）
├── empty.c / empty.h     # 主程序入口
├── empty.syscfg          # SysConfig 图形化配置文件
├── ti_msp_dl_config.*    # SysConfig 生成的底层驱动配置
├── .gitignore
└── README.md
```

## 编译与烧录

### TI Code Composer Studio (CCS)
1. 导入 `ccs/shaolu4_D_recovery_CCS.projectspec`
2. 执行 `Project -> Clean`
3. 执行 `Build Project`
4. 编译通过（0 errors）后 `Debug / Download`

### Keil MDK
1. 打开 `keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx`
2. 执行 `Rebuild`（首次打开会重新生成构建产物）
3. `Download` 烧录至 MSPM0G3507
