# DM-MC02 / M3508 速度环 PID 控制

基于达妙 **DM-MC-Board02**（STM32H723VGT6）的 **DJI M3508 + C620** 速度闭环 PID 工程。

- MCU：STM32H723VGT6，Keil MDK 工程
- 总线：CAN1，**经典 CAN 1 Mbps**（C620 不支持 CAN FD）
- 控制：**1 kHz 速度环 PID**，输出电流指令，M3508 的 FOC 由 C620 完成
- 反馈：解析 C620 的 `0x201` 帧（角度 / 转速 / 电流 / 温度）

> **编译状态**：已用 Keil MDK 的 Armcc V5.06（与本工程同版本）实际编译并链接通过，0 error。
> 生成的固件在 `MDK-ARM/CtrBoard-H7_M3508/CtrBoard-H7_M3508.hex`，可直接烧录；在 Keil 里重新 Build 也会生成同样的固件。

> 任务对照：M3508 ✔ / PID 闭环 ✔ / DM-MC02 板级工程 ✔ / 实物搭建与转动机（需在实验室完成）/ GitHub 上传（见第 9 节）

---

## 1. 硬件与接线

```
 24V 电池 ──XT30──> C620 ──三相线+编码器线──> M3508
                     │
                 CAN_H / CAN_L
                     │
        DM-MC-Board02  CAN1（H / L）
```

| 信号 | 板子 | C620 |
|---|---|---|
| CAN_H | CAN1 的 H | CAN_H |
| CAN_L | CAN1 的 L | CAN_L |
| GND | GND | GND（共地） |
| 电源 | 不要从板子 5V/3.3V 取电 | 24V 电池直接供 |

- 总线两端各 **120Ω** 终端电阻（板子 CAN 口旁有 `R` 焊盘；短线时一端也可）。
- C620 默认 CAN ID = 1；不是 1 就改 `main.c` 里的 `M3508_ID`（1~4）。
- 建议先给 C620 上 24V，再复位开发板。
- 下载：SWD（PA13/PA14），J-Link / ST-Link 均可。

---

## 2. 控制结构

```
 目标转速 ──> 斜率限制 ──> 速度 PID ──> 电流限幅 ──> 0x200 ──> C620 ──> M3508
    (rpm)                    ↑                                  │
                             └──────── 0x201 转速反馈 <──────────┘
```

- 采样/控制周期：约 **1 kHz**（`HAL_Delay(1)` + 实测 `dt`）。
- PID 输出范围：`±M3508_MAX_CURRENT`（默认 `±6000`，约 ±7.3 A）。
- 反馈单位：**转子 rpm**；输出轴转速 = 转子 rpm / 19.2。
- 通信中断 > 200 ms：清 PID、输出 0，并重新开始测试流程（防飞车）。

---

## 3. 工程结构

```
CtrBoard-H7_M3508/
├── Core/
│   ├── Inc/                     # CubeMX 生成的头文件
│   └── Src/
│       ├── main.c               # 控制主循环、目标曲线、安全逻辑
│       ├── fdcan.c              # FDCAN1 配置为经典 CAN 1 Mbps
│       └── ...
├── User/
│   ├── bsp_fdcan.c/.h           # CAN 收发、0x200 打包、0x201 解析
│   └── pid.c/.h                 # 通用位置式 PID（抗饱和、微分先行）
├── Drivers/                     # HAL + CMSIS
└── MDK-ARM/
    └── CtrBoard-H7_M3508.uvprojx
```

---

## 4. 关键实现说明

> 每一处改动的文件位置、行号和原因，见 [docs/CODE_CHANGES.md](docs/CODE_CHANGES.md)。

### 4.1 为什么用经典 CAN

C620 只支持经典 CAN（11 位标准帧、8 字节、1 Mbps）。H7 的 FDCAN 外设默认例程发的是 CAN FD + BRS，C620 不认，所以：

```c
hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;   // fdcan.c
```

发送帧同样用经典格式：

```c
tx.FDFormat      = FDCAN_CLASSIC_CAN;
tx.BitRateSwitch = FDCAN_BRS_OFF;
tx.DataLength    = 8;
```

位时序：`80 MHz / (1 + 59 + 20) = 1 Mbps`。

### 4.2 电流指令 0x200

8 字节 = 4 路 `int16`，**大端**，`±16384` 对应 `±20 A`：

```c
data[2*i]   = current[i] >> 8;
data[2*i+1] = current[i] & 0xFF;
```

### 4.3 反馈 0x201

```
[angle_H][angle_L][speed_H][speed_L][current_H][current_L][temp][保留]
```

`speed` 就是 PID 的测量值，`current` 用来观察实际出力，`temp` 用来判断过热。

### 4.4 PID

`pid.c` 是通用位置式 PID：

- 积分限幅 + 条件积分抗饱和（输出饱和时撤掉本拍积分）
- 微分作用在测量值上（目标突变不产生微分冲击）
- `dt` 用实际采样时间，不写死

速度环默认参数：

```c
#define SPEED_KP   8.0f
#define SPEED_KI   5.0f
#define SPEED_KD   0.0f
```

这只是**起步值**，必须在实验室按第 6 节整定。

---

## 5. 默认测试流程

上电且通信正常后：

| 时间 | 目标转速（转子 rpm） | 说明 |
|---|---|---|
| 0 ~ 1 s | 0 | 等 C620 启动、建立反馈 |
| 1 ~ 5 s | 1500 | 第一次阶跃 |
| 5 ~ 9 s | 3000 | 第二次阶跃 |
| 9 ~ 12 s | 1500 | 降速 |
| 12 s 后 | 0 | 刹车并保持 |

想改成固定转速：把 `m3508_target_rpm()` 直接 `return 1500.0f;`。

> 注意：上电后 12 秒测试就结束，电机停转是正常的，按复位可重来。

---

## 6. PID 整定步骤（实验室）

1. **先只给 P**：`SPEED_KI = 0`、`SPEED_KD = 0`，目标 1500。
   从小到大加 `SPEED_KP`，直到转速出现轻微等幅振荡，再回退到该值的 **60%~70%**。
2. **再加 I**：从小往大加 `SPEED_KI`，消除稳态误差。
   若出现低频摆动/过冲，说明 I 太大，减半。
3. **D 一般给 0**。超调明显时可加 `SPEED_KD = 0.01~0.1`，但转速噪声大时慎用。
4. 每次只改一个参数，记录到下表。

| 组 | Kp | Ki | Kd | 上升时间 | 超调 | 稳态误差 | 现象 |
|---|---|---|---|---|---|---|---|
| 1 | 8 | 0 | 0 | | | | |
| 2 | | | | | | | |
| 3 | | | | | | | |

**方向问题**：如果一给正电流电机就反转、转速越来越大（正反馈），把 `M3508_DIR` 改成 `-1`。这是三相线/编码器方向与命令方向相反时的保护开关。

---

## 7. 调试观测

Keil 进入调试，Watch 添加：

```
g_target_rpm      // 斜率限制后的目标
g_actual_rpm      // 实际转速
g_pid_out         // PID 输出
g_current_cmd     // 实际下发电流
g_speed_pid       // PID 内部：integral / out / prev_meas
g_m3508[0]        // 反馈：angle / speed / current / temp / online
```

- `online == 0`：CAN 没通，先查 H/L、C620 供电、ID、终端电阻。
- `temp` 持续升高：减小电流限幅或检查是否堵转。

---

## 8. 常见问题

| 现象 | 排查 |
|---|---|
| 完全不转，`online=0` | CAN_H/L 接反、C620 没上电、ID 不是 1、无终端电阻 |
| 转一下就停 | 默认测试流程 12 s 结束；按复位 |
| 只抖不转 | 电流限幅太小或 PID 输出太小；先开环给固定电流验证 |
| 越给越飞（正反馈） | `M3508_DIR` 改成 `-1` |
| 转速稳态误差大 | 增大 `SPEED_KI` |
| 转速来回摆 | `SPEED_KP`/`SPEED_KI` 太大，减小 |
| 电流很大但转速上不去 | 机械卡住/负载过重，立即断电 |

---

## 9. 上传 GitHub

在本目录执行（把 `<用户名>`、`<仓库名>` 换成自己的）：

```bash
git init
git add .
git commit -m "M3508 speed PID control on DM-MC02 (STM32H723)"
git branch -M main
git remote add origin https://github.com/<用户名>/<仓库名>.git
git push -u origin main
```

- 仓库名建议：`dm-mc02-m3508-pid`
- 新建仓库时**不要**勾选“Add README/.gitignore”，避免冲突
- 本目录已带 `.gitignore`，Keil 编译输出不会传上去（源码约 9 MB，无需 LFS）
- 上传后把仓库链接发群里

---

## 10. 安全

- 上电前把电机 **固定牢**，先空载。
- 电流限幅从 `4000` 开始，确认方向正确后再加大。
- 出现堵转、异响、发烫立即断电。
- 24V 动力电，注意正负极，避免短路。
