# 代码修改说明（相对官方 `CtrBoard-H7_FDCAN` 例程）

> 行号以当前工程文件为准（2026-12-09）。如果之后又改过代码，以实际文件为准。

## 0. 总览

官方 `CtrBoard-H7_FDCAN` 例程只做了一件事：把 FDCAN 外设跑通。

- 每 100 ms 往 `0x520` 发 8 字节 `0x00~0x07`
- 帧格式是 **CAN FD + BRS**（数据段 5 Mbps）
- 不解析任何反馈，没有电流指令，没有 PID

这套东西接上 C620 是**不会转**的。要完成“M3508 + PID”，必须补四层：

| 层 | 文件 | 做的事 |
|---|---|---|
| 总线层 | `Core/Src/fdcan.c` | FDCAN 配成经典 CAN 1 Mbps |
| 数据层 | `User/bsp_fdcan.c/.h` | 发 `0x200` 电流、收 `0x201` 反馈 |
| 控制层 | `User/pid.c/.h` + `Core/Src/main.c` | 1 kHz 速度环 PID、斜率、限幅、保护 |
| 工程层 | `MDK-ARM/*.uvprojx`、`README.md`、`.gitignore` | 把 `pid.c` 加进工程、整理成可上传仓库 |

---

## 1. 总线层：`Core/Src/fdcan.c`

### 位置

- `Core/Src/fdcan.c:44`（FDCAN1）
- `Core/Src/fdcan.c:92`（FDCAN2）
- `Core/Src/fdcan.c:140`（FDCAN3）

```c
hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;   // 原：FDCAN_FRAME_FD_BRS
```

### 为什么

- H7 的 FDCAN 外设**同时支持**经典 CAN 和 CAN FD，具体用哪种由 `FrameFormat` 决定。
- C620 是经典 CAN 控制器，只认 11 位标准帧、8 字节数据、1 Mbps。
- 原例程的 `FD_BRS` 会在帧头把 FDF 置 1，并把数据段切到 5 Mbps。C620 收到 FD 帧会报格式错误、不回 ACK，等于完全没收到。
- 位时序没有改：`80 MHz / (1 + 59 + 20) = 1 Mbps`，正好是 C620 的波特率。

### 不改会怎样

C620 不响应，`online` 永远是 0，电机不转；用示波器看总线会看到错误帧。

---

## 2. 数据层：`User/bsp_fdcan.c/.h`

### 2.1 发送帧头：`bsp_fdcan.c:67-92`

```c
tx.IdType         = FDCAN_STANDARD_ID;   // 11 位标准帧
tx.DataLength     = len;                 // 0~8
tx.BitRateSwitch  = FDCAN_BRS_OFF;       // 关闭变速
tx.FDFormat       = FDCAN_CLASSIC_CAN;   // 经典帧
```

**为什么**：C620 的控制帧是标准帧，不是扩展帧；8 字节；经典格式。原例程这里是 `FDCAN_FD_CAN` + `BRS_ON`，所以就算发 `0x200`，C620 也不认。

### 2.2 电流打包：`bsp_fdcan.c:122-134`

```c
data[2*i]     = (uint8_t)((uint16_t)current[i] >> 8);   // 高字节
data[2*i + 1] = (uint8_t)((uint16_t)current[i] & 0xFF); // 低字节
(void)fdcanx_send_data(hfdcan, 0x200u, data, 8u);
```

- `0x200` 的 8 字节 = 4 路电流，每路 `int16`，**大端**（DJI 协议规定）。
- 量程：`-16384~16384` 对应 `-20A~20A`，所以 1000 ≈ 1.2 A。
- 只驱动 `M3508_ID` 对应的那一路，其余保持 0。

**为什么强调大端**：以 1000（`0x03E8`）为例，正确是 `03 E8`；如果按小端发成 `E8 03`，C620 会读成 `0xE803 = -6141`，约 -7.5 A 反向，电机会猛冲一下。

### 2.3 反馈解析：`bsp_fdcan.c:14-30`

```c
g_m3508[idx].angle   = data[0]<<8 | data[1];   // 0~8191
g_m3508[idx].speed   = data[2]<<8 | data[3];   // rpm
g_m3508[idx].current = data[4]<<8 | data[5];   // 实际电流
g_m3508[idx].temp    = data[6];                // 温度
g_m3508[idx].last_tick = HAL_GetTick();
g_m3508[idx].online    = 1u;
```

**为什么**：

- `speed` 是速度环的**测量值**，没有它 PID 无法闭环。
- `current` 用来观察实际出力；`temp` 用来判断过热。
- `last_tick` 是超时保护的依据。
- 结构体定义在 `bsp_fdcan.h:10-20`，`online` 表示至少收到过一帧。

### 2.4 修了原例程的接收长度 bug：`bsp_fdcan.c:98-115`

原代码是一串没有 `else` 的 `if`：

```c
if (DL <= 8)  len = DL;
if (DL <= 12) len = 12;
...
if (DL <= 64) len = 64;
```

8 字节帧会依次命中后面所有条件，最后返回 **64**。原例程没用到这个返回值，所以没暴露；真拿它解析就会错。现在只判断 `<= 8`，返回真实 DLC。

### 2.5 只启动 CAN1：`bsp_fdcan.c:35-41`

```c
HAL_FDCAN_Start(&hfdcan1);
HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
```

**为什么**：本次只接一路。CAN2/CAN3 悬空启动会一直重发、可能进 bus-off，虽然不影响 CAN1，但没必要。

### 2.6 滤波器：`bsp_fdcan.c:46-61`

`FilterID1 = 0`、`FilterID2 = 0`（掩码 0）表示**接收所有标准 ID**，这样 `0x201~0x204` 都能进来，不用为每个 ID 配一条。

---

## 3. 控制层

### 3.1 PID 模块：`User/pid.h:10-25`、`User/pid.c:9-95`

```c
typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_meas;
    float out_min, out_max;
    float out;
    uint8_t initialized;
} PID_t;
```

`PID_Init()`：写入参数、清状态（`pid.c:9-18`）。
`PID_Reset()`：清积分和微分历史（`pid.c:24-30`）。

`PID_Update()`（`pid.c:39-95`）：

1. `err = target - meas`
2. 积分累加并限幅（`53-61`）
3. 微分作用在**测量值**上（`63-70`）
4. 位置式输出（`73`）
5. 条件积分抗饱和（`75-91`）

**为什么这样写：**

- **积分限幅 + 条件积分**：电机起步时输出会饱和（电流限幅 6000），如果积分继续累加，等转速接近目标时会严重超调。条件积分在“输出已饱和且误差还在同方向推”时撤掉本拍积分，避免 windup。
- **微分作用在测量值上**：`deriv = -kd * (meas - prev_meas) / dt`。如果对误差微分，目标阶跃时会产生巨大的微分冲击；对测量值微分可以避免。速度环一般 `kd = 0`，保留这个结构方便以后加。
- **`dt` 用实测值**：主循环不是硬实时，`HAL_Delay(1)` 实际约 1.0~1.1 ms；用实测 `dt` 比写死 0.001 更准，并且对 `dt` 做了上下限保护（`main.c:190-201`）。
- **`float`**：H7 有 FPU，1 kHz 下 float 运算开销可以接受；PID 参数和转速用 float 更直观。

### 3.2 参数集中定义：`main.c:55-68`

```c
#define M3508_ID            1
#define M3508_DIR           (+1)
#define M3508_MAX_CURRENT   6000.0f
#define M3508_TARGET_SLEW   4000.0f
#define M3508_FB_TIMEOUT_MS 200u

#define SPEED_KP            8.0f
#define SPEED_KI            5.0f
#define SPEED_KD            0.0f

#if (M3508_ID < 1) || (M3508_ID > 4)
#error "M3508_ID 只能是 1~4 (本工程只处理 0x200 帧)"
#endif
```

**为什么**：调参不用翻代码；`#error` 防止 ID 填 0（数组越界）或 5~8（控制帧要换 `0x1FF`，本工程没实现）。

### 3.3 目标转速曲线：`main.c:93-112`

```
0~1s    0
1~5s    1500 rpm
5~9s    3000 rpm
9~12s   1500 rpm
12s 后  0
```

**为什么**：

- 前 1 s 给 0，等 C620 启动并建立反馈。
- 用几个台阶而不是一上来就满速，方便观察 PID 的跟随、超调和稳态误差。
- 12 s 后回 0 并保持，是测试工程的安全设计；按复位可重来。

### 3.4 目标斜率：`main.c:121-134`

```c
float step = M3508_TARGET_SLEW * dt;
```

**为什么**：目标阶跃太猛会让齿轮箱受冲击、电流冲击也大。4000 rpm/s 意味着 1500 rpm 用 0.375 s 爬上去，既安全又能看出 PID 在跟踪。

### 3.5 PID 初始化：`main.c:179-180`

```c
PID_Init(&g_speed_pid, SPEED_KP, SPEED_KI, SPEED_KD,
         -M3508_MAX_CURRENT, M3508_MAX_CURRENT);
```

**为什么**：输出限幅直接传给 PID，PID 内部和主循环各限一次，双保险。

### 3.6 主循环：`main.c:188-245`

关键步骤：

| 行号 | 代码 | 作用 |
|---|---|---|
| 190-201 | 计算实测 `dt` 并限幅 | 给 PID 用 |
| 203 | `g_actual_rpm = g_m3508[..].speed` | 取反馈 |
| 205-213 | `online == 0` 或超时 → 清 PID、断流、重新计时 | **防飞车** |
| 217-218 | 目标曲线 + 斜率 | 软启动 |
| 220-221 | `PID_Update()` + 方向 | 闭环计算 |
| 223-230 | 电流限幅 `±6000` | 限制最大力矩 |
| 232-237 | 目标 0 且已停住 → 清积分、输出 0 | 防止原地蠕动/嗡嗡响 |
| 240-245 | 转 int16 下发 `0x200`，1 kHz | 执行 |

**为什么超时保护是 200 ms**：C620 反馈是 1 kHz，200 ms 没收到基本可以确定掉线。没有这层保护，CAN 接收坏了程序还在盲发电流，电机可能飞车。

**代价**：通信没通时电机不会转。所以排查时先看 `g_m3508[0].online`，不要一上来就怀疑 PID。

### 3.7 方向开关：`main.c:56`、`main.c:221`

```c
#define M3508_DIR  (+1)
...
out = out * (float)M3508_DIR;
```

**为什么**：如果三相线/编码器方向与命令方向相反，正电流会让转速往负方向走，PID 变成正反馈，越给越飞。把 `M3508_DIR` 改成 `-1`，把输出取反，闭环就恢复负反馈。

---

## 4. 工程与仓库

### 4.1 把 `pid.c` 加进 Keil 工程

- 位置：`MDK-ARM/CtrBoard-H7_M3508.uvprojx:543-546`

```xml
<File>
  <FileName>pid.c</FileName>
  <FileType>1</FileType>
  <FilePath>..\User\pid.c</FilePath>
</File>
```

**为什么**：新建的 `.c` 不写进工程文件就不会被编译，链接时会报 `PID_Init/PID_Update` 未定义。

### 4.2 `.gitignore` 与 `README.md`

- `.gitignore`：排除 `MDK-ARM/CtrBoard-H7_M3508/`、`*.uvguix.*`、`*.hex` 等编译产物，仓库只保留源码（约 9 MB）。
- `README.md`：接线、控制框图、PID 整定步骤、GitHub 上传命令。

---

## 5. 协议对照表

```
0x200（板子 → C620，8 字节）:
[ID1_H][ID1_L][ID2_H][ID2_L][ID3_H][ID3_L][ID4_H][ID4_L]
  每路 int16 大端，±16384 ↔ ±20A

0x201（C620 → 板子，8 字节）:
[angle_H][angle_L][speed_H][speed_L][current_H][current_L][temp][保留]
  angle 0~8191，speed 转子 rpm，current ±16384 ↔ ±20A
```

---

## 6. 参数速查

| 宏 | 位置 | 默认 | 说明 |
|---|---|---|---|
| `M3508_ID` | main.c:55 | 1 | C620 的 CAN ID（1~4） |
| `M3508_DIR` | main.c:56 | +1 | 方向反了就改 -1 |
| `M3508_MAX_CURRENT` | main.c:57 | 6000 | 电流限幅，约 7.3 A |
| `M3508_TARGET_SLEW` | main.c:58 | 4000 | 目标斜率 rpm/s |
| `M3508_FB_TIMEOUT_MS` | main.c:59 | 200 | 反馈超时 |
| `SPEED_KP` | main.c:61 | 8.0 | 速度环 P |
| `SPEED_KI` | main.c:62 | 5.0 | 速度环 I |
| `SPEED_KD` | main.c:63 | 0.0 | 速度环 D |

---

## 7. 为什么不能直接拿原例程改两行

原例程和“能转的 M3508 控制”之间差了四件事，缺一不可：

1. 帧格式：FD → 经典 CAN（`fdcan.c`）
2. 控制帧：`0x520` 假数据 → `0x200` 四路电流（`bsp_fdcan.c`）
3. 反馈：不解析 → `0x201` 解析（`bsp_fdcan.c`）
4. 控制：没有 → 1 kHz 速度环 PID + 保护（`pid.c`、`main.c`）

只改其中一两处，现象分别是：C620 不认（1）、电机不响应（2）、PID 没有测量值（3）、开环乱转（4）。

---

## 8. 两个容易踩的坑

1. **不要用 CubeMX 重新生成代码**：`fdcan.c` 会恢复成 CAN FD，`main.c` 的 USER CODE 之外也会被覆盖。
2. **`M3508_ID` 只支持 1~4**：5~8 的控制帧是 `0x1FF`，本工程没实现；需要时改 `m3508_send_current()` 里的帧 ID。
