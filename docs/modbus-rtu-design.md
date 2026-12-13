# Modbus RTU 从零到实现

> **协议原理 + 模块化程序设计**
>
> 配套仓库：`ModBus-RTU`（v1.0.0，commit `453114f`）
> 文档中的函数名、行为、错误码均与源码一一对应；读完后可以对照 `include/modbus/` 与 `src/` 逐模块复现。

---

## 目录

- [第 1 章 从零认识 Modbus RTU](#第-1-章-从零认识-modbus-rtu)
- [第 2 章 帧格式、CRC 与定帧](#第-2-章-帧格式crc-与定帧)
- [第 3 章 八个功能码](#第-3-章-八个功能码)
- [第 4 章 异常响应、广播与一次完整事务](#第-4-章-异常响应广播与一次完整事务)
- [第 5 章 设计目标与总体架构](#第-5-章-设计目标与总体架构)
- [第 6 章 数据结构设计](#第-6-章-数据结构设计)
- [第 7 章 模块详细设计](#第-7-章-模块详细设计)
- [第 8 章 状态机与错误矩阵](#第-8-章-状态机与错误矩阵)
- [第 9 章 API 使用与移植指南](#第-9-章-api-使用与移植指南)
- [第 10 章 测试设计](#第-10-章-测试设计)
- [第 11 章 从零实现路线](#第-11-章-从零实现路线)
- [第 12 章 调试清单与扩展方向](#第-12-章-调试清单与扩展方向)
- [附录](#附录)

---

## 第 1 章 从零认识 Modbus RTU

### 1.1 它解决什么问题

Modbus 诞生于 1979 年，目标只有一个：**让工业现场的 PLC、仪表、变频器、传感器用同一种极其简单的语言交换数据**。它不追求高速和大吞吐，追求的是：

- 报文短、解析简单，8 位单片机就能实现；
- 一问一答，时序确定，容易排查；
- 物理层可以跑在 RS-485 这种便宜、抗干扰、可拉几百米的双绞线上。

今天的 PLC、电表、温控器、逆变器、水表仍然大量使用它，所以嵌入式工程师几乎绕不开。

### 1.2 角色：主站与从站

Modbus RTU 是**单主多从**的总线协议：

| 角色 | 别称 | 职责 | 地址 |
|---|---|---|---|
| 主站 | Master / Client | 发起请求，等待应答，处理超时 | 不需要地址 |
| 从站 | Slave / Server | 监听总线，只有被点名才应答 | 1–247 |
| 广播 | — | 主站发给总线上所有从站 | 0 |

关键约束：

1. **总线上同一时刻只能有一个主站发起事务**，否则两个主站同时驱动 RS-485 会冲突。
2. **一次事务只有一问一答**；从站在处理上一帧时不会接收新请求。
3. 从站地址 0 是广播，从站执行写操作但**绝不应答**；读操作的广播没有意义。
4. RS-485 是半双工：发送和接收共用一对差分线，必须用 DE/RE 引脚切换方向。

> 类比：主站像老师在点名提问，从站像学生；老师叫"7 号同学"，只有 7 号回答，其他同学保持沉默。广播是"所有人记一下"，没人回答。

### 1.3 四种数据区

Modbus 把从站的数据抽象成四个区：

| 数据区 | 工程编号习惯 | 单位 | 访问权限 | 对应功能码 |
|---|---|---|---|---|
| 线圈 Coils | 0xxxx | 1 位 | 读 / 写 | FC1 / FC5 / FC15 |
| 离散输入 Discrete Inputs | 1xxxx | 1 位 | 只读 | FC2 |
| 输入寄存器 Input Registers | 3xxxx | 16 位 | 只读 | FC4 |
| 保持寄存器 Holding Registers | 4xxxx | 16 位 | 读 / 写 | FC3 / FC6 / FC16 |

两个容易混的点：

- **协议里传输的地址是从 0 开始的偏移**。工程上说的 "40001" 通常指保持寄存器第 1 个，协议地址是 `0`。本库统一使用 0-based 偏移，`mb_region_t::start` 可以让你把协议地址映射到任意起始值。
- 线圈和离散输入在线上**按位传递**，但很多实现内部用一个 `uint16_t` 存 16 个位，**最低位对应最小地址**（LSB first）。本库就是这种模型。

### 1.4 物理层与链路层

Modbus RTU 本身只定义"字节怎么排"，没有规定电气接口。最常见的是：

```
主站 ──── A/B 双绞线 ──── 从站1 ── 从站2 ── ... ── 从站N
         120Ω 终端电阻                          120Ω 终端电阻
```

实际工程要点：

- **RS-485 差分信号**：A/B 两线，抗共模干扰；总线两端各接 120Ω 终端电阻；长线或高干扰环境加偏置电阻和隔离。
- **UART 参数**：常见 9600 / 19200 / 115200，8 数据位、无校验（8N1）或偶校验（8E1），1 停止位。总线上所有设备必须一致。
- **标准按每个字符 11 位估算**（1 起始 + 8 数据 + 1 校验 + 1 停止；无校验时通常用 2 个停止位保持 11 位），这是 T3.5 计算的基准。
- **方向控制**：RS-485 收发器有 DE（发送使能）和 RE（接收使能）。发送前切换为发送，**必须等最后一个字节完全移出移位寄存器**（UART 的 TC 标志）后再切回接收，否则会截断最后几个位。本库通过 `set_tx()` 回调把这件事交给移植层，并约定 `write()` 返回时字节已经真正上线。

### 1.5 为什么叫 "RTU"

Modbus 有 RTU、ASCII、TCP 几种变体。RTU（Remote Terminal Unit）用**二进制**传输：

- 没有起始符/结束符，帧边界靠**时间静默**判断（T3.5，见第 2 章）；
- 同样数据量下比 ASCII 紧凑一倍；
- 是工业现场最常用的形态。

---

## 第 2 章 帧格式、CRC 与定帧

### 2.1 ADU 与 PDU

Modbus RTU 的一帧叫 **ADU**（Application Data Unit）：

```
┌──────────┬──────────────┬─────────────┐
│ 地址 1B  │  PDU 1..253B │  CRC 2B     │   ≤ 256 字节
└──────────┴──────────────┴─────────────┘
                │
                ├─ 功能码 1B
                └─ 数据 nB
```

| 字段 | 长度 | 含义 |
|---|---|---|
| 从站地址 | 1 | 1–247；0 为广播 |
| 功能码 | 1 | 1/2/3/4/5/6/15/16 |
| 数据 | 0–252 | 地址、数量、字节数、载荷等，随功能码变化 |
| CRC16 | 2 | 对前面所有字节计算，**低字节先发** |

单帧上限 256 字节：`1 + 1 + 252 + 2`。本库 `MB_MAX_FRAME` 默认 256，正好覆盖规范最大值。

### 2.2 字节序（最容易错的地方）

| 数据 | 线上顺序 |
|---|---|
| 16 位地址 / 数量 / 寄存器值 | **大端**：高字节在前 |
| CRC16 | **小端**：低字节在前 |
| 线圈 / 离散输入的位流 | 每个字节内 **LSB 在前**（地址最小的位在 bit0） |

例如寄存器值 `0x1234` 上线是 `12 34`；CRC 值 `0x8776` 上线是 `76 87`。

### 2.3 CRC16 算法

Modbus 使用 CRC-16/ARC 参数：

- 多项式：`0x8005`（反射后实现用 `0xA001`）
- 初值：`0xFFFF`
- 输入/输出反射：是
- 结果异或：`0x0000`

逐位实现（本库 `mb_crc16()`）：

```c
uint16_t mb_crc16(const uint8_t *buf, uint16_t len){
    uint16_t crc = 0xFFFF;

    for (uint16_t i = 0; i < len; i++){
        crc ^= (uint16_t)buf[i];
        for (uint8_t bit = 0; bit < 8; bit++){
            if (crc & 0x0001u)
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else
                crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}
```

**发送时**：对"地址 + PDU"计算 CRC，把 `crc & 0xFF` 先发、`crc >> 8` 后发。

**校验时**有两种等价写法：

1. 取 `len-2` 字节算 CRC，与末两字节比较（本库 `mb_frame_crc_ok()` 的做法）；
2. 对整帧（含 CRC）算 CRC，结果应为 `0x0000`。

为什么不用查表？查表法快，但要 512 字节常驻表；本库目标是小 MCU，最坏一帧 256 字节 × 8 次循环 = 2048 次迭代，在 168 MHz 的 Cortex-M4 上是微秒级，**代码体积比速度更重要**。这是典型的嵌入式权衡。

**标准测试向量**（主机测试里也在用）：

| 不含 CRC 的帧 | 自然 CRC | 线上完整帧 |
|---|---|---|
| `11 03 00 6B 00 03` | `0x8776` | `11 03 00 6B 00 03 76 87` |
| `01 03 00 00 00 0A` | `0xCDC5` | `01 03 00 00 00 0A C5 CD` |
| `01 06 00 05 12 34` | `0xBC94` | `01 06 00 05 12 34 94 BC` |
| `01 10 00 10 00 02 04 12 34 AB CD` | `0xB008` | `01 10 00 10 00 02 04 12 34 AB CD 08 B0` |
| `01 0F 00 13 00 0A 02 CD 01` | `0xCB72` | `01 0F 00 13 00 0A 02 CD 01 72 CB` |
| `01 83 02`（异常应答） | `0xF1C0` | `01 83 02 C0 F1` |

> 调试时先拿 `11 03 00 6B 00 03 76 87` 对表，校验通过再查别的。

### 2.4 定帧：T3.5 静默

RTU 帧没有开始/结束标志，接收方怎么知道一帧结束？

**规范规定**：帧内字节间隔不能超过 **1.5 个字符时间**（T1.5），帧与帧之间至少静默 **3.5 个字符时间**（T3.5）。接收端检测到总线上静默 ≥ T3.5，就认为一帧结束了。

字符时间 = 11 位 / 波特率：

| 波特率 | 1 字符时间 | T3.5 |
|---|---|---|
| 9600 | 1.146 ms | 4.01 ms |
| 19200 | 0.573 ms | 2.005 ms |
| 38400 及以上 | — | **固定 1.75 ms**（规范） |
| 115200 | 0.095 ms | 固定 1.75 ms |

实现上的两个现实问题：

1. **毫秒时钟的粒度**。T3.5 在高速下只有 1.75 ms，用 `uint32_t millis()` 做判断时，`t35_ms` 至少要 ≥ 2 ms，而且 `mb_poll()` 必须调用得足够频繁（建议 ≤1 ms 一次），否则会把一帧拆成两帧，或者两帧粘成一帧。
2. **从站也可能收到半帧**。如果总线上有干扰、断线，接收方可能只收到前半帧；等 T3.5 到期后，这一帧会被 CRC 校验拒绝，按要求保持静默，让主站超时重发。

本库的选择：

- `MB_T35_MS_DEFAULT = 5`，覆盖 ≤19200 bps；
- 更高速率由用户在 `mb_cfg_t::t35_ms` 里设 `2`；
- 不依赖 UART IDLE 中断/DMA，字节由应用通过 `mb_rx()` 投递，`mb_poll()` 负责计时和定帧。这样任何接收路径（中断、轮询、USB-CDC 回调）都能接入。

---

## 第 3 章 八个功能码

以下请求/应答中，功能码字段后面的数据部分按规范顺序排列；示例帧的 CRC 已按上一章方法算好。

### FC1 读线圈（0x01）

请求：`[从站ID][01][起始地址Hi][Lo][数量Hi][Lo]`，数量 1–2000。

应答：`[从站ID][01][字节数][线圈位图...]`，字节数 = `(数量+7)/8`，位图 LSB 在前。

```
读从站 1 的 0x0013 起的 10 个线圈：
请求  01 01 00 13 00 0A 4D C8
应答  01 01 02 CD 01 2C AC
```

`CD 01` 表示 10 个位：bit0..bit7 = `1,0,1,1,0,0,1,1`，bit8..bit9 = `1,0`。

### FC2 读离散输入（0x02）

格式与 FC1 完全相同，只是访问"只读的离散输入区"。

```
请求  01 02 00 C4 00 16 B8 39     （读 0x00C4 起 22 个输入）
```

### FC3 读保持寄存器（0x03）

请求格式同 FC1，数量 1–125。应答数据是每个寄存器 2 字节、大端：

```
请求  11 03 00 6B 00 03 76 87          （读 3 个寄存器）
应答  11 03 06 AE 41 56 52 43 40 49 AD （寄存器值 AE41 5652 4340）
```

### FC4 读输入寄存器（0x04）

格式与 FC3 相同，访问只读的输入寄存器区。

```
请求  01 04 00 08 00 01 B0 08
应答  01 04 02 00 0A 38 43             （读到 0x000A）
```

### FC5 写单个线圈（0x05）

请求：`[ID][05][地址Hi][Lo][取值Hi][Lo]`。取值只能是：

- `0xFF00`：置 ON
- `0x0000`：置 OFF

其他值从站回异常码 3。应答是请求的原样回显（6 字节 + CRC）。

```
请求  01 05 00 AC FF 00 4C 1B
应答  01 05 00 AC FF 00 4C 1B
```

### FC6 写单个寄存器（0x06）

请求：`[ID][06][地址Hi][Lo][值Hi][Lo]`。值可以是任意 16 位。应答同样回显。

```
请求  01 06 00 01 00 03 98 0B
应答  01 06 00 01 00 03 98 0B
```

### FC15 写多个线圈（0x0F）

请求：`[ID][0F][起始地址Hi][Lo][数量Hi][Lo][字节数][位图...]`，数量 1–1968，字节数 = `(数量+7)/8`。

应答：回显前 6 字节（地址、功能码、起始地址、数量），不包含位图。

```
写 0x0013 起 10 个线圈，位图为 CD 01：
请求  01 0F 00 13 00 0A 02 CD 01 72 CB
应答  01 0F 00 13 00 0A 24 09
```

> 本库会校验"字节数 == (数量+7)/8"，不匹配回异常码 3。

### FC16 写多个寄存器（0x10）

请求：`[ID][10][起始地址Hi][Lo][数量Hi][Lo][字节数][寄存器值...]`，数量 1–123，字节数 = 数量 × 2。

应答：回显 6 字节。

```
写 0x0010 起 2 个寄存器，值 0x1234、0xABCD：
请求  01 10 00 10 00 02 04 12 34 AB CD 08 B0
应答  01 10 00 10 00 02 40 0D
```

### 功能码速查表

| FC | 名称 | 区 | 数量上限 | 请求长度 | 应答 |
|---|---|---|---|---|---|
| 1 | Read Coils | 线圈 | 2000 位 | 8 | 字节数 + 位图 |
| 2 | Read Discrete Inputs | 离散输入 | 2000 位 | 8 | 字节数 + 位图 |
| 3 | Read Holding Registers | 保持寄存器 | 125 | 8 | 字节数 + 数据 |
| 4 | Read Input Registers | 输入寄存器 | 125 | 8 | 字节数 + 数据 |
| 5 | Write Single Coil | 线圈 | 1 | 8 | 回显 |
| 6 | Write Single Register | 保持寄存器 | 1 | 8 | 回显 |
| 15 | Write Multiple Coils | 线圈 | 1968 位 | 9+字节数 | 回显 6B |
| 16 | Write Multiple Registers | 保持寄存器 | 123 | 9+字节数 | 回显 6B |

> 数量上限来自 Modbus Application Protocol V1.1b3，是协议上限，不是实现随意定的。

---

## 第 4 章 异常响应、广播与一次完整事务

### 4.1 异常响应

从站收到**格式正确、但语义不合法**的请求时，回一个异常帧：

```
[从站ID][功能码 | 0x80][异常码][CRC]
```

异常码 1–4：

| 码 | 名称 | 触发例子 |
|---|---|---|
| 1 | Illegal Function | 功能码不支持 |
| 2 | Illegal Data Address | 地址越界、区域不存在 |
| 3 | Illegal Data Value | 数量为 0/超上限、FC5 取值不是 FF00/0000、字节数与数量不符 |
| 4 | Slave Device Failure | 从站内部执行出错（本库目前未主动产生） |

示例：

```
请求  01 03 00 10 00 01 ...      读不存在的地址
应答  01 83 02 C0 F1             功能码 0x03|0x80=0x83，异常码 2
```

注意：**CRC 错、帧长不对、接收溢出属于链路问题，规范要求从站保持静默**，不返回异常帧，让主站靠超时发现异常。这两种错误的处理方式完全不同，本库用 `mb_err_classify()` 把策略集中在一处。

### 4.2 广播

地址 0 是广播：

- 主站可以写多个从站（FC5/6/15/16），从站执行写入但**不应答**；
- 广播读没有意义（所有从站同时应答会冲突）；
- 广播请求即使非法，从站也不回异常（因为规范禁止广播应答）；
- **主站不能用地址 0 发起查询**——写操作无法确认是否成功。本库 `mb_frame_build_query()` 返回 `MB_ERR_BAD_ROLE_ID` 拒绝。

```
广播写两个寄存器：
00 10 00 10 00 02 04 12 34 AB CD 0C 4C
```

### 4.3 一次完整事务的时序

```mermaid
sequenceDiagram
    participant M as 主站
    participant B as RS-485 总线
    participant S as 从站 7
    M->>B: 请求帧 (地址=7, FC3, ...)
    B->>S: 广播到所有从站，只有 7 号接收
    Note over S: T3.5 后定帧 → CRC/长度/地址校验<br/>→ 执行 → 组应答
    S-->>B: 应答帧
    B-->>M: 应答
    Note over M: 校验 CRC、功能码、字节数<br/>→ 提取数据 / 回显核对
```

如果从站没收到、CRC 错、或者从站故障不应答，主站会**在 `timeout_ms` 后超时**，把 `MB_ERR_TIME_OUT` 交给应用。规范没有强制重试；重试策略由应用决定。

### 4.4 主站一次只能有一笔在途查询

半双工总线的物理约束：请求发出去后，必须等应答或超时，才能发下一帧；否则自己会收到自己发的数据、或者和应答冲突。本库在 `mb_master_send()` 里用 `waiting` / `has_result` 两个标志强制这一点。

---

## 第 5 章 设计目标与总体架构

### 5.1 设计目标

这个库不是"Modbus 全协议实现"，而是一个**面向 MCU、可裁剪、可测试的 RTU 主/从站内核**。明确的目标：

| 目标 | 具体约束 |
|---|---|
| 可移植 | 纯 C99，不依赖 OS/RTOS/HAL；不包含任何平台头文件 |
| 零动态内存 | 不用 `malloc/free`；实例、缓冲区全部由调用方提供 |
| 非阻塞 | `mb_poll()` 永不阻塞；接收靠 `mb_rx()` 投递 |
| 可测试 | 协议核心不碰时间/串口；用假时钟 + 内存传输即可完成主从回环 |
| 主从同库 | 同一个 `mb_t`，通过 `cfg.mode` 切换角色 |
| 严格编译 | GCC `-Wall -Wextra -Wpedantic -Werror` 零告警 |
| 小体积 | 位运算 CRC（省查表）、就地改写帧（省缓冲区） |

**非目标**（刻意不做）：

- 不接管 UART 中断/DMA，不规定线程模型；
- 不做自动重试、多主站仲裁；
- 不实现 Modbus ASCII / TCP / 网关；
- 不实现 FC 0x16、0x17 等扩展功能码；
- 不内置 RTOS 互斥锁。

### 5.2 分层架构

```mermaid
flowchart TB
    APP["应用层<br/>业务逻辑 / UART / RS-485 方向"]
    PUB["公开 API<br/>modbus.h · modbus_error.h · modbus_config.h"]
    ENG["engine 引擎层<br/>engine.c（从站 + 定帧）<br/>master.c（主站查询）"]
    CORE["core 协议核心<br/>crc.c · frame.c · func.c · map.c"]
    ERR["error 错误模型<br/>modbus_error.c"]
    PORT["port 传输实现（可选）<br/>memory.c（测试/仿真）"]

    APP --> PUB
    PUB --> ENG
    ENG --> CORE
    CORE --> ERR
    ENG --> ERR
    APP -.回调 write/set_tx/millis.-> ENG
    PORT -.实现回调.-> ENG
```

依赖方向严格单向：**core 不依赖 engine，core/engine 不依赖 port**。`error` 是最底层的独立模块，甚至连 `mb_t` 都不认识（只接收指针）。

### 5.3 模块划分与文件职责

| 模块 | 文件 | 对外接口 | 职责 | 依赖 |
|---|---|---|---|---|
| 配置 | `include/modbus/modbus_config.h` | 宏 | 帧长、T3.5、超时默认值 | 无 |
| 错误 | `include/modbus/modbus_error.h`<br>`src/error/modbus_error.c` | `mb_err_*` | 错误枚举、分类、异常字节、钩子、统计上报 | 无 |
| 公开 API | `include/modbus/modbus.h` | `mb_*` | 实例/配置/映射/查询类型与生命周期函数声明 | config/error |
| CRC 与字节 | `src/core/crc.c` | `mb_crc16` `mb_word` | CRC16、双字节拼装 | — |
| 内存映射 | `src/core/map.c` | `mb_area_for_fc` 等 | 四个数据区解析、共享内存模型 | modbus.h |
| 帧层 | `src/core/frame.c` | `mb_frame_*` | 构造/封 CRC/校验/解码/异常帧 | crc/map |
| 功能码 | `src/core/func.c` | `mb_frame_process_request` | 8 个 FC 的从站执行与就地组应答 | frame/map |
| 核心私有头 | `src/core/mb_core.h` | 内部 | 字段偏移、长度常量、私有接口 | modbus.h |
| 从站引擎 | `src/engine/engine.c` | `mb_init` `mb_rx` `mb_poll` 等 | 接收缓冲、T3.5 定帧、从站状态机、统计 | core/error |
| 主站引擎 | `src/engine/master.c` | `mb_master_send` 等 | 查询序列化、应答处理、超时 | core/error |
| 引擎私有头 | `src/engine/engine.h` | 内部 | 主站钩子 | modbus.h |
| 内存传输 | `include/modbus/modbus_memory.h`<br>`src/port/memory.c` | `mb_memory_*` | 捕获发送字节、转发给对端，供测试/仿真 | modbus.h |

### 5.4 关键设计决策

| 决策 | 选择 | 理由 | 代价 |
|---|---|---|---|
| 时间来源 | 应用传入 `millis()` 回调 | 不依赖 SysTick/HAL，测试可用假时钟 | 调用方要保证单调、回绕安全 |
| 发送方式 | 同步 `write()` 回调 | 库不知道 UART/DMA 细节；返回即上线 | 应用必须阻塞到 TC，不能只写 FIFO |
| 定帧 | T3.5 软件计时 | 不绑定 IDLE 中断/DMA，任何接收路径可用 | 需要频繁 `mb_poll()` |
| 接收缓冲 | 每实例固定 256B | 静态分配、无堆；覆盖规范最大帧 | 小 RAM 芯片可下调（最低 32） |
| 帧处理 | 就地改写 `work` 帧 | 请求→应答不需第二块缓冲 | 处理中有覆盖风险，必须在校验后使用 |
| CRC | 逐位计算 | 省 512B 表，速度足够 | 比查表慢（可忽略） |
| 在途查询 | 只允许一笔 | 半双工常规用法，状态简单 | 应用要串行化查询 |
| 错误模型 | 单枚举 + 分类函数 | 异常码与内部错误共用稳定值 | 需要分类函数区分处理策略 |

---

## 第 6 章 数据结构设计

### 6.1 实例 `mb_t`

```c
struct mb {
    mb_cfg_t cfg;              /* 配置副本（map 指针是借用） */
    mb_err_t last_error;       /* 最近一次运行时错误 */
    uint16_t err_count;        /* 运行时错误计数 */
    uint16_t in_count;         /* 定帧收到的帧数（含发给别人的） */
    uint16_t out_count;        /* 成功/尝试发送的帧数 */

    uint8_t  rx[MB_MAX_FRAME]; /* 接收累积缓冲 */
    uint16_t rx_len;           /* 已累积字节 */
    uint32_t rx_last_ms;       /* 最近一个字节到达的毫秒时间 */
    bool     rx_overflow;      /* 本帧超长，静默后整帧丢弃 */

    mb_frame_t work;           /* 当前校验/处理的帧 */
    bool     frame_ready;      /* 已定帧，等待 poll 处理 */

    bool     broadcast;        /* 当前帧是否广播 */

    mb_query_t query;          /* 主站：在途查询参数（data 指针借用） */
    uint32_t   deadline;       /* 主站：超时截止时间 */
    mb_err_t   result;         /* 主站：结果码 */
    bool       has_result;     /* 主站：结果待取走 */
    bool       waiting;        /* 主站：等待应答中 */
};
```

设计说明：

- `rx[]` 和 `work.buf[]` 各占 `MB_MAX_FRAME`，仅这两块缓冲区就是 `2 × MB_MAX_FRAME = 512B`（实例总大小还包含其他字段）；这是为了**接收和解析分离**——`mb_rx()` 可以在中断里只做搬运，`mb_poll()` 在上下文里慢慢处理。
- 没有显式状态机枚举：从站状态由 `rx_len` / `frame_ready` 隐含，主站由 `waiting` / `has_result` 隐含。字段少、切换无需额外赋值；代价是阅读时要理解这些组合（第 8 章给了状态表）。
- 指针字段（`cfg.map`、`query.data`）都是借用，**生命周期由应用保证**；库不复制数据。

### 6.2 配置 `mb_cfg_t`

| 字段 | 必填 | 说明 |
|---|---|---|
| `mode` | 是 | `MB_MODE_SLAVE` / `MB_MODE_MASTER` |
| `write` | 是 | 同步发送；返回 0 成功，非 0 记为 `MB_ERR_TRANSPORT` |
| `set_tx` | 否 | RS-485 方向；`true`=发送，`false`=接收 |
| `millis` | 是 | 单调毫秒时钟，允许回绕 |
| `user` | 否 | 传给上述回调的上下文指针 |
| `slave_id` | 从站必填 | 1–247；0/大于 247 初始化失败 |
| `map` | 从站必填 | 至少一个区域有存储，否则初始化失败 |
| `t35_ms` | 否 | 0 表示用 `MB_T35_MS_DEFAULT` |
| `timeout_ms` | 否 | 0 表示用 `MB_TIMEOUT_MS_DEFAULT` |

`mb_init()` 会校验这些条件并**复制**配置（`map` 指针仍借用），失败统一返回 `MB_ERR_BAD_CONFIG`。

### 6.3 数据映射 `mb_map_t` / `mb_region_t`

```c
typedef struct mb_region{
    uint16_t *data;   /* NULL = 该区域不存在 */
    uint16_t  start;  /* 该区域第一个协议的地址（位区域单位是位） */
    uint16_t  count;  /* data[] 中 uint16_t 的个数 */
} mb_region_t;
```

关键语义：**`count` 永远是"字"的数量**。

- 寄存器区域：可寻址范围 = `count` 个寄存器；
- 位区域（线圈/离散输入）：每个字装 16 位，可寻址范围 = `count * 16` 个位。

地址校验公式（`mb_frame_validate_request()`）：

```c
span = (位区域) ? region->count * 16 : region->count;
if (addr < region->start ||
    (uint32_t)addr + quantity > (uint32_t)region->start + span)
        -> MB_EXC_ADDR_RANGE;
```

`mb_map_shared()` 是"经典单内存模型"：把四个区域都指向同一个数组、`start` 都为 0。很多小型设备就一个寄存器数组，线圈和寄存器共用字，省内存也符合老式 PLC 的行为。

```c
static uint16_t regs[10];
mb_map_t map;
mb_map_shared(&map, regs, 10);
/* coils/discrete/input/holding 都指向 regs，位区域可用 160 个位 */
```

### 6.4 主站查询 `mb_query_t`

| 字段 | 读操作 | 写操作 |
|---|---|---|
| `slave_id` | 1–247 | 1–247（不能用 0） |
| `fc` | 1/2/3/4 | 5/6/15/16 |
| `addr` | 起始地址 | 起始地址 |
| `count` | 读取数量 | FC5/6 忽略（取值来自 `data[0]`）；FC15/16 为数量 |
| `data` | **接收缓冲区**，容量按 count 决定 | 待写数据来源 |

`data` 的容量约定：

- FC3/4：至少 `count` 个 `uint16_t`；
- FC1/2：至少 `(count + 15)/16` 个 `uint16_t`（位按字打包）；
- FC15：至少 `(count + 15)/16` 个 `uint16_t`（LSB 对应最小地址）；
- FC16：至少 `count` 个 `uint16_t`；
- FC5/6：`data[0]` 为取值（FC5 非零即 ON）。

缓冲区在 `mb_master_done()` 取走结果之前必须有效——库只保存指针。

### 6.5 错误枚举 `mb_err_t`

| 值 | 名称 | 分类 | 含义 |
|---|---|---|---|
| 0 | `MB_OK` | OK | 成功 |
| 1 | `MB_EXC_FUNC_CODE` | PROTO_EXC | 非法功能 |
| 2 | `MB_EXC_ADDR_RANGE` | PROTO_EXC | 非法地址 |
| 3 | `MB_EXC_REGS_QUANT` | PROTO_EXC | 非法数量/取值 |
| 4 | `MB_EXC_EXECUTE` | PROTO_EXC | 从站故障 |
| 10 | `MB_ERR_NOT_MASTER` | USAGE | 从站调主站 API |
| 11 | `MB_ERR_POLLING` | USAGE | 上一笔结果未取走 |
| 12 | `MB_ERR_BAD_CONFIG` | CONFIG | 初始化配置非法 |
| 13 | `MB_ERR_NO_DATA` | USAGE | 缺少数据缓冲区 |
| 14 | `MB_ERR_BAD_ROLE_ID` | CONFIG | 从站 ID/广播地址非法 |
| 15 | `MB_ERR_BAD_SLAVE_ID` | USAGE | 目标地址超 1–247 |
| 16 | `MB_ERR_BAD_FC` | USAGE | 不支持的功能码 |
| 20 | `MB_ERR_BUFF_OVERFLOW` | COMM | 接收溢出 |
| 21 | `MB_ERR_BAD_CRC` | COMM | CRC 错 |
| 22 | `MB_ERR_EXCEPTION` | COMM | 收到异常应答 |
| 23 | `MB_ERR_BAD_SIZE` | COMM | 帧长/内容不一致 |
| 24 | `MB_ERR_TIME_OUT` | COMM | 查询超时 |
| 25 | `MB_ERR_TRANSPORT` | COMM | 发送失败 |

**为什么 1–4 直接复用异常码？** 因为从站最终要填进异常响应的就是这几个字节，省一次映射，也让日志和线上值一致。其余值从 10 开始，保持稳定，便于应用持久化/统计。

---

## 第 7 章 模块详细设计

### 7.1 CRC 与字节工具（`src/core/crc.c`）

两个函数：

- `mb_crc16(buf, len)`：第 2 章算法；
- `mb_word(hi, lo)`：`(hi<<8)|lo`，把线上大端两字节拼成 16 位。

这一层没有状态、没有依赖，是纯函数，最容易单元测试。测试向量见 2.3 节。

### 7.2 数据映射（`src/core/map.c`）

职责：把功能码映射到数据区、把地址映射到存储。

```c
mb_area_t mb_area_for_fc(uint8_t fc){
    switch (fc){
    case MB_FC_READ_COILS:
    case MB_FC_WRITE_COIL:
    case MB_FC_WRITE_COILS:      return MB_AREA_COILS;
    case MB_FC_READ_DISCRETE_INPUTS: return MB_AREA_DISCRETE;
    case MB_FC_READ_INPUT_REGS:  return MB_AREA_INPUT;
    default:                     return MB_AREA_HOLDING;
    }
}
```

`mb_map_region(map, area)`：

- `map == NULL` 时返回一个静态的空区域（`data == NULL`），避免到处判空；
- 区域不存在时，上层会把请求判为 `MB_EXC_ADDR_RANGE`。

`mb_map_has_any()` 用于初始化校验：从站至少要挂一个区域，否则没有任何数据可服务。

位与字的换算规则集中在这里的语义约定上，具体位操作在 `func.c`：

- 位地址 `addr` → 字下标 `(addr - start) / 16`
- 位位置 `(addr - start) % 16`
- LSB 对应最小地址。

### 7.3 帧层（`src/core/frame.c`）

这是协议正确性的核心，414 行，分成 6 组函数。

**字段位置常量**（`mb_core.h`）：

```
ID=0  FUNC=1  ADD_HI=2  ADD_LO=3  NB_HI=4  NB_LO=5  BYTE_CNT=6
```

**长度常量**：

| 常量 | 值 | 含义 |
|---|---|---|
| `MB_REQ_MIN_LEN` | 8 | 最短请求：地址+FC+地址2+数量2+CRC2 |
| `MB_MULTI_WRITE_MIN_LEN` | 10 | 多写请求最短：多一个字节数字段 + 至少 1 字节载荷 |
| `MB_READ_ACK_MIN_LEN` | 5 | 读应答最短：地址+FC+字节数+CRC2 |
| `MB_F_RESPONSE_SIZE` | 6 | 写应答回显（不含 CRC） |
| `MB_F_EXCEPTION_SIZE` | 3 | 异常应答（不含 CRC） |

#### 7.3.1 封 CRC：`mb_frame_seal()`

**统一约定：所有构造/改写函数只写内容、更新 `len`，CRC 由调用方统一追加一次。**

```c
crc = mb_crc16(f->buf, f->len);
f->buf[f->len]     = crc & 0xFF;   /* 低字节先 */
f->buf[f->len + 1] = crc >> 8;
f->len += 2;
```

为什么要统一？如果在构造函数里封一次、引擎里再封一次，同一帧会被盖两遍 CRC，整帧失效。这是协议库里非常常见的坑，本库用"构造与封尾分离"从结构上避免。

边界保护：`len + 2 > MB_MAX_FRAME` 时直接返回、不写越界。

#### 7.3.2 校验请求：`mb_frame_validate_request()`

这是从站最重要的函数。它返回三类结果，决定后续动作：

- `MB_OK`：合法，继续执行；
- `MB_EXC_*`（1–4）：协议异常，**回异常帧**；
- `MB_ERR_*`（CRC/长度）：链路错误，**保持静默**。

处理顺序（每一步失败就返回）：

1. **长度下限**：少于 8 字节 → `MB_ERR_BAD_SIZE`；
2. **CRC**：`mb_frame_crc_ok()` 失败 → `MB_ERR_BAD_CRC`；
3. **按功能码核对帧长**：
   - 读/单写：整帧必须正好 8 字节（含 CRC）；
   - 多写：至少 10 字节，且总长必须等于 `9 + byte_count`；
   - 其他功能码 → `MB_EXC_FUNC_CODE`；
4. **数量/取值合法性**：
   - FC1/2：1–2000；
   - FC3/4：1–125；
   - FC5：值必须是 `0xFF00` 或 `0x0000`；
   - FC15：1–1968，且 `(count+7)/8 == byte_count`；
   - FC16：1–123，且 `count*2 == byte_count`；
   - 非法 → `MB_EXC_REGS_QUANT`；
5. **地址范围**：
   - 区域 `data == NULL` → `MB_EXC_ADDR_RANGE`；
   - `addr < start` → 异常；
   - `addr + quantity > start + span` → 异常；
   - 位区域 `span = count * 16`，寄存器区域 `span = count`。

注意 FC5/FC6 的"数量"字段实际上放的是取值，所以计算实际覆盖数量时用 `quantity = 1`：

```c
quantity = (fc == MB_FC_WRITE_COIL || fc == MB_FC_WRITE_REG) ? 1 : count;
```

设计要点：**先做便宜的检查（长度、CRC），再做语义检查**，避免对垃圾数据做复杂解析。

#### 7.3.3 校验应答：`mb_frame_validate_answer()`

主站侧，检查从站回来的帧：

- 最短 5 字节、CRC 正确；
- 功能码最高位为 1 → 异常应答：长度必须正好 5（3 + CRC），异常码必须在 1–4，否则 `MB_ERR_BAD_SIZE`；合法则返回 `MB_ERR_EXCEPTION`；
- 读功能码：第 3 字节 `byte_count` 不能为 0，且整帧长度必须 `5 + byte_count`；
- 写功能码：长度必须正好 8（6 + CRC）；
- 其他功能码 → `MB_EXC_FUNC_CODE`。

注意主站这里不直接判断"是不是我发的功能码/数量"——那是 `master.c` 的职责，因为它需要对照在途查询。

#### 7.3.4 构造异常帧：`mb_frame_build_exception()`

```c
f->buf[MB_F_FUNC]   |= 0x80;          /* 功能码最高位置 1 */
f->buf[MB_F_ADD_HI]  = exception_byte; /* 第 3 字节放异常码 */
f->len               = 3;              /* CRC 由 seal 补 */
```

它直接在收到的请求帧上改写，不分配新缓冲。调用前提：请求帧至少有 3 字节（校验流程已保证）。

#### 7.3.5 构造查询：`mb_frame_build_query()`

主站把 `mb_query_t` 序列化成请求帧。检查顺序：

1. `slave_id == 0` → `MB_ERR_BAD_ROLE_ID`（拒绝广播）；
2. `slave_id > 247` → `MB_ERR_BAD_SLAVE_ID`；
3. `data == NULL` → `MB_ERR_NO_DATA`；
4. FC5/FC6 的取值从 `data[0]` 换算（FC5 非零 → `0xFF00`）；
5. 各功能码数量上限；
6. 写前 6 字节（地址、FC、addr、count/取值）；
7. FC15 按 `(count+7)/8` 打包位图，FC16 按 `count*2` 打包寄存器值；
8. 不封 CRC，返回 `MB_OK`。

FC15 打包示例（`func` 里也遵循同样的 LSB-first）：

```c
for (i = 0; i < byte_count; i++)
    for (bit = 0; bit < 8; bit++){
        coil = i * 8 + bit;
        if (coil >= count) break;
        if (q->data[coil / 16] & (1u << (coil % 16)))
            value |= (1u << bit);
    }
```

#### 7.3.6 解码应答：`mb_frame_decode_answer()`

主站收到读应答后把载荷搬进 `query.data`：

- 读位（FC1/2）：字节流按 LSB 展开到 `uint16_t` 数组，`byte i` 落在字 `i/2`、偏移 `(i%2)*8`；
- 读寄存器（FC3/4）：每两字节大端拼成字，先检查 `byte_count` 是偶数、且 `words <= dst_words`；
- 写应答：没有数据要取，直接 `MB_OK`。

容量检查在这里做，防止从站返回超过应用缓冲区的数据（虽然正常从站不会）。

### 7.4 功能码执行（`src/core/func.c`）

**前置条件：请求已通过 `validate_request()`**。因此这里可以直接信任地址、数量、帧长，不做重复校验——这是"校验与执行分离"的职责划分。

#### 7.4.1 位操作

```c
static bool mb_bit_get(region, addr){
    index = addr - region->start;
    return region->data[index / 16] & (1u << (index % 16));
}

static void mb_bit_set(region, addr, on){
    mask = 1u << ((addr - region->start) % 16);
    ...
}
```

地址已经由校验函数保证在 `[start, start + count*16)` 内，所以这里不做边界判断。

#### 7.4.2 读应答

- `mb_read_bits()`：`byte_count = (count+7)/8`，逐位取、按 LSB 打包；写入 `buf[2]`（字节数）和 `len = 3 + byte_count`；
- `mb_read_regs()`：每个寄存器高字节在前，写入 `buf[2] = count*2` 和 `len = 3 + count*2`。

注意：**帧的前两字节（从站 ID、功能码）保持不变**，所以"构造应答"只是在原请求帧上改数据区。

#### 7.4.3 写操作

| FC | 执行 | 非广播应答 |
|---|---|---|
| 5 | `mb_bit_set(region, addr, count == 0xFF00)` | `mb_echo_head()`：`len = 6` |
| 6 | `region->data[addr - start] = count` | `len = 6` |
| 15 | 逐位从 `buf[7 + i/8]` 取 bit `i%8`，写入 `addr+i` | `len = 6` |
| 16 | 逐字从 `buf[7 + i*2]` 拼大端，写入 `addr+i` | `len = 6` |

`mb_echo_head()` 非常巧妙：写应答的前 6 字节（地址、FC、addr、count/取值）**和请求完全一样**，所以不需要重新构造，只要把长度截到 6 再封 CRC 即可。

#### 7.4.4 广播语义

`mb_frame_process_request(f, map, broadcast)` 的 `broadcast` 参数决定"写执行后要不要组应答"：

- 写操作**无条件执行**（广播写要生效）；
- `broadcast == true` 时不改写成应答，调用方直接不发送；
- 读操作在广播时不产生应答（广播读无意义）。

### 7.5 从站引擎与定帧（`src/engine/engine.c`）

#### 7.5.1 初始化：`mb_init()`

校验顺序：

1. 指针非空；
2. `write`、`millis` 必须提供；
3. `mode` 必须是合法值；
4. 从站模式：`slave_id` 必须在 1–247；`map` 至少有一个区域有 `data`；
5. `t35_ms`/`timeout_ms` 为 0 时填默认值（5 / 1000）；
6. 清零实例并复制配置。

任何失败都走 `MB_FAIL(MB_ERR_BAD_CONFIG)`，同时触发错误钩子。

#### 7.5.2 接收：`mb_rx()`

```c
mb->rx_last_ms = millis();          /* 每批字节更新一次时间戳 */
for (each byte){
    if (rx_len >= MB_MAX_FRAME)
        rx_overflow = true;          /* 只置标志，继续吞字节 */
    else
        rx[rx_len++] = byte;
}
```

设计取舍：

- **每批字节只取一次时钟**，而不是每字节一次，减少 `millis()` 调用；
- **溢出时不立即丢弃**，因为此时不知道帧边界；继续吞掉剩余字节，等 T3.5 静默后整帧丢弃。若在这里截断，下一帧的边界会错位。

#### 7.5.3 定帧：`mb_engine_freeze()`

```c
if (rx_len == 0) return;
if (now - rx_last_ms < t35_ms) return;   /* 无符号差，回绕安全 */

if (rx_overflow){
    MB_REPORT(mb, MB_ERR_BUFF_OVERFLOW);
    rx_overflow = false;
} else {
    memcpy(work.buf, rx, rx_len);
    work.len = rx_len;
    frame_ready = true;
    in_count++;
}
rx_len = 0;
```

只有 `mb_poll()` 调用频率足够高，T3.5 才能正确工作。建议主循环 ≤1 ms 调一次，或在定时器回调里调。

#### 7.5.4 从站主流程：`mb_engine_slave()`

```mermaid
flowchart TD
    A[帧已定] --> B{ID == 自己 或 0?}
    B -- 否 --> Z[静默丢弃]
    B -- 是 --> C[validate_request]
    C --> D{结果?}
    D -- 协议异常 --> E{广播?}
    E -- 是 --> Z
    E -- 否 --> F[build_exception]
    D -- 链路错误 --> G[记错误, 静默]
    D -- OK --> H[process_request]
    H --> I{广播?}
    I -- 是 --> Z
    I -- 否 --> J[封 CRC]
    F --> J
    J --> K[set_tx true → write → set_tx false]
    K --> L[out_count++]
```

要点：

- **先按 ID 过滤**：`id != slave_id && id != 0` 直接丢，连 CRC 都不算。这节省了总线其他从站通信时的 CPU。
- **语义非法但帧格式正确的请求要回异常帧**，但广播的非法请求不回（规范要求广播不应答）。
- **链路错误（CRC/长度）绝不应答**，只记录统计，等主站超时。
- **RS-485 方向**：`set_tx(true)` → `write()` → `set_tx(false)`。`write()` 必须同步到最后一个字节真正发完（见移植章）。
- 发送失败记 `MB_ERR_TRANSPORT`，但 `out_count` 仍然增加（它统计"尝试发送的帧数"）。
- `in_count` 在 `freeze` 时就已经增加，包含发给其他从站的帧和校验失败的帧；它是"总线活动计数"，不是"有效请求计数"。

### 7.6 主站状态机（`src/engine/master.c`）

#### 7.6.1 状态变量

| 变量 | 含义 |
|---|---|
| `waiting` | 已发出查询，等待应答/超时 |
| `has_result` | 有结果，等待 `mb_master_done()` 取走 |
| `result` | 结果码（`MB_OK` / 异常 / 超时等） |
| `deadline` | `send` 时刻 + `timeout_ms` |
| `query` | 在途查询的副本（`data` 指针借用） |

状态只有三种组合：

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAITING: mb_master_send()
    WAITING --> RESULT_READY: 收到合法应答
    WAITING --> RESULT_READY: 超时
    RESULT_READY --> IDLE: mb_master_done()
    RESULT_READY --> RESULT_READY: mb_master_send() 被拒绝(MB_ERR_POLLING)
```

#### 7.6.2 发起查询：`mb_master_send()`

流程：

1. 不是主站 → `MB_ERR_NOT_MASTER`；
2. `waiting || has_result` → `MB_ERR_POLLING`（上一笔没结束/没取走）；
3. `mb_frame_build_query()` 做参数与长度校验；
4. `mb_frame_seal()` 加 CRC；
5. 保存 `query`（浅拷贝）、清结果、置 `waiting`；
6. `deadline = now + timeout_ms`；
7. `set_tx(true)` → `write()` → `set_tx(false)`；
8. 发送失败：`waiting = false`，返回 `MB_ERR_TRANSPORT`；成功：`out_count++`。

注意：`deadline` 在发送**之前**设置，包含发送耗时；对慢速链路（如 1200 bps）超时要留足余量。

#### 7.6.3 取结果：`mb_master_done()`

```c
if (!has_result) return false;
if (err) *err = result;
has_result = false;
return true;
```

**结果是"消费式"的**：取走一次就没了，之后才能发下一笔查询。应用必须先把 `data` 拷走/用完再做下一笔。

#### 7.6.4 每轮推进：`mb_engine_master_poll()`

只做超时检查：

```c
if ((uint32_t)(now - deadline) < 0x80000000u) {  /* now >= deadline */
    waiting = false;
    result = MB_ERR_TIME_OUT;
    has_result = true;
}
```

用无符号差与 `0x80000000` 比较，是为了在 `millis()` 回绕（约 49.7 天）时仍然正确。这是嵌入式时间比较的标准写法。

#### 7.6.5 处理应答：`mb_engine_master_frame()`

只有 `waiting` 时处理，否则当噪声丢弃。步骤：

1. **ID 必须等于 `query.slave_id`**，否则丢；
2. `mb_frame_validate_answer()`：
   - `MB_ERR_EXCEPTION` → `waiting=false`，结果 `MB_ERR_EXCEPTION`（异常应答是一个确定的结果，不等超时）；
   - 其他错误（CRC/长度/未知 FC）→ **记错误、继续等**，由超时兜底；
3. 功能码必须与查询一致（去掉异常位后比较）；
4. **读应答**：
   - 字节数必须等于期望值（FC1/2：`(count+7)/8`；FC3/4：`count*2`）；
   - 位读按 `(count+15)/16` 个字解码，寄存器读按 `count` 个字解码；
5. **写应答**：
   - 回显地址必须等于查询地址；
   - FC15/16 回显数量必须等于查询 `count`；
   - FC5/6 回显取值必须等于查询值（FC5 先把 `data[0]` 换算成 FF00/0000）；
6. 全部通过 → `waiting=false; result=MB_OK; has_result=true`。

设计要点：**收到坏帧不立即失败**，而是继续等，因为总线上可能有噪声帧、其他从站的应答混入；最终由超时给出确定的失败结果。这种"宽容接收、超时兜底"是 RTU 的常规做法。

### 7.7 错误模型（`src/error/modbus_error.c`）

#### 7.7.1 分类函数

`mb_err_classify()` 把错误映射为四种处理策略：

| 分类 | 错误 | 从站动作 | 主站动作 |
|---|---|---|---|
| `OK` | `MB_OK` | 正常执行 | 正常完成 |
| `PROTO_EXC` | 1–4 | 回异常帧（广播除外） | 收到异常码 → 结果 `MB_ERR_EXCEPTION` |
| `COMM` | 20–25 | 静默、计数 | 继续等/超时/结果失败 |
| `USAGE` | 10、11、13、15、16 | 应用误用，返回值处理 | 同左 |
| `CONFIG` | 12、14 | 初始化/配置失败 | 同左 |

#### 7.7.2 异常字节

`mb_err_exception_byte(err)`：仅 `PROTO_EXC` 返回 1–4，其他返回 0（表示"不要组异常帧"）。这让引擎层的分支非常干净：

```c
if (mb_err_classify(err) == MB_CLASS_PROTO_EXC)
    mb_frame_build_exception(&mb->work, mb_err_exception_byte(err));
```

#### 7.7.3 上报与钩子

- `mb_err_set_hook(hook)`：安装全局诊断回调（传入 NULL 移除）；
- `MB_REPORT(inst, err)`：写 `last_error`、`err_count++`、通知钩子；
- `MB_FAIL(err)`：配置类错误，只通知钩子，不写实例统计；
- `mb_err_str()`：稳定的可读字符串，适合日志。

钩子是全局的（不是每实例），适合调试时统一打印；多实例产品可以改成在 cfg 里挂回调，这是可选扩展。

### 7.8 内存传输（`src/port/memory.c`）

`mb_memory_t` 实现三个回调：

- `mb_memory_write()`：把发送的字节拷进 `buf[]`，并 **直接调用对端的 `mb_rx()`**——相当于把两个实例用一根零延迟的线接起来；
- `mb_memory_set_tx()`：记录当前方向；
- `mb_memory_init(m, peer)`：绑定对端。

这个模块不属于协议内核，只在测试/仿真里用；它把"硬件"抽象成了内存，让主从回环测试完全不需要串口。这也是本库可测试性设计的关键：**协议核心不依赖任何物理层，物理层可以被完全替换**。

---

## 第 8 章 状态机与错误矩阵

### 8.1 从站隐式状态机

本库没有显式 `enum state`，状态由字段组合表示：

| 状态 | 判定条件 | 行为 |
|---|---|---|
| IDLE | `rx_len == 0 && !frame_ready` | 等待字节 |
| RECEIVING | `rx_len > 0`（且未到 T3.5） | `mb_rx` 继续累积 |
| FRAME_READY | `frame_ready == true` | `mb_poll` 本轮处理 |
| PROCESSING | 在 `mb_engine_slave()` 内 | 校验/执行/组帧 |
| RESPONDING | 调用 `write()` 期间 | 方向切换、发送 |
| DROPPING | `rx_overflow == true` 且静默到期 | 整帧丢弃并计数 |

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> RECEIVING: mb_rx(字节)
    RECEIVING --> RECEIVING: 继续收到字节
    RECEIVING --> FRAME_READY: T3.5 静默
    RECEIVING --> DROPPING: 溢出且静默
    FRAME_READY --> RESPONDING: 合法请求
    FRAME_READY --> IDLE: ID 不匹配/链路错误/广播
    DROPPING --> IDLE: 丢弃整帧
    RESPONDING --> IDLE: 发送完成
```

### 8.2 错误处理矩阵

从站收到请求后的完整决策：

| 情况 | 判定 | 从站动作 | 是否回应 | 统计 |
|---|---|---|---|---|
| 地址不是自己且不是 0 | ID 过滤 | 丢弃 | 否 | 无 |
| 帧太短 | `BAD_SIZE` | 丢弃 | 否 | `err_count++` |
| CRC 错 | `BAD_CRC` | 丢弃 | 否 | `err_count++` |
| 功能码不支持 | `EXC_FUNC_CODE` | 异常帧 | 广播否；否则是 | 不计数（协议异常） |
| 数量/取值非法 | `EXC_REGS_QUANT` | 异常帧 | 同上 | 不计数 |
| 地址越界/区域空 | `EXC_ADDR_RANGE` | 异常帧 | 同上 | 不计数 |
| 合法读 | `OK` | 组读应答 | 是 | `out_count++` |
| 合法写到单播 | `OK` | 写 + 回显 | 是 | `out_count++` |
| 合法写到广播 | `OK` | 只写 | 否 | 无 |
| 超长帧 | `BUFF_OVERFLOW` | 整帧丢弃 | 否 | `err_count++` |

主站收到帧后的完整决策：

| 情况 | 判定 | 动作 |
|---|---|---|
| 不在等待 | `!waiting` | 丢弃（噪声） |
| ID 不匹配 | 非目标从站 | 丢弃 |
| CRC/长度错误 | `COMM` | 记错误，继续等 → 超时 |
| 异常应答 | `MB_ERR_EXCEPTION` | 立即完成，结果异常 |
| FC 与查询不符 | `BAD_SIZE` | 记错误，继续等 |
| 读字节数不符 | `BAD_SIZE` | 记错误，继续等 |
| 写回显不符 | `BAD_SIZE` | 记错误，继续等 |
| 全部匹配 | `OK` | 完成，`has_result = true` |
| 超时 | `TIME_OUT` | 完成，结果超时 |

---

## 第 9 章 API 使用与移植指南

### 9.1 从站完整示例

```c
#include <modbus/modbus.h>

static mb_t     mb;
static mb_map_t map;
static uint16_t holding[10];

/* --- 移植层：由应用实现 --- */
static int uart_write(void *user, const uint8_t *buf, uint16_t len){
    /* 必须同步等待最后一个字节移出（UART TC），返回 0 表示成功 */
    return uart_send_blocking(user, buf, len) ? 0 : -1;
}

static void uart_set_tx(void *user, bool tx){
    /* RS-485 DE/RE，可为 NULL */
    gpio_write(RS485_DE, tx);
}

static uint32_t tick_ms(void *user){
    return HAL_GetTick();   /* 单调、可回绕 */
}

void slave_init(void){
    mb_map_shared(&map, holding, 10);

    mb_cfg_t cfg = {
        .mode     = MB_MODE_SLAVE,
        .write    = uart_write,
        .set_tx   = uart_set_tx,
        .millis   = tick_ms,
        .user     = &uart,
        .slave_id = 1,
        .map      = &map,
        .t35_ms   = 2,      /* 115200 bps，建议 2 ms */
    };
    mb_init(&mb, &cfg);
}

/* UART 中断 / DMA 回调 / 轮询，任何路径都可以 */
void on_uart_rx(const uint8_t *data, uint16_t len){
    mb_rx(&mb, data, len);
}

void main_loop(void){
    for (;;){
        mb_poll(&mb);
        /* 其他任务 */
    }
}
```

### 9.2 主站完整示例

```c
static mb_t mb;

void master_init(void){
    mb_cfg_t cfg = {
        .mode     = MB_MODE_MASTER,
        .write    = uart_write,
        .set_tx   = uart_set_tx,
        .millis   = tick_ms,
        .user     = &uart,
        .timeout_ms = 200,
    };
    mb_init(&mb, &cfg);
}

/* 同步风格封装：阻塞到结果（适合简单应用） */
bool read_regs(uint8_t slave, uint16_t addr, uint16_t count,
               uint16_t *out, mb_err_t *err){
    mb_query_t q = {
        .slave_id = slave,
        .fc       = MB_FC_READ_HOLDING_REGS,
        .addr     = addr,
        .count    = count,
        .data     = out,
    };

    if (mb_master_send(&mb, &q) != MB_OK)
        return false;

    for (;;){
        mb_poll(&mb);
        if (mb_master_done(&mb, err))
            return *err == MB_OK;
    }
}
```

> 注意：`read_regs()` 里的忙等只是为了示例简单。产品代码应把 `mb_poll()` 放进主循环，用状态机驱动查询，避免阻塞其他任务。

### 9.3 移植清单

1. **实现两个必需回调**：`write`、`millis`；RS-485 还需要 `set_tx`。
2. **`write()` 的语义**：调用返回时，帧的最后一个字节必须已经**真正移出 UART**（查询 TC 标志），否则 `set_tx(false)` 会截断尾部。如果使用 DMA，要在 DMA 完成 + TC 之后再返回。
3. **`millis()` 的语义**：单调递增，允许 32 位回绕；分辨率建议 ≤ `t35_ms / 2`。
4. **接收路径**：把收到的每个字节块交给 `mb_rx()`；可以在中断里调用（它只做拷贝和一次 `millis()`），但 `mb_poll()` 不要和 `mb_rx()` 并发。
5. **并发约束**：一个实例只能在一个上下文里使用。若 `mb_rx()` 在中断、`mb_poll()` 在主循环，必须在 `mb_poll()` 前后关闭接收中断，或者把 `mb_rx()` 也放到同一上下文。
6. **T3.5 选择**：≤19200 bps 用默认 5 ms；高速率设 2 ms；确保 `mb_poll()` 调用间隔明显小于 T3.5。
7. **缓冲区**：`MB_MAX_FRAME` 至少 32，默认 256 覆盖规范最大值；RAM 紧张可以减小，但必须 ≥ 实际最大帧。
8. **RS-485 方向时序**：`set_tx(true)` → 发送 → 等 TC → `set_tx(false)`；接收使能要在发送前关闭，避免自己听到自己。

### 9.4 RS-485 方向控制细节

```mermaid
sequenceDiagram
    participant CPU
    participant UART
    participant RS485 as RS-485 收发器
    CPU->>RS485: DE=1 (发送)
    CPU->>UART: 写数据到 TX
    UART->>RS485: 逐位发送
    Note over UART: 最后一字节移出 (TC=1)
    CPU->>RS485: DE=0 (接收)
```

常见错误：写完 TX FIFO 就切回接收，导致最后 1–2 个字节被截断，CRC 校验失败。正确做法是等 TC（Transmission Complete），而不是 TXE（TX Empty）。

---

## 第 10 章 测试设计

### 10.1 分层测试策略

| 层 | 测试方式 | 依赖 |
|---|---|---|
| core（crc/map/frame/func） | 纯函数单测，直接调用私有接口 | 无 |
| engine 从站 | 内存回环 + 假时钟 | `mb_memory_t` |
| engine 主站 | 内存回环 + 假时钟 + 故障注入 | `mb_memory_t` |
| 真实串口/RS-485 | 板端自测（STM32F407VE） | 硬件 |

### 10.2 宿主测试用例（`tests/test_modbus.c`）

| 用例 | 验证内容 |
|---|---|
| `test_crc` | 标准向量 `11 03 006B 0003 → 0x8776`、应答/异常向量、CRC 余数为 0、坏 CRC 检测 |
| `test_frame_build` | 读/写查询序列化、字节序、FC5 取值、FC16 字节数、构造阶段不含 CRC |
| `test_validate_request` | 长度、CRC、未知 FC、数量越界、地址越界、空区域 |
| `test_func_execute` | FC3/1/6/5/15/16 的执行与就地应答 |
| `test_loopback_registers` | 主从内存回环：FC6/3/16 |
| `test_loopback_coils` | 主从内存回环：FC5/1/15 |
| `test_exception_reply` | 越界请求 → 异常帧，CRC 自洽 |
| `test_silent_on_bad_crc` | CRC 错 → 从站静默、错误计数 |
| `test_broadcast` | 广播写生效、不应答；主站拒绝广播 |
| `test_timeout` | 对端不存在 → `MB_ERR_TIME_OUT` |
| `test_error_model` | 分类、异常字节、字符串 |
| `test_init_validation` | 配置校验：回调/模式/ID/map |
| `test_stats_and_hook` | 统计计数与钩子触发 |

### 10.3 测试基建：假时钟 + 内存回环

`tests/test_modbus.c` 里维护一个全局毫秒计数器 `g_now`，`now_ms()` 回调直接返回它；测试代码通过递增 `g_now` 推进时间，从而**确定性地**触发 T3.5、超时等时序，不依赖 `sleep()`：

```c
static uint32_t g_now;

static uint32_t now_ms(void *user){
    (void)user;
    return g_now;
}

/* 推进若干轮：每轮把时钟推过 T3.5，两侧各跑一次状态机 */
static void pump(bus_t *b, int rounds){
    for (int i = 0; i < rounds; i++){
        g_now += 10u;
        mb_poll(&b->slave);
        mb_poll(&b->master);
    }
}
```

`bus_init()` 故意把 `g_now` 初始化为 1000 而不是 0，用来验证"时钟起点不影响判帧"；超时用例则直接 `g_now += 1001` 越过默认的 1000 ms。内存回环把主站的 `write()` 直接转给从站的 `mb_rx()`，`pump()` 让从站定帧并把应答送回主站。

这种设计的价值：**协议逻辑的测试与真实时间、真实串口完全解耦**，CI 里可以毫秒级跑完全部用例。

### 10.4 板端测试（`tests/stm32f407ve/`）

独立交叉编译工程，零厂商依赖（手写寄存器/启动文件），17 个用例：

| # | 用例 | 是否需要接线 |
|---|---|---|
| 1–3 | 时钟、SysTick、临界区 | 否 |
| 4 | CRC 标准向量 | 否 |
| 5–10 | 协议内存回环 FC1/3/5/6/15/16 | 否 |
| 11–14 | 异常应答、广播、CRC 坏静默、主站超时 | 否 |
| 15 | RS-485 DE 方向 | 否 |
| 16 | 统计与钩子（收发计数、全局诊断回调） | 否 |
| 17 | 真实 UART 自环（PA9–PA10 跳线） | **是** |

上板前必须确认：HSE 晶振频率与 `BSP_HSE_HZ` 一致、自环时断开 USB-TTL 的 TX（避免两个推挽输出对驱）、从 `0x08000000` 启动（否则补 `SCB->VTOR`）。

### 10.5 建议补充的边界测试

现有测试已覆盖主路径，生产前建议再补：

- 每个 FC 的**最小/最大数量**边界（0、1、上限、上限+1）；
- `start` 非 0 的区域地址映射；
- 位区域跨字的读写（如地址 15、16、31）；
- 32 位 `millis` 回绕时的 T3.5 与超时；
- `MB_MAX_FRAME` 恰好的 256 字节帧与 257 字节溢出帧；
- 随机帧模糊测试（CRC 随机破坏、长度截断）；
- 多从站地址过滤（总线上有别的 ID 的流量）；
- 发送回调返回失败时的状态一致性；
- 主站在等待中收到其他从站的应答（应丢弃）。

---

## 第 11 章 从零实现路线

如果要从空目录自己写一遍，建议按下面顺序推进，每一步都有可验证的产出：

### 阶段 0：定义边界

- 写清目标/非目标、API 草案、错误码、配置宏；
- 确定"回调 + millis"的移植接口；
- 产出：`modbus.h` 骨架（类型、函数声明），能编译通过。

### 阶段 1：CRC 与字节工具

- 实现 `mb_crc16`、`mb_word`；
- 用标准向量 `11 03 00 6B 00 03 → 0x8776` 验证；
- 验收：3 个测试向量通过，CRC 余数为 0。

### 阶段 2：内存映射

- 定义 `mb_region_t`/`mb_map_t`，实现 `mb_area_for_fc`、`mb_map_region`、`mb_map_has_any`、`mb_map_shared`；
- 验收：四个区域解析正确，位区域跨字换算正确。

### 阶段 3：帧构造与校验

- 字段偏移常量、长度常量；
- `mb_frame_seal`、`mb_frame_build_query`、`mb_frame_validate_request`、`mb_frame_validate_answer`、`mb_frame_build_exception`、`mb_frame_decode_answer`；
- 验收：用真实十六进制帧测试读/写/异常/坏 CRC/越界。

### 阶段 4：功能码执行

- 位读写原语、FC1/2/3/4 组应答、FC5/6/15/16 执行与回显；
- 验收：内存回环下六个功能码全部正确。

### 阶段 5：从站引擎

- `mb_init` 配置校验；
- `mb_rx` 缓冲、溢出标志；
- `mb_engine_freeze` T3.5 定帧；
- `mb_engine_slave` ID 过滤、异常/静默分支、方向控制；
- 验收：假时钟下能对一帧请求产生正确应答；坏 CRC 静默；广播不应答。

### 阶段 6：主站引擎

- `mb_master_send`、`mb_master_busy`、`mb_master_done`；
- 超时（回绕安全）；
- 应答校验（ID、异常、FC、字节数、回显）；
- 验收：内存回环读/写成功；对端缺失超时；异常应答映射正确。

### 阶段 7：错误模型

- 错误枚举、分类、异常字节、钩子、统计宏；
- 验收：每类错误走对应分支，统计计数正确。

### 阶段 8：测试与移植

- 内存传输模块、宿主测试、板端自测；
- 验收：CTest 全过；目标板上 16 个免接线用例通过；接跳线后 #17 通过。

### 阶段 9：收尾

- `-Werror` 零告警；
- README/API 文档；
- 可选：重试、扩展 FC、RTU over TCP。

---

## 第 12 章 调试清单与扩展方向

### 12.1 常见故障与定位

| 现象 | 最可能原因 | 检查 |
|---|---|---|
| 主站总是超时 | CRC 字节序反、波特率/校验位不一致 | 抓帧对 CRC 表；确认 8N1/8E1 |
| 从站不应答但帧正确 | ID 不匹配、`mb_poll` 没被调用、T3.5 太大导致未定帧 | 看 `in_count` 是否增加；缩短 t35 |
| 应答尾部字节丢 | `write()` 在 TC 前返回，DE 提前释放 | 等 UART TC 再切方向 |
| 偶发 CRC 错 | T3.5 太小/太大、poll 间隔太大、总线干扰/终端电阻 | 调整 t35；查波形和终端 |
| 地址整体偏移 1 | 工程编号 40001 vs 协议偏移 0 混淆 | 用 `mb_region_t::start` 显式映射 |
| 线圈顺序反了 | 位序 MSB/LSB 混用 | Modbus 是 LSB first |
| 写多寄存器失败 | 字节数算错（应 count*2） | 对照 FC16 示例帧 |
| 主站第二笔查询报 `MB_ERR_POLLING` | 上一笔结果没 `mb_master_done()` | 每次结果必须取走 |
| 49 天后超时异常 | 时间比较用了有符号 | 用无符号差 + 半区间比较 |
| 多任务偶发错乱 | `mb_rx` 与 `mb_poll` 并发 | 同一上下文或关中断 |

### 12.2 扩展方向

| 扩展 | 做法 | 影响 |
|---|---|---|
| 自动重试 | 在应用层封装 `send → done → 重发` | 不改库 |
| 暴露从站异常码 | `mb_t` 增加 `last_exception`，master 记录 | 小改 API |
| FC 0x16（掩码写） | `func.c` 增加分支 + 校验 | 中 |
| FC 0x17（读写复合） | 新查询类型/状态 | 较大 |
| RTU over TCP | 用 `write`/`mb_rx` 回调承载 TCP 流，T3.5 设为 0/禁用（靠 MBAP 长度） | 中，需新帧层 |
| ASCII 模式 | 新帧层（LRC、冒号/CRLF） | 中 |
| DMA + IDLE 定帧 | 用 IDLE 中断替代 T3.5；仍调用 `mb_rx` | 移植层改动 |
| 多主站/网关 | 需要总线仲裁/路由，超出本库范围 | 大 |
| 诊断计数细分 | 按错误分类分别计数 | 小 |

---

## 附录

### A. 功能码速查

| FC | 功能 | 请求数据 | 应答数据 | 数量上限 |
|---|---|---|---|---|
| 01 | 读线圈 | 起始地址 2B + 数量 2B | 字节数 1B + 位图 | 2000 位 |
| 02 | 读离散输入 | 同上 | 同上 | 2000 位 |
| 03 | 读保持寄存器 | 同上 | 字节数 + 寄存器值 | 125 |
| 04 | 读输入寄存器 | 同上 | 同上 | 125 |
| 05 | 写单线圈 | 地址 2B + 取值 2B（FF00/0000） | 原样回显 | 1 |
| 06 | 写单寄存器 | 地址 2B + 值 2B | 原样回显 | 1 |
| 15 | 写多线圈 | 地址 + 数量 + 字节数 + 位图 | 回显地址+数量 | 1968 位 |
| 16 | 写多寄存器 | 地址 + 数量 + 字节数 + 值 | 回显地址+数量 | 123 |

### B. 异常码

| 码 | 名称 | 典型原因 |
|---|---|---|
| 01 | Illegal Function | 功能码不支持 |
| 02 | Illegal Data Address | 地址越界、区域不存在 |
| 03 | Illegal Data Value | 数量/字节数/取值非法 |
| 04 | Slave Device Failure | 从站执行失败 |

### C. 完整帧示例（CRC 已计算）

```
# FC3 读 3 个保持寄存器（规范示例）
请求  11 03 00 6B 00 03 76 87
应答  11 03 06 AE 41 56 52 43 40 49 AD

# FC1 读 10 个线圈
请求  01 01 00 13 00 0A 4D C8
应答  01 01 02 CD 01 2C AC

# FC5 写单线圈 ON
请求  01 05 00 AC FF 00 4C 1B
应答  01 05 00 AC FF 00 4C 1B

# FC6 写单寄存器
请求  01 06 00 05 12 34 94 BC
应答  01 06 00 05 12 34 94 BC

# FC15 写 10 个线圈
请求  01 0F 00 13 00 0A 02 CD 01 72 CB
应答  01 0F 00 13 00 0A 24 09

# FC16 写 2 个寄存器
请求  01 10 00 10 00 02 04 12 34 AB CD 08 B0
应答  01 10 00 10 00 02 40 0D

# 异常应答（地址越界）
请求  01 03 00 10 00 01 ...
应答  01 83 02 C0 F1

# 广播写（无应答）
00 10 00 10 00 02 04 12 34 AB CD 0C 4C
```

> 写应答的 CRC 请按实际 6 字节重新计算；上表标注"回显前 6 字节"的地方没有写死 CRC，避免误导。

### D. 术语

| 术语 | 含义 |
|---|---|
| ADU | Application Data Unit，完整帧（地址+PDU+CRC） |
| PDU | Protocol Data Unit，功能码+数据 |
| T3.5 | 帧间最小静默时间，用于定帧 |
| FC | Function Code，功能码 |
| DE/RE | RS-485 收发器的发送/接收使能 |
| TC | UART Transmission Complete，最后一位移出 |
| LSB/MSB | 最低有效位/最高有效位 |

### E. 文件索引

| 路径 | 内容 |
|---|---|
| `include/modbus/modbus.h` | 公开类型、功能码、实例、API |
| `include/modbus/modbus_error.h` | 错误枚举与分类 |
| `include/modbus/modbus_config.h` | 编译期配置 |
| `include/modbus/modbus_memory.h` | 内存传输接口 |
| `src/core/mb_core.h` | 字段偏移、长度常量、私有接口 |
| `src/core/crc.c` | CRC16、字节拼装 |
| `src/core/map.c` | 四区映射与共享模型 |
| `src/core/frame.c` | 帧构造/校验/解码 |
| `src/core/func.c` | 8 个功能码执行 |
| `src/engine/engine.c` | 初始化、接收、T3.5、从站状态机 |
| `src/engine/master.c` | 主站查询状态机 |
| `src/engine/engine.h` | 主站钩子 |
| `src/error/modbus_error.c` | 错误分类/上报 |
| `src/port/memory.c` | 内存回环传输 |
| `tests/test_modbus.c` | 13 组宿主测试 |
| `tests/stm32f407ve/` | 板端自测工程 |
| `AUDIT_REPORT.md` | 独立审查报告与处置记录 |

---

*本文档与仓库 v1.0.0 对应。若后续修改了功能码、错误码或状态机，请同步更新第 3、7、8 章。*
