# UWB TDOA 下行定位系统

基于 DW3210/DW3000 的**下行 TDOA** 室内定位系统：多个 Anchor 在统一 TDMA 栅格上轮流广播信标，Tag 收齐一轮信标后本地解算自身三维坐标，坐标经 UWB 上行报给网关，网关再以 ASCII 转发给上位机（Python/Tkinter）。Tag 同时通过串口把坐标直接输出给机器人控制器。

- 定位算法在 **Tag 本地**完成，UWB 上行只搬运坐标，网关不做解算。
- 锚间时基由 **DS-TWR（双向测距）** 闭合，不是各自自由跑。
- 解算器是 **Gauss-Newton 最小二乘**（不是 Chan-Taylor），带离群剔除、多起点与 z 维可辨识性判定。

---

## ⚠️ 当前验证状态（请先读这一段）

**本仓库的代码尚未编译、尚未烧录、尚未在真实硬件上跑通。**

| 项目 | 状态 |
|------|------|
| 编译 | ❌ 未做（本机无 ARM 工具链，仓库内无 CI） |
| 烧录 / 上机 | ❌ 未做 |
| 真实数据跑通 | ❌ 未做 |
| 语法检查 | ✅ 用 WSL 桩编译脚本做过（仅查语法，不查链接与时序） |
| 上位机 `uwb_host.py` | ✅ `python -m py_compile` 通过 |

仓库里 `uwb_tag/_build_tag.log`、`uwb_anchor/_build_*.log` 是 **8 月 21 日**的历史产物，**早于当前架构**（那时还是 32 B 信标 / 250 µs 槽 / Chan-Taylor），**不能**当作当前代码可编译的证据。

因此本文档描述的是**设计意图与代码现状**，不是**实测结论**。所有精度指标一律以"待上机验证"标注。

---

## 系统组成

| 节点 | 硬件 | 职责 |
|------|------|------|
| **Gateway 网关** | STM32L412 + DW3210 | UWB 嗅探/AT 桥，解析下行帧，向上位机吐 ASCII；承载组网、坐标写入、OTA 广播 |
| **Anchor 基站** | STM32L412 + DW3210 | 同一份固件，运行时扮演 **Root** 或 **Child**；Root 占 slot 0 并发栅格，Child 占分配到的槽 |
| **Tag 标签** | STM32L412 + DW3210 | 被动收信标、时钟对齐、TDOA 解算、串口输出坐标、UWB 上行报告 |
| **Host 上位机** | PC / Python + Tkinter | 地图显示、设备管理、坐标配置、组网向导、固件升级 |

Tag 的消费者是机器人，**Tag 与机器人之间走普通串口**，UWB 上行只用于上位机地图调试。

---

## 分层架构

```
L4 业务/应用层    上位机 uwb_host.py（地图 / 组网 / 配置 / OTA）
      ▲
L3 接入/协议转换   Gateway（UWB 帧 ⇄ ASCII 行，AT 命令解析）
      ▲
L2 节点逻辑层     fusion_anchor.c（Root/Child 角色、栅格、DS-TWR 链路）
                  fusion_tag.c（收信标、槽补偿、解算、上报）
      ▲
L1 算法层         tdoa_solver.c（Gauss-Newton）
                  clock_sync.c（频率比 + 相位偏置卡尔曼/RC 滤波）
      ▲
L0 协议/常量层    downlink_protocol.h / shared_defines.h
      ▲
L-1 平台/驱动层   decadriver（DW3210 驱动）/ platform（Keil 移植层）
```

---

## 运行时序：TDMA 栅格

| 常量 | 值 | 含义 |
|------|-----|------|
| `DL_SLOT_DTU_US` | 6250 | 一个时隙 6.25 ms |
| `DL_TIMESYNC_PERIOD_MS` | 50 | 一轮（round）= 8 槽 × 6.25 ms = 50 ms |
| `DL_SUPERCYCLE_MS` | 100 | 超周期 = 2 轮 |
| `DL_SOLVE_INTERVAL_MS` | 50 | Tag 解算节拍 = 20 Hz |
| `DL_RX_WINDOW_MS` | 100 | Tag 收信标窗口 = 1 个超周期 |
| `DL_MAX_TRACKED_ANCHORS` | 8 | 最多跟踪 8 个 Anchor |
| `NET_MAX_PARTICIPANTS` | 8 | 网络成员上限（Root 含在内） |

- **Root** 固定占 **slot 0**，其余成员按 roster 顺序分配 slot 1..N-1，**确定性分配，不做伪随机相位**。
- 槽序号由**上位机选定**，Root 用 `slot_table`（8 × uint16 rank）广播，全网一致。
- Tag 只用**同一 `cycle_id` 轮次**的信标配对做 TDOA（跨轮配对会引入整轮 50 ms = 3.19 M DTU 的误差，远超接受窗口）。
- **上行保护窗**：Tag 的报告落在 slot 0 的保护窗内，发送时刻 = 收到 Root 信标时刻 + `TAG_REPORT_DELAY_US`(3000 µs) + ALOHA 抖动(0..1200 µs)，即 3.0–4.2 ms，相对 6.25 ms 槽留 2.05 ms 余量。Tag 不占自己的槽。

### 单位换算（务必记住）

| 换算 | 值 |
|------|-----|
| 1 DTU | 15.65 ps = **0.46907 cm** 光程 |
| 1 µs | 63 898 DTU = **299.7 m** 光程 |
| 1 ns | **≈ 30 cm** 光程 |
| `CS_REF_MAX_AGE_DTU` = 3.0e10 | 0.4695 s |

---

## 六阶段主流程

```
① 上电 / 发现      Anchor 广播 0xEC ANCHOR_DISCOVERY → Gateway 记下在线设备
② 配坐标          上位机 AT+COORD=<x>,<y>,<z> → Anchor 存坐标并置 COORD_VALID 位
③ 组网            上位机选 Root + 名单 → AT+NETSTART=<root>,<r1>,<r2>...
                  Gateway 广播 0xE8 NETWORK_START → Anchor 回 0xE9 ACK
                  Root 确认上槽（slot != 255）并开始发栅格
④ 跑栅格          Root slot 0 发起；每 50 ms 一轮，8 槽轮转，20 Hz
⑤ 解算            Tag 收齐一轮 → 槽补偿 → Gauss-Newton → 位置 + 质量
⑥ 上报            Tag 发 0xE3 位置报告（24 B）→ Gateway 转成 +POS 行 → 上位机画地图
```

**组网名单是强制的**：上位机不传 roster 时 Gateway 直接回 `+NETSTART_ERR,NOROSTER`，不再回退到"网关恰好知道的全部 Anchor"。因为没配坐标的 Anchor 会给 TDOA 解算贡献一个假的 `(0,0)` 位置，把结果往原点拽；一个成员不符合预期的网络比没有网络更糟——它看起来是能用的。

---

## 核心算法

### 1. 锚间时钟同步（`shared/shared_data/clock_sync.c`）

模型：`local(remote) = ref_rx + factor × (remote − ref_tx)`

- `factor` 是两钟频率比，用 **CFO + 测量斜率**两种来源，优先用 16 次采样（≈800 ms）的斜率估计。
- `CS_FACTOR_CLAMP` = 2e-6 是**单次校正步长上限**，不是"接受带宽"；`CS_FACTOR_CLAMP_WARMUP` = 50e-6 用于预热期。
- `factor = 1.0 + cfo_raw / 67108864.0`。
- 质量门控：`CS_GATE_MIN_INTERVALS` = 3、`CS_GATE_MAX_REJECT` = 8。

> ⚠️ **这里有一个已被证明的关键物理约束**：参考对 `(ref_tx, ref_rx)` 会把该参考帧的**传播时延**吸收进映射常数项，于是 `rx_A − M_A(tx_A)` 只是路径长度的**变化量**。每帧各自刷新参考时 TDOA ≈ 0。
> ⇒ **绝对 TDOA 不可能由 per-anchor 单程映射得到**，只能来自：① 公共时基 / ② 锚↔锚往返测量 / ③ 有线公共参考。本项目走 ①+②：Root 栅格作公共时基，DS-TWR 闭合锚间往返。

### 2. DS-TWR 锚间时基链路（Root ↔ Child）

双向测距闭合 Root↔Child 的传播时延：

```
(r2 − T1) = prop_R→X + f · (T2 − r1) + prop_X→R
⇒ 2 · prop = (r2 − T1) − f · (T2 − r1)
```

- 信标里回带 `rx_ref_ts40` / `rx_ref_cycle`（本帧作为时钟参考的那一帧的 RX 时刻与轮次）。
- Root 求解后把修正**批量单播**给全体 Child（`FUNC_TWR_CORR` = 0xE7，一帧带全部子站，每轮一次）。
- Child 用 `base_origin = rx_local(root beacon) − s_twr_corr_dtu − s_tx_delay_dtu` 把自己的信标摆到 Root 的栅格上。

### 3. 槽补偿 TDOA（Tag）

```
toa_eq = rx_local − slot × (DTU_PER_SLOT × s_root_rate) − tx_err
```

- `s_root_rate` 是 Tag 侧对 Root 速率的**中值滤波**估计（`TAG_RATE_SAMPLES` = 5，单轮 50 ms，≈1–2 ppb）。
- `tx_err`（信标 `[63-64]`，int16 DTU）= 本帧实际离开发射天线的时刻与计划栅格时刻之差，含①DX_TIME 4 ns 粒度截断 ②器件 TX 管线延迟残差。收发时刻都是**时刻**，两锚的原始 TX 戳不能直接相减（各自时基里含 Root→Child 传播时延，几十米量级），能跨锚发布的只有**相对自身栅格的偏差**。
- 栅格**摆放**误差（自身栅格原点离 Root 栅格多远）不由 `tx_err` 解决，由 Root 自标定解决。

### 4. Gauss-Newton 解算（`shared/downlink/tdoa_solver.c`）

| 参数 | 值 |
|------|-----|
| `MAX_ITER` | 24（R7-M2 / P0-A：冷启动是线性收敛，12 次不够） |
| `CONV_THRESH` | 0.10 cm |
| `OUTLIER_THRESH` | 3.0（超阈残差权重 ×0.5） |
| `Z_INFO_MIN` | 0.02 |

- **多起点**：上一帧解 + 质心两次尝试，取残差小者。
- **维度分级（R7-M）**：**默认 3D**。旧的"`n < 5` 一律 2D"已删除——实际部署的锚点挂在不同高度上，4 锚点网络的高度是真实信息。现在只有三种情况走 2D：不同位置的锚点 `< 4`（`mode=2D-FEW`）；锚点高度极差 `< 10 cm` 即**共面**（`mode=2D-COPLANAR`，z **约束**到锚点平面，因为共面锚点原理上看不见高度）；3D 解没有明显优于水平参考（增益检验 `rms3² ≤ 0.6·rms2² + 0.25`，`mode=2D-FALLBACK`）。2D 路径在**迭代前**就把 z 种子设为锚点平面高 `cz`，保证残差模型与上报的 z 自洽。
- **信托域 + 回溯（R7-M）**：单步步长 ≤ 30 cm，且只在让拟合变好时才迈出去（不好就折半重试，最多 6 次）。没有这两样时，z 方向信息弱会把高斯-牛顿步变成野 excursion（实测 z 从 62 cm 走到 341 → −61 → 1486 cm，每步残差都变差）。
- **信任域会长大（R7-M2 / P0-A）**：上面的 30 cm 是**起点**不是定值——信任域随实际走出的步长一起长大（天花板 1000 cm），靠近解时自己缩回去。**为什么**：冷启动从锚点质心起步，可能离标签 20 m；30 cm × 12 次 = 3.6 m 行程，**物理上走不过一个房间**，首帧必然错。实测 8 锚 7×7 网格冷启动：平均误差 **123.6 → 19.4 cm**、远角 **328.8 → 21.1 cm**。
- **2D 分支用同一对 helper（R7-M2 / P1-B）**：以前只有 3D 分支有步长上限与回溯，水平分支一步能迈出几米。现在 2D/3D 共用 `gn_cap_step` / `gn_backtrack`；2D 分支**只在上限真的截短了步子时**才回溯（那才是"还在远处"的时候），全程回溯会把收敛拖慢、在数据自相矛盾的场景里留下更差的尾巴。
- **z 可辨识性**：`z_info = H[2][2] / trace(H)`，低于阈值即判 z 不可辨识，走 2D 并置 `Z_VALID = 0`。共面锚点下 z 本质不可辨识到 20 cm 量级，`Z_VALID` 就是"这个高度是不是测出来的"的诚实答案。
- **高度不确定度 σ_z（R7-M2 / P1-A）**：`σ_z = σ̂·√((H_obs⁻¹)₃₃)`（`H_obs` 只带离群权重 = 纯几何；`σ̂` = 拟合残差（自由度校正）与标称噪声 5 cm 的较大者）。这是高度自己的 Cramer-Rao 下界，顶替了旧的 `cond3` 条件数判据——`cond3` 是"水平信息 × 竖直无知"，在**水平几何最好**的地方最大，判据与物理量反相关。`σ_z > 40 cm` 时**高度不作为测量值发布**（`Z_VALID = 0` + `Z_UNCERTAIN` 标志），但 3D 解与 x/y 照旧；只有 `H_obs` 非正定（竖直方向根本没被定下来）才否决 3D 尝试。
- **绝对残差门限（R7-M2 / P0-B）**：3D 候选必须满足 `rms ≤ max(30 cm, 3·σ_model)`，`σ_model` 是**测量本身带的噪声**（先验权重是 1/σ²，一组权重的有效 σ = √(个数/Σw)；没有噪声信息时用标称 5 cm）。门限在 `solve_attempt` 里生效，因此**在增益检验之前**：残差是米的 3D 候选根本不会去和水平参考比。**只作用于 3D 候选**——水平解的高度被钉在锚点平面上，它的残差带着标签的高度误差。另有**收敛标志**：迭代跑完 24 次预算而末步仍 > 1 cm ⇒ 置诊断位 `NO_CONVERGE`，但**不否决**候选（冷启动从质心起步需要约 15 次迭代，否决会拒掉每一帧；冷启动已由 P0-A 修好，否决与否决见审查文档）。上报帧的标志位已全部分完（`DL_POS_FLAG_ALL = 0xFF`），`NO_CONVERGE` 暂只在主机侧可见。
- 返回码：`1` 解算成功且 z 有效 / `0` 解算成功但 z 不可解（`mode = 3D` ⇒ z 只是不确定，`mode = 2D-*` ⇒ z 是锚点平面）/ `-1` 奇异 / `-2` 锚点不足。
- **降级要看得见**：解算模式进日志（`TSLV ... mode=3D|2D-COPLANAR|2D-FEW|2D-FALLBACK`）、进帧标志 bit4（`DL_POS_FLAG_2D_FALLBACK`）、进串口行 `M=3D|2D|2F`。**`2F` 要看一眼**：3D 被拒了，这个网络的几何不适合 3D 定解，再等也不会变。

### 5. 质量分（0..1000，越大越好）

```
q_r = 1000 × clamp(1 − rms_cm/50, 0, 1)      /* 残差：5 cm→900，20 cm→600，50 cm→0 */
q_n = 1000 × n_inlier / n_used               /* 内点率 */
q   = q_r × q_n / 1000                       /* 两者都好才算好 */
```

`65535` = **无解**（不是"质量极差"）。

---

## 协议

### 1. TimeSync 信标（75 字节，func = 0xEE）

| 偏移 | 字段 | 说明 |
|------|------|------|
| `[0-1]` | frame_ctrl | `0x41, 0x88` |
| `[2]` | seq8 | 序号 |
| `[3-4]` | pan_id | `0xCA, 0xDE` |
| `[5-6]` | dest | `0xFFFF` 广播 |
| `[7-8]` | source | Anchor rank（LE） |
| `[9]` | func | `0xEE` |
| `[10-14]` | tx_timestamp40 | 40 bit，**本帧** TX 时刻（不是上一帧） |
| `[15]` | flags | bit0 `TX_TS_PRECISE` / bit1 `TX_ERR_VALID` / bit2 `TX_OFFGRID` / bit3 `COORD_VALID` / bit4 `ZONE_REF_VALID` / bit5 `ROLE_V2` |
| `[16-17]` | reserved | |
| `[18]` | slot | 自身 TDMA 槽号，255 = 未分配 |
| `[19-26]` | reserved | 旧的 parent_eui64，M3 起不用 |
| `[27]` | zone_role | `DL_ZONE_ROLE_MEMBER 0` / `DL_ZONE_ROLE_REF 1`（区参考锚 = 1）。**M7/P0-1 翻转过极性**（旧固件是 0 = 参考锚），接收端看 `[15]` 的 `ROLE_V2` 位判断编码 |
| `[28-43]` | slot_table | 8 × uint16 rank，0 = 空 |
| `[44-51]` | x/y/z + 2 pad | int16 cm |
| `[52-53]` | cycle_id | TDMA 轮次计数 |
| `[54-55]` | present_mask | roster 在位位图 |
| `[56-60]` | rx_ref_ts40 | 本帧所用参考帧的 RX 时刻 |
| `[61-62]` | rx_ref_cycle | 该参考帧的轮次 |
| `[63-64]` | tx_err | 本帧 TX 离格误差（发送方 DTU，int16 LE） |
| `[65]` | zone_id | 区号（`0xFF` = 不在任何区）—— **标签按这个字节分桶** |
| `[66]` | link_quality | 本锚点时钟参考边的质量（0..255） |
| `[67]` | zone_role | `DL_ZONE_ROLE_MEMBER 0` / `DL_ZONE_ROLE_REF 1`（与 `[27]` 同编码） |
| `[68-72]` | zone_ref_ts40 | 本锚点参考锚信标的 TX 时刻，映射到区时基上 |
| `[73-74]` | tail pad | `0xCC 0xDD` |

> M2 起信标帧是 **75 字节**（上表只列到旧版 67 字节的字段）；区字段追加在末尾。

> ⚠️ **破坏性协议变更（M7/P0-1）**：信标 `[27]` 的角色位极性翻转成 `DL_ZONE_ROLE_*`（**1 = 区参考锚点，0 = 成员**，与 `[67]` 一致）。**基站 / 标签 / 网关必须全量刷写成同一版** —— 新基站 + 旧标签 ⇒ 永远配不出 TDOA 对；旧基站 + 新标签 ⇒ 时基基线取错。发射侧一律置 `[15]` 的 `ROLE_V2` 位，标签见不到位就**拒收**该帧（而不是拿反了的角色位继续解算）。

> 🐛 **DW3210 铁律**：**帧的最后 2 字节是 FCS 槽** —— DW3210 在硬件里算 IEEE 802.15.4 的 CRC-16 并写在那两字节上（`dwt_writetxdata()` 只把 `len-2` 字节拷进发送缓冲），接收方读回来的那两字节就是芯片的 CRC，**不是我们写进去的内容**。这不是芯片缺陷、也不是配置错误，是 802.15.4 的标准帧尾。所以吸收垫必须放在帧**末尾**，所有 `frame_len` 判断都是**下限**（`DL_TIMESYNC_MIN_LEN` = 63），不能用 `DL_TIMESYNC_LEN`（67）。旧固件发的 63 B 信标仍能被解析，只是 `rx_ref_cycle` 是垃圾值 → 该条 DS-TWR 链路作废，其余功能照常（半刷新的网络会降级而不是全黑）。
>
> 协议头里有一组**编译期断言**（`DL_STATIC_ASSERT`）钉死这条铁律：吸收垫必须是帧的最后两字节，且所有活字段都必须落在吸收垫之前。改帧长时忘了挪吸收垫 ⇒ **编不过**，而不是等到上机才发现。

### 2. 位置报告（24 字节，func = 0xE3，Tag → Gateway）

| 偏移 | 字段 | 说明 |
|------|------|------|
| `[0-1]` | frame_ctrl | |
| `[2]` | seq8 | 轮次计数（网关据此算丢包） |
| `[16-17]` | quality | 0..1000，越大越好；65535 = 无解 |
| `[18-19]` | fw_version | |
| `[20]` | flags | bit0 `Z_VALID` / bit1 `SOLVE_VALID` / bit2 `3D_SOLVED` / bit3 `DEGRADED` / bit4 `2D_FALLBACK`（R7-M：3D 解被拒，退回水平面）/ bit5 `Z_UNCERTAIN`（R7-M2：3D 解跑了，但高度不确定度超阈值，**高度不是测量值**） |
| `[21]` | rms_mm | 残差毫米（255 饱和） |
| `[22-23]` | tail pad | `0xCC 0xDD` |

帧长从 22 → 24 是为了让 flags 和残差落在尾部垫**之前**。

`DEGRADED` 置位表示 Tag 活着但**全网静默**（Root 挂了），此时报告会**主动降频**，序列号出现空洞是**故意的**，消费方不要当成丢帧。

### 3. 其他帧

| func | 名称 | 方向 |
|------|------|------|
| `0xE3` | `DL_POS_REPORT` | Tag → Gateway |
| `0xE7` | `FUNC_TWR_CORR` | Root → 广播（批量路径修正） |
| `0xE8` | `FUNC_NETWORK_START` | Gateway → Anchor 广播 |
| `0xE9` | `FUNC_NETWORK_ACK` | Anchor → Gateway 单播 |
| `0xEC` | `FUNC_ANCHOR_DISCOVERY` | Anchor → Gateway 广播 |
| `0xED` | `FUNC_CLOCK_FEEDBACK` | Observer → 单播 |
| `0xEE` | `FUNC_DOWNLINK_BEACON` | Anchor → 全体（TimeSync） |

---

## 接口

### 1. 网关 AT 命令（UART，921600 8N1）

| 命令 | 说明 |
|------|------|
| `AT+PING` | 心跳，回 `+PONG` |
| `AT+LIST` | 列出已知设备 |
| `AT+FIND` | 触发发现扫描 |
| `AT+COORD?=<uid>` / `AT+COORD=<uid>,<x>,<y>,<z>` | 读/写基站坐标（写后置 `COORD_VALID`） |
| `AT+NETWORK=<...>` | 查看网络配置 |
| `AT+NETSTART=<root>[,<r1>,...]` | **起网**，roster 必填 |
| `AT+START` / `AT+STOP` | 起停定位栅格 |
| `AT+RATE=<n>` | 设置上报率 |
| `AT+RESET=<...>` | 复位 |
| `AT+FWV` | 查询固件版本 |
| `AT+OTA_START= / AT+OTA_DATA= / AT+OTA_END=` | 单机 OTA |
| `AT+OTA_BCAST= / ..._DATA= / ..._END` | 广播 OTA |

### 2. 网关 → 上位机 ASCII 行（`+` 前缀）

`+POS`（位置）、`+ONLINE` / `+SEEN` / `+OFFLINE`（设备上下线）、`+DEVTYPE`（同一 ID 类型冲突）、`+FIND`（发现结果）、`+COORDA` / `+COORDERR` / `+COORDSTAT`（坐标写入结果）、`+NETSTART_OK` / `+NETSTART_ERR` / `+NET_OK` / `+NET_ERR`（组网）、`+NETGRID`（已上槽成员）、`+NETMISS`（缺失成员）、`+NETNBR`（邻居）、`+RANKCOLL`（rank 冲突）、`+RATE_OK` / `+RATE_ERR`、`+PONG`、`+OTA_*`、`+START_OK` / `+STOP_OK`。

`+POS` 格式：

```
+POS,<UID>,<X.XX>,<Y.XX>,<Z.ZZ>,<Q>[,<FLAGS>,<RMS_MM>][,<SEQ>]
```

坐标单位米，质量是 0..1000 分（越大越好，65535 = 无解）。`FLAGS`/`RMS_MM`/`SEQ` 是**追加在末尾**的，老解析器按前 6 字段读照样正确。

### 3. Tag 本地串口行（给机器人）

```
P,SEQ,X=<m>,Y=<m>,Z=<m>,Q=<0..1000>,ZV=<0|1>,R=<残差 m>,M=<2D|3D|2F>
```

**每个字段都是从已发布的帧缓冲里读回来的**，所以串口行与空中的 UWB 帧永远不会互相矛盾。`ZV=0` 表示高度不是测出来的（是锚点平面高）。

### 4. 诊断

| 位置 | 内容 |
|------|------|
| Tag 串口 | `P,...` 产品行、`TSUM` 汇总行、`TDOA_DBG` 逐锚残差、`RX_TS` / `CFO` 时钟诊断 |
| Anchor 串口 | `GR,<rank>,<残差 cm>,<cs_count>,<cs_q>`，1 Hz 打印栅格残差与时钟同步状态 |
| Gateway | `+NETGRID` / `+NETMISS` / `+DEVTYPE` / `+RANKCOLL` 等 |

---

## 仿真模拟器（`sim/`）

`sim/` 是一套**离线事件驱动模拟器**：它复现固件看不见的物理层（各设备独立 ppm 晶振、TDMA 栅格、TX 流水线延迟、传播时延、链路丢失/遮挡/噪声），而固件模型（`sysmodel.py` / `tagmodel.py` / `clkmodel.py` / `solver.py`）原样复用 C 代码的移植版。因此它回答的是"**固件在这条无线电链路上会算出什么**"，而不是"另一个算法会算出什么"。

### 命令行

```powershell
cd sim
& "<python>" run.py --list              # 列出全部场景
& "<python>" run.py --scenario nominal   # 跑单个场景
& "<python>" run.py --all                # 跑全部场景
& "<python>" run.py --selftest           # 自检（365 项）：常量 + 31 条算法规则是否漂移
& "<python>" run.py --parity             # parity：128 个常量 + 31 条算法规则，逐项列出 OK / DRIFT / MISSING
& "<python>" run.py --baseline           # 建立/刷新回归基线 sim/baseline.json
& "<python>" run.py --regress            # 与基线对比，worse>0 时退出码非零（可直接进 CI）
& "<python>" run.py --compare-gates      # 对比旧判据(cond3) 与现判据(σ_z)
```

### Web UI（推荐）

双击 `sim/run_ui.bat`，或：

```powershell
& "<python>" ui_server.py            # 自动打开 http://127.0.0.1:8765/
```

UI 提供：

| 区域 | 内容 |
|------|------|
| 俯视图 (XY) / 侧视图 (XZ) | 基站物理位置与配置位置、标签真值、解算结果、实时误差标注 |
| 定位误差随时间 | 每次解算的误差曲线 + 均值线 |
| 基站表 | rank / 角色 / 槽位 / tx / rx / 是否在栅格 / TWR 校正是否有效 |
| 统计卡 | 解算次数、成功数、平均误差、最大误差、2-D 退化次数、**高度来源 测/持/参**、**帧间 z 跳变**、**窗口野值拒绝** |
| 误差预算报告 | 与 `run.py` 完全相同的 `decompose.py` 输出 |

UI 与命令行共用同一套引擎与场景定义，数字必然一致（`nominal` 场景两边都是 solves=102 / err_mean=14.8 cm）。

### 场景清单

| 场景 | 考察点 |
|------|--------|
| `nominal` | 5 基站不同高度（目标部署，3-D 解算） |
| `nominal8` | 8 基站冗余组网 |
| `four_mixed` | 4 基站挂**不同高度** —— R7-M 主场景，旧规则下被强制 2-D（rmse 151 cm），R7-M 之后 105.7 cm，R7-M2（σ_z 判据）之后 **68.7 cm（−54.5 %）** |
| `flat4` | 4 个共面基站 → 求解器被迫退化到 2-D |
| `drift` | 各设备 ppm 晶振偏差 |
| `noisy` | 传播路径 20 cm 高斯噪声 |
| `txjitter` / `txjitter_mid` | TX 流水线延迟漂移（±600 / ±60 DTU） |
| `one_down` / `two_down` / `net_not_ready` | 链路中断与组网失败 |
| `unidirectional` | 成员听不到参考基站 → 拿不到栅格原点 |
| `no_twr_corr` | 参考基站停播 DS-TWR → 槽位补偿失效 |
| `wrong_coords` | 配置坐标与实际位置不符 |
| `tag_out_of_reach` | 标签只听得到两个基站 |
| `nlos_bias` | NLOS 遮挡：多径是**固定有偏**时延（+45 / +30 cm），位置被推离被挡基站 |
| `moving_tag` | 标签以 1.06 m/s 走动 —— TDOA 窗口滞后 175 ms（P0-M4 修好门限锁死后误差 26.4 cm；**P0-M1 运动补偿之后 13.8 cm**） |
| `moving_fast2` | 标签以 **2.00 m/s** 快走（奔跑）—— 最常用的快速移动档，误差 **20.0 cm**（P0-M1 运动补偿之后；与 `moving_fast` 同方向，差异只来自速度） |
| `moving_fast` | 标签以 2.57 m/s 快走 —— 误差 **30.1 cm**（P0-M1 运动补偿之后；此前 59.8 cm，剩余误差主要还是**上报滞后**） |

## 模拟器的保真度边界与预期误差

这一节回答两个很容易误解的问题：**「模拟器跑的是不是工程的实际代码？」** 和
**「我改了固件，模拟器的数据会跟着变吗？」**

### 模拟器跑的是什么

| 层 | 模拟器实现 | 与固件的关系 |
|---|---|---|
| 协议与帧格式 | `sim/proto.py` | **直接解析** `shared/shared_data/downlink_protocol.h` + `shared_defines.h` —— 常量在 import 时从头文件拉取，不硬编码 |
| TDOA 求解 | `sim/solver.py` | `shared/downlink/tdoa_solver.c` 的**逐行手工移植**（多起点、阻尼、野值剔除、2D/3D 判定分支全部一致） |
| TDOA 窗口 | `sim/sysmodel.py` | `shared/shared_data/tdoa_window.h` 的移植（8 样本 / σ 下限 3 cm / σ 上限 100 cm / K=3） |
| 标签行为 | `sim/tagmodel.py` | `shared/fusion_tag/fusion_tag.c` 的移植（slot 补偿、原始回退解算） |
| 基站行为 | `sim/sysmodel.py` | `shared/fusion_anchor/fusion_anchor.c` 的移植（栅格对齐、DX_TIME 截断、DS-TWR） |
| 时钟同步 | `sim/clkmodel.py` | `shared/shared_data/clock_sync.h` 的移植（factor/offset、MAD 门控、Kalman） |
| 无线电物理层 | `sim/engine.py` | **自造模型**（不是固件的一部分）：各设备独立 ppm、TX 流水线延迟、传播时延、链路遮挡/噪声 |
| 上位机位置层 | `sim/host_smoothing.py` | `uwb_gateway_py/uwb_host.py` 的**移植**（EMA 平滑、野值/跳变门槛、区域切换门限、**速度前馈**）—— 模拟"操作员在屏幕上看到的坐标"，P0-1 起 |

一句话：**固件「会做什么」的部分是移植过来的；「物理世界会发生什么」的部分是自造的。**

### 我改了固件，模拟器会跟着变吗

| 固件改动 | 模拟器自动跟随？ | 说明 |
|---|---|---|
| 协议头文件常量、字节偏移、DTU 换算 | ✅ **自动跟** | `proto.py` import 时解析头文件，重启模拟器即生效，**不需要重编译固件** |
| 求解器 / 窗口 / 标签 / 时钟的**行为常量** | ⚠️ **能自动检测** | `run.py --parity` 会逐项比对并报 `DRIFT`，`--selftest` 也包含这一项 |
| 求解器 / 标签 / 时钟的**算法逻辑** | ❌ **不会自动跟** | Python 是手工移植，C 改了必须同步改 `sim/` 里对应文件。**但 `--parity` 现在有 31 条算法级规则**会直接读固件 C 源码核对关键判定分支/门限，漏改会报 `DRIFT` |
| **3D 解的接受判据**（条件数 vs σ_z 门限） | ✅ **默认跟固件** | 模拟器默认策略 `r7m2` = 固件现行的 `sigma_z` 门限，所以默认输出就是板子当前行为；旧固件的 `cond3` 判据保留为策略 `r7m`，用 `--compare-gates` 做回归对照 |
| 物理层行为（CFO 估计器、SPI 延迟、多径自相关） | ❌ 本来就未建模 | 模拟器用的是高斯/常数模型 |
| 上层业务（UART/AT、网关协议） | ❌ 不在仿真范围 | 模拟器只跑到"解算出坐标"这一层 |

**推荐迭代节奏**

```
改固件 C  →  run.py --selftest     # 常量漂移会直接报 FAIL，并给出新旧数值
          →  同步改 sim/ 里对应的 Python 移植（算法逻辑部分）
          →  run.py --all           # 看 18 个场景的指标变化
          →  run.py --regress        # 与基线自动对比：better / unchanged / worse，worse>0 就报警
          →  run_ui.bat             # UI 上动画确认
```

### 烧录到板子上，是不是差不多的效果

**机制上差不多，数值上不要直接对表。**

* **可以对表的**：判定分支（`n_distinct<4` 无解、共面锚点走 2D、3D 增益检验、slot 补偿 `n_sel>=3`）、
  TDOA 窗口参数、时间单位换算、帧格式（真的走 `pack→bytes→unpack`）、DS-TWR（真算）
* **不能对表的**：传播延迟用单高斯（真实 UWB 是首径+反射径）、TX 延迟建模为「常数+抖动」、
  没有 UART/AT/网关、没有 DW3210 内部行为、没有干扰与碰撞、NLOS 用显式偏置而非真实绕行

**现实误差预期**

> 下表是 **R7-M4**（σ_z 判据 + 高度迟滞 / z 保持 + **3σ 门限锁死修复**）
> 与 **R7-M2 / P0-A + P1-B**（冷启动信任域）、**R7-M2 / P0-M1（运动补偿）**
> 落地**之后**的实测值
> （`run.py --baseline --duration 8000`，19 场景，err_mean）。

| 场景 | 模拟器 err_mean | 板子上的合理预期 |
|---|---|---|
| `nominal`（静止、无遮挡） | 7.2 cm | 同量级，**20~40 cm** |
| `noisy` / `txjitter_mid`（轻度多径+抖动） | 30~33 cm（32.6 / 30.4） | **50~80 cm** |
| `four_mixed`（4 锚点挂不同高度） | 39.5 cm（rmse 62；旧的 2D 降级 rmse 151 cm，**−59 %**） | 同量级 |
| `flat4`（锚点共面） | 141 cm | 同量级（高度本就不可观测，报的是锚点平面高） |
| `one_down`（一个锚点掉线） | 15.6 cm（rmse 18.8；R7-M2 时还是 91 cm） | 同量级 |
| `txjitter`（病态抖动） | 165 cm（rmse 196，err_max 730） | 可能更差（真实远支解更多） |
| `moving_tag`（移动标签） | **13.8 cm**（P0-M4 后 26.2；R7-M3 时还是 100 cm） | 同量级（板子上还剩"窗口滞后"的残余） |
| `moving_fast2`（快速移动 2 m/s） | **20.0 cm**（P0-M4 后 46.3） | 同量级 |
| `moving_fast`（快速移动 2.57 m/s） | **30.1 cm**（P0-M4 后 59.8；R7-M3 时是 177 cm） | 同量级（剩余误差主要是窗口滞后与速度估计噪声） |

> `moving_tag` / `moving_fast2` / `moving_fast` / `drift` / `noisy` 的大幅改善来自
> **P0-M4（3σ 门限锁死修复）**，见下一节第 3 条；
> 移动场景的**第二轮**改善（再降约 50 %）来自 **P0-M1 运动补偿**，见下一节第 7 条。

> **模拟器适合回答**："我的改动会让误差变大还是变小"、"哪条失效链被触发了"。
> **不适合回答**："板子上绝对会是多少厘米"。

### 模拟器揭示的固件真问题（7 条缺陷 + 6 轮整改：R7-M / R7-M2 / R7-M3 / R7-M4 / 冷启动信任域 / 运动补偿）

1. **主导失效模式是 2-D 降级，不是 TDOA 不准。** 纯 3D 解稳定在 ~7 cm；
   旧的 `n<5` 规则（少一个锚点就强制 2-D）会让误差瞬间变成 ~160 cm（差 20 倍）。
   **R7-M 已按建议落地**：默认 3-D，只在几何/数据不支持时才降级，且降级必带
   `2D_FALLBACK` 标志和 `M=2D/2F` 上报，上位机能自己判断可信度。
   影子对比：非共面场景误差下降 29~84 %，共面场景两种解法结果完全一致。
2. **NLOS 是「有偏」不是「抖动」。** `nlos_bias` 场景显示 8 样本均值窗口**压不掉**
   确定性偏置（R7-M 之后纯 3D 误差就有 131.5 cm，且 2D 降级占比 0 % —— 是"干净的错答案"）。
   R7-M 之后这个场景 142 次解算**全部**是 3D、err_mean 131.5 cm（R7-M3 后）—— 误差一点没降，
   更加说明问题不在降级上。
   建议：按 anchor pair 建模偏差，或做 NLOS 检出，而不是加长窗口。
3. **移动标签会让 TDOA 窗口永久锁死　【R7-M4 / P0-M4 已修复】。**
   `tdoa_window.h` 的 3σ 门限在连续拒绝后**不再更新 `inc`**，预测值冻结 →
   后续样本永远超门限，**没有恢复机制**。
   实测 v=100 cm/s 时三个 tracker 的窗口从 t=2550 ms 起冻结，解算卡死在旧位置。
   建议：超时强制重置窗口 / 对 `inc` 限幅 / 连续拒绝则标记该 anchor 跟踪丢失并降权。
   → **逐帧实测确认根因就是它**（不是"历元不一致"）：`moving_fast` 场景里锚点 321 的
   TDOA 窗口从 cycle 12 起就再也不更新（`rej=134`），解出来的坐标是标签几秒前的位置；
   而同一帧的 TDOA 本身误差只有 ±8 cm。
   **已修（固件 + Python 镜像同步）**：① 漂移估计**跟着被拒的样本走**
   （`DL_TDOA_INC_ADAPT_K = 0.25`）；② 连拒 `DL_TDOA_REJ_STREAK_MAX = 2` 次后，
   样本**强制收进窗口**——陈旧的窗口比一个野值更糟。
   实测：`moving_tag` **99.9 → 26.4 cm**、`moving_fast2`（2.00 m/s 档）**46.3 cm**、`moving_fast` **176.6 → 59.7 cm**、
   `drift` **160.2 → 33.2 cm**、`noisy` **63.0 → 32.6 cm**、`txjitter` 244 → 180 cm。
4. **P1-A（3D 判据改用 σ_z 门限）已按「只标记」语义落地。**
   固件现在跑 `DL_TDOA_SIGMA_Z_MAX_CM = 40 cm`：σ_z 超门限时**不否决 3D 解**，
   3D 位置与 3D 的 z 照旧保留，只是高度**不作为测量值发布**（`Z_VALID = 0` + `Z_UNCERTAIN`）。
   `run.py --compare-gates --all --duration 8000`（旧 `cond3` 判据 vs 现在的 σ_z）实测：
   **better 3 / unchanged 87 / worse 1**；`four_mixed` err_mean **80.7 → 47.3 cm**、
   RMSE **105.7 → 68.7 cm**、2D 降级占比 **47.9 % → 14.8 %**，其余 17 个场景逐帧相同。
   代价是 `err_mean_3d_cm` **16.0 → 29.1 cm** —— 这是**分类口径**的副作用
   （原先记作 2D 降级的帧现在记作 3D-高度不可发布），不是定位变差；
   固件用 `Z_VALID = 0` 告诉上位机"这个 z 别用"。
   σ_z 门限取 25 / 40 / 60 / 120 cm 时对比结果**完全相同**（better 3 / unchanged 87 / worse 1）——
   因为语义是「标记」不是「否决」，门限只决定哪些解的高度标志被撤下，不改变解本身。
   **结论：P1-A 已完成**，原审查里"不能单独上板"针对的是已被否掉的「否决」变体。
5. **P0-M3（模式迟滞 + z 保持）已落地。**
   高度不再是单帧的函数：每个区保存一个高度状态机，高度按"本帧测到 /
   保持上一次测到的 / 锚点平面参考值 / 3D 解但不可信"四类发布
   （`Z_VALID` / `Z_HELD` / `Z_REFERENCE` / `Z_UNCERTAIN`）。
   降级时**保持**上一次测到的高度，绝不再出现"真值跳到锚点质心高"；
   迟滞为连续 2 帧可测才进、连续 6 帧不可测才出（6 帧 = 300 ms，量出来的）。
   实测（`run.py --regress --duration 8000`，18 场景）：**变好 24 / 不变 67 / 变差 0**；
   帧间 z 跳变 `nominal` **148.6 → 8.7 cm**、`one_down` 187.6 → 12.9 cm、
   `moving_fast` 82.0 → 19.5 cm；发布的 mode 翻转 `nominal` **2 → 0 次**。
   仍未达标的两处已在 `docs/系统架构与算法说明.md` §5 如实记录
   （`four_mixed` 高度从来不可测、`nominal8` 的"首次测到"语义切换）。
   **结论：P0-M3 已完成**，随后 **P0-M4（3σ 门限锁死）** 也已修复（第 3 条）、
   **P0-M1（运动补偿）** 也已修复（第 7 条）。

6. **冷启动的首帧必然是错的　【R7-M2 / P0-A + P1-B 已修复】。**
   迭代从**锚点质心**起步，而步长上限被固定在 30 cm、迭代预算只有 12 次 ——
   一共 3.6 m 的行程，**物理上走不完一个房间**。所以每个网络刚起来的那一帧
   （或每次"种子失效"的帧）都停在大半个房间之外：8 锚 7×7 网格实测首帧误差
   平均 **123.6 cm**、最差 **422.4 cm**、远角 **328.8 cm**。
   **已修**：① 信任域**随实际走出的步长一起长大**（天花板 `DL_TDOA_TRUST_MAX_CM = 1000 cm`，
   靠近解时自己缩回 30 cm）；② 迭代预算 12 → **24**（冷启动是线性收敛，实测约需 15 次）；
   ③ 2D 与 3D 分支**共用**同一对 helper（`gn_cap_step` / `gn_backtrack`），
   水平分支**只在上限真的截短了步子时**才回溯。
   实测同网格首帧误差：**平均 123.6 → 19.4 cm、最差 422.4 → 52.8 cm、远角 328.8 → 21.1 cm**，
   两个真正病态的点**改为拒绝解算**而不是发一个几百厘米的答案。
   代价（如实记录）：信任域长大本身让 `one_down` 降级率 46.5 → 50.0 %、
   `txjitter` 的 err_max 683.7 → 729.6 cm、降级率 55.6 → 60.3 %。
   **结论：P0-A + P1-B 已完成**（未编译、未烧录、未上机）。

7. **移动标签的位置**系统性**滞后 175 ms　【R7-M2 / P0-M1 已修复】。**
   解算器拿到的 TDOA 是 **8 个样本（400 ms）的滑动平均**，描述的是**窗口中点**
   ——也就是 **175 ms 之前**的标签。这不是噪声，是**系统性滞后**，而且
   **随速度线性增长**：`滞后 = v × 0.175 s`（100 cm/s → 17 cm，250 cm/s → 44 cm）。
   在移动场景里，这就是误差的**主要来源**。
   **已修（运动补偿 / 历元对齐）**：用窗口里每条 TDOA 序列的**漂移** `inc` 反解速度
   ——`d(TDOA_k)/dt = (û_k − û_ref) · v`，每个锚点一条方程，**≥4 个锚点**（含参考）
   把两个速度分量**过定**，做**加权最小二乘**（权重 = 漂移的逆方差），
   再把位置**外推** `p_report = p_solve + v · age_ms/1000`（`age_ms` = 各锚点
   `(n−1)/2 × 50 ms` 的平均，满窗 175 ms）。
   实现在 `shared/shared_data/tdoa_motion.h`（纯算术，标签与宿主测试共用）。
   **噪声不许推位置**：加了**显著性判据**——不动假设下拟合也会给出速度，
   其平方长度的期望是 `tr(S⁻¹)`，速度低于 **4σ** 就拒绝补偿（阈值是量出来的：
   3σ 时 `nominal8` 的 3D 误差涨 6.7 %，4σ 之后静止场景**逐帧不变**）。
   另外还拒：锚点 < 4、窗口样本 < 4、残差 > 60 cm/s、几何退化、速度 > 1000 cm/s。
   **只动 x/y 不动 z**（垂直速度本来就观测不到），**只在有窗口的那条路径上补偿**，
   **解算的种子留在测量历元**（求解器要收敛的是"窗口中点的答案"）。
   实测（`run.py --regress --duration 8000`，19 场景）：**变好 9 / 不变 90 / 变差 0**；
   `moving_tag` **26.2 → 13.8 cm**、`moving_fast2`（2.00 m/s）**46.3 → 20.0 cm**、
   `moving_fast`（2.57 m/s）**59.8 → 30.1 cm** —— **三个移动场景全部达标**
   （验收 <30 / <50 / <50）。
   **不解决什么（如实记录）**：模型是**直线**运动（拐弯、撞墙反弹的那几帧残差超标 ⇒
   补偿被拒 ⇒ 位置停在滞后处）；**速度逐帧估计、没有时间滤波**，速度本身带噪声；
   匀速转弯时残差不大，拟合出的是**平均**速度；**高度永远滞后**。
   **结论：P0-M1 已完成**（未编译、未烧录、未上机）。

详细数据与推导见 [`sim/README.md`](sim/README.md)。

## 上位机（`uwb_gateway_py/uwb_host.py`）

- Tkinter 单文件应用，串口连网关，ASCII 行解析。
- **地图视图**：基站按状态着色（运行中 / 降级 / 未组网 = 灰），Tag 实时位置与轨迹，z 无效时显示 `~` 而不是伪精确的平面高。
- **设备列表**：在线 / 见过（`+SEEN`）/ 离线三态，类型冲突（`+DEVTYPE`）单独标记。
- **坐标配置**：单站对话框 + 批量写入。
- **组网向导**：选 Root → 勾选 roster → 选槽序（默认按到 Root 距离排序）→ 下发 `AT+NETSTART`；按钮状态由 `net_phase()` 驱动（"组网中 n/m" → "✓ 组网成功" / "⚠ 降级运行"），名单不全时**绝不**显示成功。
- **固件升级**：单机 OTA 与批量 OTA（基站 / 标签分别选）。
- **轨迹管理**：清除标签轨迹、离群点剔除（按 0..1000 质量刻度，绿 ≥700 / 黄 ≥400 / 红 <400 / 离群 <300）。

---

## 硬件与射频配置

| 项 | 值 |
|----|----|
| MCU | STM32L412KBUx |
| UWB | DW3210 / DW3000 |
| 信道 | Channel 9（4940 MHz） |
| 前导码 | `DWT_PLEN_128` + `DWT_PAC8` |
| 速率 | `DWT_BR_6M8`（6.8 Mbps） |
| 天线延迟 | TX = RX = 16385 |
| 调试串口 | 921600 8N1（bootloader 引导日志仍为 115200） |

> `dwt_configure()` 的返回值**必须检查**：PLL 自校准失败会静默留在 FOSC 上，跨站率差远超 20 ppm 预算。

---

## 目录结构

```
.
├── shared/                  ← 真正的公共代码与构建目录
│   ├── fusion_anchor/       基站固件逻辑（Root/Child 同一份）
│   ├── fusion_tag/          标签固件逻辑
│   ├── downlink/            TDOA 解算器
│   ├── shared_data/         协议头、时钟同步、共享常量
│   ├── platform/            Keil 移植层
│   ├── decadriver/          DW3210 驱动
│   └── config/              配置
├── uwb_tag/                 标签 Keil 工程
├── uwb_anchor/              基站 Keil 工程
├── uwb_gateway/             网关 Keil 工程
├── uwb_gateway_py/          上位机（uwb_host.py）
├── bootloader/              Bootloader
├── docs/                    架构、方案、评审文档
├── test/                    宿主端测试（`solver_host_test.c`：求解器可执行回归）
└── API/                     ⚠️ DW3000 官方示例 + **陈旧副本**，勿改
```

> ⚠️ **`API/Src/examples/ex_09b_fusion_anchor/`、`ex_09a_fusion_tag/`、`ex_10a_downlink_tag/` 里是旧版源码副本**（行数与现行版本差几千行），且 `API/DWS3000_STL412.uvprojx` 真的在编译 ex_09b 那两份。请**不要**在那些文件里改代码——改动不生效。
>
> 真正的代码在 `shared/` 下，`uwb_*/` 里是 Keil 工程与 `main.c` 入口。

---

## 文档

| 文档 | 内容 |
|------|------|
| [`docs/系统架构与算法说明.md`](docs/系统架构与算法说明.md) | **活文档**：流程分层、算法细节、已知偏差（§5）、TDMA 鲁棒性分析（§3.13）、误差预算更正（§3.15） |
| [`docs/UWB_TDOA3_Optimization_Plan_v2.md`](docs/UWB_TDOA3_Optimization_Plan_v2.md) | 优化方案 v2（**当前有效的方案**） |
| [`docs/UWB_TDOA3_Optimization_Plan.md`](docs/UWB_TDOA3_Optimization_Plan.md) | 优化方案 v1，**已降为历史备份**，其三条主要结论已被 v2 推翻 |
| [`docs/粮库UWB定位系统技术方案.md`](docs/粮库UWB定位系统技术方案.md) | 应用侧方案 |
| [`docs/代码审查报告.md`](docs/代码审查报告.md) | 2026-11-20 代码审查轮：11 项已修复 + 16 项未修复清单（含位置、后果、优先级） |
| [`docs/Zone_Mesh_Plan_Review.md`](docs/Zone_Mesh_Plan_Review.md) | 2026-11-24：Zone Mesh 方案评审 —— 5 项待拍板事项的结论 + 方案 3 处前提更正 + 求解器退化保护的宿主端实测 |
| [`docs/DW3000_Delayed_TX技术手册.md`](docs/DW3000_Delayed_TX技术手册.md) | 延迟发送机制 |

**活文档约定**：任何改动影响到流程或算法的提交，必须**同一次提交**更新 `docs/系统架构与算法说明.md`。

---

## 已知约束

- **z 维本质不可辨识**（共面锚点）。`Z_VALID` 标志就是为此存在。真正的三维部署需要"标签安装高度已知 → 固定 z 解 x/y"，目前没有这条配置链路。
- **Tag 侧速率估计已改成栅格基（M7/P1-A）**：分母用 `轮次差 × 标称周期`（精确），分子用 `rx_local − tx_err`（截断被抵消），基线取 8~16 轮滑窗的最老一条、取最近 5 次中位数。理论精度 ≈1.25~2.5 ppm，**待实测**。旧写法 `Δrx / Δtx` 因接受条件 `d_tx < 2^30` 而一轮就是 3.19e9 DTU ⇒ **那条通道从未产生过样本**。
- **`tx_err` 不解决栅格摆放误差**，那需要 Root 侧自标定。
- **锚点坐标的 flash 持久化是桩实现**：重启后 `COORD_VALID` 会清零，需重新下发坐标。
- **上行无调度**：多个 Tag 共享 slot 0 的保护窗，靠 ALOHA 抖动避让，标签一多就会撞。正式方案需要每 Tag 独立上行槽。
- **OTA** 功能存在，但未在真实硬件上验证过。

---

## 贡献约定

- 每个离散改动单独提交，conventional-commit 前缀 + 中文一行标题。
- 落在 `feature/ds-twr-sts`，之后 fast-forward `main` 并把两个分支一起推。
- 涉及流程/算法的改动，同 commit 更新 `docs/系统架构与算法说明.md`。
- 本机无 ARM 工具链，只能做 WSL 桩语法检查；**编译与上机验证的责任在上机侧**。
