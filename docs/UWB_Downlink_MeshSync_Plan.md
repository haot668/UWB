# UWB 下行 TDOA 定位系统 —— 完整改造方案
## 「上位机组网 + 信标间 Mesh 同步 + 每信标固定时隙下行 + 标签侧高频输出」

- 版本：v1.0
- 日期：2026-11-24
- 目标代码基线：`D:\Work\UWB_project\UWB_V0.0.1`
- 文档性质：**纯方案文档，不含代码改动**。本文档为团队开发路线图，所有条目均可直接转为编码任务。

---

## 0. 结论摘要（先看这一节）

### 0.1 目标架构一句话

> **上位机/网关是唯一的「组网协调者」（下发时隙表与网络名单），但不是时钟主节点。
> 信标之间用双向时间戳交换（TWTT）测出彼此的时钟相对偏移，通过偏移洪泛在全网形成统一时间域；
> 每个信标在自己的固定时隙内广播带「本地 TX 时间戳 + 相对参考时基偏移」的信标帧；
> 标签收到这些帧后用 `rx - tx - off` 组成到达时间，做 TDOA 解算，并以 20~50Hz 高频输出坐标。**

### 0.2 与空循环（Nooploop）uBeacon 的对应关系

| 空循环 uBeacon | 本方案 | 说明 |
|---|---|---|
| uBeacon Tool 一键/手动部署 | 上位机组网（选锚 → 配坐标 → 下发名单+时隙） | 同思路，网关为协调者 |
| 指示灯 橙（待同步）→ 绿（同步完成） | 组网状态：NETWORKING → RUNNING / DEGRADED | 网关已有 `NET_PHASE_*` 状态机 |
| location_link（定位链路，要求少遮挡） | 参与 TDOA 的锚之间：需相互可达 + 偏移可测 | 对应「链路质量矩阵」 |
| mesh_link（通信链路，抗遮挡） | 仅转发偏移、不参与 TDOA 的中继链路 | 对应偏移洪泛多跳 |
| 「未同步链路时蓝绿灯同时闪」 | 链路未同步 = 该链路未收敛到可接受精度 | 对应 `link_bm` 同步位图 |
| 双向收发率 > 85% 才算健康 | 双向收发率门限，低于门限的链路不参与偏移融合 | 直接采纳 |
| Beacon Link Ranging Results（信标间测距） | 本方案用 TWTT 偏移 + 距离自检（可选 TWR 校验） | 见 §2.3 |
| 每信标 1Hz 下行、50Hz 输出、10cm | **参数化**：下行 1/2/5/10/20Hz 可配；输出 20~50Hz | 见 §0.4 |
| Tag 侧解算，输出 pos/posNoise/vel/velNoise/time | 现有 `tag_solve` + 新增 α-β/卡尔曼外推 | 已有 `FUNC_DL_POS_REPORT` |

### 0.3 核心技术变化（本次改造的实质）

| 项 | 现状 | 目标 |
|---|---|---|
| 时基来源 | 单一 Root 锚点（`cs_level==0`），其余锚是 child | **无 Root**，全网对称，任意锚都能离线续跑 |
| 时钟对齐手段 | Root 栅格 slot 绝对对齐（`tdma_grid_target` / `tdma_may_tx`） | **锚间 TWTT 相对偏移 + 偏移洪泛**，slot 只负责防碰撞 |
| 偏移估计 | `clock_sync_update` 只对 Root 单实例（`clock_sync.h:135`） | **每邻居一个 TWTT 卡尔曼实例 + 全网偏移表** |
| 标签端 TDOA 配对 | 依赖「同一 round + slot 栅格补偿」+ `s_root_rate` | `TOA_i = rx_i - tx_i - off_i`，与 round/slot 解耦 |
| 锚数上限 | 8（`NET_MAX_SLOTS`/`DL_MAX_TRACKED_ANCHORS`，`downlink_protocol.h:54/183`） | **16** |
| 故障模式 | 单向链路 → Root 选举失败 → 全网 slot=255 → TDOA 全 0 | 单向链路只影响该条边的偏移精度，其余边仍可用；中继可补 |

### 0.4 必须先讲清的一个矛盾（诚实提示）

空循环标称「每信标 1Hz 下行 + 50Hz 输出 + 10cm」——那是**静态/低速**场景（文娱、体育、资产盘点）。

本项目是**机器人导航**，速度 1~2 m/s：

- 若下行真的只有 **1Hz**，两次定位更新间隔 1s，机器人 1.5m/s 时误差可达 **1.5m**，与 20cm 目标差一个数量级；
- 1Hz 下行 + 20ppm 晶振，锚间相对频率漂移在 1s 内累积 **20µs = 6000m 等效路径差**，必须靠高阶（频率+二阶）外推才能压住，工程上不稳健。

**本方案的折中（推荐落地值）**：

- 下行周期做成**可配**：`1 / 2 / 5 / 10 / 20 Hz`；粮仓推荐 **10Hz（16锚 × 6.25ms 槽 = 100ms 一轮）**；
- 标签侧用 **α-β 滤波 / 常速卡尔曼外推**，在两次下行更新之间以 **20~50Hz** 输出坐标，并附带 `posNoise`（位置不确定度）随外推时间增长；
- 外推超过 `T_outdated`（建议 300ms）仍未收到新下行 → 标记 `STALE`，上位机置灰，不输出假坐标；
- 20cm 精度留作 P3 阶段（需天线延时标定 + 频率二阶项 + 距离门限优化），P0~P2 先把「组网 → 同步 → 下行 → 解算 → 上位机显示」主流程走通。

---

## 1. 目标架构与端到端时序

### 1.1 分层图

```
┌──────────────────────────────────────────────────────────────────────┐
│  4. 应用层 / 上位机 (uwb_gateway_py)                                  │
│  · 选锚 → 配坐标 → 分配时隙表 → 下发组网                              │
│  · 链路质量矩阵（双向率/偏移残差/是否同步）· 地图 · 轨迹 · 告警        │
└───────────────▲──────────────────────────────────────────────────────┘
                │ UART/TCP 下行指令
┌───────────────┴──────────────────────────────────────────────────────┐
│  3. 网关 (uwb_gateway)                                                │
│  · 协调者（Coordinator, 不是时钟主节点）                              │
│  · 维护 roster / slot 表 / 组网状态机 / 链路健康度汇总                │
└───────────────▲──────────────────────────────────────────────────────┘
                │ UWB 空口
┌───────────────┴──────────────────────────────────────────────────────┐
│  2. 信标层 (fusion_anchor)  —— 无主从、全对称                         │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐               │
│  │ Anchor 0     │──│ Anchor 1     │──│ Anchor 2     │  mesh 同步    │
│  │ slot 0       │  │ slot 1       │  │ slot 2       │  (TWTT 偏移)  │
│  │ off_to_ref   │  │ off_to_ref   │  │ off_to_ref   │               │
│  └──────────────┘  └──────────────┘  └──────────────┘               │
│   每锚固定时隙下行：帧内含 [tx_ts(5B) | ref_rank | off_to_ref | ...]  │
└───────────────▲──────────────────────────────────────────────────────┘
                │
┌───────────────┴──────────────────────────────────────────────────────┐
│  1. 标签层 (fusion_tag)                                               │
│  · 收集各锚下行帧 → 计算 TOA_i = rx_i - tx_i - off_i                  │
│  · TDOA 解算 (≥3 锚, 加权最小二乘) → α-β 外推 → 20~50Hz 输出          │
└──────────────────────────────────────────────────────────────────────┘
```

### 1.2 完整业务时序

```
t0  上电：所有锚/标签上电，锚进入 NET_IDLE，发 300ms 周期 discovery
t1  网关/上位机：用户勾选 N 个锚（≤16），逐个写入坐标（现网功能已有）
t2  上位机点击「组网」：
    - 上位机按链路质量 + 物理邻近度生成 slot 表（不按 rank 排序！见 §7.3）
    - 网关广播 FUNC_NETWORK_START：roster(rank列表) + slot 表 + ref_rank + 组网参数
t3  锚收到 NETWORK_START：
    - 记录 roster / 自己 slot / ref_rank，进入 NET_JOINING
    - 不再指望 Root，而是**主动发起 TWTT 探测**（§5.4）
    - 收到邻居的 offset 洪泛 → 更新自己的 off_to_ref
t4  收敛判据：每个锚满足
    - 至少有 2 个邻居的偏移残差 |Δ 残差| < 阈值（建议 15 DTU ≈ 4.7cm）
    - 且到 ref 的跳数 hops ≤ 4
    - 且反向双向率 ≥ 85%（门限可配）
    → 锚上报 FUNC_NETWORK_ACK(sync_ok=1, hops, quality)
t5  网关汇总：所有选中锚 ACK 且 sync_ok → NET_PHASE_RUNNING，上位机点灯：橙→绿
t6  稳态下行：超周期 = 一轮 = N × slot_len（16 锚 × 6.25ms = 100ms → 10Hz）
    - 每个锚在自己的 slot 发下行帧
    - 帧携带：本地 tx_ts(5B, precise) + ref_rank + off_to_ref(i32 DTU) + hops + 质量 + 坐标
t7  标签接收：在 round 窗口内收集各锚帧，算 TOA_i，做 TDOA 解算
    - 每收到一个新 round 的完整集合 → 解算一次（10Hz）
    - α-β 外推，20~50Hz 输出 P,x,y,z,Q
t8  上位机：地图显示已组网锚（绿）+ 标签轨迹；断链的锚置灰/红
```

---

## 2. 关键技术原理（为什么这样设计是对的）

### 2.1 TDOA 只需要锚点间相对偏移，不需要公共绝对时基

记锚 i 的本地时钟读数为 `L_i`，其相对公共参考 C 的偏移定义为 `off_i`，即：

```
L_i(t) = C(t) - off_i          （C 为公共参考时间域）
```

标签本地时钟 `L_T`，偏移 `off_T`。锚 i 在本地时刻 `tx_i` 发射，标签本地 `rx_i` 收到，路径时延 `d_i/c`：

```
(tx_i + off_i) + d_i/c = (rx_i + off_T)
→  TOA_i ≡ rx_i - tx_i - off_i = off_T - d_i/c
```

于是：

```
TDOA_ij = TOA_i - TOA_j = (rx_i - tx_j差...) 具体为：
TDOA_ij = (rx_i - tx_i) - (rx_j - tx_j) - (off_i - off_j)
```

**结论（关键）**：

1. `off_T`（标签自身时钟偏移）在差分中被**完全消掉** → **标签的时钟不需要被同步**；
2. 只需要锚点之间的**相对**偏移 `off_i - off_j` → **不需要任何 Root/主时钟**；
3. 锚只需在帧里公布「我的 tx_ts（本地钟）+ 我到公共参考的 off」，任意两个锚的 off 相减即得相对偏移。

这正是「不搞主从时钟」诉求的理论支撑。

### 2.2 锚间相对偏移的测量：TWTT（IEEE 1588 式双向时间戳交换）

**为什么不能只用单向 TOA**：单向 TOA 需要知道锚间距离 d，而距离本身有测距误差（DW3210 双向测距典型 ±10~30cm → 0.33~1ns → 10~30cm 路径误差），会成为时隙对齐误差的直接来源。

**TWTT 做法（距离项自动抵消）**：锚 i 发起探测帧，锚 j 应答，i 侧记录 4 个时间戳：

| 记号 | 含义 | 时钟域 |
|---|---|---|
| t1 | i 发射探测帧 | i |
| t2 | j 收到探测帧 | j |
| t3 | j 发射应答帧（**延时发送，精确时刻**） | j |
| t4 | i 收到应答帧 | i |

两向飞行对称（静态锚点，同一路径）：

```
t2 + off_j = t1 + off_i + d/c        →  A = t2 - t1 = d/c + (off_i - off_j)
t4 + off_i = t3 + off_j + d/c        →  B = t4 - t3 = d/c + (off_j - off_i)
⇒ A - B = 2(off_i - off_j)
⇒ Δ_ij ≡ off_i - off_j = (A - B) / 2      ← 无需知道 d！
⇒ d/c = (A + B) / 2                        ← 顺带得到距离，可做链路质量自检
```

实现要点：

- **j 的应答必须用延时发送（delayed TX）**，使 `t3` 为精确编程时刻（去掉发送抖动）。本项目 `fusion_anchor.c:1110` 的 `anchor_tx_timesync` 已具备该能力与 `s_tx_delay_dtu` 标定（`fusion_anchor.c:391`），可直接复用；
- **A、B 是跨时钟的差值**，在表达式里各自已经含了 `off` 的加减，代数上严格成立（推导见上），无需额外换算；
- 40bit `DW_TIME` 单位 1 DTU ≈ 2ns（499.2MHz），路径差 30cm ≈ 150 DTU；目标 20cm ≈ 100 DTU → **偏移测量残差需 < 30 DTU**；
- **前提**：两向路径对称。粮仓内静态锚点、金属遮挡会破坏对称性 → 用 A+B 反推的距离做异常检测（若 `|A+B|` 与 TWR 测距差 > 门限，判该边「不可信」，降权）。

### 2.3 偏移洪泛（Offset Flooding）形成统一时间域

TWTT 给出的是**边**上的相对偏移。要得到「所有锚都相对同一参考 R」的偏移，需要路径累积：

```
off_i(to R) = off_j(to R) + Δ_ij
```

洪泛规则（每锚一条下行帧即可携带，天然广播）：

- 每个锚维护 `ref_rank`（参考锚 rank）与 `off_to_ref`（i32, DTU），以及 `hops`、`quality`、`updated_ms`；
- 收到邻居 j 的帧，若 j 的 `(ref_rank, off_to_ref, hops)` 满足
  `hops_j + 1 < hops_me` 或（同跳数但残差更小）→ 更新自己的 `off_to_ref = off_j + Δ_ij`，`hops = hops_j + 1`；
- 参考锚自身 `off_to_ref = 0, hops = 0`；
- 允许**参考切换**：若某邻居提供更短路径且其 ref 与我不同，允许「以邻居的 ref 为准」并同步切换 ref_rank（带迟滞，避免抖动）。

**这解决了历史痛点**：此前「R=488↔R=209 单向可达」导致 Root 选举失败、全网 slot=255、TDOA 全 0。现在单向链路只让**该边**的偏移不可测（该边不参与融合），只要剩余图连通，偏移仍可通过多跳洪泛收敛。

### 2.4 为什么不把「绝对对齐」交给 slot 栅格

现有实现用 `tdma_grid_target` / `tdma_may_tx`（`fusion_anchor.c:975` / `1055`）让所有锚把发射时刻对齐到 Root 的栅格。这带来两个硬约束：

1. Root 挂掉 → 全网瘫痪；
2. 锚必须能听到 Root 才能对齐，链路要求比 TDOA 本身更苛刻。

改造后 slot 只承担**防碰撞 + 限定观测窗口**两个职责：

- 防碰撞：不同锚不同时发射；
- 窗口约束：标签在同一轮（100ms）内收集各锚帧，保证 `off` 外推时间短（频率漂移项小）。

由于每帧自带 `tx_ts` 与 `off`，**即使两锚的帧不在同一轮、slot 不连续**，TDOA 依然成立（只要 `off` 外推有效期内）。

### 2.5 频率漂移与外推

锚间晶振差异（±20ppm）导致 `off` 随时间线性变化：

```
off_i(t) = off_i(t0) + (f_i - f_ref) × (t - t0)
```

TWTT 每轮（100ms）更新一次，可同时估计**频率**（二阶卡尔曼：状态 = [offset, rate]）。收敛后残差 ≈ 速率估计误差 × Δt，可压到亚 DTU 量级。

**因此频率项必须建模**，这是「1Hz 下行也能工作」的前提，也是本方案允许把下行做成 1Hz 的技术依据（但输出频率仍受限于定位刷新需求，故推荐 10Hz 下行）。

### 2.6 标签侧解算

```
TOA_i = rx_i - tx_i - off_i            （i = 1..N）
TDOA_ij = TOA_i - TOA_j                （参考锚 = 质量最好的锚）
约束：|TOA_i - TOA_ref| × c ≤ 150m（路径差上限）
求解：加权最小二乘（权重 = 锚帧质量 × 噪声因子），输出 (x,y,z) + 残差
外推：α-β 滤波，输出 20~50Hz，posNoise 随外推时长增长
```

现有的 `tag_solve`（`fusion_tag.c:489`）已经具备：≥3 有效锚筛选、按 `quality*1000 - age` 选参考锚、TDOA ±150m 窗口、坐标有效性过滤、`desynced` 排除。**改造点是**：把「slot 栅格补偿 + `s_root_rate` 单参考」替换为「逐锚 `off_i` 修正」。

---

## 3. 现状 vs 目标 差异总表

| # | 模块 | 现状（代码位置） | 目标 | 影响等级 |
|---|---|---|---|---|
| 1 | 常量 | `NET_MAX_SLOTS=8` / `NET_MAX_PARTICIPANTS=8` / `DL_MAX_TRACKED_ANCHORS=8`（`downlink_protocol.h:54,77,183`） | 全部 → 16 | 高 |
| 2 | 邻居表 | `ANCHOR_MAX_NEIGHBORS = DL_MAX_TRACKED_ANCHORS`（`fusion_anchor.c:61`），实为 8 | 16（每锚最多跟踪 16 个邻居） | 高 |
| 3 | 时序常量 | `DL_TIMESYNC_PERIOD_MS=50`（=8槽×6.25ms）、`DL_SLOT_DTU_US=6250`（`downlink_protocol.h:176,178`） | **动态**：`DL_TIMESYNC_PERIOD_MS = N × SLOT_LEN`；N 由组网配置决定 | 高 |
| 4 | 时钟同步 | `AnchorClockSync` 单实例对 Root（`clock_sync.h:135`） | 每邻居 TWTT 实例（K=8~12）+ 全网 `off_to_ref` 表 | 高 |
| 5 | Root 概念 | `cs_level==0` 为 Root，slot 表由 Root 构建（`tdma_build_table`, `fusion_anchor.c:805`） | Root 降级为「参考锚 / 协调者」；slot 表由网关下发 | 高 |
| 6 | slot 分配 | `tdma_build_table_from_roster` 按 rank 升序（`fusion_anchor.c:727`） | 上位机按**物理邻近/链路质量**分配（§7.3） | 中 |
| 7 | 下行帧 | `DL_TS_SLOT_TABLE_IDX`（8×u16）+ `DL_TS_COORD_IDX`（`downlink_protocol.h:326,327`） | 帧内新增 `(ref_rank u16, off_to_ref i32, hops u8, quality u8)`；slot 表扩 16 槽 | 高 |
| 8 | Tag 解算 | slot 栅格补偿 + `s_root_rate`（`fusion_tag.c:489` 区域） | `TOA_i = rx_i - tx_i - off_i` | 高 |
| 9 | Tag 输出 | 每次解算输出一帧 | 解算 10Hz + α-β 外推 20~50Hz + `posNoise`/`STALE` 标记 | 高 |
| 10 | 网关 | `FUNC_NETWORK_START` 已带 roster（`gateway_cmd.c:375`），有组网状态机（`uwb_host.py:45`） | 增加：slot 表下发、链路质量矩阵、橙→绿状态、16 锚上限 | 中 |
| 11 | 协议帧型 | 无 TWTT 探测/应答帧型 | 新增 `FUNC_LINK_PROBE 0xE6`（探测）、`FUNC_LINK_REPLY 0xE5`（应答）、可选 `FUNC_OFFSET_FLOOD 0xE4` | 高 |
| 12 | 兼容性 | — | 保留 legacy Root 栅格路径，编译期开关 `DL_CFG_MESH_SYNC`（默认开） | 中 |

---

## 4. 协议层改造清单

### 4.1 常量（`shared/shared_data/downlink_protocol.h`）

```c
/* 规模 */
#define NET_MAX_SLOTS            16u   /* 原 8 → 16 */
#define NET_MAX_PARTICIPANTS     16u   /* 原 8 → 16 */
#define DL_MAX_TRACKED_ANCHORS   16u   /* 原 8 → 16 */
#define ANCHOR_MAX_SLOTS         16    /* fusion_anchor.c:63，8 → 16 */
#define ANCHOR_MAX_NEIGHBORS     16    /* fusion_anchor.c:61 */

/* 时隙与轮次（动态化） */
#define DL_SLOT_DTU_US           6250u /* 保持 6.25ms：可容纳 ~200µs 空口帧 + 余量 */
#define DL_ROUNDS_PER_CYCLE      1u    /* 一轮 = N 槽；超周期不再固定 100ms */
#define DL_DOWNLINK_HZ_DEFAULT   10u   /* 默认 10Hz（16 锚 → 100ms 一轮） */
/* DL_TIMESYNC_PERIOD_MS 由 N×SLOT 计算，不再硬编码 50 */

/* Mesh 同步 */
#define DL_TWTT_MAX_NEIGHBORS    12u   /* 每锚最多维护的 TWTT 边 */
#define DL_OFFSET_HOP_MAX        4u    /* 偏移洪泛最大跳数 */
#define DL_LINK_RATE_MIN_PCT     85u   /* 双向收发率健康门限（对齐空循环 >85%） */
#define DL_OFFSET_RESIDUAL_MAX   30u   /* 偏移残差门限 (DTU) ≈ 9.4cm */

/* 新功能码（避开现有 0xE3~0xEE 已用段） */
#define FUNC_OFFSET_FLOOD        0xE4u
#define FUNC_LINK_REPLY          0xE5u
#define FUNC_LINK_PROBE          0xE6u
```

> 现有已用：`0xE3`(POS_REPORT) `0xE7`(TWR_CORR) `0xE8`(NETWORK_START) `0xE9`(NETWORK_ACK) `0xEC`(DISCOVERY) `0xED`(CLOCK_FEEDBACK) `0xEE`(BEACON) → `0xE4/0xE5/0xE6` 空闲，安全。

### 4.2 下行信标帧（`FUNC_DOWNLINK_BEACON 0xEE`）格式扩展

现有布局（`downlink_protocol.h:326` 起）：

```
[0..15]   头部 + tx_ts(5B @10) + flags(@15)
[18..43]  slot table (8 × u16 rank)
[44..51]  坐标 x/y/z
[52..53]  cycle id
[54..55]  presence bitmap
[56..60]  RX ref ts
[61..62]  RX ref cycle
```

**扩展后**（保持向后兼容，老字段偏移不变）：

```
[0..15]   头部 + tx_ts(5B @10) + flags(@15)          ← 不变
[16..17]  SLOT_TABLE 长度 u16                        ← 新增：槽数 N（用于按新偏移解析）
[18..49]  slot table (16 × u16 rank)                  ← 28 → 44 字节
[50..51]  ref_rank u16                                ← 新增：公共参考锚 rank
[52..55]  off_to_ref i32 (DTU, 本锚 → ref 的偏移)     ← 新增：核心字段
[56..57]  hops u8 + quality u8                        ← 新增（2 字节对齐）
[58..61]  cycle id u16 + presence bitmap u16         ← 位置顺延
[62..66]  RX ref ts (5B)
[67..68]  RX ref cycle u16
[69..76]  坐标 x/y/z (24bit 定点 ×3)
```

配套修改：
- `DL_TS_SLOT_TABLE_IDX` 28 保持不变（向后兼容），新增 `DL_TS_REF_RANK_IDX 50`、`DL_TS_OFF_REF_IDX 52`、`DL_TS_HOPS_IDX 56`、`DL_TS_QUALITY_IDX 57`、`DL_TS_CYCLE_IDX 58`、`DL_TS_PRESENT_IDX 60`；
- **帧长从 51 字节增加到 ~80 字节**：空口时间 @6.8Mbps ≈ 100µs，@2Mbps ≈ 340µs，仍远小于 6.25ms 槽；
- 新增标志位 `DL_TS_FLAG_OFF_VALID 0x10`（off 有效）、`DL_TS_FLAG_SYNCED 0x20`（该锚自身同步收敛）。

### 4.3 TWTT 帧

**`FUNC_LINK_PROBE 0xE6`（锚 i 广播/定向发送）**

```
[0]      头部
[1..2]   seq u16
[3..7]   tx_ts (5B, 本地钟，精确)
[8..9]   initiator_rank u16
[10]     slot_index u8
[11]     ttl u8 (mesh 多跳)
```

**`FUNC_LINK_REPLY 0xE5`（锚 j → 锚 i，定向）**

```
[0]      头部
[1..2]   seq u16（回显 probe 的 seq）
[3..7]   rx_ts_of_probe (5B, j 本地钟)
[8..12]  tx_ts_of_reply  (5B, j 本地钟，延时发送编程时刻)
[13..14] responder_rank u16
[15]     tx_err (DX_TIME 截断修正)
[16]     quality u8
```

**关键**：`tx_ts_of_reply` 必须是**延时发送的编程时刻**（含 `s_tx_delay_dtu` 修正），这样 `t3` 精确，`Δ = (A-B)/2` 才成立。

### 4.4 `FUNC_NETWORK_START` 扩展（网关 → 锚）

现有 `FUNC_NETWORK_START_LEN 16` + roster（`downlink_protocol.h:125,126`）。扩展：

```
[0..15]      原有固定字段
[16]         slot_count u8
[17]         ref_rank u16
[19]         slot_table: slot_count × u16 rank      ← 上位机分配的物理邻近序
[19+2N..]    downlink_hz u8, slot_len_us u16, sync_epoch u16, flags u8
```

> 现有实现已由 `FUNC_NETWORK_START` 下发 roster（`gateway_cmd.c:375-405`），因此**时隙表下发可复用同一帧**，改造量最小。

### 4.5 `FUNC_NETWORK_ACK` 扩展

现有 `FUNC_NETWORK_ACK_LEN 15`。新增：`hops u8`、`sync_quality u8`、`offset_residual i16`、`neighbors_ok u8`、`sync_ok u8`。网关据此判定「橙→绿」。

---

## 5. Anchor 端改造（`shared/fusion_anchor/fusion_anchor.c`）

### 5.1 新增数据结构

```c
/* 每邻居一条 TWTT 边 */
typedef struct {
    uint16_t rank;
    bool     valid;
    int32_t  offset_dtu;      /* Δ_ij = off_i - off_j */
    float    rate_ppb;         /* 频率估计 */
    uint16_t seq_last;         /* 最近一次探测序号 */
    uint32_t last_tx_ms;       /* 最近一次主动探测时间 */
    uint32_t rx_cnt, tx_cnt;   /* 双向计数（算双向率） */
    uint8_t  hops;             /* 到该邻居的偏移跳数（1=直连） */
    uint8_t  quality;          /* 0..100 */
    int32_t  resid_dtu;        /* 残差 EMA */
} AnchorTwttEdge;

/* 全网偏移表 */
typedef struct {
    uint16_t ref_rank;
    int32_t  off_to_ref;       /* i32 DTU */
    uint8_t  hops;
    uint8_t  quality;
    uint32_t updated_ms;
} AnchorOffsetState;
```

锚全局状态新增：
- `AnchorTwttEdge twtt[DL_TWTT_MAX_NEIGHBORS];`
- `AnchorOffsetState off_state;`
- `uint16_t twtt_seq;`
- `uint8_t  my_slot;`（由网关下发，替代 Root 计算）
- `uint16_t net_ref_rank;`

### 5.2 时钟同步模块改造（`shared/shared_data/clock_sync.h/.c`）

**保留** `AnchorClockSync`（`clock_sync.h:135`）作为**通用标量卡尔曼**，但新增一个**二阶（offset+rate）**实例类型：

```c
typedef struct {
    float offset_dtu;   /* 状态1 */
    float rate_dtu_s;   /* 状态2, DTU/s */
    float P00, P01, P11;
    float q_off, q_rate;
    bool  init;
} ClockKalman2;
```

新增 API：
- `clock2_init(ClockKalman2*)`
- `clock2_update(ClockKalman2*, float meas_dtu, float dt_s)` —— 输入 TWTT 测得的 `Δ` 残差
- `clock2_predict(ClockKalman2*, float dt_s)` —— 外推到当前时刻

> 现 `clock_sync_init/update`（`clock_sync.h:206,229`）保持不动（legacy Root 路径仍需要），只是新增平行实现，避免破坏既有链路。

### 5.3 下行帧构造改造（`anchor_tx_timesync`, `fusion_anchor.c:1110`）

在现有填充逻辑（`fusion_anchor.c:1152` 设 `TX_TS_PRECISE`、`:1188` 填 `tx_err`、`:1249` 填 `COORD_VALID`）**之后追加**：

- `ref_rank` = `s_off_state.ref_rank`
- `off_to_ref` = `s_off_state.off_to_ref`（若有效则置 `DL_TS_FLAG_OFF_VALID`）
- `hops` / `quality`
- 槽表改为 16 槽写入（`for (si=0; si<ANCHOR_MAX_SLOTS; si++)`，`fusion_anchor.c:1228` 已有此循环，改上限即可）
- presence bitmap 从 u16 → u32（16 位）

### 5.4 TWTT 探测流程（新增）

**发起侧（锚 i）**：

```
每 DL_TWTT_PROBE_PERIOD_MS（建议 100ms，与轮同步）:
  if (存在已到探测时刻且超时的邻居 j) {
      选 j（按 quality 升序，超时最久优先）
      seq = ++twtt_seq
      发 FUNC_LINK_PROBE（tx_ts = 发送编程时刻 + s_tx_delay_dtu）
      记录 probe_pending[j] = {seq, t1}
      超时 = 2 × slot_len + 2ms
  }
```

**应答侧（锚 j 收到 probe）**：

```
  收到 FUNC_LINK_PROBE:
    t2 = 本地接收时刻（精确到 DTU）
    计算 t3 = 立即延时发送时刻 = t2 + REPLY_DELAY_US（按 j 的 slot 错开，防碰撞）
      REPLY_DELAY_US = DL_SLOT_DTU_US + (j_slot * 40us)   ← 每邻居错开，避免多应答同槽碰撞
    dwt_starttx(delay=t3)
    应答帧内填 rx_ts_of_probe=t2, tx_ts_of_reply=t3
```

**计算侧（锚 i 收到 reply）**：

```
  A = t2 - t1          (跨钟差，DTU)
  B = t4 - t3
  delta_ij = (A - B) / 2       /* off_i - off_j */
  dist_c  = (A + B) / 2       /* 锚间距离（自检用） */
  clock2_update(edge[j], delta_ij, dt)
  edge[j].offset_dtu = clock2_predict(edge[j], dt_now)
  rx_cnt++; tx_cnt++ (j 侧对应关系由 j 的 reply 计数)
```

**双向率统计**：
- `tx_cnt` = 本锚发出的 probe 数（j 会看到 → j 记录 `rx_cnt`）；
- 每锚在收到邻居帧时置 `edge[j].rx_cnt++`；
- 双向率 = 2 × min(rx,tx) / (rx + tx)，或更简单用 `reply_ok_cnt / probe_cnt`；
- 低于 `DL_LINK_RATE_MIN_PCT` 的边不参与偏移融合。

### 5.5 偏移洪泛（新增）

```
anchor_rx_timesync(fusion_anchor.c:1978) 收到邻居 j 的下行帧:
  1) 更新 edge[j] 的 rx 统计、时间戳
  2) 读取帧中 (ref_rank, off_to_ref_j, hops_j, quality_j)
  3) 若 j 是直连邻居且已有 TWTT delta:
       cand = off_to_ref_j + delta_ij(off_j - off_i? 方向需统一)
       统一定义：delta_ij = off_i - off_j ⇒ off_i = off_j + delta_ij
       cand_off_i_to_ref = off_to_ref_j - delta_ij      ← 注意符号
     若 hops_j + 1 < hops_me 或 (同 hops 且残差更小) → 采纳
  4) 若 j 的 ref_rank 与我不同且其路径更短 → 允许切换 ref（带 3s 迟滞）
  5) 本锚 off 变化 > 阈值 → 置为「需要重新同步」标记
```

**参考锚选取**：默认由网关指定 `ref_rank`（建议选链路质量最好、位置居中的锚，**不要求它能听到所有锚**）。参考锚自身 `off_to_ref = 0, hops = 0`。

### 5.6 slot 与发射调度改造

现状：`tdma_may_tx`（`fusion_anchor.c:1055`）依据 Root 栅格 `tdma_grid_target`（`:975`）决定是否发。**改造为**：

```
允许发射条件：
  1) net_state == RUNNING（组网成功）
  2) my_slot != 255
  3) 当前本地栅格时间落在 my_slot 的窗口内
     窗口起点 = round_start_local + my_slot * DL_SLOT_DTU_US
     其中 round_start_local 由「本锚本轮的第一个上行事件 + 固定栅格」本地维护
     → 只需锚间**相对**时间一致（相对偏移已知），无需绝对公共栅格
  4) 不在 mesh 探测/应答的禁发窗口内
```

> 关键：`round_start_local` 是**本地**维护的栅格（锚自选起点），只要各锚的栅格起点之间差一个常数（= 相对偏移），slot 就在统一时间域里对齐了。这就是 mesh 方案替代 Root 栅格的地方。

**legacy 路径保留**：`DL_CFG_ROOT_GRID` 编译开关，打开时用现有 `tdma_grid_target` 逻辑，用于对照实验。

### 5.7 组网状态机改造（`anchor_init` / `anchor_loop`）

现有：`NET_IDLE → SCAN → ELECTING → SYNC → RUNNING`（`fusion_anchor.c:3200` / `2786`）。

新状态机：

```
NET_IDLE ──收到 NETWORK_START──► NET_JOINING
                                   │  · 记录 roster / my_slot / ref_rank
                                   │  · 立即开始 TWTT 探测 + 收集邻居偏移
                                   ▼
                             NET_SYNCING  ──收敛判据满足──► NET_RUNNING
                                   │  · hops ≤ 4
                                   │  · ≥2 个邻居 residual < 门限
                                   │  · 双向率 ≥ 85%
                                   ▼
                             NET_DEGRADED ──掉线/残差超限──►（回落，保留最后可用 off）
```

**选举/ELECTING 逻辑删除或降级为「参考锚提名」**：不再要求全网收敛到唯一 Root，仅在无网关下发 ref_rank 时，用「rank 最小 + 链路质量最好」提名一个参考锚，作为兜底。

### 5.8 关键代码改动点清单（Anchor）

| 位置 | 现状 | 改动 |
|---|---|---|
| `fusion_anchor.c:61` | `ANCHOR_MAX_NEIGHBORS = DL_MAX_TRACKED_ANCHORS` | → 16 |
| `fusion_anchor.c:63` | `ANCHOR_MAX_SLOTS 8` | → 16 |
| `fusion_anchor.c:179` | `AnchorClockSync neighbors[]` | 增加 `AnchorTwttEdge twtt[]` |
| `fusion_anchor.c:344-347` | Root 网格残差数组 | 保留（legacy） |
| `fusion_anchor.c:727/761/805` | 三套 slot 表构建函数 | 保留 legacy；新增「网关下发表」为首选路径 |
| `fusion_anchor.c:975/1055` | `tdma_grid_target` / `tdma_may_tx` | 改为「本地栅格 + 网关 slot」判定 |
| `fusion_anchor.c:1110` | `anchor_tx_timesync` | 追加 off/ref/hops/quality 字段 |
| `fusion_anchor.c:1978` | `anchor_rx_timesync` | 增加：邻居统计、偏移洪泛、坐标/槽表解析扩 16 |
| `fusion_anchor.c:2678` | `anchor_process_rx` | 增加 TWTT 帧分发 |
| `fusion_anchor.c:2786` | `anchor_loop` | 增加探测调度、超时处理、状态机推进 |
| `fusion_anchor.c:3200` | `anchor_init` | 初始化 twtt/off_state |
| `fusion_anchor.c:3200` 附近 | `dl_set_beacon_interval` (`:3192`) | 下行周期改为可配 |

---

## 6. Tag 端改造（`shared/fusion_tag/fusion_tag.c`）

### 6.1 收集与配对

现状 `tag_rx_timesync`（`fusion_tag.c:1275`）已解析 tx_ts / flags / 坐标 / 槽表。改造：

- 解析新增字段 `(ref_rank, off_to_ref, hops, quality)`；
- **一致性校验**：同一轮内各锚的 `ref_rank` 必须一致，否则该轮数据作废（标记 `ref_mismatch`）；
- `hops` 超过 `DL_OFFSET_HOP_MAX` 的锚，其 off 外推误差大 → 降权或排除；
- 记录 `off_updated_ms`（发射方自己的时间戳）+ 本地接收时刻，用于外推。

### 6.2 TOA 计算（替换 slot 栅格补偿）

```
现状（fusion_tag.c:489 区域）：
    toa = rx_ts - (tx_ts + slot_comp + s_root_rate 修正)
目标：
    toa_i = rx_ts_i - tx_ts_i - off_to_ref_i
    （off 已由发射方按其发射时刻给出，标签只需读取）
```

删除/停用：`DTU_PER_SLOT` 槽补偿、`s_root_rate` 单参考缩放。这两项是 Root 架构的产物，mesh 架构下不再成立。

**注意**：`off_to_ref` 是发射方在**其发射时刻**的偏移估计；若发射方到参考的路径较远，off 更新滞后，标签需用 `tx_ts` 做一次外推（用锚端频率估计 `rate` 外推到发射时刻）。为此帧内建议增加 `off_rate`（可选，i32 DTU/s），或标签侧用相邻两帧的 off 差分自行估率。

### 6.3 解算与滤波

- 保留 `tag_solve`（`fusion_tag.c:489`）的主体：≥3 有效锚、`quality*1000 - age` 选参考锚、TDOA ±150m 窗口、坐标有效性、`desynced` 排除、tracker 槽位管理与淘汰（不淘汰 slot==0 的 Root → 改为「不淘汰质量最好的两个」）；
- **新增加权最小二乘权重**：`w_i = quality_i / (1 + age_i/τ) / σ_i²`；
- **新增残差输出**：解算残差 RMS → 用于 `posNoise` 初值；
- **新增 α-β 外推器**（每轴独立）：
  ```
  predict: x' = x + v·Δt
  update (测量 z):  r = z - x'
             x = x' + α·r
             v = v + β·r/Δt
  ```
  α、β 按定位周期与速度上限（≤3m/s）整定；
- 输出节拍 20~50Hz（`DL_TAG_OUT_HZ`，建议 25Hz）；
- `posNoise` = 残差基值 + 外推时长 × 速度不确定度；
- **STALE 判定**：超过 `DL_TAG_STALE_MS`（300ms）无新解算 → 停止输出坐标或输出最后一次值 + `STALE` 标志（上位机置灰），避免机器人按过期坐标走。

### 6.4 标签端频率

- 解算触发：收到新 round 完整集合 → 解算（10Hz）；
- 外推输出：定时器 25Hz；
- 若下行周期设为 1Hz，则 `posNoise` 会快速变大 → 上位机提示「下行速率过低」。

### 6.5 标签端改动点清单

| 位置 | 改动 |
|---|---|
| `fusion_tag.c:328` `tag_build_pos_report` | 增加 `posNoise`、`STALE`、速度分量字段 |
| `fusion_tag.c:489` `tag_solve` | 改用 `toa = rx - tx - off`；权重；残差输出 |
| `fusion_tag.c:1054` `tag_report_publish` | 增加 posNoise/vel |
| `fusion_tag.c:1135` `tag_solve_and_report` | 解算与发布分离（解算 10Hz / 发布 25Hz） |
| `fusion_tag.c:1144/1153` tracker 槽位 | 淘汰规则改为「不淘汰质量前二」 |
| `fusion_tag.c:1240/1266/1275` | `tag_now_sys_ext`/`tag_rx_ts_ext`/`tag_rx_timesync` 解析新字段 |
| `fusion_tag.c:1676` `tag_tx_pos_report` | 上报 posNoise/vel |
| 新增 | α-β 滤波器模块 `tag_alpha_beta.c/.h` |

---

## 7. 网关与上位机改造

### 7.1 网关（`uwb_gateway/Src/gateway_cmd.c`）

| 位置 | 现状 | 改动 |
|---|---|---|
| `:312-322` | `gw_net_roster[NET_MAX_PARTICIPANTS]`（8） | 扩到 16 |
| `:327-334` | 「在栅」判定 = slot!=255 或 level0 | 增加 `sync_ok` 字段判定 |
| `:375-405` | `FUNC_NETWORK_START` 下发 | 扩展携带 slot 表、ref_rank、下行周期、sync_epoch |
| `:426-505` | ACK 统计与 roster 缺失检测 | 增加 hops/quality/residual 统计，输出「橙→绿」判据 |
| `:507-513` | roster 索引函数 | 适配 16 |
| `:870-907` | 重试按 TDMA slot 对齐 | 保持；16 锚时注意 slot 窗口不重叠 |

**新增网关职责**：
1. 维护 `link_health[16][16]`：由 ACK 上报的 `neighbors_ok` 汇总成链路质量矩阵；
2. 计算「组网成功」判据：选中锚全部 ACK + `sync_ok` + 关键链路双向率 ≥ 85%；
3. 向上位机上报 `net_phase`、`roster`、`sync_quality`、`link_matrix`。

### 7.2 上位机（`uwb_gateway_py/uwb_host.py`）

| 位置 | 现状 | 改动 |
|---|---|---|
| `:45-51` | `NET_PHASE_IDLE/STARTING/RUNNING/DEGRADED` | 增加 `NET_PHASE_SYNCING`（橙）与 `NET_PHASE_PARTIAL` |
| `:123-124` | `net_roster` / `net_missing_ranks` | 增加 `net_sync_quality`、`net_link_matrix` |
| `:363-428` | 组网按钮与状态提示 | 组网向导：选锚 → 配坐标 → 分配时隙 → 下发 → 进度条 → 完成 |
| `:486-492` | 「roster 顺序 = slot 顺序」的残余误差分析 | **修正**：slot 按物理邻近/链路质量排序，见 §7.3 |

### 7.3 时隙分配策略（重要修正）

现状按 rank 升序分配 slot（`tdma_build_table_from_roster`, `fusion_anchor.c:727`）。**rank 与物理位置无关**，会导致：
- 相距很远的两个锚占用相邻 slot → 标签在同一轮内先后收到它们，TOA 差大 → 路径差大 → 精度与解算稳定性变差；
- 更严重：相邻 slot 的锚若距离远，标签在该轮内接收时间跨度变长。

**建议：上位机按「物理邻近（坐标）+ 链路质量」做聚类排序**，使 slot 相邻的锚在物理上也相邻（减少标签接收跨度），并把链路质量差的锚放到轮次末尾（留缓冲）。

同时，**上下行时隙应分离**：一轮 = N 个下行槽 + M 个 mesh 槽（N=16, M=16 → 100ms + 100ms = 200ms → 5Hz）。若希望 10Hz，则 mesh 探测与下行**共用同一轮的不同相位**：
- 相位 1（下行，N 槽）：锚按 slot 发信标帧
- 相位 2（mesh，N 槽）：锚按 slot 发 probe，应答在下一相位内错开回复
  → 一轮 200ms。若 mesh 探测频率可降到 2Hz（每轮只做 1/10 的边），则 mesh 探测用独立稀疏时隙，下行仍可 10Hz。

> **推荐简化（P0 阶段）**：先不做多跳 mesh，**用单跳双向 TWTT + 全连接假设**（粮仓 4~6 锚通常可全互达），下行 10Hz、mesh 5Hz 交替，轮长 100ms（下行 8 槽 + mesh 8 槽各 6.25ms = 100ms → 10Hz）。16 锚时轮长 200ms → 5Hz 下行，配合标签端滤波仍可满足导航。

### 7.4 上位机新增显示

- 链路质量矩阵热力图（绿/黄/红，数字=双向率%）；
- 每个锚的同步状态灯：橙（同步中）/ 绿（已同步）/ 红（失步）；
- 标签轨迹 + `posNoise` 可视化（误差圈）；
- 「下行速率」「锚数」「组网耗时」指标条。

---

## 8. 参数表（默认值 / 可配）

| 参数 | 建议默认 | 可配范围 | 说明 |
|---|---|---|---|
| `DL_DOWNLINK_HZ` | 10 | 1/2/5/10/20 | 下行刷新率 |
| `DL_SLOT_DTU_US` | 6250 | 3125~12500 | 槽长 |
| `DL_MAX_SLOTS` | 16 | 4~16 | 锚数上限 |
| `DL_TWTT_MAX_NEIGHBORS` | 12 | 4~16 | 每锚跟踪边数 |
| `DL_OFFSET_HOP_MAX` | 4 | 1~6 | 洪泛跳数上限 |
| `DL_LINK_RATE_MIN_PCT` | 85 | 70~95 | 链路健康门限（空循环同款） |
| `DL_OFFSET_RESIDUAL_MAX` | 30 DTU (≈9.4cm) | 15~60 | 偏移残差门限 |
| `DL_TWTT_TIMEOUT_MS` | 20 | 8~50 | 探测应答超时 |
| `DL_OFFSET_HOLD_MS` | 3000 | 1000~10000 | 偏移保持时长（超时则失步） |
| `DL_TAG_OUT_HZ` | 25 | 20~50 | 标签输出频率 |
| `DL_TAG_STALE_MS` | 300 | 100~1000 | 过期判定 |
| `DL_TDOA_CM_PER_DTU` | 0.46907 | 固定 | DTU→cm（`downlink_protocol.h`） |
| `DL_TAG_ALPHA` / `BETA` | 0.55 / 0.08 | — | α-β 滤波整定 |
| 天线延时标定 | 每锚实测 | — | **20cm 精度的关键**，见 §9.4 |

---

## 9. 实施阶段与验收标准

### P0：最小闭环（4 锚，桌面临时搭建）—— 目标 1~2 周

**范围**：单跳 TWTT（不做洪泛）、4 锚、网关手动下发 slot 表、下行 10Hz、Tag 单次解算输出（先不做滤波）。

**任务清单**：
1. 协议：新增 `FUNC_LINK_PROBE/REPLY`，扩展下行帧字段，扩 16 槽；
2. Anchor：TWTT 发起/应答/计算，`off_to_ref` 计算（参考锚固定为 rank 最小者）；
3. Anchor：slot 由网关下发，`tdma_may_tx` 改判定；
4. Tag：`toa = rx - tx - off`，`tag_solve` 改造；
5. 网关：`FUNC_NETWORK_START` 扩展带 slot 表；上位机组网按钮下发。

**验收**：
- 4 锚任意摆放，Tag 解算坐标**不是质心**（残差 < 50cm 量级即可，具体精度后调）；
- 连续 100 次解算坐标稳定（抖动 < 30cm）；
- 上位机能显示 4 锚在线且坐标正确。

### P1：滤波与高频输出（4~8 锚）

- 标签侧 α-β 外推，输出 25Hz，`posNoise`；
- 锚二阶卡尔曼（offset+rate）；
- 上位机：链路质量矩阵、橙→绿状态、posNoise 圈。

**验收**：机器人以 1m/s 直线移动，输出坐标与真值误差在 **P1 目标 ≤ 50cm**，输出频率 ≥ 20Hz，无跳变。

### P2：规模扩展（8~16 锚）+ mesh 多跳

- 16 锚常量放开；偏移洪泛 + 参考切换；中继锚（仅转发不定位）；
- 槽长/轮长按 §7.3 重排；
- 上位机按物理邻近分配 slot。

**验收**：16 锚、8 标签同开，无丢帧；任意移除 1 个锚（中间节点）后剩余锚仍能收敛（多跳生效）。

### P3：精度工程（20cm 目标）

- 每锚**天线延时标定**（收发各一次，标定值写入 OTP/配置区，帧内补偿）；
- 频率二阶项 + 温度补偿；
- 残差加权与异常帧剔除（距离门限 + A+B 自检）；
- 多帧滑窗最小二乘（用 2~3 轮做时间扩展以改善等效 SNR）。

**验收**：静态 20 点测距，最大误差 < 20cm，RMS < 10cm；动态 1m/s 轨迹误差 < 20cm。

### P4：产品化

- 链路健康度可视化、告警（失步/低双向率）；
- 配置持久化（坐标、slot 表、标定值）；
- 一键部署向导（对标 uBeacon Tool）。

---

## 10. 风险与回退

| 风险 | 影响 | 缓解 |
|---|---|---|
| TWTT 对称性被遮挡破坏 | 偏移误差大 | 用 `A+B` 反推距离与 TWR 交叉校验，不一致则该边降权；mesh 绕行 |
| 单向链路 | 部分锚无直连 | 洪泛多跳 + 中继锚；`link_bm` 标记 |
| 16 锚下轮长翻倍 → 5Hz 下行 | 动态误差 | 标签端滤波外推 + 上位机提示；必要时提高槽内速率（更短槽 + 更高 SPI/空口速率） |
| 晶振温漂 | 慢漂 | 二阶卡尔曼 + 频率外推 |
| 天线延时不一致 | 固定偏差（可到 30cm+） | P3 逐锚标定（**这是 20cm 的头号杀手**） |
| 改动面过大 | 回归风险 | legacy 开关 `DL_CFG_ROOT_GRID`（默认关），旧路径保留可对比 |
| 与既有上位机不兼容 | 上位机报错 | 协议帧保留旧字段偏移，网关向下兼容旧锚；新增功能码不冲突 |

**回退策略**：任何阶段出现无法收敛，`DL_CFG_ROOT_GRID=1` 编译回退到现有 Root 栅格方案（当前代码路径基本不动），保证系统始终有可用基线。

---

## 11. 需团队确认的开放问题

1. **锚数目标确认**：矩形仓 6 锚 / 圆筒仓 16 锚，是否直接按 16 设计（帧长、RAM 增加约 16×20B，可接受）？
2. **空口速率**：是否启用 DW3210 最高速率（6.8Mbps）以压缩帧时隙？当前 SPI 是否已足够（前面测过延迟，需确认峰值）。
3. **组网拓扑**：粮仓内锚是否要求全互达？是否允许布设「仅中继」锚？
4. **下行频率**：确认用 10Hz（16 锚需 5Hz）——若机器人速度高（>1.5m/s），是否接受标签端外推为主？
5. **坐标写入链路**：现上位机坐标写入已有功能，但历史上有过「写入后显示 0.02 0.02 0」的 bug，需回归测试覆盖（建议列为 P0 必测项）。
6. **上位机地图**：是否需要实时轨迹回放与历史查询？

---

## 附录 A：关键代码位置索引

| 主题 | 文件:行 |
|---|---|
| 协议常量（时序/槽/上限） | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\downlink_protocol.h:53,54,68,69,70,71,72,77,176,177,178,179,180,181,182,183` |
| 下行帧字段偏移 | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\downlink_protocol.h:326,327,328,329,337,338` |
| 功能码定义 | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\downlink_protocol.h:38,39,44,45,48,401` |
| NETWORK_START/ACK 长度 | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\downlink_protocol.h:125,126,146` |
| 时钟同步（标量卡尔曼） | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\clock_sync.h:135,206,229,237,251,259` |
| Anchor 全局状态 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:61,63,179,182,297,344` |
| 延时发送与 tx_err | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:391,398,410,416,1152,1188,1193,1249` |
| slot 表构建 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:727,761,805,829` |
| 栅格与发射守卫 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:871,905,959,975,1055` |
| 下行帧发送 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:1110,1228` |
| 下行帧接收 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:1978,2012,2023,2107` |
| Anchor 状态机 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:2786,2939,3200,3192,3281` |
| 组网帧处理 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c:1726,1880,1937` |
| Tag 解算 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_tag\fusion_tag.c:489,1054,1135,1144,1153` |
| Tag 时间戳 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_tag\fusion_tag.c:1240,1266,1275` |
| Tag 上报 | `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_tag\fusion_tag.c:1631,1676,1796,1824,1868,1918` |
| 网关组网 | `D:\Work\UWB_project\UWB_V0.0.1\uwb_gateway\Src\gateway_cmd.c:312,327,375,426,507,870` |
| 上位机组网状态机 | `D:\Work\UWB_project\UWB_V0.0.1\uwb_gateway_py\uwb_host.py:45,123,363,486` |

## 附录 B：TWTT 公式速查

```
A = t2 - t1        (j 收到 i 的探测 → j 钟)   = d/c + (off_i - off_j)
B = t4 - t3        (i 收到 j 的应答 → i 钟)   = d/c - (off_i - off_j)
Δ_ij = off_i - off_j = (A - B)/2
d/c = (A + B)/2                              ← 自检：与 TWR 距离比对
```
