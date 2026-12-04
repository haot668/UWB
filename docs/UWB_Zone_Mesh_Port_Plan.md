# UWB 区域化 Mesh 同步架构 —— 技术移植方案

> 版本：v1.0（2026-11-24）
> 适用工程：`D:\Work\UWB_project\UWB_V0.0.1`
> 参考资料：`D:\Work\UWB_project\UWB_V0.0.1\docs\Nooploop_uBeacon_Tech_Profile.md`、`D:\Work\UWB_project\UWB_V0.0.1\docs\UWB_Downlink_MeshSync_Plan.md`
> 本文档只描述**做什么、改哪里、怎么验收**，不包含代码实现。

---

## 0. 文档说明与总体结论

### 0.1 一句话结论

当前工程是一套**「单 Root 主从选举 + 全局 slot 表 + 单区混解」**的 TDOA 下行架构，它在"基站摆放整齐、链路全互连"的理想条件下可以工作，但在粮库/筒仓的真实场景（遮挡、高度差、多区域、单向链路）下会出现：

1. Root 选举失败 → 全网无参考锚 → TDOA 跨 cycle 相减 ≈ 0 → **输出永远等于质心**；
2. 标签把不同区域的基站混在一个集合里解算 → 几何上无解或多解 → 同样表现为质心；
3. 时隙表、参数同步、时钟同步三件事耦合在 Root 上 → Root 一掉，全网瘫痪（与"拔除一个信标其余仍可定位"的目标形态相反）。

本方案的移植目标是把工程改造成**「无 Root、区内逐链路独立时钟同步 + 显式区域(Zone) + 上位机主导组网」**的架构，对标空循环 uBeacon 的成熟形态：

| 维度 | 现状 | 目标 |
|---|---|---|
| 时钟拓扑 | 全局单 Root（`cs_level==0`） | 无 Root，逐链路独立同步（每条边一个标量钟） |
| 定位域 | 隐式（所有基站混解） | 显式 `zone_id`，标签按区聚类解算 |
| 组网 | 运行时自动选举 | **上位机配置驱动**（选基站 → 下发 roster+zone → 成功才解算） |
| 时隙 | 全局 slot 表依赖 Root | **区内 slot 表**，由网关/上位机统一下发 |
| 降级 | ALOHA 抢发（`:1069`） | 删除，改为"无时隙则静默 + 上位机告警" |
| 信标可用性 | Root 掉 → 全网失效 | 拔除任一信标，其余照常定位 |

### 0.2 移植原则

- **P0 先跑通**：zone 化 + 参考锚去 Root 化 + 时隙表下发，是解决"解算质心"的三把钥匙，必须先做；
- **可清除**：凡是只服务于"Root 层级"或"Master/Slave 时代"的代码，一并删除，不做兼容保留；
- **量纲唯一**：全工程统一使用 `shared_defines.h` 的 `DTU_PER_CM_F = 2.1320`，**禁止再出现 "1 DTU = 2ns" 这类错误换算**；
- **不改硬件**：全部改动限于软件与上位机；
- **分阶段可回滚**：每个里程碑独立可编译、可烧录、可回归。

### 0.3 影响面概览

| 层 | 文件 | 改动量级 | 风险 |
|---|---|---|---|
| 协议 | `shared\shared_data\downlink_protocol.h` | 中（+新功能码、+zone 字段、帧格式调整） | 中（需三端同版本） |
| 时钟 | `shared\shared_data\clock_sync.c/.h` | 大（单实例 → 逐边实例） | 高 |
| Anchor | `shared\fusion_anchor\fusion_anchor.c` | 大（162KB，删 Root 路径） | 高 |
| Tag | `shared\fusion_tag\fusion_tag.c` | 大（zone 聚类解算） | 高 |
| 网关 | `uwb_gateway\Src\gateway_cmd.c` | 中（roster/zone 下发） | 中 |
| 上位机 | `uwb_gateway_py\uwb_host.py` | 中（区域管理 + 链路诊断） | 低 |
| 清理 | 全工程 | 中（删死代码/残留/过期文档） | 低 |

---

## 1. 现状基线（代码盘点结论）

### 1.1 工程结构

```
D:\Work\UWB_project\UWB_V0.0.1\
├─ shared\                       三端共用
│  ├─ fusion_anchor\fusion_anchor.c      162KB  ★Anchor 主逻辑
│  ├─ fusion_tag\fusion_tag.c            101KB  ★Tag 主逻辑
│  ├─ downlink\tdoa_solver.c              21KB  ★TDOA 解算（声明在 downlink_protocol.h:612）
│  ├─ shared_data\downlink_protocol.h     36KB  ★协议/帧格式
│  ├─ shared_data\clock_sync.c/.h        21/14KB ★时钟同步（单实例标量 KF）
│  ├─ shared_data\auto_anchor.h          5.5KB  ★死代码（见 §8.2）
│  ├─ shared_data\shared_defines.h        2.5KB ★量纲定义
│  ├─ gw_ota\gw_ota.c/.h                 39KB  ★OTA（保留）
│  ├─ MAC_802_15_4\ MAC_802_15_8\ decadriver\ platform\ config\ system\
├─ uwb_anchor\ uwb_tag\ uwb_gateway\      各含 Keil .uvprojx
├─ uwb_gateway_py\uwb_host.py            216KB  ★上位机
├─ API\Src\examples\                      41 个 Qorvo 官方示例目录
├─ docs\ scripts\ test\ bootloader\
└─ _gen_projects.py                       16KB  工程生成脚本
```

### 1.2 关键实现位置（本次移植的主要触点）

**Anchor — `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_anchor\fusion_anchor.c`**

| 行号 | 符号 | 现状 | 处置 |
|---|---|---|---|
| `:137` | `AnchorRunState` | SCAN→ELECTING→SYNC→ORPHAN（根选举制） | 改造 |
| `:147` | `NetworkState` | NET_IDLE/STARTING/WAIT_CONFIRM/RUNNING | 保留 + 加 ZONE |
| `:157` | `AnchorState` | 含 `cs_level`/`parent_eui64`/`parent_rank`/`my_slot_idx` | 改造 |
| `:217` | `s_root_grid_base` | Root 时隙网格基准 | **删除** |
| `:344` | `s_gr_resid[]` | Root 相对残差 | **删除** |
| `:458-460` | `s_root_tx_ts/s_root_tx_cycle/s_root_tx_idx` | Root TX 历史环形缓冲 | **删除** |
| `:463` | `root_tx_ts_for_cycle()` | 按 cycle 取 Root TX 时刻 | **删除** |
| `:481` | `s_aloha_mode` | Root 未确认 → ALOHA 抢发 | **删除** |
| `:727/761/805` | `tdma_build_table_from_roster/_from_neighbors/_` | 三套并存的时隙表构建 | 重写为一套 |
| `:915/930` | `root_sync()` / `root_sync_mut()` | 取"我的父锚"时钟 | **改为取"参考锚"** |
| `:959` | `root_clock_to_local()` | Root 时钟 → 本地 | **删除** |
| `:1055` | `tdma_may_tx()` | 时隙守卫（含 ALOHA 放行 `:1069`） | 改造 |
| `:1110` | `anchor_tx_timesync()` | 下行帧发送 | 改造（加 zone/tx_ts 语义） |
| `:1978` | `anchor_rx_timesync()` | 接收对端 timesync | 改造（逐边同步） |
| `:1822/1851/2076` | `parent_rank` 赋值 | 层级选举写入 | **删除** |
| `:2447-2475` | Root 网格路径修正 | Root 广播路径修正 | **删除** |

**Tag — `D:\Work\UWB_project\UWB_V0.0.1\shared\fusion_tag\fusion_tag.c`**

| 行号 | 符号 | 现状 | 处置 |
|---|---|---|---|
| `:128` | `TagAnchorTracker` | 含 `rank`/`slot`/`cycle_id`/`tdoa_*`/`sc_*` | 改造（加 zone） |
| `:197` | `s_trackers[DL_MAX_TRACKED_ANCHORS]` | 8 个跟踪槽 | 保留 |
| `:206-208` | `s_root_rank/s_root_rate/s_root_rate_valid` | 全局 Root 速率 | **删除** |
| `:218-219` | `s_root_last_rx_ms/s_root_seen` | Root 存活 | **删除** |
| `:449-451` | `s_root_toa_eq/s_root_toa_cycle/s_root_toa_valid` | Root 参考 TOA | **改为逐锚参考** |
| `:489` | `tag_solve()` | 混合全部基站解算 | **改为按 zone 分组解算** |
| `:1135` | `tag_solve_and_report()` | 解算+上报 | 改造 |
| `:1275` | `tag_rx_timesync()` | 接收 timesync 并做 CFO/offset 估计 | 改造 |
| `:1536-1562` | `slot_eff` / `tdoa_now` 计算 | 依赖 `s_root_rate` | **改为逐锚时钟** |
| `:1843/1923/2086` | `s_root_seen` 门控 | Root 超时即停上行/keepalive | **删除** |

**协议 — `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\downlink_protocol.h`**

| 行号 | 符号 | 说明 |
|---|---|---|
| `:176` | `DL_TIMESYNC_PERIOD_MS 50` | 一轮 8 槽×6.25ms |
| `:178-180` | `DL_SLOT_DTU_US 6250` / `DL_ROUNDS_PER_CYCLE 2` / `DL_SUPERCYCLE_MS 100` | 时隙节拍 |
| `:181` | `DL_SOLVE_INTERVAL_MS 50` | 标签 20Hz 解算 |
| `:183` | `DL_MAX_TRACKED_ANCHORS 8` | 跟踪上限 |
| `:186-189` | `DL_CS_LEVEL_*` / `DL_PARENT_LOST_TIMEOUT_MS` / `DL_SCAN_TIMEOUT_MS` | **层级选举，待删** |
| `:305` | `DL_TIMESYNC_LEN 67` | 帧长 |
| `:317/323/325/326` | TX_TS / SLOT / LEVEL / SLOT_TABLE 字段偏移 | **LEVEL 待删** |
| `:327-329` | COORD / CYCLE / PRESENT | 保留 |
| `:337` | `DL_TS_RX_REF_TS_IDX` | 参考帧 RX 时刻（保留，语义扩展为"逐边参考"） |
| `:413-414` | `DL_TWR_CORR_MIN_DTU 40` / `MAX_DTU 22000` | Root 路径修正，**待删** |
| `:505` | `DL_POS_REPORT_LEN 24` | 标签上报 |
| `:529` | `DL_MAX_ANCHORS 8` | 解算输入上限 |
| `:564` | `DL_ANCHOR_ENTRY_SIZE 7` | 锚点条目 |
| `:612` | `tdoa_solve()` 声明 | 保留 |

**量纲 — `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\shared_defines.h`**

```
:44  #define DTU_PER_CM_F     2.1320f   /* 1 cm = 2.132 DTU */
:46  #define CM_PER_DTU_F     0.46907f  /* 1 DTU = 0.469 cm */
```
→ **20 cm = 42.64 DTU**；40-bit 回绕 = 17.21 s；50 ms 周期 = 3,194,900,000 DTU。

> ⚠️ 既有文档 `UWB_Downlink_MeshSync_Plan.md:185`、`:110`、`:287` 使用了错误的 "1 DTU≈2ns / 15 DTU≈4.7cm / 30 DTU≈9.4cm"，本次移植统一按上表修正。

### 1.3 现状故障链（为什么现在输出质心）

```
基站摆放随意/有遮挡
      │
      ├─► 部分基站互不可达（如 R=488 收不到 R=209）
      │        └─► 选举收敛失败：无 cs_level==0 的 Root
      │              └─► s_root_grid_base==0，无 slot 表
      │                    └─► s_aloha_mode=1，各基站 ALOHA 抢发
      │                          └─► 标签收到的帧 cycle_id 跨周期，slot=255
      │                                └─► TDOA 跨 cycle 相减 ≈ 0 或巨大
      │                                      └─► sanity check 全过滤 → n_valid<3 → 质心
      └─► 标签不区分来源区域
               └─► 跨区基站混入同一线性方程组 → 病态/无解 → 质心
```

**两条独立成因必须同时修**，只修一条不解题。

---

## 2. 目标架构

### 2.1 分层总览

```
┌──────────────────────────────────────────────────────────────────────┐
│ 上位机 uwb_host.py                                                   │
│  ① 在线设备表（基站/标签） ② 坐标配置 ③ 区域(Zone)管理              │
│  ④ 链路健康诊断 ⑤ 组网下发 ⑥ 地图与轨迹显示 ⑦ 坐标合理性校验       │
└───────────────▲───────────────────────────────┬──────────────────────┘
                │ 状态回传                        │ 配置下发
┌───────────────┴────────────────────────────────▼──────────────────────┐
│ 网关 gateway_cmd.c（WiFi/以太网，可多台）                              │
│  roster 管理 / zone 分配 / slot 表生成与下发 / 时钟健康汇总            │
└───────────────▲───────────────────────────────────┬────────────────────┘
                │                                   │
        ┌───────┴────────┐              ┌───────────┴──────────┐
        │ Zone A（定位域）│◄─ mesh_link ─►│ Zone B（定位域）    │
        │                │  （跨区互联） │                     │
        │ Anchor1 ─┐     │              │   Anchor5 ─┐         │
        │ Anchor2 ─┼ 各自独立时钟同步   │   Anchor6 ─┼         │
        │ Anchor3 ─┘     │              │   Anchor7 ─┘         │
        └───────┬────────┘              └───────────┬──────────┘
                │ UWB 下行（每信标独立时隙，区内 slot 表）                │
        ┌───────▼───────────────────────────────────────▼──────────┐
        │ Tag：按 zone 聚类 → 组内 TDOA 解算 → ≥20Hz 输出 + 上报    │
        └──────────────────────────────────────────────────────────┘
```

### 2.2 区域（Zone）定义

| 属性 | 说明 |
|---|---|
| 语义 | 一个 Zone = **一个定位域 + 一个时钟域**，集合内基站两两可达且位置相邻 |
| 容量 | 建议 ≤ 8 个基站（受 `DL_MAX_ANCHORS 8` 约束），与工程当前上限一致 |
| 信标归属 | 一个信标**可属多个 Zone**（对应空循环"A beacon can be shared by multiple zones"），跨 Zone 复用需独立信道或信道跳变 |
| 坐标 | 坐标是**绝对量**，跨 Zone 不需要时钟同步，只需上位机保证坐标系一致 |
| 判定 | 上位机根据"链路双向收包率 > 85%"+ 坐标间距自动给出建议分组，最终由人工确认 |

### 2.3 时钟同步新模型（去 Root 化）

**核心思想**：时钟同步是**逐链路**的，而不是**逐节点**的。

每个信标维护一组"边时钟"（Edge Clock），一条边 = (对端 rank, 标量因子 factor, 偏移 offset, 质量)：

```
Anchor X 维护：
  edges[] = { {对端 Y, factor_XY, offset_XY, quality_XY, last_rx_ms, rssi, rate_conf}, ... }
```

- `factor_XY`：`t_X = factor_XY × t_Y + offset_XY`（把 Y 的时间轴映射到 X）
- 一个锚的"参考锚（Reference）"= 它质量最好的那条边（`quality` 最高、且 `last_rx_ms` 最新）
- 参考锚**不要求全网一致**，只要求**区内收敛**：通过「多跳 + 周期性的锚间时钟互测」使区内各锚的绝对时间轴趋于一致

**为什么这样能替代 Root：**

1. 无选举 → 无收敛失败 → 单向链路只影响该边，不影响其他基站定位；
2. 拔除一个信标 → 其余边不受影响，其余基站照常解算；
3. 符合空循环"无主从"的对外形态。

**必须补的机制（否则会漂）：**

| 机制 | 作用 | 实现落点 |
|---|---|---|
| 锚间双向时间对敲 | 让区内各锚互测时钟，抵消单向累积误差 | 复用 `FUNC_CLOCK_FEEDBACK 0xED`，语义改为"边对敲" |
| 参考锚切换滞回 | 防止参考锚抖动导致 TDOA 跳变 | 新增 `ref_switch_hysteresis` |
| 边质量衰减 | 长时间收不到对端 → 该边失效，切换参考 | `last_rx_ms` 超时判定 |
| 区内公共时间轴标定 | 把各锚的参考统一到"区内网格" | 用网关/上位机下发一个 `zone_time_base`，各锚把自己的参考锚时间映射到该基准 |

### 2.4 信标下行时序（区内 TDMA）

保留现有 6.25 ms 槽长的节拍，改造为**区内独立**：

```
区内 Zone A，N 个基站（slot 0..N-1），超周期 100 ms：
  slot 0  : Anchor1 TX
  slot 1  : Anchor2 TX
  ...
  slot N-1: AnchorN TX
  其余槽  : 全员静默（守听）
```
- 槽表由**网关按 roster 顺序生成并下发**（不再由 Root 广播）；
- 信标的 TX 时刻 = `zone_time_base + slot_index × 6.25 ms + n × 100 ms`；
- 信标 TX 时用的是**自己的本地时钟**，但本地时钟已通过边同步映射到 zone 基准，因此标签用收到的 TX 时间戳即可直接互比。

> 这样就实现了"每信标 1Hz~20Hz 独立下行"，且标签收到的各帧 TX 时刻在同一时间轴上。

### 2.5 标签解算（核心改造）

```
收到一帧 (anchor, zone_id, tx_ts, rx_local_ts)
        │
        ├─ 1. 按 zone_id 分桶 → zone_buckets[]
        │      （同一 zone 的锚才有可比性）
        │
        ├─ 2. 对每个桶：选该桶内质量最好的 3~4 个锚作为参考集
        │      ├─ 参考集 < 3 → 该桶判无效（不参与输出）
        │      └─ 用 s_root_toa_eq 机制（改为逐桶 ref_toa_eq）算 TDOA
        │
        ├─ 3. tdoa_solve() 解算 → 该桶的 (x,y,z,Q)
        │
        ├─ 4. 多桶结果融合：
        │      ├─ 单桶 → 直接输出
        │      └─ 多桶 → 按"最近有效桶优先 + Q 加权"融合
        │
        └─ 5. 无有效桶 → 保持上一次结果，不输出质心
```

**关键原则：宁可不出，也不输出质心。** 这直接消灭"一直解算质心"的现象。

---

## 3. 协议层改造

### 3.1 新增 `zone_id` 语义

| 字段 | 位宽 | 位置 | 说明 |
|---|---|---|---|
| `zone_id` | uint8 | **帧尾新增**（信标 [65]） | 0xFF = 未分配/未加入任何区 |
| `zone_role` | uint8 | **帧尾新增**（信标 [67]）+ **复用旧 `cs_level` 字节**（信标 [27]） | 0=普通成员 1=区内参考提供者 |

> **M2~M7 的落地结论（与本节初稿不同）**：`DL_TS_LEVEL_IDX`（原 `cs_level`）**没有**被复用为 `zone_id`。
> 原因：`zone_id` 语义在 M2 才加进协议头时，旧字节仍被选举逻辑和标签的 Root 识别逻辑读写，**当场改语义会让两端读到垃圾**；于是 `zone_id` 追加在帧尾（信标 [65]），把语义变更推迟到 M3（去 Root 化）之后。
> **M7/P0-1 进一步把 [27] 统一成 `DL_TS_ROLE_IDX`（区角色 `DL_ZONE_ROLE_*`，1 = 参考锚点、0 = 成员），与 [67] 同义同极性**；旧名 `DL_TS_LEVEL_IDX` **已删除**（漏改的读取点编译失败），`parent_eui64` **保留未删**（信标帧长 67 → 75）。
> ⚠️ [27] 的极性翻转是**破坏性协议变更**，基站/标签/网关必须**全量刷写**成同一版（详见 `docs/系统架构与算法说明.md` §5 的 P0-1 条目与 `docs/Zone_Mesh_Plan_Review.md` §2.2）。

### 3.2 帧格式变更总表

| 变更 | 位置 | 动作 |
|---|---|---|
| `cs_level` 字段删除 | `downlink_protocol.h:325` | **未按初稿改名 `DL_TS_ZONE_IDX`**：该字节最终统一为**区角色** `DL_TS_ROLE_IDX`（`DL_ZONE_ROLE_*`，1 = 参考锚点、0 = 成员），`zone_id` 另开在帧尾 [65]。旧名 `DL_TS_LEVEL_IDX` **已删除** |
| `parent_eui64` 字段删除 | `:324` | **未删除**（原计划删，帧长缩短 8 字节）—— 保留，帧长 67 → **75** |
| `parent_rank` 字段删除 | `:324` 附近 | **未删除** |
| `slot_table` 语义变更 | `:326` | 由"全局 slot"改为"**区内 slot**"，条目 = zone 内成员 rank |
| `DL_TS_PRESENT_IDX` 语义变更 | `:329` | 改为"区内成员在位位图" |
| 新增 `zone_ref_ts` | 帧尾预留 | 该信标参考锚的最近一次 TX 时刻（5B），供标签做跨区 sanity check |
| 新增 `link_quality` | 帧尾预留 | 该信标与其参考边的质量分（0~255） |
| `DL_TS_RX_REF_TS_IDX` 保留 | `:337` | 语义扩展：对端发来这帧时的对端 RX 时刻，用于双向对敲 |
| `FUNC_TWR_CORR` 废弃 | `:401-419` | **未废弃**（M6 主动保留）：只有区参考锚能闭合往返，这个帧是把成员信标放回区栅格的唯一途径，删了成员的槽补偿 TDOA 全错。只把发送方语义 Root → 区参考 |
| `FUNC_NETWORK_START/ACK` 扩展 | — | 载荷增加 zone_id + slot 表 + zone_time_base |

### 3.3 新增/复用的功能码

| 功能码 | 名称 | 动作 | 用途 |
|---|---|---|---|
| `0xE8` `FUNC_NETWORK_START` | 组网启动 | **扩展载荷** | 携带 zone_id / 成员列表 / slot 表 / zone_time_base |
| `0xE9` `FUNC_NETWORK_ACK` | 组网应答 | 扩展 | 回带"我接受了哪个 slot、我选了哪个参考锚" |
| `0xEE` `FUNC_DOWNLINK_BEACON` | 信标下行 | 扩展 | 加 zone_id / link_quality / zone_ref_ts |
| `0xED` `FUNC_CLOCK_FEEDBACK` | 时钟反馈 | **语义改造** | Root 路径修正 → **逐边时钟对敲** |
| `0xEC` `FUNC_ANCHOR_DISCOVERY` | 发现 | 保留 | 用于链路质量统计 |
| `0xE3` `FUNC_DL_POS_REPORT` | 位置上报 | 扩展 | 加 zone_id，使上位机能区分区 |
| `0xE7` `FUNC_TWR_CORR` | — | **删除** | |
| `0xEA`（新）`FUNC_ZONE_SYNC_REQ` | 区同步请求 | 新增 | 区内广播本锚参考锚的时刻，供其它锚校准公共时间轴 |
| `0xEB`（新）`FUNC_ZONE_SYNC_RSP` | 区同步应答 | 新增 | 对端回自己的参考时刻与 factor |

### 3.4 新增协议常量（建议值）

| 常量 | 建议值 | 依据 |
|---|---|---|
| `DL_MAX_ZONES` | 4 | 单网关支持 4 区 |
| `DL_ZONE_MAX_MEMBERS` | 8 | 对齐 `DL_MAX_ANCHORS 8` |
| `DL_REF_QUALITY_MIN` | 60 | 边质量低于此值不可作参考锚 |
| `DL_REF_STALE_MS` | 3000 | 边超时判失效（原 `DL_PARENT_LOST_TIMEOUT_MS 30000` 过长） |
| `DL_REF_SWITCH_HYSTERESIS` | 15 | 参考锚切换需新锚质量高出此值 |
| `DL_LINK_BI_RATE_MIN_PCT` | 85 | 双向收包率门限（对标空循环 >85%） |
| `DL_EDGE_PROBE_PERIOD_MS` | 200 | 锚间时钟对敲周期 |
| `DL_TDOA_MAX_CM` | 2000 | TDOA 合理上限（20m），超出判为跨区/异常 |

### 3.5 量纲修正（必须全工程统一）

| 项 | 正确值 | 常见错误值 |
|---|---|---|
| 1 DTU | 15.649 ps | 2 ns（错 128×） |
| 1 cm | 2.1320 DTU | 0.469 DTU |
| 20 cm | 42.64 DTU | 30 DTU |
| 40-bit 回绕 | 17.21 s | — |
| 50 ms 周期 | 3,194,900,000 DTU | — |

**动作**：全工程搜索 `DTU` 相关魔法数字，一律替换为 `shared_defines.h` 的宏；`downlink_protocol.h:569` 的 `DL_TDOA_CM_PER_DTU 0.46907` 与 `shared_defines.h:46` 重复，**保留一处**（建议统一引用 `shared_defines.h`）。

---

## 4. Anchor 改造

### 4.1 数据结构重构

**`AnchorState`（`fusion_anchor.c:157`）—— 删除层级字段，增加边表：**

```
删除：
  cs_level            （Root 层级）
  parent_eui64        （父锚）
  parent_rank         （父锚）
  my_slot_idx         → 改为 zone_slots[].slot（一个锚可属多区）
  slot_owners[]       → 改为区内 slot 表

新增：
  uint16_t my_zone_ids[DL_MAX_ZONES];      /* 本信标所属区域 */
  uint8_t  my_zone_count;
  uint8_t  zone_slot[DL_MAX_ZONES];        /* 各区内我的 slot 号 */
  uint64_t zone_ref_ts[DL_MAX_ZONES];       /* 各区 zone_time_base 本地映射 */
  EdgeClock edges[DL_MAX_ZONE_MEMBERS];    /* 逐边时钟 */
  uint8_t  ref_edge_idx;                   /* 当前参考边索引 */
  uint8_t  ref_zone;                       /* 参考边所属区 */
```

**新增结构 `EdgeClock`（放在 `clock_sync.h`）：**

```
typedef struct {
  uint16_t peer_rank;
  uint8_t  active;
  uint8_t  quality;          /* 0..255 综合评分 */
  double   factor;           /* t_local = factor * t_peer + offset */
  double   offset_dtu;
  int64_t  resid_ema_dtu;    /* 残差 EMA，用于异常剔除 */
  uint32_t last_rx_ms;
  uint32_t rx_total, rx_ok;  /* 双向收包率统计 */
  uint8_t  zone_id;
} EdgeClock;
```

### 4.2 `clock_sync.h/.c` 改造：单实例 → 逐边实例

**现状**：`AnchorClockSync`（`clock_sync.h:135`）是**单实例标量卡尔曼**，`clock_sync_init:206` / `clock_sync_update:229` / `clock_sync_to_global:251` / `clock_sync_tdoa_dtu:259` 都假定"一个锚只有一个同步对象"。

**目标**：`AnchorClockSync` 变成**边时钟的成员**，接口加 peer 维度：

| 现有 API | 改造后 | 说明 |
|---|---|---|
| `clock_sync_init(AnchorClockSync*, ...)` | `clock_sync_init(EdgeClock*, ...)` | 初始化一条边 |
| `clock_sync_update(sync, peer, ...)` | `clock_sync_update(edge, peer_rank, tx_remote, rx_local, cfo)` | 显式带对端 |
| `clock_sync_note_tx_event(sync, ...)` | `clock_sync_note_tx_event(edge, ...)` | TX 冻结记账归到具体边 |
| `clock_sync_to_global(sync, ts)` | **删除**（注释已声明"不在定位路径上"，`clock_sync.h:245-250`） |
| `clock_sync_tdoa_dtu(sync, ...)` | `clock_sync_tdoa_dtu(edge, ...)` | 逐边 TDOA 换算 |
| — | **新增** `clock_sync_pick_ref(edges[], n)` | 按质量选参考边（含滞回） |

**关键点**：现有 `ClockSync` 里的 `rate` 滑窗（`rate_tx[]/rate_rx[]`）、`innov_abs_avg`、`stable_count`、`gate_reject_count`、`outlier_hist`、`freeze_count` 全部**逐边复制一份**。边数最多 8，单锚 RAM 增量约 8×~80B ≈ 640 B，STM32L412 可接受。

### 4.3 Anchor 状态机改造

**现状**（`fusion_anchor.c:137`）：`SCAN → ELECTING → SYNC → ORPHAN`，其中 ELECTING 是根选举。

**目标**：

```
BOOT
  │
  ├─ IDLE：等待网关/上位机下发组网配置（含 zone、slot 表、zone_time_base）
  │     └─ 超时无配置 → 保持静默（不抢发，不做选举）
  │
  ├─ CONFIGURED：已收到本区的 zone 描述
  │     ├─ 开启 RX，收集邻区基站下行帧 → 建立/维护 edges[]
  │     ├─ 周期性发 FUNC_ZONE_SYNC_REQ（带我的参考时刻）
  │     └─ 收到对端 RSP → 更新对应 edge
  │
  ├─ SYNCED：edges[] 中至少 1 条 quality ≥ DL_REF_QUALITY_MIN
  │     └─ 按 slot 表在指定时刻 TX
  │
  └─ DEGRADED：参考边失效（stale）
        └─ 自动切到次优边；若无 → 仍可按 slot TX，但标记 unsynced
           （上报给上位机告警，而不是静默失能）
```

**必须删除的分支：**
- `fusion_anchor.c:1069` 起的 ALOHA 放行 → **整段删除**；
- `:1822/1838/1851/1869/2052/2060/2138-2140` 的 `parent_rank` / `s_aloha_mode` 赋值 → **整段删除**；
- `:1071/1075` 选举相关比较 → 删除。

### 4.4 时隙表改造

**现状**：三套并存 —
- `tdma_build_table_from_roster()`（`:727`）：用上位机 roster
- `tdma_build_table_from_neighbors()`（`:761`）：用邻居发现
- `tdma_build_table()`（`:805`）：入口，择一调用

**目标**：**只保留一套 —— 网关下发**。

| 步骤 | 动作 |
|---|---|
| 1 | 上位机选定基站集合 → 分配 zone_id |
| 2 | 网关按 roster 顺序生成区内 slot 表（slot = roster 下标） |
| 3 | 网关在 `FUNC_NETWORK_START` 载荷中下发：zone_id、成员列表、slot 表、zone_time_base |
| 4 | 各锚 ACK 并回报"我接受了哪个 slot" |
| 5 | 网关收集齐所有 ACK → 回传上位机"组网成功" |
| 6 | 上位机置位"允许解算"，标签按 zone 解算 |

**删除**：`tdma_build_table_from_neighbors()`（`:761`）及其调用；`tdma_build_table_from_roster()` 改为"直接解析网关下发表"。

### 4.5 时钟映射与 TX 调度

**新的 `tdma_may_tx()`（改造 `:1055`）逻辑：**

```
1. 若本锚不属于任何 zone → 不 TX
2. 若 zone 配置未收到 ACK 确认 → 不 TX
3. 取 zone 的 slot 号 → 计算目标 TX 时刻
     target = zone_time_base_local + slot*6.25ms + cycle*100ms
4. 用本锚的参考边时钟把 target 映射到本地实际时刻
     t_local_target = inverse_map(zone_time_base, ref_edge)
5. 距离 target < ANCHOR_TX_LEAD_US(4000) → 触发 delayed TX
6. 若参考边失效 → 退化为 immediate TX，但上报 unsynced 标志
```

**删除**：`root_clock_to_local()`（`:959`）、`root_current_cycle()`（`:1547`）、`s_root_grid_base` 相关（`:217`、`:1500-1507`、`:1587-1604`）、`root_tx_ts_for_cycle()`（`:463`）、`:2447-2475` 的 Root 网格路径修正。

### 4.6 逐边时钟同步（替代 Root 广播）

**新增 `anchor_edge_clock_update()`：**

```
输入：对端帧中的 (peer_rank, peer_tx_ts, 我的 rx_local_ts, cfo_raw)
1. 更新 edge.factor / edge.offset（复用 clock_sync_update 的标量 KF）
2. 计算 resid = (factor*peer_tx_ts + offset) - rx_local_ts
   resid_ema = EMA(resid)
3. 更新 edge.quality：
   q = f(残差一致性, 收包率, 新鲜度, CFO 稳定性)
4. 若 peer 是我的参考锚 → 记录 peer 的 zone_ref_ts，用于公共时间轴校准
```

**公共时间轴标定（去 Root 的关键）：**
- 网关下发 `zone_time_base`（一个 64-bit 时刻）；
- 每个锚把自己的参考锚时间映射到该基准；
- 区内锚间通过 `FUNC_ZONE_SYNC_REQ/RSP` 交换"我的参考时刻"，让各锚的本地→zone 基准映射互相收敛（本质是一个分布式坐标一致性/共识问题，用最小二乘或简单迭代平均即可，工程上 2~3 轮即可收敛到亚 DTU 级）。

### 4.7 Anchor 逐函数改造清单

| 函数 | 行号 | 动作 | 详情 |
|---|---|---|---|
| `anchor_init()` | `:3200` | 改造 | 初始化 edges[]；去掉选举定时器；等待组网配置 |
| `anchor_loop()` | `:2786` | 改造 | 主循环改为"等配置 → 收帧 → 更新边 → 按 slot TX" |
| `anchor_rx_timesync()` | `:1978` | 改造 | 解析 zone_id；按对端 rank 找/建 edge；调 edge 更新；**删除** `:2076/2083/2095` 的 parent 逻辑 |
| `anchor_tx_timesync()` | `:1110` | 改造 | 帧内填 zone_id / link_quality / zone_ref_ts；**删除** `:1220` 的 parent_eui64 打包 |
| `anchor_handle_network_start()` | `:1726` | 改造 | 解析新载荷：zone_id / slot 表 / zone_time_base；替换 `:1803`、`:1822-1869` 的 Root 分派逻辑 |
| `anchor_send_network_ack()` | `:1880` | 改造 | ACK 回带 slot + 选定参考锚 rank |
| `tdma_may_tx()` | `:1055` | 改造 | 见 §4.5 |
| `tdma_build_table()` | `:805` | 重写 | 只解析下发表 |
| `tdma_build_table_from_neighbors()` | `:761` | **删除** | |
| `root_sync()` / `root_sync_mut()` | `:915`/`:930` | 重写 | → `ref_sync()` / `ref_sync_mut()`，取参考边 |
| `root_clock_to_local()` | `:959` | **删除** | |
| `root_current_cycle()` | `:1547` | **删除** | |
| `root_tx_ts_for_cycle()` | `:463` | **删除** | |
| `s_root_tx_ts[]` 等 | `:458-460` | **删除** | |
| `s_gr_resid[]` 等 | `:344` | **删除** | |
| `s_aloha_mode` 相关 | `:481`、`:1069`、`:1752`、`:1826`、`:1842`、`:1869`、`:2052`、`:2060`、`:2138-2140` | **删除** | |
| `g_anchor.cs_level == 0` 判断 | `:1500`、`:2452` | **删除** | |
| ALOHA 兜底 TX 条件 | `:2923`、`:2940` | 改造 | 改为"无配置则静默" |
| `gw_ota_*` 调用 | `:2685-2690`、`:2896`、`:3086` | 保留 | OTA 功能有效 |
| `ensure_pll_locked()` | `:3281` | 保留 | 与本方案无关 |

---

## 5. Tag 改造

### 5.1 数据结构

**`TagAnchorTracker`（`fusion_tag.c:128`）新增：**

```
新增：
  uint8_t  zone_id;          /* 该基站所属区 */
  uint8_t  ref_edge_ok;      /* 是否已有可用时钟关系 */
  int64_t  tdoa_vs_ref;      /* 相对本桶参考锚的 TDOA */
```

**新增全局桶结构：**

```
#define TAG_MAX_ZONES 4
typedef struct {
  uint8_t  zone_id;
  uint8_t  member_count;
  uint16_t member_ranks[DL_MAX_ZONE_MEMBERS];
  uint8_t  member_valid[DL_MAX_ZONE_MEMBERS];
  uint8_t  ref_rank;              /* 桶内参考锚 */
  int64_t  ref_toa_eq;            /* 参考锚的等效 TOA */
  uint16_t ref_cycle;
  uint8_t  ref_valid;
  uint32_t last_rx_ms;
  int32_t  last_x, last_y, last_z;
  uint8_t  last_q;
  uint8_t  have_result;
} TagZoneBucket;
static TagZoneBucket s_zones[TAG_MAX_ZONES];
```

### 5.2 删除 Root 全局依赖

| 符号 | 行号 | 动作 |
|---|---|---|
| `s_root_rank` | `:206` | 删除 |
| `s_root_rate` | `:207` | 删除 |
| `s_root_rate_valid` | `:208` | 删除 |
| `s_root_last_rx_ms` | `:218` | 删除 |
| `s_root_seen` | `:219` | 删除 |
| `s_root_toa_eq` | `:449` | 改为桶内 `ref_toa_eq` |
| `s_root_toa_cycle` | `:450` | 同上 |
| `s_root_toa_valid` | `:451` | 同上 |
| `TAG_ROOT_TIMEOUT_MS` 门控 | `:362`、`:533`、`:1843`、`:1923`、`:2086` | **删除**（改为"任何区有效即可上行"） |
| `slot_rate = s_root_rate` | `:617` | 改为桶内参考锚的 factor |
| `rank == s_root_rank` 判定 | `:678` | 改为桶内参考锚判定 |
| `s_root_rate` 赋值 | `:1508-1517` | 改为更新对应 edge |
| `slot_eff` 计算 | `:1536` | 用桶内 factor |
| `tdoa_now` 计算 | `:1558-1562` | 桶内参考锚 |

### 5.3 `tag_solve()` 重写（`:489`）

```
tag_solve():
  1. 清理过期 tracker（TAG_TRACKER_FRESH_MS 250）
  2. 把有效 tracker 按 zone_id 分桶 → s_zones[]
  3. for each bucket:
       a. member_valid 计数
       b. 若 < 3 → bucket->have_result = 0（不参与输出）
       c. 选参考锚：质量最好 + 新鲜 + 滞回
       d. 计算各锚相对参考锚的 TDOA（走 s_root_toa_eq 的替代逻辑）
       e. 组装 dl_anchor_entry_t[]（最多 4 个：参考 + 3 个）
       f. tdoa_solve() → (x,y,z,Q)
       g. sanity check：
          - 残差门限：|resid| ≤ 50 cm 对应的 TDOU 门限
            50 cm = 106.6 DTU
          - 解算距离 ≤ DL_TDOA_MAX_CM (2000 cm)
          - Q ≥ 阈值
       h. 若通过 → bucket->have_result = 1，缓存结果
  4. 汇总：
       - 有 1 个有效桶 → 输出该桶结果
       - 有多个有效桶 → 按 Q 加权 + 最近有效优先
       - 无有效桶 → **不输出**（保持上一次输出，不写质心）
```

**重点**：`tdoa_solve()`（`downlink_protocol.h:612` 声明，实现 `shared\downlink\tdoa_solver.c:387`）本身算法（`solve_3x3:85`、`gn_solve:138`）可保留，但**必须做 2 项加固**：

1. **病态检测**：3×3 线性方程组条件数过大（近共面锚）→ 返回失败，而不是给出质心。当前 `z_result_usable`（`tdoa_solver.c:75`）门限太松，需加入"最小奇异值/最大奇异值比"判据；
2. **退化保护**：三个锚共线 / 坐标重合 → 直接失败。

### 5.4 Tag 上报改造

- `tag_report_publish()`（`:1054`）：`DL_POS_REPORT_LEN 24`（`downlink_protocol.h:505`）载荷增加 `zone_id` 与 `quality`；
- `tag_uplink_on_root_beacon()`（`:1796`）→ 重命名为 `tag_uplink_on_beacon()`，去掉 root 判定；
- `tag_uplink_poll()`（`:1824`）、`tag_keepalive_poll()`（`:1918`）、`tag_tx_pos_report_degraded()`（`:1868`）的 Root 门控（`:1843`、`:1923`、`:2086`）全部去掉；
- **上行目标改为"网关/任一在线基站"**，不依赖 Root。

### 5.5 Tag 侧其它

| 项 | 位置 | 动作 |
|---|---|---|
| `TAG_DIAG_LEVEL` | `:89` | 保留 |
| `TAG_SELFCHECK_BASELINE 16` | `:191` | 保留 |
| `TAG_DESYNC_DTU 2000` | `:192` | **复核**：2000 DTU≈938 cm（≈9.4 m），作为"时钟失配"门限过宽，建议改为 50 DTU（≈23 cm） |
| `TAG_DESYNC_LIMIT 3` | `:193` | 保留 |
| `TAG_TOA_AVG_N 8` | `:194` | 保留 |
| `TAG_TRACKER_FRESH_MS 250` | `:195` | 保留 |

---

## 6. 网关改造

**文件**：`D:\Work\UWB_project\UWB_V0.0.1\uwb_gateway\Src\gateway_cmd.c`

| 功能 | 现状 | 改造 |
|---|---|---|
| roster 管理 | `:312` | 扩展为 `(rank, zone_id, slot, coord, online)` |
| `FUNC_NETWORK_START` 下发 | `:375` | 载荷扩展：zone_id、成员列表、slot 表、zone_time_base |
| ACK 统计 | `:426` | 扩展：统计"每区 ACK 齐备率"，齐备 → 回上位机"组网成功" |
| 链路健康 | — | **新增**：统计每对基站的双向收包率、RSSI、最近交互时间 → 供上位机诊断 |
| 时间基准 | — | **新增**：维护每个 zone 的 `zone_time_base`，并按各基站 ACK 上报做统一标定 |
| 多网关 | 单网关 | **新增**：同一 Zone 可跨多个网关（网关间通过上位机同步 zone_time_base） |

**网关不做时钟同步**（区间不需要时钟同步，跨区靠绝对坐标融合）—— 这与空循环"远距离区域 = 独立定位系统"的结论一致。

---

## 7. 上位机改造

**文件**：`D:\Work\UWB_project\UWB_V0.0.1\uwb_gateway_py\uwb_host.py`（216KB）

| 功能 | 现状 | 改造 |
|---|---|---|
| 设备列表 | 已有 | 扩展显示 zone_id / slot / 同步质量 / 是否 unsynced |
| 坐标配置 | 已有 | 增加合理性校验：同一 zone 内基站间距误差 < 5%（对标空循环要求） |
| **区域管理** | 无 | **新增**：手工分组 + 自动建议（基于双向收包率与距离） |
| **组网按钮** | `:363` | 扩展：选基站 → 选/建区 → 下发 → 轮询 ACK → 成功后置"允许解算" |
| **slot 分配** | `:486`（slot=roster 顺序） | 保持顺序分配，但**分区生成**，并在 UI 显示 slot 表 |
| **链路诊断面板** | 无 | **新增**：全基站对的双向收包率矩阵，<85% 标红 |
| 地图与轨迹 | 已有 | 增加 zone 圈层显示；轨迹按 tag→zone 着色 |
| 告警 | 无 | **新增**：组网失败、参考锚失联、区内锚点数不足 |

---

## 8. 死代码与冗余清理清单

> 清理分三档。**A 档直接删；B 档先解耦再删；C 档保留。**

### 8.1 A 档：确认后可直接删除

| 目标 | 路径 | 依据 |
|---|---|---|
| `auto_anchor.h`（工程版） | `D:\Work\UWB_project\UWB_V0.0.1\shared\shared_data\auto_anchor.h` | `fusion_anchor.c:33` 只 `#include`，**全文件无任何 `auto_anchor_*` / `AUTO_ANCHOR_*` 实体调用**（已 grep 确认）→ 删 include + 删文件 |
| Master/Slave 残留 hex | `D:\Work\UWB_project\UWB_V0.0.1\test\anchor_master_V0_1（9）.hex`、`test\anchor_slave_V0_1（9）.hex`、`test\2Hz\anchor_master_V0_1.hex`、`test\2Hz\anchor_slave{1,2,3,4}_V0_1.hex` | 与"无主从"目标直接冲突 → 删 |
| 构建日志残留 | `D:\Work\UWB_project\UWB_V0.0.1\uwb_anchor\_build_slave.log`、`_build_master.log` | 删 |
| 合并脚本 | `D:\Work\UWB_project\UWB_V0.0.1\scripts\unify_slave.ps1` | Master/Slave 时代脚本 → 删 |
| 过期/重复文档 | `docs\代码审查报告.md`、`docs\UWB_TDOA3_Optimization_Plan.md`（被 v2 取代） | 合并到 `docs\UWB_TDOA_技术路线与开发分工.md` → 删 |
| 冗余文档 | `docs\UWB_Downlink_MeshSync_Plan.md`（本文档取代） | 归档到 `docs\archive\` |
| `DL_TWR_CORR` 相关常量 | `downlink_protocol.h:401-419` | Root 路径修正，随 Root 删除 |
| `DL_CS_LEVEL_*` | `downlink_protocol.h:186-187` | 随层级删除 |
| `DL_PARENT_LOST_TIMEOUT_MS` / `DL_SCAN_TIMEOUT_MS` | `:188-189` | 随选举删除 |

### 8.2 B 档：先解耦再删

| 目标 | 路径 | 步骤 |
|---|---|---|
| `MAC_802_15_8` | `shared\MAC_802_15_8\mac_802_15_8.c`（2.6KB） | 三个 Keil 工程都引用（`uwb_tag\DWS3000_Tag.uvprojx:478`、`uwb_anchor\DWS3000_Anchor_Master.uvprojx:473`、`uwb_gateway\DWS3000_Gateway.uvprojx:468`），但 `shared/` 下**无任何 `.c` 调用其 API**（仅自身 include）→ 先从工程移除并编译验证，再删目录 |
| `MAC_802_15_4` | `shared\MAC_802_15_4\` | 同样流程：先移出工程 → 编译 → 删 |
| Qorvo 示例 | `D:\Work\UWB_project\UWB_V0.0.1\API\Src\examples\ex_00a…ex_15`（41 个） | 保留 `ex_10a_downlink_tag`、`ex_10b_downlink_anchor`、`ex_09a/ex_09b`（`API\DWS3000_STM32L412.uvprojx:425/430` 引用 `ex_09b`）；其余移入 `API\Src\examples_archive\` 或删除 |
| 工程名残留 | `uwb_anchor\DWS3000_Anchor_Master.uvprojx` | **重命名**为 `DWS3000_Anchor.uvprojx`（去 Master 字样）；同步改 `_gen_projects.py` |
| `example_selection.h` 中 `AUTO_ANCHOR_ENABLE` | `uwb_anchor\Src\example_selection.h:17`、`API\Src\example_selection.h:103` | 删除该宏及相关注释块 |
| `DL_TDOA_CM_PER_DTU` | `downlink_protocol.h:569` | 与 `shared_defines.h:46` 重复 → 统一引用 `shared_defines.h` |

### 8.3 C 档：必须保留

| 目标 | 路径 | 理由 |
|---|---|---|
| `gw_ota` | `shared\gw_ota\gw_ota.c/.h` | Anchor `:2685-2690`、`:3086`、Tag `:2097` 实际调用；bootloader 与其 CRC 约定耦合（`bootloader\bootloader.c:539`） |
| `tdoa_solver.c` | `shared\downlink\tdoa_solver.c` | 核心解算，声明在 `downlink_protocol.h:612` |
| `clock_sync.c/.h` | `shared\shared_data\` | 需大改，但保留 |
| `auto_anchor.h`（API 副本） | `API\Src\examples\shared_data\auto_anchor.h` | 随 ex_09b/ex_10b 保留或一并归档 |
| `bootloader` | `bootloader\bootloader.c` | 与 gw_ota 强耦合 |
| `scripts/` 其余 | `scripts\` | 保留 |

### 8.4 清理后的验收

1. 三个 Keil 工程全量编译通过，map 文件中无 `auto_anchor` / `mac_802_15_8` 符号；
2. `rg -n "cs_level|parent_rank|parent_eui64|s_root_|s_aloha_mode|root_sync|root_clock_to_local|FUNC_TWR_CORR|AUTO_ANCHOR"` 在 `shared/`、`uwb_*/` 下**零命中**（`API\Src\examples\` 例外）；
3. `docs\` 只保留 5 份：`Nooploop_uBeacon_Tech_Profile.md`、`UWB_Zone_Mesh_Port_Plan.md`（本文档）、`UWB_TDOA_技术路线与开发分工.md`、`DW3000_Delayed_TX技术手册.md`、`粮库UWB定位系统技术方案.md`。

---

## 9. 迁移里程碑

> 每个里程碑结束时代码可编译、可烧录、可回归。**禁止并行大改**。

### M0 — 基线固化（0.5 天）
- 冻结当前可用版本，打 tag/备份 hex；
- 补一份"当前三基站 + 一标签"的日志基线（用于回归对比）；
- 跑通现有自动测试（`test\`）。

### M1 — 量纲与常量清理（0.5 天）
- 统一 DTU 换算；清理重复常量；
- 不改行为，用于建立可信基线。

### M2 — 协议层扩展（1 天）
- 协议头加 `zone_id`、新功能码、新载荷；
- **只改协议头，三端不改逻辑**，保证可编译可烧录（旧逻辑按 zone_id=0xFF 走原路径）。

### M3 — Anchor 去 Root 化（3 天）★核心
- 删选举、删 ALOHA、删 Root 时钟路径；
- 引入 `EdgeClock` 逐边同步；
- 参考锚选取 + 滞回 + 公共时间轴标定；
- 网关下发 zone/slot/zone_time_base；
- **验收**：3 基站 + 1 标签，标签能输出非质心坐标（哪怕精度差）。

### M4 — Tag 区聚类解算（2 天）★核心
- 桶结构 + 分桶解算 + 病态检测；
- 无有效桶不输出；
- **验收**：把标签放在已知位置，输出坐标落在合理范围（1~2 m 级误差内）。

### M5 — 上位机区域管理与组网（2 天）
- 区域管理、组网下发、ACK 轮询、链路诊断面板、坐标校验；
- **验收**：上位机选 3 基站组网 → 成功后标签开始输出坐标 → 地图显示基站与轨迹。

### M6 — 冗余清理（1 天）
- 按 §8 执行 A/B 档清理；
- **验收**：三工程编译通过 + grep 零命中 + 回归测试通过。

### M7 — 场景验证与调优（3 天+）
- 矩形粮库：6 基站 + 16 标签；
- 筒仓：16 基站 + 16 标签；
- 遮挡、拔除一个信标、单向链路场景。

**合计：约 13 天**（不含场景调试与算法精调）。

---

## 10. 验证与回归测试清单

### 10.1 单元/静态

| 项 | 命令/方法 | 期望 |
|---|---|---|
| 量纲一致性 | 审查所有 DTU↔cm 换算 | 全部走 `shared_defines.h` |
| 死符号残留 | `rg -n "cs_level\|parent_rank\|s_root_\|s_aloha_mode\|AUTO_ANCHOR" shared uwb_anchor uwb_tag uwb_gateway` | 0 命中 |
| 帧长一致 | `DL_TIMESYNC_LEN` 与实际打包长度 | 一致（改字段后必查） |
| 编译 | 三个 Keil 工程全量 | 0 error 0 warning |

### 10.2 功能

| 用例 | 步骤 | 期望 |
|---|---|---|
| F1 三基站定位 | 上电 3 基站 + 1 标签，组网 | 标签输出非质心坐标，≥20 Hz |
| F2 拔除信标 | 运行中拔掉 1 个基站 | 其余基站继续定位；上位机告警 |
| F3 单向链路 | 制造单向可达 | 定位不中断（该边不参与） |
| F4 无组网 | 不点组网 | 标签不输出坐标（不输出质心） |
| F5 多区 | 建 2 个 Zone，各 3 基站 | 标签按区解算，不跨区混算 |
| F6 坐标写入 | 上位机写 (2,2,0) | 基站坐标一致（修既有 "0.02 0.02 0" bug） |
| F7 Find | 上位机点 Find | **只选定基站**闪烁（修"三个同时闪"bug） |
| F8 上行 | 标签持续上报位置 | 上位机可见在线标签与轨迹 |
| F9 失步注入 | 断开某基站 | 上位机显示 unsynced，标签降级但不出质心 |
| F10 参考锚切换 | 拔掉参考锚 | 自动切次优边，坐标不跳变 |

### 10.3 性能

| 指标 | 目标 |
|---|---|
| 标签坐标输出频率 | ≥ 20 Hz |
| 坐标延迟 | < 200 ms |
| 时钟稳定度 | 区内各锚相对偏差 < 20 DTU（≈9.4 cm） |
| 解算残差 | < 30 DTU（≈14 cm） |
| 双向收包率 | > 85% |
| 连续运行 | > 8 h 无失步、无内存泄漏 |

---

## 11. 风险与回滚

| 风险 | 概率 | 影响 | 缓解 | 回滚 |
|---|---|---|---|---|
| 逐边时钟同步不收敛（环路误差累积） | 中 | 高 | 公共时间轴标定 + 周期对敲；必要时引入区内"虚拟基准锚"（由网关提供时间戳） | 恢复 Root 版本（M0 备份） |
| 帧格式改动导致三端不匹配 | 中 | 高 | M2 阶段只加不改；统一版本号字段 | 协议头回退 |
| TDOA 解算仍出质心 | 中 | 高 | M3/M4 分别设验收点；保留病态检测与"不输出"策略 | 上位机隐藏输出 |
| 参考锚频繁切换导致坐标跳变 | 中 | 中 | 滞回 + 切换后短时抑制输出 | 提高 `DL_REF_SWITCH_HYSTERESIS` |
| 时隙冲突（两个锚同 slot） | 低 | 高 | 网关 ACK 校验，冲突即重下发 | 手动指定 slot |
| 清理误删导致编译失败 | 中 | 低 | 每档清理后立即编译验证 | git 回退 |

**回滚策略**：全部改动落在 `shared/`、`uwb_*/`、上位机、docs 四个面，按里程碑打 tag；任一里程碑失败 → 回退到上一个 tag 重新烧录。

---

## 12. 附录

### 12.1 符号删除/新增对照表（摘要）

| 类别 | 符号 | 位置 |
|---|---|---|
| 删 | `cs_level` / `parent_eui64` / `parent_rank` | `fusion_anchor.c:157-172` |
| 删 | `s_root_grid_base` | `fusion_anchor.c:217` |
| 删 | `s_gr_resid[]` / `s_gr_count[]` / `s_gr_last_ms[]` / `s_gr_valid[]` | `fusion_anchor.c:344` 附近 |
| 删 | `s_root_tx_ts[]` / `s_root_tx_cycle[]` / `s_root_tx_idx` | `fusion_anchor.c:458-460` |
| 删 | `root_tx_ts_for_cycle()` | `fusion_anchor.c:463` |
| 删 | `s_aloha_mode` | `fusion_anchor.c:481` |
| 删 | `tdma_build_table_from_neighbors()` | `fusion_anchor.c:761` |
| 删 | `root_sync()` / `root_sync_mut()` | `fusion_anchor.c:915` / `:930` |
| 删 | `root_clock_to_local()` | `fusion_anchor.c:959` |
| 删 | `root_current_cycle()` | `fusion_anchor.c:1547` |
| 改 | `tdma_build_table()` | `fusion_anchor.c:805` |
| 改 | `tdma_may_tx()` | `fusion_anchor.c:1055` |
| 改 | `anchor_tx_timesync()` | `fusion_anchor.c:1110` |
| 改 | `anchor_rx_timesync()` | `fusion_anchor.c:1978` |
| 改 | `anchor_handle_network_start()` | `fusion_anchor.c:1726` |
| 改 | `anchor_send_network_ack()` | `fusion_anchor.c:1880` |
| 改 | `anchor_init()` / `anchor_loop()` | `fusion_anchor.c:3200` / `:2786` |
| 删 | `s_root_rank` / `s_root_rate` / `s_root_rate_valid` / `s_root_last_rx_ms` / `s_root_seen` | `fusion_tag.c:206-219` |
| 改 | `s_root_toa_eq` → 桶内 `ref_toa_eq` | `fusion_tag.c:449-451` |
| 改 | `tag_solve()` | `fusion_tag.c:489` |
| 改 | `tag_rx_timesync()` | `fusion_tag.c:1275` |
| 改 | `tag_uplink_on_root_beacon()` → `tag_uplink_on_beacon()` | `fusion_tag.c:1796` |
| 改 | `tdoa_solve()`（加固病态检测） | `shared\downlink\tdoa_solver.c:387` |
| 改 | `z_result_usable()`（收紧门限） | `shared\downlink\tdoa_solver.c:75` |
| 新 | `EdgeClock` / `clock_sync_pick_ref()` | `shared\shared_data\clock_sync.h` |
| 新 | `TagZoneBucket` / `s_zones[]` | `shared\fusion_tag\fusion_tag.c` |
| 新 | `DL_TS_ZONE_IDX` / `FUNC_ZONE_SYNC_REQ/RSP` | `shared\shared_data\downlink_protocol.h` |

### 12.2 与空循环 uBeacon 的对照（已证实 / 推断 / 未知）

| 项 | 空循环 | 本项目目标 | 证据等级 |
|---|---|---|---|
| 区域概念 | 有（A beacon 可属多区） | 显式 zone_id | 【事实】 |
| 主从 | 无 | 无 Root | 【事实（口述）+ 实测拔除不失效】 |
| 两类链路 | location_link / mesh_link | 区内强连通 + 跨区弱互联 | 【事实】 |
| 信标下行频率 | ~1 Hz | 20 Hz（工程需求更高） | 【事实】 |
| 标签解算 | 本地批量解算 | 本地按区解算 | 【事实】 |
| 橙→绿 | 参数同步 | 单独上报"参数同步状态" | 【事实】 |
| 空口协议 | 未知 | 沿用 DW3000 802.15.4 | 【未知】 |
| 同步算法 | 未知 | 逐边标量 KF + 区内时间轴标定 | 【推断】 |

### 12.3 需要团队确认的开放问题

1. **区内公共时间轴的收敛方法**：最小二乘全局拟合 vs 迭代平均 vs 以网关时间为区内基准 —— 建议第 3 种（网关提供 zone_time_base），实现最简、收敛最快。
2. **跨 Zone 复用信标时的信道策略**：DW3000 单信道，同一信道下两个 Zone 的 slot 表会冲突 —— 建议先**不允许跨区复用信标**，一期只支持独立分区。
3. **单向链路是否要纳入解算**：单向可达时该锚的时间戳不可比 —— 建议直接剔除该锚，不做单向补偿。
4. **16 基站上限**：工程现为 8（`DL_MAX_TRACKED_ANCHORS 8`、`DL_MAX_ANCHORS 8`）。筒仓需 16 —— 建议**分组为 2 个 Zone × 8 基站**，标签在区内解算，跨区坐标融合。这比硬扩到 16 更稳。
5. **标签 16 个同时在线**：下行带宽 = 16 锚 × 20 Hz = 320 帧/s，需核算空口时间预算与多标签碰撞。

---

*文档结束*