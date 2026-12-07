# UWB TDOA 下行定位系统 — 离散事件模拟器

本目录下的代码用于在**不连接真实硬件**的情况下跑一遍 UWB TDOA 下行定位系统的整条链路，用以验证、定位与微调。

> 重要：本模拟器**是一个独立的 Python 工具**，不改固件的运行时行为；它通过**直接解析固件头文件**来保持常量与位置不漂移，并通过 `--selftest` / `--parity` 报警漂移。
> 但**固件改了算法，模拟器不会自动跟着变**——`sim/solver.py` 等是手工移植，必须同步改（见 §7.4）。R7-M 那次改造就同步了 `solver.py`，并加了两道回归防线。
>
> 现在有三道防线：`--parity` 的 **67 个常量比对**、`--parity` 里的 **15 条算法级规则**（读固件 C 源码核对分支与判据）、
> 以及 `--regress` 的 **回归基线**（改动前后指标自动对比，见 §7.5）。
>
> **求解策略默认 = 固件策略**：模拟器默认跑 `r7m2`（**R7-M2 / P1-A**：3D 解的接受判据是**高度的 CRLB σ_z**，
> 门限 `DL_TDOA_SIGMA_Z_MAX_CM = 40 cm`），与当前固件 `shared/downlink/tdoa_solver.c` 的行为完全一致；
> 第 15 条算法级规则会在固件换判据时立刻报 DRIFT。

---

## 1. 快速开始

Windows 下（把 `python` 换成 PATH 上的解释器；若 PATH 上没有，直接用完整路径）：

```powershell
cd D:\Work\UWB_project\UWB_V0.0.1\sim
$env:PYTHONIOENCODING="utf-8"

python run.py --list          # 列出全部场景
python run.py --selftest      # 128 项一致性自检（推荐先跑这个）
python run.py --parity        # 固件常量 ↔ 模拟器常量逐项比对（漂移防护）
python run.py --scenario nominal --duration 8000
python run.py --all --duration 8000
python run.py --shadow --all   # R7-M：旧 2D 降级 vs 新 3D 求解的 RMSE 对比表
python run.py --baseline --duration 8000   # 建立/刷新回归基线 sim/baseline.json
python run.py --regress  --duration 8000   # 与基线逐项对比，worse>0 时退出码非零
python run.py --compare-gates --duration 8000   # 对比 R7-M2 之前的判据(cond3) 与现在的判据(σ_z)
python run.py --scenario nominal --json > out.json
```

Linux / macOS 直接用 `python3` 代替 `python` 即可。

Web UI 双击 `run_ui.bat` 启动（它会依次找 PATH 上的 `python` / `py -3` / `python3`，都找不到就报错退出）。

#### 1.1 Web UI 面板说明

Web UI（`run_ui.bat` / `python ui_server.py --port 8765`）的统计区除了原有的
「误差均值 / 最大误差 / RMSE / 降级率 / 解算帧数 / 位置模式」外，R7-M3 起新增两个
**高度质量**指标，用来直接观察 P0-M3（迟滞 + z 保持）是否真的生效：

| 面板 | 含义 | 正常值 | 说明 |
|---|---|---|---|
| **高度来源 测/持/参** | 本次运行的每一帧里，高度分别有多少帧是「本帧测到」「保持上一次测到的」「锚点平面参考值」 | 测 100 %（静止场景） | 出现「持」说明这一帧高度不可测，标签保持住了上一次的高度；出现「参」说明这个网络**从未测到过**高度（此时只能是锚点平面参考值） |
| **帧间 z 跳变** | 相邻两帧发布高度的最大差值（cm），括号内是发布的**位置模式翻转次数** | 静止场景 < 15 cm、翻转 0 次 | 跳变大 = 高度在抖；翻转次数 > 0 = 2D/3D 模式还在来回切（迟滞没起作用）。R7-M3 之前 `nominal` 是 148.6 cm / 翻转 2 次，现在 8.7 cm / 0 次 |

要点：**高度来源里出现「持」是正常的、不是 bug**——它正是 P0-M3 要的行为
（测不到高度时不要把 z 钉回锚点平面，否则会出现上百厘米的矩形跳变）。
反倒是**翻转次数不为 0** 才说明迟滞门限或帧数配错了。

只需标准库，**无任何第三方依赖**（无 numpy）。

---

## 2. 模块与固件对应关系

模拟器分为两层：

* **上层 = 固件行为模型**（从 C 代码逐行端移）——决定“谁能发送、谁能收、解算出什么坐标”。
* **下层 = 无线电环境模型**（原创）——表现真实硬件才会出现的噪声、时钟偏差、延迟、挡死、丢弧。

| 模拟器文件 | 对应固件代码 | 职责 |
|---|---|---|
| `proto.py` | `shared/shared_data/downlink_protocol.h:537`、`shared/shared_data/shared_defines.h` | 帧字节布局、时间单位、编解码。**常量在 import 时从头文件里拉** |
| `clkmodel.py` | `shared/shared_data/clock_sync.c` | 每锚点时钟模型（factor/offset、MAD 门控、Kalman） |
| `solver.py` | `shared/downlink/tdoa_solver.c` | TDOA 几何求解（**逐行等价端移**，多起点、野值处理、2D/3D 降级阈值全部一致；R7-M 起含信托域/回溯/增益检验） |
| `sysmodel.py` | `shared/fusion_anchor/fusion_anchor.c:492`、`:504`、`:1294`、`shared/shared_data/tdoa_window.h` | 基站行为：调度网格对齐、DX_TIME 截断、slot 分配、tx_err、DS-TWR |
| `tagmodel.py` | `shared/fusion_tag/fusion_tag.c:954`、`:1072`、`:2335` | 标签行为：接收判定、slot 补偿 TDOA（`n_sel >= 3`）、原始回退解算 |
| `engine.py` | （无对应，原创） | 离散事件引擎：独立时钟基准、时滞、传播延迟、链路遮挡、噪声 |
| `scenarios.py` | （无对应） | 18 个部署场景（含 NLOS 遮挡、移动标签、混合高度 4 锚点） |
| `decompose.py` | （无对应） | TDOA 误差预算分解（闭合性验证） |
| `parity.py` | （无对应） | 自动扫描固件 C 源码的 `#define`，逐项比对 Python 端手写常量，输出 OK / DRIFT / MISSING |
| `algo_rules.py` | （无对应） | **算法级 parity**：从固件 C 源码里核对 15 条行为规则（判定分支、门限、模式编号、窗口参数）。固件改了判据而 Python 没跟上会直接报 DRIFT |
| `baseline.py` | （无对应） | **回归基线**：采集各场景指标 → `baseline.json` → 与基线逐项对比，标出 better / unchanged / worse |
| `run.py` / `selftest.py` | （无对应） | CLI 入口 / 一致性自检 |

### 关键行号对照

* `fusion_anchor.c:492` `dx_time_programmed(s) = s & ~0xFF` —— 定时发送时间被截到 256 DTU 粒度
* `fusion_anchor.c:504` `dx_time_trunc_err(s) = -(s & 0xFF)` —— 截断误差，由 Root 写入帧的 `tx_err` 字段传给 Tag
* `fusion_anchor.c:1294-1358` —— 真实 TX 时刻与帧内时刻的差分传递
* `fusion_tag.c:954` `use_slot_compensation = (n_sel >= 3)` —— 不足 3 个有效 slot 时退回原始 RX 时间差
* `fusion_tag.c:2335-2375` `toa_eq = rx_local - slot * slot_eff` （再减 `tx_err`）—— 将不同 slot 对齐到 slot=0
* `tdoa_solver.c:1023` `n_distinct < 4` → 无解；`tdoa_solver.c:1104` `dz_spread < DL_TDOA_COPLANAR_DZ_CM` → 共面走 2D —— **本项目最关键的精度决定位置**（R7-M 起的规则；旧的 `n < 5` 强制 2D 规则已删除）
* `downlink_protocol.h:537` `DL_TIMESYNC_LEN 86`；`:552` `DL_TS_TAIL_PAD_IDX 84`；`:563` `DL_TS_TX_ERR_IDX 63`；`:646-654` 坐标/周期/在场位

---

## 3. 模拟器运行流程

```
scenarios.py  构建场景（锚点布局、ppm、噪声、遮挡）
      |
      v
engine.py     离散事件循环：
      |          • 每个设备独立时钟基准（电源上电时刻、ppm 偏差）
      |          • 真实 TX 管线延迟 + 抖动
      |          • 传播延迟、链路损失、遮挡、测量噪声
      |          • 帧的打包 -> 上线 -> 打包
      v
sysmodel.py   基站行为（实现于确认到格网格、slot、tx_err、DS-TWR）
tagmodel.py   标签行为（接收、slot 补偿、解算）
clkmodel.py   时钟同步（与固件一致）
solver.py     TDOA 求解（与固件一致）
      |
      v
decompose.py  误差预算分解 + 闭合性验证
```

**闭合性验证是模拟器的核心信任机制**：把实测 TDOA 误差拆成

```
meas = A + B
A = rate·(D_m - D_r) - slot_m·slot_eff_m + slot_r·slot_eff_r     → 时钟/网格项
B = tx_err_r - tx_err_m                                                     → 发送时刻项
```

并且必须满足 `meas - (A+B) ≈ 0`。当前全部 18 个场景的残差均在 **±0.4 DTU** 以内，拟合 slope ≈ 1.0000，说明模型自洽，不是“凑出来的”。

---

## 4. 场景覆盖范围

| 场景 | 说明 | 实测结果（`--duration 8000`，R7-M 之后） |
|---|---|---|
| `nominal` | 5 基站、不同高度、正常 | err_mean 12.7 cm，rmse 31.6 cm；3D:137 / 2D 降级 5 |
| `nominal8` | 8 基站满载 | err_mean 38.2 cm，rmse 72.2 cm；3D:112 / 2D 30 |
| `flat4` | 4 基站共面 | 100% `2D-coplanar`（z 不可观测），rmse 141.1 cm |
| `four_mixed` | 4 基站挂**不同高度** | err_mean 47.3 cm，rmse 68.7 cm，旧 2D 降级是 150.9 cm（**−54.5 %**）；3D:121 / 2D 21 |
| `drift` | 各基站 ppm 不同 | 100% `2D-few`（锚点不够），rmse 160.2 cm |
| `noisy` | 噪声增大（20 cm 高斯） | err_mean 86.1 cm，rmse 96.0 cm；3D:126 / 2D 16 |
| `txjitter` | TX 抖动 step=120（真实 ±600 DTU ≈ 28 cm，病态） | err_mean 293.2 cm，rmse 345.2 cm，err_max 1310 cm；3D:42 / 2D 98 |
| `txjitter_mid` | TX 抖动 step=12 | err_mean 82.2 cm，rmse 102.6 cm；3D:100 / 2D 42 |
| `one_down` | 1 个基站下线 | err_mean 91.2 cm，rmse 122.5 cm（旧 2D 降级是 172.1 cm，**−29 %**） |
| `two_down` | 2 个基站下线 | 100% `2D-few`（只剩 2 个锚点），rmse 182.2 cm |
| `net_not_ready` | 网络未建成 | solved=0（正确拒绝解算） |
| `unidirectional` | 单向链路 | err_mean 11.3 cm，rmse 25.8 cm（旧 2D 降级是 162.3 cm，**−84 %**） |
| `no_twr_corr` | 无 TWR 时钟校正 | solved=0（无法 slot 补偿） |
| `wrong_coords` | 基站坐标配错 | solved=0（不发布坐标） |
| `tag_out_of_reach` | 标签超出基站区域 | 100% `2D-few`，rmse 142.6 cm |
| `nlos_bias` | NLOS：tag0→321 附加 45 cm、→633 附加 30 cm | err_mean 132.8 cm，rmse 133.6 cm，3D:142 —— **多径是"有偏"而非"抖动"，无法被窗口平均掉** |
| `moving_tag` | 标签以 1.06 m/s 走动 | err_mean 100.2 cm，rmse 116.1 cm，3D:142 —— **TDOA 窗口滞后 175 ms + 3σ 门限锁死** |
| `moving_fast` | 标签以 2.57 m/s 快走 | err_mean 186.6 cm，rmse 195.7 cm —— 窗口彻底锁死，解算卡在旧位置 |

> 三个新场景（`nlos_bias` / `moving_tag` / `moving_fast`）在第 5.5、5.6 节展开。
> `four_mixed` 是 R7-M 新增的场景：4 个锚点挂在不同高度，是旧规则（`n < 5` 强制 2D）
> 直接扔掉的网络。
>
> **R7-M2 之后只有 `four_mixed` 变了**（3D 判据从 `cond3` 换成 `σ_z`）：err_mean 80.7 → 47.3 cm、
> rmse 105.7 → 68.7 cm、2D 降级 47.9 % → 14.8 %；代价是 3D 解的平均误差 16.0 → 29.1 cm
> （σ_z 不再把病态解踢回 2D，而是保留 3D 解、只把「高度是实测的」这个标志撤掉，
> 于是 3D 这一栏里多了一批高度不可信但 xy 正确的解）。其余 17 个场景逐指标完全不变 —— 见 §7.6。

---

## 5. 模拟器揭示的固件真实缺陷

这是模拟器最有价值的输出。

### 5.1 主导失效模式：`< 5` 有效锚点 → 强制 2D　【R7-M 已修复】

**旧现象**：`tdoa_solver.c` 里有 `if (n < 5) use_2d = 1;`。一旦任一锚点 TDOA 被判为野值而被过滤，有效锚点就会降到 5 个以下，z 被钉在锚点质心平面上，误差约 **160 cm**。

实测数据：

* 3D 解的 err_mean 恒定在 **约 7 cm**
* 2D 解的 err_mean 恒定在 **约 160 cm**

两者相差 20 倍。**所以“解算不准”的问题中，绝大多数不是 TDOA 不准，而是锚点数量不够导致的 2D 降级。**

改进建议：不要盲目地强制 2D，而应在 2D 解下报出的坐标上带一个“z 不可观测”的标志，由上位机决定是否使用。

**R7-M 的落地做法**（建议已变成固件行为）：

* `use_2d` 默认 0（3D），只有在**几何或数据不支持**时才降级（见 5.7 的判据表）
* 降级不再是"看不见的硬切"：位置帧带 `2D_FALLBACK` 标志，ASCII 报告带 `M=2D/2F`，
  固件日志里还有 `mode=` 字段，上位机能自己判断这次结果可不可信
* 影子对比（`run.py --shadow --all`）：非共面场景误差下降 **24~84 %**，
  共面场景新旧解**完全一致**（0.0 %）—— 见 5.8

### 5.2 抖动传导级联效应

TX 抖动增大 → TDOA 野值 → 冠实过滤 → `n_valid` 下降 → 降级。这是一条完整的失效链。
**R7-M 之后**：链子的最后一环不再是"锚点少于 5 个就强制 2D"，而是"锚点不够（< 4）
或几何/数据不支持 3D"；所以同一条链在 `txjitter` 上从 rmse 482.5 cm 降到 345.2 cm。

### 5.3 远支解被接受

`txjitter` 场景下 GN 收敛到 TDOA 远支（z = 8995 cm），而 `rms <= spread` 的判据过松，将误解作为有效解发布出去。建议收紧该阈值或加上几何 sanity check。

### 5.5 NLOS：多径是「有偏」，不是「抖动」

`noisy` 场景给传播路径叠加的是**零均值高斯噪声**，所以 TDOA 窗口（8 样本均值）能把它平均掉。
但真实 NLOS（人体、货架、金属遮挡）引入的是**固定方向的正向时延偏置**：多径绕行路径比直达路径长。

`nlos_bias` 场景给 tag0→321 附加 45 cm、tag0→633 附加 30 cm。结果：

* err_mean **132.8 cm**，其中纯 3D 解就有 132.8 cm —— 误差**不是**降级造成的
* 2D 降级只有 **0 %**（142 次解算全是 3D），说明这是"干净的错答案"，比 2D 降级更危险
* 窗口平均**无法**消除偏置：8 个样本全都带同一个 +45 cm 偏置，均值还是 +45 cm

**结论**：均值型滤波（窗口）只能压随机抖动，压不掉确定性偏置。要处理 NLOS 必须引入
**按锚点对（anchor pair）** 的偏差建模或 NLOS 检出（残差一致性检验），而不是靠加窗口长度。

### 5.6 移动标签：TDOA 窗口的 3σ 门限会「永久锁死」

固件 `shared/shared_data/tdoa_window.h` 的 `dl_tdoa_win_push()` 是这样写的：

```
pred = hist[head-1] + inc
if |x - pred| > 3σ:   →  拒绝（rej++），不更新 hist
else:                  →  hist[head] = x, mean/inc 更新
```

`inc` 是**相邻两次采样的增量估计**。当标签以恒定速度 v 移动时，ΔTDOA 本身是常量 `v·Δt`，
所以门限在"跟随"这个常量——**只要 v 恒定，理论上应该能跟上**。

问题出在**恢复机制缺失**上：

1. 标签加速/减速/拐弯的瞬间，ΔTDOA 突变 → 连续几个样本被拒
2. 窗口被拒满后，`inc` **不再更新**，于是 `pred` 冻结在旧的均值上
3. 后续每一个样本都与冻结的 `pred` 相差越来越多 → **永远超过门限，永远被拒**
4. 没有任何"重置窗口"的逻辑

实测（`moving_tag`，v = 100 cm/s）：

* t = 2550 ms 起，R321 / R488 / R512 三个 tracker 的窗口 mean **分别冻结在
  -342 / -197 / -432 DTU**，再也不更新
* 每个 tracker 的 rej 计数每轮 +1，一直持续到 7500 ms
* 解算位置因此**卡死在旧位置**，误差 100 cm（1 m/s 时约等于滞后 1 s 的位移）

> 附带说明：固件该头文件的注释里本来就写了 *"the tag does move (it rides on a robot)"*，
> 说明厂商考虑过移动标签，但 3σ 门限的恢复路径没做。

**改进建议**（三选一或组合）：

* `inc` 超过一个门限时间窗未更新时，**强制重置窗口**（清空 hist，重新起样本）
* 门限用 `σ` 的**上包络**而非瞬时值，或对 `inc` 单独做限幅/EMA
* 检测到连续拒绝达 `SIGMA_MIN_SAMPLES` 次时，把该 anchor 标记为"跟踪丢失"，降权而非死等

### 5.7 2D/3D 的切换是「刀锋」式的　【R7-M 已重新设计判据】

**旧现象**（R7-M 之前）：`tdoa_solver.c` 的 `if (n < 5) use_2d = 1;` 只是**强制**降级；
但即使 `n >= 5`，求解器仍会因为 `z_info`（z 方向的可观测性信息量）低于
`Z_INFO_MIN = 0.02` 而**自发**降级。

实测：标签只移动 5 cm/s 时，2D 解占比从 3.5% 跳到 **31.7%**。
逐次采样 `z_info`：

| 速度 | z_info 最小值 | z_info 中位数 |
|---|---|---|
| 0 cm/s | 0.0092 | 0.0275 |
| 5 cm/s | 0.0091 | 0.0209 |

中位数从 0.0275 掉到 0.0209 —— **只差一点点就跨过 0.02 阈值**。
这说明 2D/3D 的切换是"刀锋"式的：锚点几何或权重的微小变化就能翻转结论，
导致 err_mean 在 12.7 cm（nominal）和 55 cm 之间跳变，而**误差来源并不是 TDOA 变差**。

**旧建议**：不要用硬阈值切换 2D/3D。可以始终解 3D，同时输出 `z_info`，
让上位机自己决定采信 z 还是把 z 标记为不可信。

**R7-M 的新判据**（不再是单一的 `z_info` 阈值，而是四层）：

| 层 | 判据 | 结果模式 |
|---|---|---|
| 1. 锚点不够 | `n_distinct < 4` | 无解（不发布坐标） |
| 2. 锚点共面 | `max(z) - min(z) < DL_TDOA_COPLANAR_DZ_CM`（10 cm） | `2D-coplanar`：解 XY，**Z 约束为锚点平面高度** |
| 3. 数据不支持 | 3D 解的残差没有明显优于"高度 = 锚点平面"这个假设（增益检验 `r3² ≤ 0.6·r2² + 0.25`） | `2D-fallback`：退回水平面，**带 `2D_FALLBACK` 标志** |
| 4. 病态 | 3×3 法方程**水平块**的最弱方向份额 < `COND_MIN_RATIO`（0.010），或末次更新的正规方程奇异 | 无解 |
| 5. 高度不确定（R7-M2 / P1-A，新） | 高度自己的 Cramer-Rao 下界 `σ_z = σ̂·√((H_obs⁻¹)₃₃) > DL_TDOA_SIGMA_Z_MAX_CM`（40 cm） | **不是无解**：3D 解照发，但高度**不作为测量值**发布（`Z_VALID=0` + `Z_UNCERTAIN`） |
| 6. 绝对残差（R7-M2 / P0-B，新） | 3D 候选的残差 `rms > max(DL_TDOA_RMS_ABS_MAX_CM, DL_TDOA_RMS_ABS_SIGMA_K · σ_model)`（30 cm / 3·σ_model） | `2D-fallback`：3D 候选**在增益检验之前**被扔掉，水平解接管；`rej3=1` + `rej3_rms_cm` 记录原因与残差 |

即"刀锋"还在（几何变化会翻转结论，这是物理事实），但**每次降级都看得见**：
位置帧的 flags 和 ASCII 的 `M=` 字段会告诉上位机这次用的是 3D 还是降级解。

> **R7-M2 / P1-A：`cond3` 判据已删除。** 旧的第 4 层是"3×3 法方程的 Cholesky 主元比
> `cond3 ≤ DL_TDOA_COND_MAX = 1000`"，而 `cond3` **不是**高度的可观测性：
> 它是"水平信息 × 竖直无知"，在**水平几何最好**的地方（房间正中）**最大**——
> 判据与物理量反相关，于是"在全网最好的位置拒绝、在最差的位置接受"。
> 换成 σ_z 之后，`four_mixed` 场景的平均误差从 80.7 cm 降到 **47.3 cm**、
> 2D 降级比例从 47.9 % 降到 **14.8 %**，其余 17 个场景逐帧相同。
> 对比工具：`python run.py --compare-gates --all --duration 8000`
> （旧的 `cond3` 策略 vs 新的 `sigma_z` 策略）。
> 仿真器里两套判据都留着：`solver.POLICY_GATE = {"legacy": "none", "r7m": "cond3", "r7m2": "sigma_z"}`，
> 默认策略 `FIRMWARE_POLICY = "r7m2"`（与固件一致），`"r7m"` 保留作回归对照。
> **R7-M2 / P0-B：绝对残差门限。** 残差原先只有"锚点间最大距离"那么松的上界（米级），
> 于是残差 142 cm 的假 3D 解能通过全部门限，只靠增益检验**偶然**拦下。
> 现在 3D 候选必须满足 `rms ≤ max(30 cm, 3·σ_model)`，门限在 `solve_attempt` 里生效，
> 因此**必然在增益检验之前**：残差是米的候选根本不会去和水平参考比。
> `σ_model` 是**测量本身带的噪声**（先验权重是 1/σ²，一组权重的有效 σ = √(个数/Σw)，
> 没有噪声信息时用标称 5 cm），所以真正吵闹的网络拿到的界更宽。
> **门限只作用于 3D 候选**——水平解的高度被钉在锚点平面上，它的残差带着标签的高度误差。
> 镜像里的开关是 `solver.POLICY_ABS_GATE`（只有 `r7m2` 为真），
> 拒绝原因与残差在结果字典的 `rej3` / `rej3_rms_cm` 里。
> 另有**收敛标志**：迭代跑完 12 次预算而末步仍 > 1 cm ⇒ `no_converge = 1`，
> 但**不否决**候选（冷启动从质心起步需要约 15 次迭代，否决会拒掉每一帧）。

### 5.4 其他

* `wrong_coords`、`no_twr_corr`、`net_not_ready` 三个场景正确地不发布坐标——说明这些保护分支是生效的。
* 共面布局下 z 本身不可观测，必须通过高度差布局获得 z。

### 5.8 影子对比：旧 2D 降级 vs 当前固件的 3D 求解

`run.py --shadow --all` 是求解器改动的**验收工具**（不是直接上线）：

```powershell
& $py run.py --shadow --all --duration 8000
```

每个场景跑**两遍**：一遍用 R7-M 之前的求解器策略（`legacy`：`n < 5` 就强制 2D），
一遍用**当前固件正在跑的策略**（`solver.FIRMWARE_POLICY`，现在是 R7-M2 的 `r7m2`：默认 3D，
高度由 `σ_z` 判据把关）。对照侧永远是 `legacy`，被对照侧永远跟着固件走 ——
所以这张表描述的永远是「现在板子上的固件 vs R7-M 之前」。
两次看到的是**同一批测量值**——仿真是定种子的，而求解器不反过来影响无线电——
所以误差的差别**全部来自求解器本身**。

实测结果（`--duration 8000`）：

| 场景 | 旧 RMSE | 新 RMSE | 变化 | 新解的模式 |
|---|---|---|---|---|
| `nominal` | 31.6 | 31.6 | 0.0 % | 3D:137 / 2D-fallback:5 |
| `nominal8` | 72.2 | 72.2 | 0.0 % | 3D:112 / 2D-fallback:30 |
| `flat4`（共面） | 141.1 | 141.1 | **0.0 %** | 2D-coplanar:142 |
| `four_mixed` | 150.9 | 68.7 | **−54.5 %** | 3D:121 / 2D-fallback:21 |
| `drift`（锚点不够） | 160.2 | 160.2 | **0.0 %** | 2D-few:142 |
| `noisy` | 96.0 | 96.0 | 0.0 % | 3D:126 / 2D-fallback:16 |
| `txjitter` | 482.5 | 345.2 | **−28.5 %** | 3D:42 / 2D-fallback:98 |
| `txjitter_mid` | 102.3 | 102.6 | +0.3 % | 3D:100 / 2D-fallback:42 |
| `one_down` | 172.1 | 122.5 | **−28.8 %** | 3D:70 / 2D-fallback:72 |
| `two_down`（锚点不够） | 182.2 | 182.2 | **0.0 %** | 2D-few:142 |
| `unidirectional` | 162.3 | 25.8 | **−84.1 %** | 3D:139 / 2D-fallback:3 |
| `tag_out_of_reach` | 142.6 | 142.6 | **0.0 %** | 2D-few:142 |
| `nlos_bias` | 133.6 | 133.6 | 0.0 % | 3D:142 |
| `moving_tag` | 116.1 | 116.1 | 0.0 % | 3D:142 |
| `moving_fast` | 187.2 | 195.7 | +4.5 % | 3D:117 / 2D-fallback:25 |

```
better: 4   unchanged: 11   worse: 0
```

**验收判据与结论**：

* **非共面场景，3D 必须显著更好** → `four_mixed` −55 %、`one_down` −29 %、
  `txjitter` −29 %、`unidirectional` −84 %，全部达标；
* **共面场景，两种解法必须一致** → `flat4` 0.0 %，完全一致，达标；
* **锚点不够的场景不受影响** → `drift` / `two_down` / `tag_out_of_reach` 0.0 %；
* 没有场景变差（`moving_fast` +4.5 % 落在 ±5 % 的"未变"带内）。

**增益门限的标定**：`DL_TDOA_3D_GAIN_SQ`（3D 相对 2D 的残差增益门限）不是拍脑袋定的，
是扫出来的：

| 门限 | 结果 |
|---|---|
| 0.40 | 2 个场景变差 |
| 0.50 | 1 个场景变差（最差的一个差 5 %） |
| 0.54 | 1 个场景变差 |
| 0.56 | 0 个场景变差 |
| 0.56 ~ 0.60 | 结果**完全相同**（平台区） |
| 0.65 / 0.70 | `txjitter` 的收益变小 |
| 0.90 / 1.00 | 只有 3 个场景变好 |

取 **0.6**：位于 0.56~0.60 平台区的中间。

> **镜像会漂移**：这次改造里，`sim/solver.py` 的 Cramer 展开写错了一个下标
> （`f * i` 应为 `g[1] * i`），高度算错了 25 cm，整张影子对比表测的是一个
> 固件根本不会做的解。固件是对的、镜像是错的。现在 `selftest.py` 里有两道
> 防线：`H·x = g` 不变量（200 组随机矩阵）+ 固件 case-14 的数值对表。

### 5.9 高度自己会跳：模式一翻转，z 就被钉回锚点平面　【R7-M3 / P0-M3 已修复】

**旧现象**：降级到 2D 时求解器把 `z` 写成锚点平面的高度（`z = cz`）。
于是一个挂在 245 cm 的锚点群配一个 100 cm 高的机器人标签，静止不动也会
**每 20 Hz 跳一次 145 cm**——消费端分不清"标签真的动了"和"求解器降级了"。
实测（8000 ms，`nominal` 场景）：帧间 z 跳变最大 **148.6 cm**，`one_down`
**187.6 cm**，`noisy` **134.8 cm**。

**R7-M3 / P0-M3 的做法**：高度**不再是单帧的函数**。每个区（`TagZone.solve_track`）
保存一个状态机，固件侧是 `dl_tdoa_track_t`：

| 状态 | 发布的 z | 标志位 |
|---|---|---|
| `MEASURED` | 本帧测到的高度 | `Z_VALID` |
| `DEGRADED` | **上一次测到的高度**（保持） | `Z_HELD`（0x40） |
| 从未测到过 | 锚点平面的高度（参考） | `Z_REFERENCE`（0x80） |
| 3D 解跑了但 σ_z 超门限 | 3D 解自己的高度（不可信） | `Z_UNCERTAIN`（0x20） |

**迟滞**：连续 `Z_ENTER_FRAMES = 2` 帧可测才进 `MEASURED`，连续
`Z_EXIT_FRAMES = 6` 帧不可测才出。**6 是量出来的**：静止场景里噪声会让增益
检验连续失败 5 帧，退出帧数取 3 时模式每 142 帧仍翻转 2 次，取 6 才真正 0 次。

**发布的模式是"状态的模式"**：宽限期内（状态还没翻转）3D 被拒的那一帧仍按 3D
上报——单帧降级是噪声，不是几何。

**实测（`python run.py --regress --duration 8000`，18 场景）：变好 24 / 不变 67 / 变差 0**。
帧间 z 跳变：`nominal` 148.6 → **8.7 cm**、`one_down` 187.6 → **12.9 cm**、
`moving_fast` 82.0 → **19.5 cm**；发布的 mode 翻转：`nominal` **2 → 0 次**。

**两处仍然超标（如实记录）**：`four_mixed` 的 z 跳变仍 **150 cm**（那个场景高度
**从来就不可测**，没有可保持的高度，发布的一直是"不可信的 3D 高度"，处理办法属
P1-M4）；`nominal8` 第 17 帧一次 **156 cm** 的跳变是"从未测到 → 第一次测到"的
**语义切换**（参考高 215 → 实测 59），标志位已经区分了两者。

---

## 6. 与真实硬件的差异（重要）

模拟器是**行为级**模型，不是周期级确定模型。以下未建模：

* DW3210 内部行为：SPI 延迟、IRQ 延迟、真实 CFO 估计器、无线前后后纯网路时延
* 真实 RF 链路：无线力、多路径反射、多路径抽风、防护网超分距离
* 严格时钟误差模型：代表性用 ppm 偏差拟合，不是真实噪声时序
* TX 延迟按“常数 + 抖动”建模，不是尤其是端到端分布
* 理想 TDOA 使用**真实物理坐标**作为基准（而不是配置坐标），因此 `wrong_coords` 场景才会显示错误归因

---

## 7. 保真度边界：模拟器到底「跟不跟得上」我的固件改动

这是最容易被误解的一点，所以单独说明。

### 7.1 结论先说

| 我改了固件的哪一部分 | 模拟器会自动跟着变吗 | 原因 |
|---|---|---|
| **协议头文件常量**（`downlink_protocol.h` / `shared_defines.h`）：帧长度、字段偏移、DTU 换算、栅格周期、槽长 | ✅ **会自动跟** | `proto.py` 在 import 时**直接解析 C 头文件**，不硬编码 |
| **求解器/窗口/标签/时钟的行为常量**（阈值、窗口长度、门限 K 等） | ⚠️ **需要同步一次** | 这些是 Python 手工移植，但 `run.py --parity` 会**自动比对并报 DRIFT** |
| **求解器/标签/时钟的算法逻辑**（改判定分支、改迭代、改流程） | ❌ **不会自动跟** | Python 是**手工逐行移植**，C 改了 Python 不会变。**但 `--parity` 现在有 15 条算法级规则**会读 C 源码核对关键分支/判据（见 §7.2） |
| **3D 解的接受判据**（条件数 vs σ_z 门限） | ✅ **默认跟固件** | 模拟器默认策略 `r7m2` = 固件的 `σ_z` 门限（40 cm）；旧判据（`r7m` / cond3）可用 `--compare-gates` 对比（见 §7.6） |
| **无线物理层**（CFO 估计器、SPI 延迟、多径自相关） | ❌ 本来就没建模 | 模拟器用的是**自造的**高斯/常数模型 |
| **上层业务**（UART/AT 指令、网关协议、上位机） | ❌ 不在仿真范围 | 模拟器只跑到"解算出的坐标"这一层 |

**一句话**：**改常量 → 模拟器会知道（甚至会报警）；改算法 → 模拟器不会知道，必须手动同步移植。**

### 7.2 用 `--parity` 把「会不会跟得上」变成可执行的检查

`sim/parity.py` 会把固件 C 源码里的 `#define` 全部抓出来，跟 Python 端逐项比对：

```powershell
& $py run.py --parity
```

输出形如：

```
  [OK     ] solver.Z_INFO_MIN                    py=0.02  C Z_INFO_MIN=0.02
  [DRIFT  ] solver.OUTLIER_THRESH                py=3.0  C OUTLIER_THRESH=4.0 (expected 4.0)
  [MISSING] sysmodel.TX_DELAY_SAMPLES            C constant TX_DELAY_SAMPLES not found in ...
```

当前覆盖 **67 个常量**：

| 来源文件 | 常量个数 |
|---|---|
| `shared/downlink/tdoa_solver.c` | 13 |
| `shared/shared_data/tdoa_window.h` | 5 |
| `shared/shared_data/clock_sync.h` | 17 |
| `shared/fusion_tag/fusion_tag.c` | 8 |
| `shared/fusion_anchor/fusion_anchor.c` | 7 |
| `shared/shared_data/downlink_protocol.h` | 11 |
| `shared/shared_data/shared_defines.h` | 4 |

**除了常量，`--parity` 还有 15 条「算法级」规则**（`sim/algo_rules.py`）。它们不做数值比对，而是
**直接读固件 C 源码**，检查 Python 移植所依赖的关键实现是否还在、行为是否一致：

| 规则 | 检查什么 |
|---|---|
| `n_distinct` 门限（2 条） | 少于 3 个 / 少于 4 个不同锚点时的行为与 C 一致 |
| 共面判定 | `dz_spread` 门限与固件一致 |
| 默认 3D | 默认解算路径是 3D 而非 2D |
| 重合锚点 | 位置重合的锚点被正确处理 |
| 残差 / 模式编号 / `z_info` / 旧 `n<5` 规则已删（4 条） | 固件上报字段的含义一致，旧强制 2D 规则确实删干净 |
| 三重守卫 | 降级守卫的判定顺序与固件一致 |
| 窗口门限 / 算术 / 权重 / 溢出（4 条） | 8 样本、σ 下限 3 cm、σ 上限 100 cm、K=3、σ 最小样本 3、累加溢出保护 |
| **3D 接受判据与固件一致** | 固件用 `cond3 > DL_TDOA_COND_MAX` 还是 `σ_z > DL_TDOA_SIGMA_Z_MAX_CM`？**模拟器默认策略必须与之一致** |

> 最后一条是这一轮加的最关键的一条：**固件改了 3D 接受判据，模拟器没跟上会直接报 DRIFT**，
> 而不是「模拟器悄悄给出与板子不同的结论」。
>
> 当前状态：固件用 `σ_z`（`DL_TDOA_SIGMA_Z_MAX_CM`），模拟器默认策略 = `r7m2` —— **一致**。

`run.py --selftest` **已经把 parity 作为其中一项检查**（共 128 项，其中包含 67 个常量 + 15 条算法规则），所以：

> **改完固件 → 跑一次 `run.py --selftest` → 如果常量漂移了，它会直接报 FAIL，
> 告诉你哪个常量、从哪个文件、改成了多少。**

### 7.3 「烧录到板子上，是不是差不多的效果？」

**机制上差不多，数值上不能直接对表。** 逐条说：

**可以对表的部分（模拟器复现的是同一套机制）**

* **判定分支**：`n_distinct < 4` 无解、共面锚点走 2D、3D 增益检验、slot 补偿 `n_sel >= 3` —— 这些是固件的**控制流**，Python 逐行照抄了
* **TDOA 窗口参数**：8 样本、σ 下限 3 cm、σ 上限 100 cm、门限 K=3、σ 最小样本 3
* **时间单位**：DTU ↔ cm ↔ ps 的换算（`CM_PER_DTU_F = 0.46907`）
* **帧格式**：真的走 `pack() → bytes → unpack()`，所以字段排布错了模拟器也会发现
* **DS-TWR 校正**：真的算往返时间，不是直接给答案

**不能对表的部分（模拟器的模型是自造的）**

* **传播延迟用单高斯延迟**：真实 UWB 是首径 + 若干反射径，室内 NLOS 下反射径能量可能超过首径
* **TX 延迟建模为「常数 + 抖动」**：真实的是 `SPI → 射频启动 → 天线` 的流水线，随机源很多
* **没有 UART / AT 指令 / 网关协议**：模拟器跑到坐标就停了
* **没有 DW3210 内部行为**：SPI 时序、IRQ 延迟、真实 CFO 估计器、晶振温漂
* **没有干扰与碰撞**：多基站同时发射的互相干扰
* **多径/遮挡是"要么通要么不通"**：真实 NLOS 是路径变长，模拟器里 `nlos_bias` 是显式加偏置

**因此现实的误差预期是：**

| 场景 | 模拟器 err_mean | 现实板子预期 |
|---|---|---|
| `nominal`（无遮挡、静止） | 12.7 cm | **同量级，20~40 cm** |
| `noisy` / `txjitter_mid`（轻度多径+抖动） | 82~86 cm | **50~80 cm** |
| `four_mixed`（4 锚点不同高度） | 47 cm（旧的 2D 降级 rmse 151 cm，**−54.5 %**） | **同量级**（R7-M 之前这里是 151 cm） |
| `flat4`（锚点共面） | 141 cm | **同量级**（高度本就不可观测，报的是锚点平面高） |
| `one_down`（一个锚点掉线） | 91 cm | **同量级**（R7-M 之前这里是 172 cm） |
| `txjitter`（病态抖动） | 293 cm | **可能更差**（真实远支解更多） |
| `moving_tag`（移动标签） | 100 cm | **同量级甚至更差**（窗口锁死是固件真实现） |

> 结论：**模拟器适合用来判断"我的改动会让误差变大还是变小"和"哪条失效链被触发了"，
> 不适合用来预测"板子上绝对会是多少厘米"。**

### 7.4 什么时候必须手动同步 Python 移植

以下改动**必须**同时改 `sim/` 里对应的 Python 文件，否则模拟器会给出**过时的结论**：

| 固件改动 | 必须同步的 Python 文件 |
|---|---|
| `tdoa_solver.c` 改迭代/权重/野值/降级逻辑 | `sim/solver.py` |
| `tdoa_window.h` 改门限/窗口/恢复逻辑 | `sim/sysmodel.py`（`TdoaWindow` 类） |
| `fusion_tag.c` 改接收判定/slot 补偿/降级策略 | `sim/tagmodel.py` |
| `fusion_anchor.c` 改调度/DS-TWR/TX 时序 | `sim/sysmodel.py` |
| `clock_sync.h` / `clock_sync.c` 改滤波/门控 | `sim/clkmodel.py` |
| `downlink_protocol.h` 改帧布局 | **不用改** —— `proto.py` 自动解析 |

建议的迭代节奏：

```
改固件 C  →  run.py --selftest   （常量漂移会报出来）
          →  同步改对应 Python 文件（算法逻辑）
          →  run.py --all         （看 18 个场景的指标变化）
          →  run.py --regress      （与基线自动对比，worse>0 就报警）
          →  run.py --shadow --all（改动求解器时：看新旧策略的 RMSE 对比）
          →  run_ui.bat           （UI 上看动画确认）
```

---

### 7.5 回归基线：`--baseline` / `--regress`

改了固件之后，怎么**自动**知道「误差是变好了还是变坏了」？用回归基线。

```powershell
& $py run.py --baseline --duration 8000                        # 把 18 个场景的指标写进 sim/baseline.json
& $py run.py --regress  --duration 8000                        # 重跑一遍，与基线逐项对比
& $py run.py --regress  --duration 8000 --tol 3                # 更严格的容差（默认 5 %）
& $py run.py --regress  --duration 8000 --baseline-file my.json # 对比另一份基线
```

`sim/baseline.json` 记录了每个场景的 `solved / err_mean / rmse / err_max / 3D 占比 / 2D 占比`，
外加基线生成时的 `git HEAD` 与 `duration`（换 duration 不会误判）。

对比结果分三类：**better**（显著变好）、**unchanged**（落在 `--tol` 容差带内）、**worse**（显著变坏）。

**`--regress` 只要出现 `worse > 0` 就以非零退出码结束**（CI 里可以直接用）。当前基线（**R7-M3：σ_z 判据 + 高度迟滞 / z 保持**落地后重建，
默认策略 `r7m2`）下：

```
better: 0   unchanged: 91   worse: 0
```

> 基线是**按固件当前行为（R7-M3 的 σ_z 判据 + 高度迟滞 / z 保持）**重建的。所以「固件改了、模拟器没同步」这种情况一定会被报成 worse ——
> 这正是它要的效果。正确流程是：改固件 → 同步改 `sim/` → `--baseline` 刷新基线 → `--regress` 确认无 worse。

### 7.6 判据对比：`--compare-gates`（门限决策工具）

固件在 **R7-M2 之前**用**条件数**（`cond3 > DL_TDOA_COND_MAX`）决定是否接受 3D 解；
**R7-M2 / P1-A 已落地**，现在用的是 **σ_z 门限**（高度自己的 Cramer-Rao 下界），
且语义是**「只标记、不否决」**：σ_z 超阈值时 3D 解照发，只是撤下「高度是测量值」的标志（`Z_VALID = 0`）。

模拟器把两种判据都实现了，用「策略」区分：

| 策略 | 3D 接受判据 | 用途 |
|---|---|---|
| `legacy` | R7-M 之前：`n < 5` 强制 2D | 仅用于 `--shadow` 影子对比 |
| `r7m` | **条件数 `cond3`** —— R7-M2 之前的固件 | `--compare-gates` 的**对照侧**（内部自动复位） |
| `r7m2` | **σ_z** —— **当前固件** | **默认策略**（`solver.FIRMWARE_POLICY`） |

```powershell
& $py run.py --compare-gates --duration 8000
& $py run.py --compare-gates --duration 8000 --sigma-z-max 25,40,60,120   # 扫门限
```

实测（`--duration 8000`，对照侧 = `r7m`/`cond3`，被对照侧 = `r7m2`/`σ_z`）：

| σ_z 门限 | better | unchanged | worse |
|---|---|---|---|
| 25 cm | 3 | 87 | 1 |
| 40 cm | 3 | 87 | 1 |
| 60 cm | 3 | 87 | 1 |
| 120 cm | 3 | 87 | 1 |

**四个门限结果完全相同** —— 因为语义是「标记」不是「否决」，门限只决定哪些解的高度标志被撤下，**不改变解本身**。
唯一实质变化的场景是 `four_mixed`：err_mean **80.7 → 47.3 cm**、RMSE **105.7 → 68.7 cm**、
2D 降级占比 **47.9 % → 14.8 %**；其余 17 个场景逐帧相同。

> **代价要知道**：`err_mean_3d_cm` 16.0 → 29.1 cm。这是**分类口径**的副作用
> （原先记作 2D 降级的帧，现在记作「3D 但高度不可发布」），**不是定位变差** ——
> 固件用 `Z_VALID = 0` 告诉上位机这个 z 别用。

> **P0-M3（迟滞 + z 保持）已落地**（见 §5.9）：高度按「本帧测到 / 保持上次测到的 /
> 锚点平面参考值 / 3D 解但不可信」四类发布，降级时**保持**上一次测到的高度，
> 帧间 z 跳变 `nominal` 148.6 → **8.7 cm**、`one_down` 187.6 → **12.9 cm**。
>
> **默认策略恒等于固件策略**：`sim/solver.py` 的 `solver.FIRMWARE_POLICY = "r7m2"`，
> 即 **σ_z 判据始终是默认**；`r7m`（cond3）只是 `--compare-gates` 的对照侧。
>
> 下一批待办是 **P0-M1（运动补偿）**：`moving_fast` 的 degraded 率仍是 17.6 %，
> 迟滞只能吸收短促降级，吸收不了持续的运动模糊。

## 8. 自检

```powershell
& $py run.py --selftest      # 128 项
& $py run.py --parity        # 67 个常量的固件↔模拟器比对 + 15 条算法级规则
& $py run.py --regress       # 与 sim/baseline.json 对比，worse>0 则退出码非零
& $py run.py --shadow --all  # 求解器改动的验收：新旧策略的 RMSE 对比
```

128 项检查，覆盖：

1. 头文件常量与模拟器宿主常量的一致性
2. Python 端硬编码常量与头文件的一致性
3. C 代码行为规则（grep 确认关键实现仍在原位置）
4. `dx_time_programmed` / `dx_time_trunc_err` 不变量
5. 帧编解码 round-trip
6. 单位自洽（1 m = 100 cm = 213.2 DTU）
7. **常量 parity（65 项）：固件 `#define` ↔ Python 移植逐项比对，无漂移**
8. **18 个场景全部存在且可运行**
9. **移动标签场景：速度、窗口滞后（175 ms）、越界反弹数学正确**
10. **3×3 求解满足 `H·x = g`（200 组随机矩阵）——防 Cramer 展开抄错下标**
11. **镜像与固件在同一个 3D 场景上给出同一个答案（固件 case-14 数值对表）**
12. **算法级 parity（15 条规则）：固件 C 源码里的判定分支 / 门限 / 模式编号与 Python 移植一致**
13. **baseline 模块自检**：指标提取、better/worse/unchanged 判定、存取往返一致**
14. **求解策略检查**：默认策略 == 固件策略，对照策略（`r7m`/`cond3`）用不同门限，可切换且可恢复**

若修改了固件头文件或 C 里的常量，自检会报出差异（并指出 DRIFT 的具体数值），提示模拟器需同步。
