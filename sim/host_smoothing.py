"""上位机的位置平滑层（uwb_host.py 的模型）。

为什么仿真器需要这一层
------------------------
操作员在 App 上看到的坐标不是解算器算出来的坐标，而是上位机**平滑之后**
的坐标：

* 质量太差（q < DL_Q_OUTLIER）的帧整帧丢掉，位置不更新；
* 跳变太大**而且**质量差的帧丢掉；
* 其余的帧做指数平滑

    x = prev_x * (1 - α) + x * α          (α = SMOOTH_ALPHA = 0.3)

这个滤波器的**稳态滞后**是 (1 − α)/α × dt = 2.33 帧：50 ms 的帧间隔下就是
117 ms。标签以 1 m/s 走时，117 ms 就是 12 cm —— 正好把固件在 P0-M1 里用
外推补回来的滞后又吃掉（"补偿白做了"）。

所以仿真器必须把这一层建出来，否则仿真给出的误差是**解算器**的误差，而
操作员看到的是**上位机**的误差，两者差一个 α。

P0-1：外推帧不再被往回拉
-------------------------
标签把位置外推到"此刻"之后，上位机再拿**上一帧**（比"此刻"还旧）去平滑
它，等于把补偿又抹掉了。所以当帧里带着有效的速度（EXTRAPOLATED +
VEL_VALID）时，上位机先把上一帧按速度外推 dt（feed-forward），再平滑
——这样平滑的是"偏离直线的量"（innovation），而不是位置本身，滞后就没有
了。

单位：这一层和上位机一样用**米**；帧里的速度是 cm/s，传进来时带着
``_cm_s`` 的后缀。

用法::

    hs = HostSmoother()
    r = hs.apply(t_s=0.05, x_m=1.0, y_m=0.0, q=900,
                 extrap=True, vel_valid=True, vx_cm_s=100.0)
    r["x"]        # 上位机显示的坐标（米）
    r["accepted"] # 这一帧被接受了没有
"""

import math

# ── 上位机的常量（uwb_gateway_py/uwb_host.py 里的同一批数字）──────────────
SMOOTH_ALPHA = 0.3        # 指数平滑的混合系数（30% 新，70% 旧）
OUTLIER_MIN_M = 0.5       # 跳变门槛的下限
OUTLIER_SPEED_MPS = 3.0  # 跳变门槛按速度算：门槛 = max(下限, 速度 × dt)
ZONE_SWITCH_TAU_S = 0.30  # 换区时的平滑时间常数
ZONE_SWITCH_ALPHA_MAX = 0.35  # 换区时一帧最多走这么远
Q_OUTLIER = 1             # 低于这个质量：整帧丢掉（DL_Q_OUTLIER）
Q_JUMP_MIN = 4            # 低于这个质量：跳变不算数（DL_Q_JUMP_MIN）
# 上位机记住"上次见到的速度"多久（秒）。标签在动的时候，可能某一帧的
# 速度拟合被拒（4σ 门限没过），那一帧的位置是**旧的**；上位机如果这时
# 把状态往回拉，就会把滞后又攒起来。记住最近的速度就能把状态照常往前
# 推。0.3 s = 6 帧，够覆盖一次拟合失败，也不会让"早就停下的标签"继续
# 被往前推。
VEL_REUSE_S = 0.30


class HostSmoother(object):
    """上位机对一个标签的位置做的那一层处理。

    每个标签一个实例（上位机那边也是每个设备一份状态）。
    """

    def __init__(self, alpha=SMOOTH_ALPHA, feed_forward=True,
                 vel_reuse_s=VEL_REUSE_S):
        self.alpha = alpha
        # P0-1: 前馈开关。关掉它就是"改之前"的上位机（纯 EMA），
        # 用来做改前/改后的对照。
        self.feed_forward = feed_forward
        # 记住最近的速度多久（秒）；0 = 不记（只用当前帧的速度）。
        self.vel_reuse_s = vel_reuse_s
        self.reset()

    def reset(self):
        self.x = None          # 上位机当前显示的坐标（米）
        self.y = None
        self.last_acc_t = None  # 最后一个**被接受**的帧的时刻（秒）
        self.dropped = 0        # 被丢掉 / 没有解的帧数
        self.accepted = 0
        self.vx_cm_s = 0.0      # 最近一次见到的有效速度
        self.vy_cm_s = 0.0
        self.v_t = None         # 什么时候见到的

    # ------------------------------------------------------------------ #
    def apply(self, t_s, x_m, y_m, q=1000, no_fix=False, extrap=False,
              vel_valid=False, vx_cm_s=0.0, vy_cm_s=0.0,
              age_ms=0.0, zone_switched=False):
        """喂一帧进去，返回这一帧的**上位机显示坐标**。

        返回 dict：x / y（米，上位机显示的值；丢掉时是上一个值）、
        accepted（这一帧的位置被采用了没有）、reason（为什么被丢掉）。
        """
        if no_fix:
            # "没有解"的帧不参与平滑，也不能把显示坐标往原点拖。
            self.dropped += 1
            return self._out(False, "no_fix")

        if q < Q_OUTLIER:
            # 质量太差：位置不采用。
            self.dropped += 1
            return self._out(False, "worthless")

        if self.x is None:
            # 第一帧：不平滑。
            self.x = x_m
            self.y = y_m
            self.last_acc_t = t_s
            self.accepted += 1
            return self._out(True, "first")

        # 间隔从上一个**被接受**的位置算起（丢掉的帧不该让跳变显得更大）。
        dt = t_s - self.last_acc_t
        if dt < 0.0:
            dt = 0.0
        jump_max = max(OUTLIER_MIN_M, OUTLIER_SPEED_MPS * dt)
        # P2-9（与 uwb_host.py 同一处改动）：跳变守卫不能把**最该留下**的
        # 帧丢掉。门槛只知道"3 m/s"这个固定速度，而帧里带着标签**真实的**
        # 速度；被外推过的帧描述的是它**测量历元**上的位置，不是此刻的
        # 位置——所以相邻两帧之差可以大出"走过的路"，还可以大出"外推
        # 过的距离"（speed × age）。
        #
        # 守卫丢掉的恰恰是快速移动时最该看的帧 ⇒ 轨迹上出现空洞。所以
        # 门槛按标签自己说的数放宽：按真实速度走过的路（dt）+ 外推本身
        # （speed × age）。标签自己的数**解释不了**的跳变仍然会被丢——
        # 那才是野值。
        if vel_valid:
            v_mps = math.hypot(vx_cm_s, vy_cm_s) * 0.01
            jump_max += v_mps * dt
            jump_max += v_mps * (age_ms / 1000.0)
        dist = math.hypot(x_m - self.x, y_m - self.y)

        if zone_switched:
            # 换区不是跳变：用 300 ms 的时间常数慢慢走过去。
            alpha = (1.0 - math.exp(-dt / ZONE_SWITCH_TAU_S)
                     if dt > 0 else 1.0)
            if alpha > ZONE_SWITCH_ALPHA_MAX:
                alpha = ZONE_SWITCH_ALPHA_MAX
            nx = self.x * (1.0 - alpha) + x_m * alpha
            ny = self.y * (1.0 - alpha) + y_m * alpha
        elif dist > jump_max and q < Q_JUMP_MIN:
            # 跳得太远，而且质量差到不能相信：丢掉。
            self.dropped += 1
            return self._out(False, "jump")
        else:
            # P0-1: 前馈——把上一帧按速度推到"此刻"，再平滑。这样平滑的
            # 是 innovation（偏离直线的量），位置本身不再滞后。
            #
            # 用哪个速度：这一帧带来的就用这一帧的；这一帧没有（标签的
            # 速度拟合被拒了）就用最近一次见到的，只要它还不够老。
            #
            # P1-2：只看 VEL_VALID，不再要求 EXTRAPOLATED。VEL_VALID 说
            # "速度是真的拟合出来的"，EXTRAPOLATED 说"位移超过 2 cm"——
            # 两件事，不该用后一件来卡前一件。
            vx = 0.0
            vy = 0.0
            if vel_valid:
                vx = vx_cm_s
                vy = vy_cm_s
                self.vx_cm_s = vx_cm_s
                self.vy_cm_s = vy_cm_s
                self.v_t = t_s
            elif (self.vel_reuse_s > 0.0 and self.v_t is not None
                  and (t_s - self.v_t) <= self.vel_reuse_s):
                vx = self.vx_cm_s
                vy = self.vy_cm_s
            if self.feed_forward:
                px = self.x + vx * 0.01 * dt
                py = self.y + vy * 0.01 * dt
            else:
                px = self.x
                py = self.y
            alpha = self.alpha
            nx = px * (1.0 - alpha) + x_m * alpha
            ny = py * (1.0 - alpha) + y_m * alpha

        self.x = nx
        self.y = ny
        self.last_acc_t = t_s
        self.accepted += 1
        return self._out(True, "ok")

    # ------------------------------------------------------------------ #
    def _out(self, accepted, reason):
        return {"x": self.x, "y": self.y,
                "accepted": bool(accepted), "reason": reason,
                "dropped": self.dropped, "accepted_n": self.accepted}


def steady_state_lag_frames(alpha=SMOOTH_ALPHA):
    """指数平滑的稳态滞后（帧）。

    对一个匀速斜坡，输出落后输入 (1 − α)/α 帧。α = 0.3 时是 2.33 帧
    —— 50 ms 的帧间隔下就是 117 ms。
    """
    return (1.0 - alpha) / alpha
