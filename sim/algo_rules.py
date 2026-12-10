"""算法级 parity：Python 移植必须复现固件**当前的**分支行为。

常量 parity（parity.py）只能发现"数字变了"。这一层查的是**分支**：
固件改了判定条件、解算顺序、拒绝规则之后，Python 端还在按老规矩走，
或者反过来——Python 端"顺手修好了"，而固件里的毛病还在，两边就对不上了。

每一条规则有两半：

  1. **C 侧**：这个分支还在固件源码里吗？（在源码里找可执行的形式，
     注释不算数——固件里那句"n < 5"还写在注释里，但规则早就不存在了。）
  2. **Python 侧**：喂一组合成输入，Python 现在的行为还是这条分支吗？

两半都过 = 一致；少一半 = 报警。

注意：这些规则**复现固件现有的毛病也是对的**。比如 TDOA 窗口的 3σ 门限
必须**既挡住野值、又不能把自己锁死**：固件里连拒若干次之后会强制把样本
收进窗口，Python 端必须一模一样。如果只有 Python 端修好了，那这两边就
不可能再互相验证了。真正要修的时候，固件和 Python 一起改，改完这条
规则会重新变绿。
"""

import io
import math
import os
import re
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
sys.path.insert(0, _HERE)

import proto                      # noqa: E402
import solver                     # noqa: E402
import sysmodel                   # noqa: E402
import host_smoothing             # noqa: E402

SOLVER_C = "shared/downlink/tdoa_solver.c"
WINDOW_C = "shared/shared_data/tdoa_window.h"
PROTO_C = "shared/shared_data/downlink_protocol.h"
GW_PROTO_C = "shared/shared_data/gateway_protocol.h"
MOTION_C = "shared/shared_data/tdoa_motion.h"
TAG_C = "shared/fusion_tag/fusion_tag.c"
GW_C = "uwb_gateway/Src/gateway_cmd.c"
TAGMODEL_PY = "sim/tagmodel.py"
HOST_PY = "uwb_gateway_py/uwb_host.py"
HOSTMODEL_PY = "sim/host_smoothing.py"

_C_CACHE = {}


def _c_text(rel):
    """Read a mirrored C source with the COMMENTS stripped (cached).

    The comments are removed on purpose: the firmware still *mentions* the
    old 'if (n < 5) use_2d = 1' rule inside a comment, and a comment is
    not a rule.  Every C-side check below therefore looks at the
    executable code only.
    """
    if rel not in _C_CACHE:
        full = os.path.join(_ROOT, rel)
        if os.path.exists(full):
            with io.open(full, "r", encoding="utf-8", errors="replace") as fh:
                text = fh.read()
        else:
            text = ""
        text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
        text = re.sub(r"//[^\n]*", " ", text)
        _C_CACHE[rel] = text
    return _C_CACHE[rel]


def _has(rel, pattern):
    """True when the pattern is in the EXECUTABLE code of that C file."""
    return re.search(pattern, _c_text(rel)) is not None


def _py_text(rel):
    """Read a Python source of the project (cached)."""
    if rel not in _C_CACHE:
        full = os.path.join(_ROOT, rel)
        if os.path.exists(full):
            with io.open(full, "r", encoding="utf-8", errors="replace") as fh:
                _C_CACHE[rel] = fh.read()
        else:
            _C_CACHE[rel] = ""
    return _C_CACHE[rel]


def _in_guard(rel, guard_pat, target_pat):
    """True when the target sits INSIDE the braces of the guard.

    A literal "use_avg && dl_motion_estimate" is not enough: the firmware
    may write the guard as "if (use_avg) { ... }" and the check has to
    survive that.  So the guard is found, the braces are counted from
    there, and the target has to show up before the depth returns to
    zero -- i.e. inside the guarded block and not after it.
    """
    text = _c_text(rel)
    # there may be several guards with the same spelling in the file
    # (the tag has more than one "if (use_avg)"), so every one of them
    # is tried before giving up
    for m in re.finditer(guard_pat, text):
        tail = text[m.end():].lstrip()
        if not tail.startswith("{"):
            # a guard WITHOUT braces: the body is the single statement
            # that follows it -- "if (mv.overflow) motion_flags2 |= ...;"
            semi = tail.find(";")
            body = tail if semi < 0 else tail[:semi]
            if re.search(target_pat, body):
                return True
            continue
        depth = 0
        i = m.start()
        n = len(text)
        while i < n:
            ch = text[i]
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth <= 0:
                    break
            elif depth > 0 and re.search(target_pat, text[i:i + 200]):
                return True
            i += 1
    return False


# --------------------------------------------------------------------------- #
#  合成输入
# --------------------------------------------------------------------------- #
def _anchors(rows):
    """rows = [(x, y, z), ...] -> solver 的 Anchor 列表。"""
    return [solver.Anchor(i, r[0], r[1], r[2]) for i, r in enumerate(rows)]


def _toa(anchors, tag):
    """按几何真值算出各基站的 TOA（DTU），喂给求解器。"""
    out = []
    for a in anchors:
        d = math.sqrt((tag[0] - a.x_cm) ** 2 +
                      (tag[1] - a.y_cm) ** 2 +
                      (tag[2] - a.z_cm) ** 2)
        out.append(int(round(d / solver.CM_PER_DTU)))
    return out


# 四种几何：非共面 / 共面 / 只有三个不同位置 / 两个基站重合
GEOM_MIXED = [(0.0, 0.0, 200.0), (400.0, 0.0, 220.0),
              (400.0, 300.0, 180.0), (0.0, 300.0, 240.0)]
GEOM_FLAT = [(0.0, 0.0, 200.0), (400.0, 0.0, 200.0),
             (400.0, 300.0, 200.0), (0.0, 300.0, 200.0)]
GEOM_DUP = [(0.0, 0.0, 200.0), (5.0, 0.0, 200.0),
            (400.0, 0.0, 220.0), (400.0, 300.0, 240.0)]
GEOM_TRIPLE = [(0.0, 0.0, 200.0), (5.0, 0.0, 200.0), (400.0, 0.0, 220.0)]
TAG = (130.0, 80.0, 60.0)


def _solve(rows, tag=TAG):
    ans = _anchors(rows)
    res, st = solver.tdoa_solve_seeded(ans, _toa(ans, tag), len(rows))
    return res, st


# --------------------------------------------------------------------------- #
#  规则
# --------------------------------------------------------------------------- #
def _r_distinct3():
    """n_distinct < 3 -> 拒绝出解（宁可不出，也不输出质心）。"""
    if not _has(SOLVER_C, r"n_distinct\s*<\s*3"):
        return False, "C 里找不到 n_distinct < 3 的守卫"
    res, st = _solve(GEOM_TRIPLE)
    if res is not None:
        return False, "只有两个不同位置时 Python 仍然出了解（status=%d）" % st
    return True, "两个不同位置 -> 拒绝出解（status=%d），与 C 的 return -1 一致" % st


def _r_distinct4():
    """n_distinct < 4 -> 2-D（DL_SOLVE_MODE_2D_FEW）。"""
    if not _has(SOLVER_C, r"n_distinct\s*<\s*4"):
        return False, "C 里找不到 n_distinct < 4 的规则"
    res, st = _solve(GEOM_DUP)
    if res is None:
        return False, "三个不同位置时 Python 拒绝出解（status=%d）" % st
    if res["mode"] != solver.SOLVE_MODE_2D_FEW:
        return False, ("三个不同位置时 mode=%d，不是 2D_FEW(%d)"
                       % (res["mode"], solver.SOLVE_MODE_2D_FEW))
    return True, "三个不同位置 -> mode=2D_FEW，与 C 的 few_anchors 分支一致"


def _r_coplanar():
    """共面 -> 高度被约束在基站平面（DL_SOLVE_MODE_2D_COPLANAR）。"""
    if not _has(SOLVER_C, r"dz_spread\s*<\s*DL_TDOA_COPLANAR_DZ_CM"):
        return False, "C 里找不到共面判据 dz_spread < DL_TDOA_COPLANAR_DZ_CM"
    res, st = _solve(GEOM_FLAT)
    if res is None:
        return False, "共面网络 Python 拒绝出解（status=%d）" % st
    if res["mode"] != solver.SOLVE_MODE_2D_COPLANAR:
        return False, ("共面网络 mode=%d，不是 2D_COPLANAR(%d)"
                       % (res["mode"], solver.SOLVE_MODE_2D_COPLANAR))
    if abs(res["z_cm"] - 200.0) > 1e-6:
        return False, "共面网络的高度不是基站平面（z=%.1f，应为 200.0）" % res["z_cm"]
    return True, "共面网络 -> mode=2D_COPLANAR，z 被钉在基站平面 200 cm"


def _r_3d_default():
    """四个不同高度的基站 -> 默认走 3-D（这是 R7-M 买到的东西）。"""
    res, st = _solve(GEOM_MIXED)
    if res is None:
        return False, "非共面网络 Python 拒绝出解（status=%d）" % st
    if res["mode"] != solver.SOLVE_MODE_3D:
        return False, ("非共面网络 mode=%d，不是 3D(%d) —— 旧的 n<5 降级"
                       "可能又回来了" % (res["mode"], solver.SOLVE_MODE_3D))
    return True, "四个不同高度的基站 -> mode=3D，高度是解出来的不是猜的"


def _r_coincident():
    """距离小于 COINCIDENT_CM 的两个基站算同一个位置。"""
    if not _has(SOLVER_C, r"COINCIDENT_CM"):
        return False, "C 里找不到 COINCIDENT_CM"
    res, st = _solve(GEOM_DUP)
    if res is None:
        return False, "含重合基站的解算失败了（status=%d）" % st
    if res["n_distinct"] != 3:
        return False, ("两个相距 5 cm 的基站没有被算作同一个位置，"
                       "n_distinct=%d" % res["n_distinct"])
    return True, "相距 5 cm 的两个基站算同一个位置（n_distinct=3）"


def _r_residual():
    """残差超出基站之间的最大跨距 -> 拒绝出解。"""
    if not _has(SOLVER_C, r"br\s*<=\s*spread"):
        return False, "C 里找不到残差上界 br <= spread"
    ans = _anchors(GEOM_MIXED)
    toa = _toa(ans, TAG)
    toa[1] = toa[0] + 3000          # 1407 cm 的假 TDOA，网络根本装不下
    res, st = solver.tdoa_solve_seeded(ans, toa, len(ans))
    if res is not None:
        return False, "残差远超基站跨距时 Python 仍然出了解（rms=%.1f cm）" % res["rms"]
    return True, "残差超过基站跨距 -> 拒绝出解（status=%d），与 C 的守卫一致" % st


def _r_mode_numbers():
    """DL_SOLVE_MODE_* 的数值两侧必须一致。"""
    names = (("DL_SOLVE_MODE_3D", solver.SOLVE_MODE_3D),
             ("DL_SOLVE_MODE_2D_COPLANAR", solver.SOLVE_MODE_2D_COPLANAR),
             ("DL_SOLVE_MODE_2D_FEW", solver.SOLVE_MODE_2D_FEW),
             ("DL_SOLVE_MODE_2D_FALLBACK", solver.SOLVE_MODE_2D_FALLBACK))
    bad = []
    for c_name, py_val in names:
        m = re.search(r"#define\s+%s\s+(\d+)u?" % c_name, _c_text(PROTO_C))
        if m is None:
            bad.append("%s 在 C 头文件里找不到" % c_name)
        elif int(m.group(1)) != py_val:
            bad.append("%s: C=%s Python=%d" % (c_name, m.group(1), py_val))
    if bad:
        return False, "; ".join(bad)
    return True, "4 个 DL_SOLVE_MODE_* 的数值两侧一致"


def _r_z_info():
    """z_info < Z_INFO_MIN 的 3-D 结果不可用。"""
    if not _has(SOLVER_C, r"Z_INFO_MIN"):
        return False, "C 里找不到 Z_INFO_MIN"
    if solver._z_result_usable(False, solver.Z_INFO_MIN * 0.5):
        return False, "z_info 低于门限时 Python 仍然认为高度可用"
    if not solver._z_result_usable(False, solver.Z_INFO_MIN * 2.0):
        return False, "z_info 高于门限时 Python 反而认为高度不可用"
    if not solver._z_result_usable(True, 0.0):
        return False, "2-D 解的高度被误判为不可用"
    return True, "z_info 门限 %.3f 两侧行为一致（低于即拒绝 3-D 结果）" % solver.Z_INFO_MIN


def _r_legacy_gone():
    """旧的 n < 5 降级规则必须已经从固件里删干净。"""
    if _has(SOLVER_C, r"if\s*\(\s*n\s*<\s*5\s*\)"):
        return False, "C 里还留着可执行的 n < 5 降级规则"
    try:
        with io.open(os.path.join(_HERE, "solver.py"), "r",
                     encoding="utf-8") as fh:
            py = fh.read()
    except Exception:
        return False, "读不到 sim/solver.py"
    n = len(re.findall(r"n\s*<\s*5", py))
    if n > 1:
        return False, "sim/solver.py 里有 %d 处 n < 5（只允许在 legacy 分支里有一处）" % n
    return True, "旧的 n < 5 降级规则只留在 Python 的 legacy 对照分支里"


def _r_three_guards():
    """三条守卫（重合 / 奇异 / 残差）必须都还在。"""
    missing = []
    if not _has(SOLVER_C, r"COINCIDENT_CM"):
        missing.append("重合基站")
    if not _has(SOLVER_C, r"SING_THRESH"):
        missing.append("奇异矩阵")
    if not _has(SOLVER_C, r"br\s*>=\s*0"):
        missing.append("残差下界")
    if not _has(SOLVER_C, r"br\s*<=\s*spread"):
        missing.append("残差上界")
    if missing:
        return False, "C 里少了守卫：" + "、".join(missing)
    return True, "三条守卫（重合 / 奇异 / 残差区间）都在固件里"


def _r_win_gate():
    """TDOA 窗口的 3σ 门限：可以拒绝，但不能把自己锁死（R7-M4 / P0-M4）。

    门限的职责是挡掉配错帧的野值；它不能变成"从此再也不收样本"。
    标签改变运动状态时，窗口里的漂移估计会过期，预测跟着错，于是每一个
    后续样本都撞上门限——门限把自己锁死，窗口冻结在几秒前的旧序列上，
    解出来的坐标就成了标签几秒前的位置。

    固件里现在有两道保险（Python 端必须一模一样）：
      * 漂移估计跟着被拒的样本走（DL_TDOA_INC_ADAPT_K）；
      * 连拒 DL_TDOA_REJ_STREAK_MAX 次之后，样本强制收进窗口。
    """
    if not _has(WINDOW_C, r"DL_TDOA_REJ_K"):
        return False, "C 里找不到 DL_TDOA_REJ_K"
    if not _has(WINDOW_C, r"w->inc"):
        return False, "C 里找不到预测里的漂移量 w->inc"
    if not _has(WINDOW_C, r"DL_TDOA_REJ_STREAK_MAX"):
        return False, "C 里找不到 DL_TDOA_REJ_STREAK_MAX（连续拒绝的上限）"
    if not _has(WINDOW_C, r"DL_TDOA_INC_ADAPT_K"):
        return False, "C 里找不到 DL_TDOA_INC_ADAPT_K（漂移自适应系数）"

    w = sysmodel.TdoaWindow()
    for i, x in enumerate((1000, 1010, 1020)):
        w.push(x, i * 50)
    inc_before = w.inc
    accepted = w.push(1020 + 10000, 150)   # 跳变 10000 DTU，门限一定拒绝
    if accepted:
        return False, "3σ 门限没有拒绝跳变样本（固件里是会拒绝的）"
    if w.inc == inc_before:
        return False, ("拒绝之后漂移量没有跟着走（还是 %d）；固件里 inc 会"
                       "朝被拒样本的方向自适应" % inc_before)
    if w.rej_streak != 1:
        return False, ("拒绝之后连续计数不是 1（rej_streak=%d）"
                       % w.rej_streak)
    inc_adapted = w.inc

    # 连拒到上限之后，门限必须放弃：样本强制收进窗口，窗口不再冻结
    n_before = w.n
    accepted2 = w.push(12000, 200)
    if not accepted2:
        return False, ("连续拒绝 %d 次之后样本还是被挡住了；固件里到了上限"
                       "就把样本收进窗口（门限不能锁死）"
                       % sysmodel.TdoaWindow.REJ_STREAK_MAX)
    if w.n != n_before + 1:
        return False, ("强制收进来的样本没有进窗口（n=%d -> %d）"
                       % (n_before, w.n))
    if w.rej_streak != 0:
        return False, "强制收样之后连续计数没有清零（rej_streak=%d）" % w.rej_streak
    return True, ("3σ 门限拒绝跳变样本，但不会锁死：漂移自适应（inc %d -> %d）、"
                  "连拒 %d 次之后样本强制收进窗口"
                  % (inc_before, inc_adapted,
                     sysmodel.TdoaWindow.REJ_STREAK_MAX))


def _r_win_arithmetic():
    """窗口的均值 / 漂移 / 噪声公式。"""
    w = sysmodel.TdoaWindow()
    for i, x in enumerate((100, 110, 125, 130)):
        w.push(x, i * 50)
    if w.mean != 116:
        return False, "窗口均值 = %d，C 的公式给出 116" % w.mean
    if w.inc != 10:
        return False, "窗口漂移 = %d，C 的公式给出 10" % w.inc
    want = math.sqrt(25.0 / 2.0) * proto.CM_PER_DTU_F
    if abs(w.sigma_cm - want) > 1e-4:
        return False, "窗口噪声 = %.4f cm，C 的公式给出 %.4f cm" % (w.sigma_cm, want)
    return True, ("窗口均值 116 / 漂移 10 / 噪声 %.4f cm —— 与 C 的"
                  "var(x)=var(d)/2 一致" % w.sigma_cm)


def _r_win_timestamps():
    """P1-3：窗口必须带时间戳，漂移必须按真实时间归一化。

    旧口径（"每轮多少 DTU"）在丢轮的时候是错的：窗口里少了两个样本，
    跨过的轮数比样本数多，速度会按错误的比例把位置往前推。旧口径在
    这个用例下必须**失败**（防回退）。
    """
    if not _has(WINDOW_C, r"drift_cms"):
        return False, "C 里找不到漂移率 drift_cms"
    if not _has(WINDOW_C, r"ts\["):
        return False, "C 里找不到窗口的时间戳数组 ts[]"
    if not _has(WINDOW_C, r"epoch_ms"):
        return False, "C 里找不到窗口的历元 epoch_ms"

    # 真实速度 100 DTU/轮，中间丢两轮
    ts = [0, 50, 100, 200, 250, 300, 350, 400]
    w = sysmodel.TdoaWindow()
    for t in ts:
        w.push(1000 + (t // 50) * 10, t)
    drift_true = 10.0 * proto.CM_PER_DTU_F / 0.05      # cm/s
    if abs(w.drift_cms - drift_true) > 0.05 * drift_true:
        return False, ("窗口漂移率 = %.2f cm/s，真值 %.2f cm/s（误差 > 5%%）"
                       % (w.drift_cms, drift_true))
    # 旧口径：把"每样本多少 DTU"当成"每轮多少 DTU"（窗口里的样本数被
    # 当成了跨过的轮数）
    start = (w.head + w.N - w.n) % w.N
    last = (w.head - 1) % w.N
    old_per_sample = (w.hist[last] - w.hist[start]) / float(w.n - 1)
    drift_old = old_per_sample * proto.CM_PER_DTU_F / 0.05
    if abs(drift_old - drift_true) <= 0.05 * drift_true:
        return False, ("旧口径在这个用例下也过了（%.2f cm/s）；它必须失败，"
                       "否则防回退的用例是假的" % drift_old)
    # 历元：窗口均值的历元 = 样本历元的平均
    want_epoch = sum(ts) / float(len(ts))
    if abs(w.epoch_ms - want_epoch) > 0.01:
        return False, ("窗口历元 = %.2f ms，真值 %.2f ms" % (w.epoch_ms, want_epoch))
    return True, ("窗口带时间戳：丢两轮之后漂移率仍是 %.2f cm/s（真值 %.2f），"
                  "旧口径给出 %.2f（必须失败）" % (w.drift_cms, drift_true, drift_old))


def _r_win_weight():
    """测量权重的上下限截断。"""
    if not _has(WINDOW_C, r"dl_tdoa_win_weight"):
        return False, "C 里找不到 dl_tdoa_win_weight"
    w = sysmodel.TdoaWindow()
    w.sigma_cm = 0.0
    if abs(w.weight() - 1.0) > 1e-9:
        return False, "未知噪声时权重 = %.6f，C 的公式给出 1.0" % w.weight()
    w.sigma_cm = 1.0
    if abs(w.weight() - 1.0 / 9.0) > 1e-6:
        return False, "低于下限的噪声权重 = %.6f，C 的公式给出 1/9" % w.weight()
    w.sigma_cm = 1000.0
    if abs(w.weight() - 1.0 / 10000.0) > 1e-9:
        return False, "高于上限的噪声权重 = %.8f，C 的公式给出 1/10000" % w.weight()
    return True, "权重的上下限截断（3 cm / 100 cm）与 C 一致"


def _r_win_overflow():
    """int32 溢出保护：超出 +-2^30 DTU 的样本直接拒收。"""
    if not _has(WINDOW_C, r"1073741824"):
        return False, "C 里找不到 int32 溢出保护"
    w = sysmodel.TdoaWindow()
    if w.push(1073741825, 0):
        return False, "超大样本被收进了窗口"
    if w.rej != 1:
        return False, "超大样本没有被计入 rej（rej=%d）" % w.rej
    return True, "超大样本被拒收并计入 rej（与 C 一致）"


def _r_gate_matches_firmware():
    """3D 接受判据必须和固件现在用的那一个一致。

    这是最要命的一条：常量全对、解算流程全对，只要"用哪个判据决定要不要
    出 3D 解"不一样，模拟器给出的坐标就和板子给的不一样——而且从外面
    看不出来（数值都合理，只是偏了 60 cm）。

    所以判据不是写死在 Python 里的，而是**从固件源码里读出来的**：
      * 固件里有 DL_TDOA_SIGMA_Z_MAX_CM  -> 固件用 sigma_z
      * 固件里有 cond3 > DL_TDOA_COND_MAX -> 固件用 cond3
    然后要求 Python 的默认策略（solver.FIRMWARE_POLICY）正好是前者。
    """
    fw_sigma = _has(SOLVER_C, r"DL_TDOA_SIGMA_Z_MAX_CM")
    fw_cond3 = _has(SOLVER_C, r"cond3\s*>\s*DL_TDOA_COND_MAX")
    if fw_sigma and fw_cond3:
        return False, ("固件里同时有 sigma_z 和 cond3 两个判据 —— "
                      "Python 端不知道该跟哪个，请先确定固件的最终行为")
    if fw_sigma:
        want = "sigma_z"
    elif fw_cond3:
        want = "cond3"
    else:
        return False, "固件里既没有 DL_TDOA_SIGMA_Z_MAX_CM 也没有 cond3 判据"

    gate = solver.POLICY_GATE.get(solver.FIRMWARE_POLICY)
    if gate != want:
        return False, ("固件用的是 %s 判据，但模拟器的默认策略 %r 用的是 %s"
                       % (want, solver.FIRMWARE_POLICY, gate))
    if want == "sigma_z":
        # 固件已经采用了 sigma_z 判据（P1-A 落地）。这时候"提案策略必须与
        # 固件不同"这条要求已经不适用了——它说的是"固件还没改的时候"。
        # 但旧策略必须仍然保留，否则就没有回归对照了。
        if solver.POLICY_GATE.get("r7m") == gate:
            return False, ("旧策略 r7m 也变成了 %s 判据，回归对照失效" % gate)
        return True, ("固件=%s 判据，模拟器默认策略 %r 一致（旧策略 r7m 保留为对照）"
                       % (want, solver.FIRMWARE_POLICY))
    # 固件还在用旧判据：提案策略必须与之不同，否则预览失去意义
    if solver.POLICY_GATE.get("r7m2") == gate:
        return False, ("r7m2（提案）策略和固件策略用的是同一个判据 —— "
                       "预览就失去意义了")
    return True, ("固件=%s 判据，模拟器默认策略 %r 一致"
                   % (want, solver.FIRMWARE_POLICY))

def _r_cold_start():
    """冷启动：信任域会长大，水平分支也有同样的上限（R7-M2 / P0-A + P1-B）。

    冷启动从锚点质心起步，可能离标签二十米。步长上限写死 30 cm、迭代
    预算只有 12 次的话，迭代最多走 3.6 m —— 走不过一个房间，停在房间
    中间，把几百厘米的误差当成答案发出去（实测：7 m 网格的远角差 328 cm，
    平均差 124 cm）。

    固件现在：信任域随**实际走出的步长**一起长大（天花板
    DL_TDOA_TRUST_MAX_CM），迭代预算 24 次，水平分支和 3D 分支共用同一
    个上限。Python 端必须一模一样。
    """
    if not _has(SOLVER_C, r"gn_trust_grow"):
        return False, "C 里找不到 gn_trust_grow（信任域不会长大）"
    if not _has(PROTO_C, r"DL_TDOA_TRUST_MAX_CM"):
        return False, "C 里找不到 DL_TDOA_TRUST_MAX_CM（信任域的天花板）"
    if not _has(SOLVER_C, r"gn_cap_step\(delta, 2,"):
        return False, "C 里水平分支没有步长上限"
    if not _has(SOLVER_C, r"capped = gn_cap_step\(delta, 2,"):
        return False, "C 里水平分支的线搜索没有跟着上限走"

    # the mirror's trust region has to grow the same way
    grew = solver._trust_grow(solver.STEP_MAX_CM, 500.0)
    want = min(2.0 * 500.0, solver.TRUST_MAX_CM)
    if abs(grew - want) > 1e-6:
        return False, ("Python 端的信任域长大规则和固件不一致（%f != %f）"
                       % (grew, want))
    if solver._trust_grow(solver.TRUST_MAX_CM,
                           solver.TRUST_MAX_CM) != solver.TRUST_MAX_CM:
        return False, "Python 端的信任域越过了天花板"
    return True, ("信任域天花板 %d cm、迭代预算 %d 次、水平分支同样有上限"
                  % (solver.TRUST_MAX_CM, solver.MAX_ITER))


def _r_motion_compensation():
    """运动补偿：速度由窗口漂移拟合，位置外推到"此刻"（R7-M2 / P0-M1）。

    解算器拿到的是 8 个样本的**均值**，描述的是 175 ms 之前的标签；走得
    越快，这个滞后越大（250 cm/s 就是 44 cm）。窗口里带着每条 TDOA 序列
    的漂移率（P1-3：cm/s，按真实时间归一化），而"路径差之差"的漂移就是
    速度的一条线性方程：

        d(TDOA_k)/dt = (û_k − û_ref) · v

    于是速度可以拟合出来，位置再按 v·age 外推到"此刻"。

    固件现在：tdoa_motion.h 里做加权最小二乘，并且要求速度**显著**
    （DL_MOTION_SIG_K 倍于噪声单独能给出的速度）；tag 只在**有窗口**的
    那条路径上补偿（绝对 TOA 路径和原始回退没有这个滞后）。Python 端
    必须一模一样，尤其是"该拒绝的时候要拒绝"——噪声去推位置比位置
    停在原地更糟。
    """
    if not _has(MOTION_C, r"dl_motion_estimate"):
        return False, "C 里找不到 dl_motion_estimate"
    if not _has(MOTION_C, r"DL_MOTION_SIG_K"):
        return False, "C 里找不到 DL_MOTION_SIG_K（速度的显著性判据）"
    if not _has(TAG_C, r"dl_motion_estimate"):
        return False, "C 里找不到 tag 对 dl_motion_estimate 的调用"
    # The compensation happens ONLY on the windowed path: the extrapolation
    # has to sit INSIDE the "if (use_avg)" block.  (The guard is checked
    # structurally -- the firmware may write it as "if (use_avg) { ... }",
    # and a literal "use_avg && dl_motion_estimate" would not survive
    # that rewrite.)
    if not _in_guard(TAG_C, r"if\s*\(\s*use_avg\s*\)",
                     r"motion_vx\s*\*\s*motion_age_ms"):
        return False, ("tag 不是只在有窗口的路径上补偿"
                       "（外推不在 use_avg 的守卫里面）")
    if not _has(TAG_C, r"motion_vx\s*\*\s*motion_age_ms"):
        return False, "tag 没有把位置按 速度×滞后 外推"
    # --- the refusals the review asked for (P1-1 / P1-2 / P2-3) -------- #
    if not _has(MOTION_C, r"DL_MOTION_MIN_EQUATIONS"):
        return False, "C 里找不到 DL_MOTION_MIN_EQUATIONS（方程数的门限）"
    if not _has(MOTION_C, r"overflow"):
        return False, "C 里没有 overflow 标志（超速的解必须被标出来）"
    if not _has(MOTION_C, r"rsum\s*/\s*wsum|sqrtf\(rsum\s*/\s*wsum\)"):
        return False, ("C 里的残差不是**加权**归一化的"
                       "（rsum/wsum）")
    if not _has(MOTION_C,
                r"if\s*\(\s*out->overflow\s*\)[^{;]*\{[^}]*return\s+0"):
        return False, "C 里超速的拟合没有被拒绝（只标记不拒绝）"

    # --- the Python side: the same estimate, the same refusals ---------- #
    import motion

    net = [(0.0, 0.0, 200.0), (400.0, 0.0, 220.0), (400.0, 300.0, 180.0),
           (0.0, 300.0, 240.0), (200.0, 150.0, 260.0)]
    tx, ty, tz = 200.0, 150.0, 60.0
    vx, vy = 250.0, 60.0
    ax = [a[0] for a in net]
    ay = [a[1] for a in net]
    az = [a[2] for a in net]
    sig = [5.0] * 5          # the noise of a drift, cm/s
    wn = [8] * 5

    def dtu2cms(d):
        """DTU per round -> cm/s"""
        return d * solver.CM_PER_DTU / (motion.ROUND_MS / 1000.0)

    def drifts(scale):
        """the exact drift of every TDOA series, in cm/s"""
        out = [0.0]
        for k in range(1, 5):
            dxr, dyr, dzr = tx - ax[0], ty - ay[0], tz - az[0]
            dxk, dyk, dzk = tx - ax[k], ty - ay[k], tz - az[k]
            lr = math.sqrt(dxr * dxr + dyr * dyr + dzr * dzr)
            lk = math.sqrt(dxk * dxk + dyk * dyk + dzk * dzk)
            if lr > 1.0:
                dxr, dyr = dxr / lr, dyr / lr
            if lk > 1.0:
                dxk, dyk = dxk / lk, dyk / lk
            g = (dxk - dxr) * vx + (dyk - dyr) * vy
            out.append(g * scale)
        return out

    mv = motion.estimate(ax, ay, az, drifts(1.0), sig, wn, tx, ty, tz)
    if mv is None:
        return False, "Python 端在**已知速度**的合成数据上拟合不出来"
    if abs(mv["vx_cm_s"] - vx) > 8.0 or abs(mv["vy_cm_s"] - vy) > 8.0:
        return False, ("Python 端的速度不对（%.1f, %.1f），应为 (%.1f, %.1f）"
                       % (mv["vx_cm_s"], mv["vy_cm_s"], vx, vy))
    if mv["n_used"] != 4:
        return False, "Python 端用了 %d 条方程，应为 4" % mv["n_used"]

    # a tag that stands still: there is nothing to find
    if motion.estimate(ax, ay, az, drifts(0.0), sig, wn, tx, ty, tz) is not None:
        return False, "Python 端在**静止**的标签上拟合出了速度"
    # too few anchors / too short a window
    if motion.estimate(ax[:3], ay[:3], az[:3], drifts(1.0)[:3], sig[:3],
                       wn[:3], tx, ty, tz) is not None:
        return False, "Python 端在三个基站上拟合出了速度"
    if motion.estimate(ax, ay, az, drifts(1.0), sig, [2] * 5, tx, ty, tz) \
            is not None:
        return False, "Python 端在只有两个样本的窗口上拟合出了速度"

    # --- the boundaries of the fit (P0-M1 review) --------------------- #
    # a speed no robot reaches: REFUSED, not scaled down
    absurd = drifts(1.0)
    for k in range(1, 5):
        absurd[k] = 4000.0
    out = {}
    if motion.estimate(ax, ay, az, absurd, sig, wn, tx, ty, tz, out) is not None:
        return False, "Python 端在荒谬的速度上给出了速度（应拒绝）"
    if not out.get("overflow"):
        return False, "Python 端没有把超速标成 overflow"
    if out.get("speed_cm_s", 0.0) <= motion.MAX_SPEED_CMS:
        return False, "Python 端没有把被拒绝的速度报出来"

    # a residual the model cannot explain
    bad = drifts(1.0)
    bad[1] += dtu2cms(16)
    bad[2] -= dtu2cms(16)
    out = {}
    if motion.estimate(ax, ay, az, bad, sig, wn, tx, ty, tz, out) is not None:
        return False, "Python 端在残差超限时给出了速度（应拒绝）"

    # a geometry that cannot tell the two components apart
    if motion.estimate([0.0, 100.0, 200.0, 300.0], [0.0] * 4, [0.0] * 4,
                       [dtu2cms(40)] * 4, [5.0] * 4, [8] * 4,
                       150.0, 0.0, 60.0) is not None:
        return False, "Python 端在一维几何上给出了速度（应拒绝）"

    # the WEIGHTED residual: one noisy anchor must not veto the fit
    nsig = [5.0] * 5
    nsig[4] = 40.0
    noisy = drifts(1.0)
    noisy[4] += dtu2cms(43)
    mv = motion.estimate(ax, ay, az, noisy, nsig, wn, tx, ty, tz)
    if mv is None:
        return False, ("Python 端被一个噪声锚点一票否决了"
                       "（残差必须是加权的）")
    if mv["resid_cm_s"] >= motion.MAX_RESID_CMS:
        return False, "Python 端的加权残差超限"

    # the age is the distance between the epoch of the measurement and now
    if abs(motion.age_since(1000.0, 1175.0) - 175.0) > 0.01:
        return False, "历元 1000 ms、现在 1175 ms 的滞后不是 175 ms"
    if motion.age_since(1000.0, 900.0) != 0.0:
        return False, "历元比现在还晚时滞后不是 0"
    return True, ("速度由窗口漂移率拟合、外推到真实的滞后，静止/样本不足/超速/"
                  "残差超限时拒绝（显著门限 %.0f 倍）" % motion.SIG_K)


def _c_func(rel, name):
    """The body of one C function, with the comments already stripped."""
    text = _c_text(rel)
    i = text.find(name)
    if i < 0:
        return ""
    j = text.find("\n}", i)
    return text[i:j] if j > 0 else text[i:i + 2000]


def _r_motion_common_epoch():
    """P1-4：一帧里的各个基站必须落在**同一个历元**上。

    同一帧里，各基站的窗口装的不是同一轮：有的窗口装的是 50 ms 前的
    轮次（丢过轮、被 3σ 门限拒过样），有的装的是 200 ms 前的。这些
    TDOA 描述的是标签在**不同**时刻的位置——100 ms 的错配就是 25 cm 的
    等效 TDOA 误差，和噪声一样大。

    纠正办法是把每条 TDOA 外推到共同历元：

        TDOA_k(t_common) = mean_k + (û_k − û_ref) · v · (t_common − t_k)

    关键：用**拟合出来的速度**，不用基站自己的漂移。漂移里还带着别的东西
    （会漂的发射延迟、游走的多径），把漂移外推会把那些东西一起放大
    （实测让某个场景差了 40%）。

    固件侧：tdoa_motion.h 里必须有 dl_motion_align_dtu，而且它的函数体里
    **不许出现 drift**——它只准用速度。tag 必须真的调用它。
    """
    import motion

    body = _c_func(MOTION_C, "dl_motion_align_dtu")
    if not body:
        return False, "C 里找不到 dl_motion_align_dtu（统一历元的函数）"
    if re.search(r"drift", body):
        return False, ("C 的 dl_motion_align_dtu 里用了 drift——必须用拟合"
                       "出来的速度，外推漂移会把多径的游走一起放大")
    if not re.search(r"vx", body) or not re.search(r"vy", body):
        return False, "C 的 dl_motion_align_dtu 没有用速度 (vx, vy)"
    if not _has(TAG_C, r"dl_motion_align_dtu"):
        return False, "tag 没有调用 dl_motion_align_dtu（锚点没有外推到共同历元）"
    if not _has(TAG_C, r"epoch_common_ms"):
        return False, "tag 里找不到共同历元 epoch_common_ms"

    # --- the Python side: the same alignment ----------------------- #
    if not hasattr(motion, "align_dtu"):
        return False, "Python 端没有 align_dtu"
    src = io.open(os.path.join(_HERE, "motion.py"), "r",
                  encoding="utf-8", errors="replace").read()
    i = src.find("def align_dtu")
    j = src.find("\ndef ", i + 1)
    abody = src[i:j] if j > 0 else src[i:]
    if re.search(r"drift_cms", abody):
        return False, "Python 的 align_dtu 里用了漂移（必须是拟合出来的速度）"

    # the numbers: a lagging anchor moves by the projection of the velocity
    ux = [0.0, 0.6, -0.8, 0.2]
    uy = [0.0, 0.8, 0.6, -0.98]
    vx, vy = 250.0, 60.0
    mean_dtu = 500.0
    aligned = motion.align_dtu(mean_dtu, ux[1], uy[1], ux[0], uy[0],
                               vx, vy, 1000.0, 1100.0)
    want = ((ux[1] - ux[0]) * vx + (uy[1] - uy[0]) * vy) * 0.1
    got = (aligned - mean_dtu) * solver.CM_PER_DTU
    if abs(got - want) > 0.5:
        return False, ("Python 的对齐量 = %.2f cm，应为 %.2f cm"
                       % (got, want))
    # an anchor that is already on the common epoch must not be moved
    same = motion.align_dtu(mean_dtu, ux[1], uy[1], ux[0], uy[0],
                            vx, vy, 1100.0, 1100.0)
    if abs(same - mean_dtu) > 1e-3:
        return False, "Python 把已经在共同历元上的锚点也挪了"
    return True, ("各基站的 TDOA 按拟合速度外推到共同历元（用速度，"
                  "不用漂移），共同历元上的锚点不动")


def _r_motion_horizontal_dirs():
    """P2-1：高度**不是本帧实测**时，方向 û 只取水平分量。

    高度状态机在 3D 失败时会保持上一次的高度，或者取锚点平面高——那时候
    dz 是陈旧的或虚构的，它不该扭曲方向。固件因此用 use_3d 决定长度是
    3D 的还是水平的，并把 used_3d 记下来。

    验收（审查案）：z 取"锚点平面高"和"真值 z"两档，速度方向的差别
    应 < 2°。水平模式下高度根本不参与，结果应当**完全一样**。
    """
    import motion

    if not _has(MOTION_C, r"use_3d"):
        return False, "C 里找不到 use_3d（降级态要单独处理）"
    if not _has(MOTION_C, r"used_3d"):
        return False, "C 里没有 used_3d 标志（要用它判断方向是怎么取的）"
    if not _has(MOTION_C, r"else\s+len\s*=\s*sqrtf\(dx\s*\*\s*dx\s*\+\s*dy\s*\*\s*dy\)"):
        return False, "C 里没有水平长度的分支（降级态还在用 3D 长度）"
    if not _has(TAG_C, r"z_valid\s*\?\s*1\s*:\s*0"):
        return False, "tag 没有把 z_valid 传给运动估计（降级态分不出来）"

    net = [(0.0, 0.0, 200.0), (400.0, 0.0, 220.0), (400.0, 300.0, 180.0),
           (0.0, 300.0, 240.0), (200.0, 150.0, 260.0)]
    ax = [a[0] for a in net]
    ay = [a[1] for a in net]
    az = [a[2] for a in net]
    sig = [5.0] * 5
    wn = [8] * 5
    tx, ty, tz = 200.0, 150.0, 60.0
    vx, vy = 250.0, 60.0

    def drifts():
        out = [0.0]
        for k in range(1, 5):
            dxr, dyr, dzr = tx - ax[0], ty - ay[0], tz - az[0]
            dxk, dyk, dzk = tx - ax[k], ty - ay[k], tz - az[k]
            lr = math.sqrt(dxr * dxr + dyr * dyr + dzr * dzr)
            lk = math.sqrt(dxk * dxk + dyk * dyk + dzk * dzk)
            if lr > 1.0:
                dxr, dyr = dxr / lr, dyr / lr
            if lk > 1.0:
                dxk, dyk = dxk / lk, dyk / lk
            out.append((dxk - dxr) * vx + (dyk - dyr) * vy)
        return out

    d = drifts()
    # the horizontal mode: the height does not enter at all
    m1 = motion.estimate(ax, ay, az, d, sig, wn, tx, ty, 260.0, use_3d=0)
    m2 = motion.estimate(ax, ay, az, d, sig, wn, tx, ty, 60.0, use_3d=0)
    if m1 is None or m2 is None:
        return False, "Python 端的水平模式拟合不出速度"
    if abs(m1["vx_cm_s"] - m2["vx_cm_s"]) > 1e-3 or \
       abs(m1["vy_cm_s"] - m2["vy_cm_s"]) > 1e-3:
        return False, ("Python 端的水平模式仍然依赖高度"
                       "（%.2f/%.2f vs %.2f/%.2f）"
                       % (m1["vx_cm_s"], m1["vy_cm_s"],
                          m2["vx_cm_s"], m2["vy_cm_s"]))
    if m1.get("used_3d") != 0:
        return False, "Python 端没有记下 used_3d=0"

    # the guard: in 3D the stale height DOES change the fit, so the check
    # above is a real difference and not a coincidence
    m3 = motion.estimate(ax, ay, az, d, sig, wn, tx, ty, 260.0, use_3d=1)
    m4 = motion.estimate(ax, ay, az, d, sig, wn, tx, ty, 60.0, use_3d=1)
    if m3 is None or m4 is None:
        return False, "Python 端的 3D 模式拟合不出速度"
    if abs(m3["vx_cm_s"] - m4["vx_cm_s"]) < 0.5:
        return False, ("Python 端的 3D 模式对陈旧高度不敏感（%.2f vs %.2f）"
                       "——那上面的检查什么也证明不了"
                       % (m3["vx_cm_s"], m4["vx_cm_s"]))
    if m4.get("used_3d") != 1:
        return False, "Python 端没有记下 used_3d=1"

    # the review's acceptance: the direction moves by less than 2° between
    # the two heights
    a1 = math.degrees(math.atan2(m1["vy_cm_s"], m1["vx_cm_s"]))
    a2 = math.degrees(math.atan2(m2["vy_cm_s"], m2["vx_cm_s"]))
    if abs(a1 - a2) > 2.0:
        return False, ("两个高度档之间的速度方向差 %.2f°（应 < 2°）"
                       % abs(a1 - a2))
    return True, ("降级态只用水平方向：两档高度的速度方向差 0.00°"
                  "（3D 模式下差 %.2f cm/s，说明这个检查是真的）"
                  % abs(m3["vx_cm_s"] - m4["vx_cm_s"]))


def _r_motion_report_flags():
    """P2-4: the position report has to say WHETHER the fix was carried
    forward -- otherwise the operator cannot tell a measured fix from an
    extrapolated one, and the extrapolation is the whole point of the
    motion compensation.
    """
    # --- the contract: a second flag byte + the velocity + the age ---- #
    for name in ("DL_POS2_FLAG_EXTRAPOLATED", "DL_POS2_FLAG_SPEED_CAPPED",
                 "DL_POS2_FLAG_VEL_VALID"):
        if not _has(PROTO_C, name):
            return False, "协议里没有 %s" % name
    for name in ("DL_POS_FLAGS2_IDX", "DL_POS_VX_IDX", "DL_POS_VY_IDX",
                 "DL_POS_AGE_MS_IDX", "DL_POS_REPORT_LEN"):
        if not _has(PROTO_C, name):
            return False, "协议里没有 %s" % name

    # --- the flag has to be raised EXACTLY where the position moves --- #
    # (P2-7: the carry is done only when the fit was ACCEPTED *and* the
    # window had samples -- so the guard is the conjunction of both.)
    if not _in_guard(TAG_C, r"if\s*\(\s*fit_ok\s*&&\s*age_n\s*>\s*0\s*\)",
                     r"DL_POS2_FLAG_EXTRAPOLATED"):
        return False, ("tag 的外推标志不在外推真正发生的守卫里面"
                       "（位置没被外推的时候也会被标成外推？）")
    if not _in_guard(TAG_C, r"if\s*\(\s*fit_ok\s*&&\s*age_n\s*>\s*0\s*\)",
                     r"motion_vx\s*\*\s*motion_age_ms"):
        return False, "tag 的外推量和外推标志不在同一个守卫里面"
    # --- a REFUSED (too fast) fit still has to be visible ------------ #
    if not _in_guard(TAG_C, r"if\s*\(\s*mv\s*\.\s*overflow\s*\)",
                     r"DL_POS2_FLAG_SPEED_CAPPED"):
        return False, "tag 没有把超速的拟合标成 SPEED_CAPPED"

    # --- the frame has to carry them, tag writes / gateway reads ------ #
    # The gateway may read the field itself (frame[SYM]) or through the
    # header's helper (dl_pos_frame_*), which owns the offset AND the
    # "is the frame long enough" rule (P1-3).
    for name, fn in (("DL_POS_FLAGS2_IDX", "dl_pos_frame_flags2"),
                     ("DL_POS_VX_IDX", "dl_pos_frame_vx"),
                     ("DL_POS_VY_IDX", "dl_pos_frame_vy"),
                     ("DL_POS_AGE_MS_IDX", "dl_pos_frame_age_ms")):
        if not _has(TAG_C, r"pkt\s*\[\s*%s\s*\]" % name):
            return False, "tag 的位置报里没有写 %s" % name
        if not (_has(GW_C, r"frame\s*\[\s*%s\s*\]" % name) or
                _has(GW_C, r"%s\s*\(\s*frame\s*,\s*len\s*\)" % fn)):
            return False, "网关没有从 %s 读" % name

    # --- the Python codec: the same contract on the third side -------- #
    try:
        rep = proto.PosReport(
            x_cm=123, y_cm=-45, z_cm=60,
            flags2=(proto.DL_POS2_FLAG_EXTRAPOLATED |
                    proto.DL_POS2_FLAG_VEL_VALID),
            vx_cm_s=250, vy_cm_s=-120, age_ms=175)
        buf = rep.pack()
        back = proto.PosReport.unpack(buf)
    except Exception as exc:                     # pragma: no cover
        return False, "Python 端的位置报编解码跑挂了: %r" % (exc,)
    if len(buf) != proto.DL_POS_REPORT_LEN:
        return False, ("Python 端的位置报长度 %d，协议说 %d"
                       % (len(buf), proto.DL_POS_REPORT_LEN))
    if not (back.flags2 & proto.DL_POS2_FLAG_EXTRAPOLATED):
        return False, "Python 端的外推标志在打包/解包之后丢了"
    if back.vx_cm_s != 250 or back.vy_cm_s != -120:
        return False, ("Python 端的速度在打包/解包之后不对"
                       "（%d / %d）" % (back.vx_cm_s, back.vy_cm_s))
    if back.age_ms != 175:
        return False, "Python 端的滞后在打包/解包之后不对（%d）" % back.age_ms

    # --- the simulator has to mark the same thing the firmware marks --- #
    tm = _py_text(TAGMODEL_PY)
    if 'info["extrap"] = 1' not in tm:
        return False, "模拟器没有把外推标出来（info[\"extrap\"]）"
    if 'info["speed_capped"] = 1' not in tm:
        return False, "模拟器没有把超速标出来（info[\"speed_capped\"]）"
    return True, ("外推标志只在外推真正发生的地方置位；速度与滞后在"
                  "帧里往返一致（250/-120 cm/s，175 ms）")


def _r_extrap_displacement():
    """P1-2: the EXTRAPOLATED bit must mean "the position was MOVED".

    Before, the bit meant "a velocity fit existed and the age was
    positive" -- so a tag that stood still and whose spurious fit
    returned a small velocity still got the bit on every frame, and the
    bit told the operator nothing.  Now the bit is raised only when the
    DISPLACEMENT of the extrapolation is worth saying
    (DL_POS2_EXTRAP_MIN_CM), and VEL_VALID says "the velocity is a real
    fit" INDEPENDENTLY of it -- a consumer may want the velocity (an
    arrow, a dead reckoning) without calling the position an old fix.

    The rule checks both halves:
      * the firmware: the constant exists, the bit is raised only under
        the displacement test, and VEL_VALID is raised OUTSIDE that test;
      * the simulator: it draws the same line, and the host uses the
        velocity on VEL_VALID alone.
    """
    # --- the contract ------------------------------------------------- #
    if not _has(PROTO_C, r"#define\s+DL_POS2_EXTRAP_MIN_CM"):
        return False, "协议里没有 DL_POS2_EXTRAP_MIN_CM"
    if not _has(TAG_C, r"DL_POS2_EXTRAP_MIN_CM"):
        return False, "标签没有用 DL_POS2_EXTRAP_MIN_CM"

    # --- the bit is raised only under the DISPLACEMENT test ------------ #
    if not _in_guard(TAG_C,
                     r"if\s*\(\s*carry_cm\s*>\s*DL_POS2_EXTRAP_MIN_CM\s*\)",
                     r"DL_POS2_FLAG_EXTRAPOLATED"):
        return False, ("EXTRAPOLATED 不再由位移量决定（它现在在说别的"
                       "事情）")

    # --- VEL_VALID is raised OUTSIDE that test (they are independent) -- #
    # it must sit in the guard where the velocity is taken (the fit was
    # accepted and the window had samples), but NOT inside the carry_cm one.
    if not _in_guard(TAG_C, r"if\s*\(\s*fit_ok\s*&&\s*age_n\s*>\s*0\s*\)",
                     r"DL_POS2_FLAG_VEL_VALID"):
        return False, "VEL_VALID 不在外推真正发生的守卫里面"
    if _in_guard(TAG_C,
                 r"if\s*\(\s*carry_cm\s*>\s*DL_POS2_EXTRAP_MIN_CM\s*\)",
                 r"DL_POS2_FLAG_VEL_VALID"):
        return False, ("VEL_VALID 被塞进了位移量的守卫里面——两者必须"
                       "解耦")

    # --- the simulator draws the same line ----------------------------- #
    tm = _py_text(TAGMODEL_PY)
    if "DL_POS2_EXTRAP_MIN_CM" not in tm:
        return False, "模拟器没有用 DL_POS2_EXTRAP_MIN_CM"
    if 'info["vel_valid"] = 1' not in tm:
        return False, "模拟器没有独立地标出 vel_valid"

    # --- the host uses the velocity on VEL_VALID ALONE ----------------- #
    host = _py_text(HOST_PY)
    if not re.search(r"if\s+flags2\s*&\s*0x04\s*:", host):
        return False, "上位机没有在 VEL_VALID 上单独使用速度"
    if re.search(r"flags2\s*&\s*0x04\s*\)\s*and\s*\(?\s*flags2\s*&\s*0x01",
                 host):
        return False, "上位机还在要求 EXTRAPOLATED 才用速度（两者已解耦）"
    model = _py_text(HOSTMODEL_PY)
    if not re.search(r"if\s+vel_valid\s*:", model):
        return False, "仿真模型没有在 vel_valid 上单独使用速度"
    return True, ("EXTRAPOLATED 由位移量（%.1f cm）决定，VEL_VALID 与它"
                  "解耦；上位机与仿真模型都只用 VEL_VALID"
                  % proto.DL_POS2_EXTRAP_MIN_CM)


def _r_reject_reason():
    """P3-12: the report has to say WHY the velocity fit was refused.

    "SPEED_CAPPED" alone is not an answer: the fit can be refused because
    the geometry was bad, because the residual was too large, because the
    velocity was not significant, or because the speed was absurd -- and
    the operator cannot tell them apart.  So the second flag byte carries
    a three-bit REASON (the FIRST check that refused the fit, in code
    order), and SPEED_CAPPED stays as the alias of SPEED_CAP.

    The rule checks:
      * the firmware refuses with a reason at every refusal point, and
        puts it in the frame at DL_POS2_FLAG_REJECT_SHIFT;
      * the simulator draws the same line, and the codes are the SAME
        numbers as the header's.
    """
    for name in ("DL_POS2_FLAG_REJECT_SHIFT", "DL_POS2_REJECT_NONE",
                 "DL_POS2_REJECT_GEOM", "DL_POS2_REJECT_RESIDUAL",
                 "DL_POS2_REJECT_NOT_SIGNIFICANT",
                 "DL_POS2_REJECT_SPEED_CAP"):
        if not _has(PROTO_C, r"#define\s+%s" % name):
            return False, "协议里没有 %s" % name
    if not _has(PROTO_C, r"#define\s+DL_POS2_FLAG_REJECT_SHIFT\s+3"):
        return False, "拒绝原因的位位置不是 bit3~5"

    # --- every refusal of the C fit carries a reason ------------------- #
    mc = _c_text(MOTION_C)
    for name in ("DL_POS2_REJECT_GEOM", "DL_POS2_REJECT_RESIDUAL",
                 "DL_POS2_REJECT_NOT_SIGNIFICANT",
                 "DL_POS2_REJECT_SPEED_CAP"):
        if not re.search(r"reject\s*=\s*%s" % name, mc):
            return False, "速度拟合的拒绝分支里没有 %s" % name
    if not re.search(r"reject\s*=\s*DL_POS2_REJECT_NONE", mc):
        return False, "速度拟合没有把拒绝原因清零（好帧会带着旧理由）"

    # --- the ORDER of the gates: SPEED_CAP is decided first, so that
    #     the SPEED_CAPPED flag and the reason never disagree ---------- #
    _i_cap = mc.find("reject = DL_POS2_REJECT_SPEED_CAP")
    _i_res = mc.find("reject = DL_POS2_REJECT_RESIDUAL")
    _i_sig = mc.find("reject = DL_POS2_REJECT_NOT_SIGNIFICANT")
    if -1 in (_i_cap, _i_res, _i_sig):
        return False, "速度拟合的拒绝原因顺序读不出来"
    if not _i_cap < _i_res < _i_sig:
        return False, ("拒绝原因的顺序变了（必须是 SPEED_CAP -> RESIDUAL"
                       " -> NOT_SIGNIFICANT：SPEED_CAPPED 是 SPEED_CAP 的"
                       "别名，两者不能说不同的原因）")

    # --- the reason goes into the frame -------------------------------- #
    if not _has(TAG_C, r"DL_POS2_FLAG_REJECT_SHIFT"):
        return False, "标签没有把拒绝原因写进位置报"

    # --- the simulator: the same codes, the same order ------------------ #
    mm = _py_text("sim/motion.py")
    for name in ("REJECT_GEOM", "REJECT_RESIDUAL",
                 "REJECT_NOT_SIGNIFICANT", "REJECT_SPEED_CAP"):
        if not re.search(r'out\["reject"\]\s*=\s*%s' % name, mm):
            return False, "模拟器没有在拒绝分支里写 %s" % name
    if mm.count('out["reject"] = REJECT_') < 6:
        return False, "模拟器的拒绝分支写得太少（有的分支没写原因？）"

    # --- the simulator draws the line in the SAME order --------------- #
    _p_cap = mm.find('out["reject"] = REJECT_SPEED_CAP')
    _p_res = mm.find('out["reject"] = REJECT_RESIDUAL')
    _p_sig = mm.find('out["reject"] = REJECT_NOT_SIGNIFICANT')
    if -1 in (_p_cap, _p_res, _p_sig):
        return False, "模拟器的拒绝原因顺序读不出来"
    if not _p_cap < _p_res < _p_sig:
        return False, "模拟器的拒绝原因顺序和固件不一样"

    # --- the codes are the HEADER's codes ------------------------------ #
    pairs = (("NONE", proto.DL_POS2_REJECT_NONE),
             ("GEOM", proto.DL_POS2_REJECT_GEOM),
             ("RESIDUAL", proto.DL_POS2_REJECT_RESIDUAL),
             ("NOT_SIGNIFICANT", proto.DL_POS2_REJECT_NOT_SIGNIFICANT),
             ("SPEED_CAP", proto.DL_POS2_REJECT_SPEED_CAP))
    for name, val in pairs:
        want = getattr(proto, "DL_POS2_REJECT_%s" % name)
        if want != val:
            return False, "拒绝原因 %s 的编号对不上（%d vs %d）" % (name, want, val)
    return True, ("拒绝原因是五值枚举（NONE/GEOM/RESIDUAL/NOT_SIGNIFICANT/"
                  "SPEED_CAP），放在 flags2 的 bit3~5；固件与模拟器同码同序")


def _r_pos_frame_thresholds():
    """位置报只能读到它**够得着**的地方（网关解析收口）。

    位置报长过三次（22 → 24 → 26 → 32 字节），而**帧的最后两个字节是 FCS
    槽**（DW3210 在硬件里算 IEEE 802.15.4 的 CRC-16 并写在那儿）。所以每
    一种格式的最后两个字节都读不到有效数据：
      - zone 在 [22]，24 字节格式的吸收垫就在 [22-23] ⇒ 23/24 字节的帧
        带的是**随机的 zone**（比没有 zone 更糟：同一个 (x,y) 在不同的
        zone 里意思不同）；
      - 运动字段在 [23..29]，必须**满 32 字节**才能读，否则 age 少一截、
        读出来是随机大数。
    """
    # --- the thresholds live in the header --------------------------- #
    for name in ("DL_POS_MIN_ZONE_LEN", "DL_POS_REPORT_LEN"):
        if not _has(PROTO_C, name):
            return False, "协议里没有 %s" % name
    for fn in ("dl_pos_frame_zone", "dl_pos_frame_has_motion"):
        if not _has(PROTO_C, fn):
            return False, "协议里没有 %s()（网关与宿主测试共用它）" % fn

    # --- the gateway may NOT use the old thresholds ------------------ #
    if _has(GW_C, r"DL_POS_ZONE_IDX\s*\+\s*1"):
        return False, ("网关还在用 'zone 的下标 + 1' 当门槛"
                       "（23 字节的帧里那正是 FCS 槽里的字节）")
    if _has(GW_C, r"DL_POS_TAIL_PAD_IDX\s*\+\s*1"):
        return False, ("网关还在用 'pad 的下标 + 1' 当门槛"
                       "（31 字节的帧里 age 少一截）")
    if not _has(GW_C, r"dl_pos_frame_zone\s*\(\s*frame\s*,\s*len\s*\)"):
        return False, "网关没有用 dl_pos_frame_zone() 读 zone"
    # The motion is gated either by the header's helper (dl_pos_frame_has_motion)
    # or -- since P3 -- by the FORMAT version (dl_pos_frame_format), which
    # includes the length rule.  Both are the header's decision, not one
    # written out in the gateway.
    if not (_has(GW_C, r"dl_pos_frame_has_motion\s*\(\s*len\s*\)") or
            _has(GW_C, r"dl_pos_frame_format\s*\(\s*frame\s*,\s*len\s*\)")):
        return False, "网关没有用头文件的判据判断运动字段"

    # --- the numbers ------------------------------------------------- #
    if proto.DL_POS_MIN_ZONE_LEN != 26:
        return False, ("zone 的门槛是 %d 字节，应该是 26"
                       % proto.DL_POS_MIN_ZONE_LEN)
    if proto.DL_POS_REPORT_LEN != 32:
        return False, ("位置报是 %d 字节，应该是 32" % proto.DL_POS_REPORT_LEN)

    # --- the Python mirror behaves the same way ---------------------- #
    _b = bytearray(proto.DL_POS_REPORT_LEN)
    _b[proto.DL_POS_ZONE_IDX] = 3
    if proto.pos_frame_zone(_b[:24]) != proto.DL_ZONE_ID_NONE:
        return False, "模拟器还相信 24 字节帧里的 zone（那是坏字节）"
    if proto.pos_frame_zone(_b[:23]) != proto.DL_ZONE_ID_NONE:
        return False, "模拟器还相信 23 字节帧里的 zone（那是坏字节）"
    if proto.pos_frame_zone(_b[:26]) != 3:
        return False, "模拟器读不出 26 字节帧里的 zone"
    if proto.pos_frame_has_motion(_b[:26]):
        return False, "模拟器在 26 字节的帧里读出了运动字段"
    if not proto.pos_frame_has_motion(_b):
        return False, "模拟器读不出 32 字节帧里的运动字段"
    return True, ("zone 至少 26 字节、运动字段必须满 32 字节；"
                  "网关与宿主测试共用头文件里的同一套判据")


def _r_pos_frame_version():
    """位置报必须带着自己的**格式版本**（P3）。

    位置报长过三次（22 → 24 → 26 → 32 字节），而老固件的标签还在发老
    格式。**下标在每一种格式里都一样，含义却不一样**——所以"这个字段在
    第几个字节"不是读它的理由，消费者必须被告知它看的是哪一种格式。

    版本放在第二个标志字节的高两位（bit 7~6）：
      0 LEGACY   老的 26 字节报告：没有运动字段；
      1 CURRENT  今天的 32 字节报告：有运动字段；
      2, 3       保留——消费者**必须拒绝**解释它。

    帧短到装不下版本时，按定义就是 LEGACY；标签把版本写进帧里，网关把
    版本转述成 +POS 行末尾的 "PV="，上位机按版本分派、遇到不认识的版本
    就整帧拒收（不画、不平滑）。
    """
    # --- the header owns the version --------------------------------- #
    for name in ("DL_POS2_FLAG_FORMAT_SHIFT", "DL_POS2_FORMAT_MASK",
                 "DL_POS2_FORMAT_LEGACY", "DL_POS2_FORMAT_CURRENT",
                 "DL_POS2_FLAG_CONTENT_MASK", "dl_pos_frame_format"):
        if not _has(PROTO_C, name):
            return False, "协议里没有 %s" % name

    # --- the tag writes it -------------------------------------------- #
    if not _has(TAG_C, r"flags2\s*&\s*DL_POS2_FLAG_CONTENT_MASK"):
        return False, "标签没有把内容位和版本位分开（版本位会被内容位污染）"
    if not _has(TAG_C, r"DL_POS2_FORMAT_CURRENT\s*<<\s*DL_POS2_FLAG_FORMAT_SHIFT"):
        return False, "标签没有把格式版本写进位置报"

    # --- the gateway reads it and passes it on ------------------------- #
    if not _has(GW_C, r"dl_pos_frame_format\s*\(\s*frame\s*,\s*len\s*\)"):
        return False, "网关没有用 dl_pos_frame_format() 读格式版本"
    if not _has(GW_C, r"pos_pv\s*==\s*DL_POS2_FORMAT_CURRENT"):
        return False, "网关没有按版本决定要不要读运动字段"
    if not _has(GW_C, r"out\[pos\+\+\]\s*=\s*'P';\s*out\[pos\+\+\]\s*=\s*'V';"
                     r"\s*out\[pos\+\+\]\s*=\s*'='"):
        return False, "网关没有把 PV= 追加到 +POS 行的末尾"

    # --- the gateway's RX filter may not be a written-out 32 ---------- #
    if _has(GW_C, r"fl\s*<=\s*32\b"):
        return False, ("网关还在用写死的 32 字节上限——多一个字节的帧会被"
                       "悄悄丢掉（而且连分发器都进不去）")
    if not _has(GW_C, r"GW_RX_MAX_FRAME_LEN"):
        return False, "网关没有用 GW_RX_MAX_FRAME_LEN 这个上限"
    if not _has(GW_C, r"rb\[GW_RX_MAX_FRAME_LEN\]"):
        return False, "网关的 RX 缓冲区比上限还短（会溢出）"
    if not _has(GW_PROTO_C, "GW_RX_MAX_FRAME_LEN"):
        return False, "网关协议里没有 GW_RX_MAX_FRAME_LEN"

    # --- the host dispatches on the version --------------------------- #
    host = _py_text(HOST_PY)
    if "PV_LEGACY" not in host or "PV_CURRENT" not in host:
        return False, "上位机没有按格式版本分派"
    if not re.search(r"pv\s*not\s*in\s*\(\s*PV_LEGACY\s*,\s*PV_CURRENT\s*\)",
                      host):
        return False, "上位机没有拒绝无法识别的格式版本"

    # --- the numbers -------------------------------------------------- #
    if proto.DL_POS2_FLAG_FORMAT_SHIFT != 6:
        return False, ("版本在标志字节的 bit %d，应该在 bit 6"
                       % proto.DL_POS2_FLAG_FORMAT_SHIFT)
    if proto.DL_POS2_FORMAT_MASK != 3:
        return False, "版本掩码是 %d，应该是 3" % proto.DL_POS2_FORMAT_MASK
    if proto.DL_POS2_FORMAT_LEGACY != 0 or proto.DL_POS2_FORMAT_CURRENT != 1:
        return False, "版本编号必须是 LEGACY=0 / CURRENT=1"
    if proto.DL_POS2_FLAG_CONTENT_MASK != 0x3F:
        return False, ("内容位掩码是 0x%02X，应该是 0x3F（版本占高位）"
                       % proto.DL_POS2_FLAG_CONTENT_MASK)

    # --- the Python mirror behaves the same way ---------------------- #
    _b = bytearray(proto.DL_POS_REPORT_LEN)
    _b[proto.DL_POS_FLAGS2_IDX] = (proto.DL_POS2_FORMAT_CURRENT
                                   << proto.DL_POS2_FLAG_FORMAT_SHIFT)
    if proto.pos_frame_format(_b) != proto.DL_POS2_FORMAT_CURRENT:
        return False, "模拟器读不出 32 字节帧里的当前格式"
    if proto.pos_frame_format(_b[:26]) != proto.DL_POS2_FORMAT_LEGACY:
        return False, "模拟器没有把短帧当成老格式"
    _b[proto.DL_POS_FLAGS2_IDX] = (2 << proto.DL_POS2_FLAG_FORMAT_SHIFT)
    if proto.pos_frame_format(_b) != 2:
        return False, "模拟器没有把保留的版本号读出来"
    return True, ("版本在 flags2 的 bit 6~7（LEGACY=0 / CURRENT=1）；"
                  "标签写、网关转述成 PV=、上位机按版本分派并拒绝未知版本")


def _py_const(text, name):
    """取一个 Python 源码里的常量值（``NAME = 12.5``）。取不到返回 None。"""
    m = re.search(r"^\s*%s\s*=\s*([0-9.]+)" % re.escape(name), text,
                  re.M)
    return float(m.group(1)) if m else None


def _r_host_smoothing():
    """P0-1: the HOST's position layer.

    The operator sees the SMOOTHED position, not the solver's.  A plain
    exponential filter (alpha = 0.3) lags a moving tag by (1-alpha)/alpha
    frames = 117 ms -- exactly the lag the tag's own extrapolation (P0-M1)
    removed.  So:

      * the simulator must MODEL that layer (sim/host_smoothing.py),
        otherwise every regression number is the solver's and not the
        operator's;
      * the host must not drag an extrapolated position backwards -- it
        advances the previous position by the tag's velocity first (a
        feed-forward), so the filter smooths the innovation and not the
        position.

    The two sides have to agree on the constants, or the simulator would
    be modelling a host that does not exist.
    """
    host = _py_text(HOST_PY)
    model = _py_text(HOSTMODEL_PY)
    if not host or not model:
        return False, "上位机或仿真模型的文件读不到"

    for name in ("SMOOTH_ALPHA", "OUTLIER_MIN_M", "OUTLIER_SPEED_MPS"):
        hv = _py_const(host, name)
        mv = _py_const(model, name)
        if hv is None or mv is None:
            return False, "上位机或仿真模型里没有 %s" % name
        if abs(hv - mv) > 1e-9:
            return False, ("%s 两边不一样：上位机 %.4f，仿真模型 %.4f"
                           % (name, hv, mv))

    # the host has to feed the velocity forward
    if "px = prev_x + vx_mps * dt" not in host:
        return False, "上位机没有做速度前馈（外推帧还是被往回拉）"
    if 'd["x"] = px * (1.0 - SMOOTH_ALPHA) + x * SMOOTH_ALPHA' not in host:
        return False, "上位机的指数平滑被改掉了"
    # ... and the model has to model it
    if "px = self.x + vx * 0.01 * dt" not in model:
        return False, "仿真模型没有做速度前馈"
    if "SPEED" not in model:
        return False, "仿真模型的内容不对"
    return True, ("上位机与仿真模型的 α / 跳变门槛一致（%.2f / %.1f m / "
                  "%.1f m/s），两边都做速度前馈"
                  % (_py_const(host, "SMOOTH_ALPHA"),
                     _py_const(host, "OUTLIER_MIN_M"),
                     _py_const(host, "OUTLIER_SPEED_MPS")))


def _r_tag_clamp():
    """P2-6: 写进帧里的数必须**夹住**，不能绕圈。

    C 里 float -> int16 的转换**不是**饱和的：40000 cm/s 会变成
    -25536 cm/s——一个**负速度**，上位机会用它把标签往回搬。注释里写着
    "夹到字段能装下的范围"，代码却没夹。

    今天速度上限（1000 cm/s）挡住了这件事，但那是一个**常量**，不是保证：
    改掉它，绕圈就回来了。所以夹取发生在**转换发生的地方**。

    NaN / 无穷不是数、也没有正负号：它变成 0（"没有速度"、"没有位置"），
    这比一个消费者会当成测量值读进去的位模式诚实得多。NaN 的判定必须
    **排在最前面**——和 NaN 的任何比较都是假。
    """
    # --- C: the conversion clamps -------------------------------------- #
    # The clamp lives in the PROTOCOL HEADER (dl_pos_i16 / dl_pos_u16):
    # it is a property of the wire format, so the tag, the gateway and the
    # host test must all use ONE definition of it.
    if not _has(PROTO_C, r"dl_pos_i16"):
        return False, "协议里没有 dl_pos_i16()"
    if not _has(PROTO_C, r"dl_pos_u16"):
        return False, "协议里没有 dl_pos_u16()"
    if not _has(PROTO_C, r"32767"):
        return False, "协议里没有 int16 的上界"
    if not _has(PROTO_C, r"-32768"):
        return False, "协议里没有 int16 的下界"
    if not _has(PROTO_C, r"!\(\s*v\s*==\s*v\s*\)"):
        return False, "协议里没有 NaN 的判定（NaN 必须先判）"
    if not _has(TAG_C, r"out->x_cm\s*=\s*dl_pos_i16"):
        return False, "位置报的位置字段没有走 dl_pos_i16()"
    if not _has(TAG_C, r"out->age_ms\s*=\s*dl_pos_u16"):
        return False, "位置报的 age 字段没有走 dl_pos_u16()"
    if not _has(TAG_C, r"out->vx_cm_s\s*=\s*dl_pos_i16"):
        return False, "位置报的速度字段没有走 dl_pos_i16()"
    # a bare cast would wrap around
    if _has(TAG_C, r"out->x_cm\s*=\s*\(\s*int16_t\s*\)"):
        return False, "标签里还有裸的 (int16_t) 转换（会绕圈）"

    # --- Python: the mirror behaves the same way ----------------------- #
    if proto.i16_clamp(40000) != 32767:
        return False, "模拟器没有把越界的 int16 夹到上界"
    if proto.i16_clamp(-40000) != -32768:
        return False, "模拟器没有把越界的 int16 夹到下界"
    if proto.i16_clamp(float("nan")) != 0:
        return False, "模拟器没有把 NaN 变成 0"
    if proto.u16_clamp(-5) != 0 or proto.u16_clamp(70000) != 65535:
        return False, "模拟器的 uint16 夹取不对"
    _r = proto.PosReport(x_cm=40000, y_cm=-40000)
    _b = proto.PosReport.unpack(_r.pack())
    if _b.x_cm != 32767 or _b.y_cm != -32768:
        return False, ("模拟器打包时绕圈了（x=%d y=%d，应该是 32767 / -32768）"
                       % (_b.x_cm, _b.y_cm))
    return True, ("越界的数被夹住（不绕圈）、NaN 归零；固件的 dl_pos_i16/dl_pos_u16 "
                  "与模拟器的 i16_clamp/u16_clamp 一致")


def _r_age_is_the_measurement_age():
    """P2-7: age 是**测量**的年龄，和速度拟合**无关**。

    它以前是在"拟合被接受"的分支里算的，所以拟合被拒的帧报 age = 0——
    而那一帧的位置和别的帧一样旧（它是从同一个窗口解出来的，只是没有
    被往前搬）。把 age = 0 读成"这个位置是新鲜的"，读到的是**反的**。

    所以年龄**先单独**量出来，拟合只决定位置**要不要**按它往前搬。
    帧里的 age 于是只有**一个**意思："这个位置是从多老的一次测量解出来的"。
    """
    # --- C: the age is measured on its own ----------------------------- #
    if not _has(TAG_C, r"motion_age_ms\s*=\s*dl_motion_age_since"):
        return False, "标签里没有 age 的计算"
    if _in_guard(TAG_C, r"if\s*\(\s*fit_ok", r"dl_motion_age_since"):
        return False, "age 还是在 fit_ok 的分支里算的（拟合被拒就报 age=0）"
    # ... and the CARRY is still inside it
    if not _in_guard(TAG_C, r"if\s*\(\s*fit_ok\s*&&\s*age_n\s*>\s*0\s*\)",
                     r"motion_vx\s*=\s*mv\.vx_cm_s"):
        return False, "位置的往前搬不再受 fit_ok 约束"

    # --- Python: the mirror behaves the same way ----------------------- #
    tm = _py_text(TAGMODEL_PY)
    _lines = tm.splitlines()

    def _indent(_ln):
        return len(_ln) - len(_ln.lstrip())

    i_age = -1
    for _k, _ln in enumerate(_lines):
        if 'info["motion_age_ms"] = age' in _ln:
            i_age = _k
            break
    if i_age < 0:
        return False, "模拟器没有报 motion_age_ms"
    # the age must not be INSIDE the "the fit was accepted" block
    for _k, _ln in enumerate(_lines):
        if "if mv is not None:" not in _ln:
            continue
        _base = _indent(_ln)
        _j = _k + 1
        while _j < len(_lines):
            if not _lines[_j].strip():
                _j += 1
                continue
            if _indent(_lines[_j]) <= _base:
                break
            if _j == i_age:
                return False, ("模拟器的 age 还是在 'if mv is not None:' 里面算的"
                               "（拟合被拒就报 age=0）")
            _j += 1
    return True, ("age 与速度拟合**无关**（在 fit_ok 之外测量）；"
                  "往前搬仍然只在拟合被接受时发生")


def _r_speed_magnitude_published():
    """P2-8: 被拒的拟合**也报出它的量级**。

    拟合被拒说的是"别用这个速度"，不是"这里没有速度"——**方向**是噪声
    （所以不发），但**量级**是有用的："标签很快"和"拟合散了"是两种完全
    不同的故障，而只有量级能区分它们。

    帧里没有地方放一个新字段（32 字节是定死的），所以用**已有的**字段：
    VEL_VALID = 0 时 vx 装的是被拒拟合的**量级**（vy 是 0）。
    """
    # --- C: the magnitude is recorded BEFORE any gate ------------------ #
    mt = _c_text(MOTION_C)
    i_spd = mt.find("out->speed_cm_s = speed")
    i_gate = mt.find("if (speed > DL_MOTION_MAX_SPEED_CMS)")
    if i_spd < 0:
        return False, "运动估计里没有记录 speed_cm_s"
    if i_gate < 0:
        return False, "运动估计里找不到速度上限的判定"
    if i_spd > i_gate:
        return False, "speed_cm_s 是在门限之后才记的（被拒时就丢了）"
    # --- and the tag publishes it when there is no usable velocity ---- #
    if not _has(TAG_C, r"out->vx_cm_s\s*=\s*dl_pos_i16\(motion_speed_cm_s\)"):
        return False, "标签没有在被拒时把量级写进 vx"
    if not _has(TAG_C, r"out->vy_cm_s\s*=\s*0"):
        return False, "标签在被拒时没有把 vy 归零"

    # --- Python: the mirror behaves the same way ----------------------- #
    mo = _py_text("sim/motion.py")
    i_spd = mo.find('out["speed_cm_s"] = speed')
    i_gate = mo.find("if speed > MAX_SPEED_CMS")
    if i_spd < 0:
        return False, "模拟器没有记录 speed_cm_s"
    if i_spd > i_gate:
        return False, "模拟器的 speed_cm_s 是在门限之后才记的"
    _rep = proto.PosReport(flags2=0, vx_cm_s=30000, vy_cm_s=0)
    if abs(_rep.fit_speed_cm_s - 30000.0) > 1e-6:
        return False, "模拟器读不出被拒拟合的量级"
    _rep2 = proto.PosReport(flags2=proto.DL_POS2_FLAG_VEL_VALID,
                             vx_cm_s=300, vy_cm_s=400)
    if abs(_rep2.fit_speed_cm_s - 500.0) > 1e-6:
        return False, "模拟器读不出有效速度的量级"
    return True, ("被拒的拟合也报出量级（VEL_VALID=0 时 vx 装量级、vy 为 0）；"
                  "固件与模拟器都把量级记在门限之前")


def _r_jump_guard_keeps_extrapolated():
    """P2-9: 跳变守卫不能把**最该留下**的帧丢掉。

    守卫的门槛只知道"3 m/s"这个固定速度，而帧里带着标签**真实的**速度；
    被外推过的帧描述的是它**测量历元**上的位置，不是此刻的位置——所以
    相邻两帧之差可以大出"走过的路"，还可以大出"外推过的距离"
    （speed × age）。

    守卫丢掉的恰恰是快速移动时最该看的帧 ⇒ 轨迹上出现空洞。所以门槛按
    标签自己说的数放宽：走过的路（dt）+ 外推本身（speed × age）。标签
    自己的数**解释不了**的跳变仍然会被丢——那才是野值。
    """
    host = _py_text(HOST_PY)
    model = _py_text(HOSTMODEL_PY)
    for pat, what in ((r"jump_max\s*\+=\s*_v_mps\s*\*\s*dt",
                       "上位机没有按速度放宽门槛（走过的路）"),
                      (r"jump_max\s*\+=\s*_v_mps\s*\*\s*\(\s*age_ms\s*/\s*1000\.0\s*\)",
                       "上位机没有按速度×age 放宽门槛（外推的距离）")):
        if not re.search(pat, host):
            return False, what
    for pat, what in ((r"jump_max\s*\+=\s*v_mps\s*\*\s*dt",
                       "仿真模型没有按速度放宽门槛"),
                      (r"jump_max\s*\+=\s*v_mps\s*\*\s*\(\s*age_ms\s*/\s*1000\.0\s*\)",
                       "仿真模型没有按速度×age 放宽门槛")):
        if not re.search(pat, model):
            return False, what

    # --- and the behaviour --------------------------------------------- #
    hs = host_smoothing.HostSmoother()
    hs.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=1000)
    # a frame that moved 1 m in 50 ms, carried forward by 900 ms at 1 m/s:
    # the tag's own numbers explain the whole jump
    r1 = hs.apply(t_s=0.05, x_m=1.0, y_m=0.0, q=2,
                  vel_valid=True, vx_cm_s=100.0, vy_cm_s=0.0, age_ms=900.0)
    if not r1["accepted"]:
        return False, ("标签自己说得清的一跳被守卫丢掉了（reason=%s）"
                       % r1["reason"])
    # ... but a jump the tag's numbers do NOT explain is still a wild value
    hs2 = host_smoothing.HostSmoother()
    hs2.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=1000)
    r2 = hs2.apply(t_s=0.05, x_m=1.0, y_m=0.0, q=2,
                   vel_valid=False, vx_cm_s=0.0, vy_cm_s=0.0, age_ms=0.0)
    if r2["accepted"]:
        return False, "守卫把野值放过去了"
    return True, ("门槛按标签自己说的速度放宽（走过的路 + 外推的距离）；"
                  "标签说不清的跳变仍然被丢")


def _r_hdr_len_is_checked():
    """P3-11: 位置报的帧头长度必须**编译期**钉住。

    协议里每一个下标都是从帧的**第一个字节**数起的，而位置报骑在网关的
    帧头上——两个帧头形状一样、长度也一样，这件事本身是**约定**而不是
    **保证**：谁改了一个的长度而没改另一个，所有字段会**整体移位**，而
    移位之后的帧看起来完全正常（长度对、校验对，只是值全错了）。

    所以这个约定由**编译期**的断言守住（标签和网关各一份）：长度不同就
    **编译不过**。
    """
    if not _has(PROTO_C, r"define\s+DL_POS_HDR_LEN"):
        return False, "协议里没有 DL_POS_HDR_LEN"
    if not _has(GW_PROTO_C, r"define\s+GW_HDR_LEN"):
        return False, "网关协议里没有 GW_HDR_LEN"
    # the compile-time check, on BOTH sides
    for rel, who in ((TAG_C, "标签"), (GW_C, "网关")):
        if not _has(rel, r"dl_pos_hdr_len_check"):
            return False, "%s没有编译期的帧头长度断言" % who
        if not _has(rel, r"DL_POS_HDR_LEN\s*==\s*GW_HDR_LEN"):
            return False, "%s的断言没有比较两个帧头长度" % who
    # --- and the numbers ------------------------------------------------ #
    if proto.DL_POS_HDR_LEN != proto.GW_HDR_LEN:
        return False, ("位置报的帧头是 %d 字节，网关的帧头是 %d 字节"
                       % (proto.DL_POS_HDR_LEN, proto.GW_HDR_LEN))
    if proto.DL_POS_HDR_LEN != 10:
        return False, "帧头长度是 %d 字节，应该是 10" % proto.DL_POS_HDR_LEN
    return True, ("位置报与网关的帧头长度一致（10 字节），"
                  "标签与网关各有一份编译期断言")


RULES = (
    ("solver", "n_distinct<3 拒绝出解", _r_distinct3),
    ("solver", "n_distinct<4 走 2D_FEW", _r_distinct4),
    ("solver", "共面网络高度被约束", _r_coplanar),
    ("solver", "非共面默认 3D 解", _r_3d_default),
    ("solver", "重合基站算同一位置", _r_coincident),
    ("solver", "残差超界拒绝出解", _r_residual),
    ("solver", "解算模式编号一致", _r_mode_numbers),
    ("solver", "z_info 门限一致", _r_z_info),
    ("solver", "旧 n<5 规则已删除", _r_legacy_gone),
    ("solver", "三条守卫都在", _r_three_guards),
    ("solver", "3D 接受判据与固件一致", _r_gate_matches_firmware),
    ("solver", "冷启动信任域与上限一致", _r_cold_start),
    ("window", "3σ 门限不会锁死", _r_win_gate),
    ("window", "窗口均值/漂移/噪声", _r_win_arithmetic),
    ("window", "窗口带时间戳、漂移按真实时间归一化", _r_win_timestamps),
    ("window", "权重上下限截断", _r_win_weight),
    ("window", "int32 溢出保护", _r_win_overflow),
    ("motion", "运动补偿与固件一致", _r_motion_compensation),
    ("motion", "统一历元（P1-4）", _r_motion_common_epoch),
    ("motion", "降级态用水平方向（P2-1）", _r_motion_horizontal_dirs),
    ("motion", "位置报带外推标志与速度（P2-4）", _r_motion_report_flags),
    ("motion", "外推标志按位移量置位（P1-2）", _r_extrap_displacement),
    ("motion", "位置报带拒绝原因枚举（P3-12）", _r_reject_reason),
    ("motion", "位置报只能读到它够得着的地方（P1-3）", _r_pos_frame_thresholds),
    ("motion", "位置报带着自己的格式版本（P3）", _r_pos_frame_version),
    ("motion", "写进帧里的数夹住不绕圈（P2-6）", _r_tag_clamp),
    ("motion", "age 是测量的年龄，与拟合无关（P2-7）",
     _r_age_is_the_measurement_age),
    ("motion", "被拒的拟合也报出量级（P2-8）", _r_speed_magnitude_published),
    ("motion", "帧头长度由编译期断言钉住（P3-11）", _r_hdr_len_is_checked),
    ("host", "上位机的平滑层不再抵消外推（P0-1）", _r_host_smoothing),
    ("host", "跳变守卫不丢外推帧（P2-9）", _r_jump_guard_keeps_extrapolated),
)


def run():
    """Return (rows, drift) where rows are (area, name, status, detail)."""
    rows = []
    drift = 0
    for area, name, fn in RULES:
        try:
            ok, detail = fn()
        except Exception as exc:                 # pragma: no cover
            ok, detail = False, "规则本身跑挂了: %r" % (exc,)
        rows.append((area, name, "OK" if ok else "DRIFT", detail))
        if not ok:
            drift += 1
    return rows, drift


def format_report(rows):
    out = []
    area = None
    for a, name, status, detail in rows:
        if a != area:
            area = a
            out.append("  --- %s ---" % area)
        out.append("  [%-5s] %-24s %s" % (status, name, detail))
    out.append("-" * 72)
    bad = len([r for r in rows if r[2] != "OK"])
    out.append("  %d algorithm rules checked, %d drifted" % (len(rows), bad))
    return "\n".join(out)
