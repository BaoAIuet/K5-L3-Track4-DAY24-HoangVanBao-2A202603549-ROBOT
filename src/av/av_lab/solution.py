"""Day 24 · Nhánh AV · Phần bạn tự viết (TODO 1–8 và BONUS).

Mỗi TODO nằm giữa hai dòng ``# BEGIN TODO n`` / ``# END TODO n``. Chỉ sửa phần thân giữa hai dòng
đó; chữ ký hàm, docstring và tên hàm giữ nguyên vì ``scaffold.py``, ``experiments.py`` và bộ test gọi
đúng các tên này.

Quy ước dùng chung:

* trạng thái mục tiêu ``x4 = [x, y, vx, vy]`` trong hệ toạ độ thế giới (mô hình vận tốc không đổi, CV);
* tư thế xe ego ``ego = (ex, ey, eyaw, evx, evy)`` (vị trí, hướng, vận tốc trong hệ thế giới);
* radar đo ``[r, bearing, range_rate]``, camera đo ``[r, bearing]``; bearing đo so với hướng xe ego,
  dương ngược chiều kim đồng hồ, luôn gói về ``[-pi, pi)``;
* dự đoán quỹ đạo cho 12 thời điểm 0.5, 1.0, …, 6.0 s (``HORIZONS``).

Chỉ dùng NumPy (và các hàm tiện ích có sẵn trong ``avsim``).
"""
from __future__ import annotations

import copy
import math

import numpy as np

from avsim.assign import hungarian_numpy
from avsim.metrics import chi2_ppf

__all__ = [
    "HORIZONS", "wrap_angle",
    "cv_transition", "process_noise",
    "h_polar", "H_polar", "joseph_update",
    "nis_statistic", "nis_consistency", "innovation_whiteness",
    "gate_and_associate",
    "estimate_time_offset",
    "predict_cv", "estimate_turn_rate", "predict_ctrv",
    "predict_multimodal", "brier_min_fde",
    "diagnose",
    "ci_fuse", "oosm_reprocess", "cusum",
]

HORIZONS = np.arange(1, 13) * 0.5  # 0.5 … 6.0 s


def wrap_angle(a):
    """Gói góc (rad) về ``[-pi, pi)``; nhận số hoặc mảng."""
    return (np.asarray(a, float) + math.pi) % (2 * math.pi) - math.pi


# =============================================================================== TODO 1
def cv_transition(dt: float) -> np.ndarray:
    """Ma trận chuyển trạng thái F (4×4) của mô hình vận tốc không đổi sau bước ``dt`` giây.

    ``x_{k+1} = F x_k`` với ``x = [x, y, vx, vy]``.
    """
    # BEGIN TODO 1
    F = np.eye(4)
    F[0, 2] = F[1, 3] = dt
    return F
    # END TODO 1


def process_noise(dt: float, sigma_a: float) -> np.ndarray:
    """Nhiễu quá trình Q (4×4) của mô hình gia tốc trắng rời rạc.

    Gia tốc là nhiễu trắng độ lệch chuẩn ``sigma_a`` (m/s²) trên mỗi trục, giữ không đổi trong bước
    ``dt``. Với ``q = sigma_a²``: khối vị trí ``q dt⁴/4``, khối chéo vị trí–vận tốc ``q dt³/2``,
    khối vận tốc ``q dt²``; hai trục x, y độc lập. Q phải đối xứng và nửa xác định dương.
    """
    # BEGIN TODO 1
    G = np.array([[dt * dt / 2, 0.0], [0.0, dt * dt / 2], [dt, 0.0], [0.0, dt]])
    return sigma_a ** 2 * G @ G.T
    # END TODO 1


# =============================================================================== TODO 2
def h_polar(x4, ego, m: int = 3) -> np.ndarray:
    """Phép đo dự đoán của radar (``m = 3``) hoặc camera (``m = 2``) cho trạng thái ``x4``.

    Returns:
        ``[r, bearing, range_rate][:m]`` với ``r`` khoảng cách ego–mục tiêu, ``bearing`` góc nhìn so với
        hướng xe ego (đã gói về ``[-pi, pi)``), ``range_rate`` vận tốc tương đối chiếu lên đường ngắm.
    """
    # BEGIN TODO 2
    ex, ey, eyaw, evx, evy = ego
    dx, dy = x4[0] - ex, x4[1] - ey
    r = max(math.hypot(dx, dy), 1e-6)
    rate = ((x4[2] - evx) * dx + (x4[3] - evy) * dy) / r
    return np.array([r, float(wrap_angle(math.atan2(dy, dx) - eyaw)), rate])[:m]
    # END TODO 2


def H_polar(x4, ego, m: int = 3) -> np.ndarray:
    """Jacobian ``∂h/∂x`` (m×4) của :func:`h_polar` tại ``x4`` (đạo hàm giải tích, không sai phân)."""
    # BEGIN TODO 2
    ex, ey, _, evx, evy = ego
    dx, dy = x4[0] - ex, x4[1] - ey
    r = max(math.hypot(dx, dy), 1e-6)
    ux, uy = dx / r, dy / r
    wx, wy = x4[2] - evx, x4[3] - evy
    rate = wx * ux + wy * uy
    return np.array([[ux, uy, 0.0, 0.0],
                     [-uy / r, ux / r, 0.0, 0.0],
                     [(wx - rate * ux) / r, (wy - rate * uy) / r, ux, uy]])[:m]
    # END TODO 2


def joseph_update(x, P, z, z_hat, H, R, angle_index=1):
    """Một bước cập nhật EKF dạng Joseph.

    Args:
        x: Trạng thái trước cập nhật ``(n,)``.
        P: Hiệp phương sai trước cập nhật ``(n, n)``.
        z: Phép đo ``(m,)``.
        z_hat: Phép đo dự đoán ``h(x)`` ``(m,)``.
        H: Jacobian ``(m, n)``.
        R: Hiệp phương sai nhiễu đo ``(m, m)``.
        angle_index: Chỉ số thành phần góc trong phép đo cần gói về ``[-pi, pi)`` (``None`` nếu không có).

    Returns:
        ``(x_new, P_new, nu, S)``: trạng thái và hiệp phương sai sau cập nhật, innovation ``nu = z − z_hat``
        (đã gói góc) và hiệp phương sai innovation ``S = H P Hᵀ + R``. ``P_new`` phải đối xứng.
    """
    # BEGIN TODO 2
    x, P = np.asarray(x, float), np.asarray(P, float)
    H, R = np.asarray(H, float), np.asarray(R, float)
    nu = np.asarray(z, float) - np.asarray(z_hat, float)
    if angle_index is not None:
        nu[angle_index] = wrap_angle(nu[angle_index])
    S = H @ P @ H.T + R
    S = (S + S.T) / 2
    K = np.linalg.solve(S, H @ P).T
    A = np.eye(len(x)) - K @ H
    P_new = A @ P @ A.T + K @ R @ K.T
    return x + K @ nu, (P_new + P_new.T) / 2, nu, S
    # END TODO 2


# =============================================================================== TODO 3
def nis_statistic(nu, S) -> float:
    """Normalised innovation squared ``nuᵀ S⁻¹ nu`` (giải hệ, không nghịch đảo ma trận)."""
    # BEGIN TODO 3
    nu = np.asarray(nu, float)
    return float(nu @ np.linalg.solve(np.asarray(S, float), nu))
    # END TODO 3


def nis_consistency(nis, dof: int, alpha: float = 0.05) -> dict:
    """Kiểm tra một chuỗi NIS có phù hợp phân phối χ²(``dof``) không.

    Returns:
        dict ``mean`` (trung bình NIS), ``mean_per_dof`` (= mean/dof, kỳ vọng ≈ 1), ``lo``/``hi`` (biên
        hai phía mức ``alpha`` cho MỘT giá trị NIS, ví dụ dof = 2: [0.051, 7.378]), ``frac_inside`` (tỉ lệ
        giá trị nằm trong ``[lo, hi]``, kỳ vọng ≈ 1 − alpha) và ``n``. Bỏ qua giá trị NaN.
    """
    # BEGIN TODO 3
    v = np.asarray(nis, float).ravel()
    v = v[~np.isnan(v)]
    lo, hi = chi2_ppf(alpha / 2, dof), chi2_ppf(1 - alpha / 2, dof)
    mean = float(v.mean()) if len(v) else math.nan
    inside = float(np.mean((v >= lo) & (v <= hi))) if len(v) else math.nan
    return {"mean": mean, "mean_per_dof": mean / dof, "lo": lo, "hi": hi, "frac_inside": inside, "n": len(v)}
    # END TODO 3


def innovation_whiteness(nu, max_lag: int = 20) -> dict:
    """Kiểm tra innovation (chuẩn hoá, một chiều, theo thứ tự thời gian của MỘT track) có trắng không.

    Tự tương quan mẫu chuẩn hoá ``rho[k] = Σ e_t e_{t+k} / Σ e_t²`` (sau khi trừ trung bình) cho
    ``k = 1..max_lag``; với chuỗi trắng dài ``N``, mỗi ``rho[k]`` nằm trong ``±1.96/√N`` với xác suất ≈ 95 %.

    Returns:
        dict ``rho (max_lag,)``, ``bound``, ``n_outside`` (số lag vượt biên), ``white`` (``False`` khi
        ``n_outside >= 4`` trên 20 lag; tổng quát: ``n_outside >= ceil(0.2 · max_lag)``).
    """
    # BEGIN TODO 3
    e = np.asarray(nu, float).ravel()
    e = e - e.mean()
    n, power = len(e), float(e @ e)
    rho = np.array([float(e[:-k] @ e[k:]) / power if k < n and power > 1e-12 else 0.0
                    for k in range(1, max_lag + 1)])
    bound = 1.96 / math.sqrt(n)
    n_outside = int(np.sum(np.abs(rho) > bound))
    return {"rho": rho, "bound": bound, "n_outside": n_outside, "white": n_outside < math.ceil(0.2 * max_lag)}
    # END TODO 3


# =============================================================================== TODO 4
def gate_and_associate(cost, gate: float):
    """Gating χ² rồi ghép tối ưu (Hungarian) giữa track và phép đo.

    Args:
        cost: ``(n_tracks, n_meas)`` khoảng cách Mahalanobis bình phương (có thể chứa ``inf``).
        gate: Ngưỡng chấp nhận, ví dụ ``chi2_ppf(0.99, m)`` (9.21 với m = 2, 11.34 với m = 3).

    Returns:
        ``(pairs, unmatched_tracks, unmatched_meas)``: ``pairs`` là list ``(i_track, j_meas)``, chỉ gồm cặp
        có ``cost <= gate``; một cặp bị loại vì gate thì cả hai phía đều thành "chưa ghép". Ma trận có thể
        không vuông hoặc rỗng. Dùng ``avsim.assign.hungarian_numpy`` (không cần SciPy).
    """
    # BEGIN TODO 4
    cost = np.asarray(cost, float)
    n, m = cost.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    valid = np.isfinite(cost) & (cost <= gate)
    # Thêm n cột "không ghép". Cặp ngoài cổng đắt hơn không ghép nên không thể đẩy cặp hợp lệ đi.
    scale = float(cost[valid].max()) if valid.any() else 0.0
    skip = (scale + 1.0) * (min(n, m) + 1)
    augmented = np.full((n, m + n), skip)
    augmented[:, :m] = np.where(valid, cost, skip * (n + 2))
    rows, cols = hungarian_numpy(augmented)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if j < m and valid[i, j]]
    used_t, used_m = {i for i, _ in pairs}, {j for _, j in pairs}
    return pairs, [i for i in range(n) if i not in used_t], [j for j in range(m) if j not in used_m]
    # END TODO 4


# =============================================================================== TODO 5
def estimate_time_offset(run, taus=None) -> dict:
    """Ước lượng độ trễ thêm ``tau`` (s) của một cảm biến bằng cách quét NIS.

    Args:
        run: Hàm ``run(tau) -> array`` trả về các giá trị NIS/dof của cảm biến cần kiểm tra (được giám sát
            thụ động, không kéo track) sau khi đã trừ ``tau`` khỏi time stamp của nó. ``scaffold.nis_scan_runner``
            tạo sẵn hàm này từ dữ liệu.
        taus: Các giá trị thử (s); mặc định 0, 0.05, …, 0.6.

    Returns:
        dict ``tau`` (ước lượng), ``taus`` và ``score`` (thống kê đã dùng cho từng ``tau``).

    Ý tưởng: dữ liệu cũ nhưng mang time stamp hiện tại làm mục tiêu trông như ở vị trí cũ, nên NIS lớn;
    trừ đúng ``tau`` thì innovation nhỏ nhất. Chọn ``tau`` cực tiểu hoá thống kê, rồi tinh chỉnh bằng
    parabol qua ba điểm quanh cực tiểu.
    """
    # BEGIN TODO 5
    taus = np.arange(13) * 0.05 if taus is None else np.asarray(taus, float)

    def statistic(tau):
        v = np.asarray(run(float(tau)), float)
        v = v[np.isfinite(v)]
        # Cắt ở 10: số đo nhiễu lọt cổng giám sát rộng không được quyết định cực tiểu.
        return float(np.mean(np.minimum(v, 10.0))) if len(v) else math.inf

    score = np.array([statistic(tau) for tau in taus])
    i = int(np.argmin(score))
    tau = float(taus[i])
    if 0 < i < len(taus) - 1 and np.all(np.isfinite(score[i - 1:i + 2])):
        a, b, _ = np.polyfit(taus[i - 1:i + 2] - taus[i], score[i - 1:i + 2], 2)
        if a > 1e-12:
            tau = float(np.clip(taus[i] - b / (2 * a), taus[i - 1], taus[i + 1]))
    return {"tau": tau, "taus": taus, "score": score}
    # END TODO 5


# =============================================================================== TODO 6
def predict_cv(x4, times=HORIZONS) -> np.ndarray:
    """Dự đoán vận tốc không đổi: vị trí ``(H, 2)`` tại các thời điểm ``times``."""
    # BEGIN TODO 6
    x4, times = np.asarray(x4, float), np.asarray(times, float)
    return x4[:2] + times[:, None] * x4[2:4]
    # END TODO 6


def estimate_turn_rate(vel_hist, dt: float, window: float = 1.0) -> float:
    """Tốc độ quay ω (rad/s) từ lịch sử vận tốc ``(n, 2)`` cách nhau ``dt`` giây.

    Lấy thay đổi hướng (đã gói góc) giữa mẫu cuối và mẫu cách đó ``window`` giây, chia cho thời gian.
    Trả 0 khi lịch sử quá ngắn hoặc một trong hai tốc độ < 1 m/s (hướng không xác định).
    """
    # BEGIN TODO 6
    v = np.asarray(vel_hist, float).reshape(-1, 2)
    n = int(round(window / dt))
    if n < 1 or len(v) <= n:
        return 0.0
    old, new = v[-1 - n], v[-1]
    if min(np.hypot(*old), np.hypot(*new)) < 1.0:
        return 0.0
    turn = wrap_angle(math.atan2(new[1], new[0]) - math.atan2(old[1], old[0]))
    return float(turn) / (n * dt)
    # END TODO 6


def predict_ctrv(x4, omega: float, tau: float = 3.0, times=HORIZONS) -> np.ndarray:
    """Dự đoán tốc độ quay và vận tốc không đổi (CTRV), ω giảm dần với hằng số thời gian ``tau``.

    Hướng ``yaw(t) = yaw0 + ω·tau·(1 − e^{−t/tau})`` (``tau = inf`` là CTRV sách giáo khoa), tốc độ giữ
    nguyên; tích phân số bước 0.05 s (điểm giữa). Với ω = 0 kết quả trùng :func:`predict_cv`.

    Returns:
        ``(H, 2)`` vị trí.
    """
    # BEGIN TODO 6
    x4, times = np.asarray(x4, float), np.asarray(times, float)
    step = 0.05
    n = max(1, math.ceil(float(times.max()) / step - 1e-9))
    mid = (np.arange(n) + 0.5) * step
    turned = omega * mid if math.isinf(tau) else omega * tau * (1.0 - np.exp(-mid / tau))
    yaw = math.atan2(x4[3], x4[2]) + turned
    ds = math.hypot(x4[2], x4[3]) * step
    grid = np.arange(n + 1) * step
    px = x4[0] + np.r_[0.0, np.cumsum(ds * np.cos(yaw))]
    py = x4[1] + np.r_[0.0, np.cumsum(ds * np.sin(yaw))]
    return np.column_stack((np.interp(times, grid, px), np.interp(times, grid, py)))
    # END TODO 6


# =============================================================================== TODO 7
def predict_multimodal(x4, road, times=HORIZONS, t_change: float = 3.5, prior=(0.8, 0.1, 0.1),
                       v_lat: float = 0.6, sigma_vd: float = 0.4):
    """Ba mode bám làn: giữ làn, đổi sang làn trái, đổi sang làn phải.

    Chiếu ``x4`` lên đường (``road.project`` → ``s, d, ryaw``), tách vận tốc dọc ``vs`` và ngang ``vd``.
    Mỗi mode đi dọc đường với ``s + vs·t`` và dịch ngang theo đa thức bậc 5 (smoothstep
    ``u³(10 − 15u + 6u²)``, ``u = min(t/T, 1)``) từ ``d`` hiện tại tới tâm làn đích:

    * mode 0 giữ làn: tâm làn hiện tại, ``T = 2`` s;
    * mode 1 đổi trái (làn chỉ số lớn hơn, ``d`` dương hơn), ``T = t_change``;
    * mode 2 đổi phải, ``T = t_change``.

    Xác suất: ``prior`` nhân với hợp lý Gauss của ``vd`` (trung bình 0, ``+v_lat``, ``−v_lat``; độ lệch
    ``sigma_vd``), rồi chuẩn hoá. Làn không tồn tại có xác suất 0 (mode đó trùng mode giữ làn).

    Returns:
        ``(modes (3, H, 2), prob (3,))`` với ``prob.sum() == 1``.
    """
    # BEGIN TODO 7
    x4, times = np.asarray(x4, float), np.asarray(times, float)
    s, d, ryaw = road.project(float(x4[0]), float(x4[1]))
    c, sn = math.cos(ryaw), math.sin(ryaw)
    vs, vd = c * x4[2] + sn * x4[3], -sn * x4[2] + c * x4[3]
    lane = int(road.lane_index(d))

    def follow(target_lane, duration):
        u = np.minimum(times / duration, 1.0)
        blend = u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
        x, y, _ = road.to_xy(s + vs * times, d + (float(road.lane_d(target_lane)) - d) * blend)
        return np.column_stack((x, y))

    keep = follow(lane, 2.0)
    modes, log_w = [keep], [math.log(prior[0]) - 0.5 * (vd / sigma_vd) ** 2]
    for k, side in ((1, 1), (2, -1)):
        if 0 <= lane + side < road.lanes:
            modes.append(follow(lane + side, t_change))
            log_w.append(math.log(prior[k]) - 0.5 * ((vd - side * v_lat) / sigma_vd) ** 2)
        else:
            modes.append(keep.copy())
            log_w.append(-math.inf)
    weight = np.exp(np.array(log_w) - max(log_w))  # trừ max để vd lớn không làm mọi trọng số về 0
    return np.array(modes), weight / weight.sum()
    # END TODO 7


def brier_min_fde(modes, prob, gt) -> dict:
    """minFDE và brier-minFDE của một dự đoán đa mode.

    Args:
        modes: ``(M, H, 2)``.
        prob: ``(M,)`` xác suất các mode.
        gt: ``(H, 2)`` quỹ đạo thật.

    Returns:
        dict ``min_fde`` (sai số điểm cuối nhỏ nhất qua các mode), ``best`` (chỉ số mode đó) và
        ``brier_min_fde = min_fde + (1 − p_best)²``. Đổi xác suất thì brier đổi, minFDE không đổi.
    """
    # BEGIN TODO 7
    final = np.linalg.norm(np.asarray(modes, float)[:, -1] - np.asarray(gt, float)[-1], axis=1)
    best = int(np.argmin(final))
    min_fde = float(final[best])
    return {"min_fde": min_fde, "best": best, "brier_min_fde": min_fde + (1.0 - float(prob[best])) ** 2}
    # END TODO 7


# =============================================================================== TODO 8
def diagnose(meas: dict, rows: dict) -> dict:
    """Tìm cảm biến lỗi, loại lỗi và thời điểm bắt đầu.

    Args:
        meas: Luồng đo (``t``, ``sensor`` …) từ ``Scenario.measurements()``.
        rows: Innovation "bỏ-một-cảm-biến" (leave-one-out) theo mã cảm biến 0/1/2, do
            ``scaffold.loo_innovations`` tạo: mỗi phần tử là dict ``t (n,)`` (đã sắp xếp), ``nu (n, m)``
            innovation thô, ``sd (n, m)`` độ lệch chuẩn dự đoán, ``g (n, m)`` đạo hàm theo thời gian của
            phép đo dự đoán (dữ liệu cũ ``tau`` giây ≈ ``z_hat + tau·g``), ``z_hat (n, m)``.

    Returns:
        dict ``sensor`` (``'lidar' | 'radar' | 'camera'``), ``type`` (``'bias' | 'latency' | 'dropout'``),
        ``onset`` (s), ``score`` (> 1 là có lỗi), ``code`` (0/1/2), ``estimate`` (bias: dict ``bias (3,)``
        + ``scale``; latency: ``tau`` giây; dropout: ``None``) và ``candidates`` (mọi giả thuyết vượt ngưỡng,
        điểm giảm dần).

    Gợi ý thuật toán:

    1. dropout: khoảng trống > 1 s giữa hai time stamp liên tiếp của một cảm biến;
    2. với từng cảm biến, chuẩn hoá ``nn = nu/sd`` và ``gn = g/sd``; với mỗi onset ứng viên ``i`` (dùng
       tổng tích luỹ ngược) tính thống kê GLR "bias" ``|Σ nn|²/n`` và "latency" ``(Σ gn·nn)²/Σ|gn|²``
       (chỉ khi ``tau = Σ gn·nn / Σ|gn|²`` nằm trong (0.1, 1) s); chia cho ngưỡng báo động giả để được
       ``score``; lấy giả thuyết điểm cao nhất.
    """
    # BEGIN TODO 8
    names = ("lidar", "radar", "camera")
    stamp, sensor = np.asarray(meas["t"], float), np.asarray(meas["sensor"])
    candidates = []

    def add(code, kind, onset, score, estimate):
        if score > 1.0:
            candidates.append({"sensor": names[code], "type": kind, "onset": float(onset),
                               "score": float(score), "code": code, "estimate": estimate})

    # 1. Dropout: cảm biến im lặng > 1 s. Điểm là số chu kỳ quét bị mất.
    for code in range(3):
        ts = np.unique(stamp[sensor == code])
        if len(ts) < 3:
            continue
        gap = np.diff(ts)
        hits = np.flatnonzero(gap > 1.0)
        if len(hits):
            add(code, "dropout", ts[hits[0]], gap[hits].max() / np.median(gap), None)

    # Ngưỡng GLR theo cảm biến (lidar, radar, camera), hiệu chỉnh trên seed phát triển riêng: cao hơn
    # χ² nhiều vì innovation của cùng một track tương quan theo thời gian.
    bias_limit, late_limit = (100.0, 150.0, 70.0), (60.0, 170.0, 80.0)

    # 2. GLR cho từng cảm biến: hậu tố [i, n) bắt đầu ở onset ứng viên i.
    for code, r in rows.items():
        t, nu, sd = np.asarray(r["t"], float), np.asarray(r["nu"], float), np.asarray(r["sd"], float)
        n = len(t)
        if n < 2 * 30:
            continue
        nn, gn = nu / sd, np.asarray(r["g"], float) / sd
        suffix = lambda a: np.cumsum(a[::-1], axis=0)[::-1]
        count = np.arange(n, 0, -1)
        allowed = count >= 30
        bias_stat = np.where(allowed, np.sum(suffix(nn) ** 2, axis=1) / count, 0.0)
        i = int(np.argmax(bias_stat))
        w = 1.0 / sd[i:] ** 2
        bias, scale = np.zeros(3), 1.0
        mean = np.sum(w * nu[i:], axis=0) / np.sum(w, axis=0)
        if code == 2:  # sai tầm của camera tỉ lệ với tầm: ước lượng hệ số thay vì hằng số
            zr = np.asarray(r["z_hat"], float)[i:, 0]
            scale = 1.0 + float(np.sum(w[:, 0] * zr * nu[i:, 0]) / np.sum(w[:, 0] * zr * zr))
            bias[1] = mean[1]
        else:
            bias[:2] = mean[:2]  # range rate của radar không bị lệch lắp đặt
        add(code, "bias", t[i], bias_stat[i] / bias_limit[code], {"bias": bias, "scale": scale})

        a, b = suffix(np.sum(gn * nn, axis=1)), np.maximum(suffix(np.sum(gn * gn, axis=1)), 1e-9)
        tau = a / b
        late_stat = np.where(allowed & (tau > 0.1) & (tau < 1.0), a * a / b, 0.0)
        i = int(np.argmax(late_stat))
        add(code, "latency", t[i], late_stat[i] / late_limit[code], float(tau[i]))

    # 3. Track dựng có cảm biến lỗi bị kéo lệch dần, nên cảm biến lành cũng "lệch" nhưng MUỘN hơn.
    #    Hai giả thuyết bias ngang điểm (trong 2 lần): hạ điểm giả thuyết xuất hiện sau.
    biases = [(c, c["score"], c["onset"]) for c in candidates if c["type"] == "bias"]
    for c, score, onset in biases:
        if any(o is not c and s >= 0.5 * score and t0 < onset - 0.5 for o, s, t0 in biases):
            c["score"] = score / 2

    candidates.sort(key=lambda c: -c["score"])
    if not candidates:
        return {"sensor": None, "type": None, "onset": None, "score": 0.0, "code": None,
                "estimate": None, "candidates": []}
    return {**candidates[0], "candidates": candidates}
    # END TODO 8


# =============================================================================== BONUS
def ci_fuse(xa, Pa, xb, Pb, n_grid: int = 101):
    """Covariance intersection (B1): hợp nhất hai ước lượng có tương quan chưa biết.

    ``P⁻¹ = ω Pa⁻¹ + (1 − ω) Pb⁻¹``, ``x = P (ω Pa⁻¹ xa + (1 − ω) Pb⁻¹ xb)``, chọn ``ω ∈ [0, 1]`` cực tiểu
    ``trace(P)`` (lưới ``n_grid`` điểm).

    Returns:
        ``(x, P, omega)``.
    """
    # BEGIN BONUS
    xa, xb = np.asarray(xa, float), np.asarray(xb, float)
    Ia, Ib = np.linalg.inv(np.asarray(Pa, float)), np.linalg.inv(np.asarray(Pb, float))
    best = None
    for omega in np.linspace(0.0, 1.0, n_grid):
        P = np.linalg.inv(omega * Ia + (1 - omega) * Ib)
        if best is None or np.trace(P) < np.trace(best[0]) - 1e-12:
            best = ((P + P.T) / 2, float(omega))
    P, omega = best
    return P @ (omega * Ia @ xa + (1 - omega) * Ib @ xb), P, omega
    # END BONUS


def oosm_reprocess(history: list, scan: tuple):
    """Xử lý phép đo đến muộn (B2) bằng cách sắp xếp lại và chạy lại.

    Args:
        history: List các mục ``(t, sensor, z, ego, snapshot)`` đã xử lý, tăng dần theo ``t``;
            ``snapshot`` là bản sao tracker NGAY TRƯỚC khi xử lý mục đó.
        scan: ``(t, sensor, z, ego)`` của phép đo đến muộn (``t`` nhỏ hơn thời điểm hiện tại của tracker).

    Returns:
        ``(tracker, new_history)``: tracker sau khi đã chạy lại từ snapshot trước ``t`` với ``scan`` chèn
        đúng thứ tự, và lịch sử mới (snapshot được tạo lại cho các mục đã chạy lại). Dùng
        ``copy.deepcopy`` để sao tracker; mỗi mục chạy bằng ``tracker.predict(t)`` rồi
        ``tracker.update(sensor, t, z, ego)``.
    """
    # BEGIN BONUS
    t = scan[0]
    if not history or not history[0][0] <= t < history[-1][0]:
        raise ValueError("Số đo muộn phải nằm trong khoảng thời gian của lịch sử")
    first = next(i for i, item in enumerate(history) if item[0] > t)
    tracker = copy.deepcopy(history[first][4])  # trạng thái ngay trước mục đầu tiên muộn hơn t
    new_history = list(history[:first])
    for ti, sensor, z, ego in [tuple(scan)] + [item[:4] for item in history[first:]]:
        new_history.append((ti, sensor, z, ego, copy.deepcopy(tracker)))
        tracker.predict(ti)
        tracker.update(sensor, ti, z, ego)
    return tracker, new_history
    # END BONUS


def cusum(s, nu: float = 1.5, h: float = 4.5):
    """CUSUM một phía (B3): ``g_k = max(0, g_{k-1} + s_k − nu)``, báo động khi ``g_k > h``.

    Args:
        s: Chuỗi thống kê (ví dụ NIS/dof theo thời gian).
        nu: Độ trôi cho phép (lớn hơn trung bình lúc bình thường, ≈ 1).
        h: Ngưỡng báo động (≈ 4–5).

    Returns:
        ``(g (n,), alarm_index)``; ``alarm_index`` là ``None`` nếu không báo động.
    """
    # BEGIN BONUS
    s = np.asarray(s, float)
    g, level, alarm = np.zeros(len(s)), 0.0, None
    for k, value in enumerate(s):
        level = max(0.0, level + value - nu)
        g[k] = level
        if alarm is None and level > h:
            alarm = k
    return g, alarm
    # END BONUS
