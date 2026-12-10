"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x, P = np.asarray(x, float), np.asarray(P, float)
    Qu = odom_cov(ds, dtheta) if cov is None else np.asarray(cov, float)
    c, s = np.cos(x[2]), np.sin(x[2])
    F = np.array([[1.0, 0.0, -ds * s], [0.0, 1.0, ds * c], [0.0, 0.0, 1.0]])
    G = np.array([[c, 0.0], [s, 0.0], [0.0, 1.0]])
    x_new = np.array([x[0] + ds * c, x[1] + ds * s, float(wrap(x[2] + dtheta))])
    P_new = F @ P @ F.T + G @ Qu @ G.T
    return x_new, (P_new + P_new.T) / 2
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x, P, R = np.asarray(x, float), np.asarray(P, float), np.asarray(R, float)
    dx, dy = float(beacon[0]) - x[0], float(beacon[1]) - x[1]
    q = dx * dx + dy * dy
    if q < 1e-12:  # bearing không xác định: trả innovation 0, không dùng số đo
        return x.copy(), P.copy(), np.zeros(2), R.copy()
    r = np.sqrt(q)
    H = np.array([[-dx / r, -dy / r, 0.0], [dy / q, -dx / q, -1.0]])
    nu = np.array([float(z[0]) - r, float(wrap(float(z[1]) - (np.arctan2(dy, dx) - x[2])))])
    PHt = P @ H.T
    S = H @ PHt + R
    S = (S + S.T) / 2
    K = np.linalg.solve(S, PHt.T).T
    x_new = x + K @ nu
    x_new[2] = float(wrap(x_new[2]))
    A = np.eye(3) - K @ H
    P_new = A @ P @ A.T + K @ R @ K.T
    return x_new, (P_new + P_new.T) / 2, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, float)
    return float(nu @ np.linalg.solve(np.asarray(S, float), nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    e = np.array(error, float)
    e[2] = float(wrap(e[2]))
    return float(e @ np.linalg.solve(np.asarray(P, float), e))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    fused = [{**o, "cov": np.array(o["cov"], float)} for o in odom]
    if not use_gyro:
        return fused
    tg, rate = np.asarray(gyro["t"], float), np.asarray(gyro["rate"], float)
    variance = float(gyro["variance"])
    for o in fused:
        a, b = o["t"] - o["dt"], o["t"]
        inner = tg[np.searchsorted(tg, a + 1e-9):np.searchsorted(tg, b - 1e-9)]
        nodes = np.concatenate(([a], inner, [b]))
        step = np.diff(nodes)
        trapezoid = np.zeros(len(nodes))
        trapezoid[:-1] += step / 2
        trapezoid[1:] += step / 2
        # Mỗi nút là tổ hợp tuyến tính của hai mẫu gyro kề; gom trọng số theo MẪU để
        # phương sai đúng cả khi hai nút dùng chung một mẫu.
        hi = np.clip(np.searchsorted(tg, nodes), 1, len(tg) - 1)
        lo = hi - 1
        u = np.clip((nodes - tg[lo]) / (tg[hi] - tg[lo]), 0.0, 1.0)
        first = int(lo.min())
        weight = np.zeros(int(hi.max()) - first + 1)
        np.add.at(weight, lo - first, trapezoid * (1 - u))
        np.add.at(weight, hi - first, trapezoid * u)
        o["dtheta"] = float(weight @ rate[first:first + len(weight)])
        # Góc quay giờ đến từ gyro nên độc lập với Δs của bánh.
        o["cov"] = np.diag([o["cov"][0, 0], variance * float(weight @ weight)])
    return fused
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times, poses = np.asarray(times, float), np.asarray(poses, float)
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()
    i = int(np.searchsorted(times, t, side="right")) - 1
    before, after = t - times[i], times[i + 1] - t
    if nearest:
        return poses[i if before <= after else i + 1].copy()
    u = before / (before + after)
    out = poses[i] + u * (poses[i + 1] - poses[i])
    out[2] = float(wrap(poses[i, 2] + u * wrap(poses[i + 1, 2] - poses[i, 2])))
    return out
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    taus = np.linspace(0.0, 0.2, 21) if taus is None else np.asarray(taus, float)
    t_end = 18.0
    # Mọi ứng viên chấm trên CÙNG tập scan, nếu không NIS trung bình không so được.
    scans = [s for s in data["scans"] if taus.max() <= s["t"] < t_end]
    odom = [o for o in data["odom"] if o["t"] - o["dt"] < t_end]
    if not scans:
        return float(taus[0])
    scores = []
    for tau in taus:
        x, P = np.array(data["initial_pose"], float), np.array(data["initial_cov"], float)
        total, count, j = 0.0, 0, 0
        for o in odom:
            cursor = o["t"] - o["dt"]
            while j < len(scans) and scans[j]["t"] - tau <= o["t"] + 1e-10:
                scan = scans[j]
                st = scan["t"] - tau
                part = max(0.0, (st - cursor) / o["dt"])
                if part:
                    x, P = ekf_predict(x, P, o["ds"] * part, o["dtheta"] * part, o["cov"] * part)
                    cursor = st
                for bid, z in zip(scan["beacon_ids"], scan["z"]):
                    x, P, nu, S = beacon_update(x, P, z, data["beacons"][int(bid)], scan["R"])
                    total += nis_statistic(nu, S)
                    count += 1
                j += 1
            if j == len(scans):
                break
            part = max(0.0, (o["t"] - cursor) / o["dt"])
            if part:
                x, P = ekf_predict(x, P, o["ds"] * part, o["dtheta"] * part, o["cov"] * part)
        scores.append(total / max(count, 1))
    return float(taus[int(np.argmin(scores))])
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    cost = np.asarray(cost, float)
    n, m = cost.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    valid = np.isfinite(cost) & (cost >= 0) & (cost <= gate)
    # Bỏ ghép một hàng đắt hơn tổng mọi cặp hợp lệ, nên số cặp được tối đa trước.
    # Cặp ngoài cổng còn đắt hơn nữa, và mỗi hàng luôn có dummy nên không bao giờ bị chọn.
    skip = (float(gate) + 1.0) * (min(n, m) + 1)
    augmented = np.full((n, m + n), skip)
    augmented[:, :m] = np.where(valid, cost, skip * (n + 2))
    rows, cols = hungarian_numpy(augmented)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if j < m and valid[i, j]]
    used_rows, used_cols = {i for i, _ in pairs}, {j for _, j in pairs}
    return (pairs, [i for i in range(n) if i not in used_rows],
            [j for j in range(m) if j not in used_cols])
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x4, times = np.asarray(x4, float), np.asarray(times, float)
    return x4[:2] + times[:, None] * x4[2:4]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    if len(history) < 3:
        return 0.0
    t = np.array([h[0] for h in history], float)
    v = np.array([np.asarray(h[1], float)[2:4] for h in history])
    # Chỉ lấy 2 s gần nhất: kiểu đi cũ hơn không nói gì về tốc độ quay hiện tại.
    keep = (t >= t[-1] - 2.0) & (np.linalg.norm(v, axis=1) > 0.2)
    if keep.sum() < 3:
        return 0.0
    t = t[keep] - t[keep].mean()
    angle = np.unwrap(np.arctan2(v[keep, 1], v[keep, 0]))
    return float(t @ (angle - angle.mean()) / (t @ t))
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x4, times = np.asarray(x4, float), np.asarray(times, float)
    a = omega * times
    # sin(a)/ω và (1−cos(a))/ω viết qua sinc để liên tục tại ω = 0.
    along = times * np.sinc(a / np.pi)
    across = times * np.sin(a / 2) * np.sinc(a / (2 * np.pi))
    return np.column_stack((x4[0] + x4[2] * along - x4[3] * across,
                            x4[1] + x4[2] * across + x4[3] * along))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    return np.tile(np.asarray(x4, float)[:2], (len(np.asarray(times)), 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    error = np.linalg.norm(np.asarray(pred, float) - np.asarray(gt, float), axis=-1)
    final = error[..., -1]
    return {"ade": float(error.mean()), "fde": float(np.mean(final)),
            "miss": float(np.mean(final > miss_threshold))}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    e = np.asarray(nu, float)
    e = e[:, None] if e.ndim == 1 else e
    n = len(e)
    e = e - e.mean(axis=0)
    power = np.sum(e * e, axis=0)
    safe = np.where(power > 1e-12, power, 1.0)
    rho = np.array([np.mean(np.where(power > 1e-12, np.sum(e[:-k] * e[k:], axis=0) / safe, 0.0))
                    if k < n else 0.0 for k in range(1, max_lag + 1)])
    bound = 1.96 / np.sqrt(max(n, 1))
    outside = int(np.sum(np.abs(rho) > bound))
    return {"autocorrelation": rho, "bound": float(bound), "outside": outside,
            "fraction_outside": outside / max_lag, "fail": bool(outside >= 0.2 * max_lag)}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    scores = np.asarray(scores, float)
    g, level = np.zeros(len(scores)), 0.0
    for i, s in enumerate(scores):
        level = max(0.0, level + s - nu)
        g[i] = level
    return {"g": g, "alarms": g > h}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    t = np.asarray(diag["t"], float)
    base = t <= t[0] + min(10.0, (t[-1] - t[0]) / 3)
    # (kênh, lỗi, σ sàn, số mẫu tương quan, độ trôi ν). Residual bánh và gyro là trung bình
    # trượt 1 s ở 10 Hz nên mẫu liền nhau không độc lập: chia điểm cho độ dài tương quan.
    # Dây cung 1 s kế tiếp dùng chung đầu mút, nhiễu triệt tiêu một phần nên bánh chỉ cần 5.
    # σ sàn gyro = 0,02·√0,5 rad/s, nhiễu hướng của bánh khi chạy thẳng 0,5 m/s.
    channels = (("wheel_residual", "wheel_slip", 0.03, 5, 0.35),
                ("gyro_residual", "gyro_drift", 0.0141, 10, 0.6),
                ("time_residual", "lidar_jump", 0.002, 1, 3.0))
    normalized = {}
    for key, fault, floor, corr, _ in channels:
        r = np.asarray(diag[key], float)
        center = float(np.median(r[base]))
        sigma = max(1.4826 * float(np.median(np.abs(r[base] - center))), floor)
        # Median nền chỉ dựa trên ~10 mẫu độc lập: co về 0 đúng một sai số chuẩn của nó.
        error = 1.2533 * sigma / np.sqrt(max(1.0, base.sum() / (10 if corr > 1 else 1)))
        center = np.sign(center) * max(0.0, abs(center) - error)
        normalized[fault] = (r - center) / sigma

    def rising(alarms):
        return np.flatnonzero(alarms & ~np.r_[False, alarms[:-1]])

    events = []
    if method == "cusum":
        for _, fault, _, corr, allowance in channels:
            z = normalized[fault]
            if corr > 1:
                z = np.clip(z, -2.0, 2.0)  # một cú rẽ ngắn không được tự gây báo động
            out = cusum(z / corr, nu=allowance / corr, h=h)
            for i in rising(out["alarms"]):
                events.append({"fault": fault, "onset": float(t[i]), "index": int(i)})
    elif method in ("window", "nis"):
        nis = np.asarray(diag["nis"], float)
        total = np.cumsum(np.r_[0.0, nis])
        mean = np.full(len(t), -np.inf)
        mean[window - 1:] = (total[window:] - total[:-window]) / window
        # χ² hai bậc tự do: kỳ vọng 2, độ lệch chuẩn 2; trung bình cửa sổ có σ = 2/√window.
        level = max(2.0, float(np.median(nis[base])))
        for i in rising(mean > level + h * 2.0 / np.sqrt(window)):
            part = slice(max(0, i - window + 1), i + 1)
            fault = max(normalized, key=lambda f: float(np.sum(normalized[f][part])))
            events.append({"fault": fault, "onset": float(t[i]), "index": int(i)})
    else:
        raise ValueError("Phương pháp phải là 'cusum', 'window' hoặc 'nis'")
    events.sort(key=lambda e: e["index"])
    result = {"fault": "none", "onset": None}
    if events:
        result = {"fault": events[0]["fault"], "onset": events[0]["onset"]}
    if return_trace:
        result["events"] = [{"fault": e["fault"], "onset": e["onset"]} for e in events]
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    if not (var_a > 0 and var_b > 0):
        raise ValueError("Phương sai phải dương")
    weight_a = 0.5 if np.isclose(var_a, var_b, rtol=1e-12, atol=0.0) else float(var_a < var_b)
    # Trong một chiều, 1/P = ω/Pa + (1−ω)/Pb là hàm tuyến tính của ω nên cực trị ở biên.
    variance = 1.0 / (weight_a / var_a + (1 - weight_a) / var_b)
    gain_b = variance * (1 - weight_a) / var_b
    return float(wrap(theta_a + gain_b * wrap(theta_b - theta_a))), float(variance)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    x, P, z = np.asarray(x, float), np.asarray(P, float), np.atleast_1d(np.asarray(z, float))
    H, R = np.atleast_2d(np.asarray(H, float)), np.atleast_2d(np.asarray(R, float))
    F, Q = np.asarray(F, float), np.asarray(Q, float)
    propagated = P - Q
    if np.linalg.eigvalsh((propagated + propagated.T) / 2).min() < -1e-9:
        raise ValueError("P − Q phải nửa xác định dương")
    x_old = np.linalg.solve(F, x)
    P_old = np.linalg.solve(F, np.linalg.solve(F, propagated).T)
    P_old = (P_old + P_old.T) / 2
    S = H @ P_old @ H.T + R
    cross = F @ P_old @ H.T
    K = np.linalg.solve(S, cross.T).T
    P_new = P - K @ S @ K.T
    return x + K @ (z - H @ x_old), (P_new + P_new.T) / 2
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    slopes = np.asarray(slopes, float)
    t, onset = np.arange(1200) * 0.1, 10.0
    noise = np.random.default_rng(seed).normal(size=len(t))
    delay = np.full(len(slopes), np.inf)
    for k, slope in enumerate(slopes):
        alarms = cusum(noise + slope * np.maximum(t - onset, 0.0))["alarms"]
        hits = np.flatnonzero(alarms & (t >= onset))
        if len(hits):
            delay[k] = t[hits[0]] - onset
    return {"slopes": slopes.copy(), "delay": delay}
    # END BONUS
