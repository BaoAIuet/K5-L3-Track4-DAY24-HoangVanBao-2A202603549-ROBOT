# Báo cáo Day 24 · Robot

- **Họ tên:** Hoàng Văn Bảo · **MSSV:** 2A202603549 · **Nhánh chính:** Robot · **Nhánh phụ:** AV ([cuối tệp](#nhánh-phụ-av))
- **Môi trường:** Python 3.13.17, NumPy 2.5.5, Windows 11, chỉ cài `requirements.txt`
- **Commit lúc chạy A–C:** `4a4051f` (lời giải chưa commit, xác định bằng `solution_sha = 78321347aa89`) · **Commit chẩn đoán trước reveal:** `6339100`
- **Verifier:** `--rerun` đạt 56/56 mục PASS, không FAIL, không WARN; pytest 56 passed, 1 skipped (test đối chiếu HOTA cần repo ngoài `TRACK4_SIM`)
- **Dữ liệu:** [results.json](../../src/robot/results.json), [A.csv](../../src/robot/results/A.csv), [B.csv](../../src/robot/results/B.csv), [C.csv](../../src/robot/results/C.csv), [runs.csv](../../src/robot/results/runs.csv)

Mọi số là kết quả **mô phỏng 2D**. Trừ khi ghi khác, mỗi số là trung bình cộng qua 4 seed của split đã nêu. Verifier lấy giá trị **xấu nhất** qua seed eval:

| Chỉ số eval (xấu nhất) | Kết quả | Ngưỡng |
|---|---:|---:|
| ATE (m) | 0,0624 | ≤ 0,093 |
| NEES trong dải 95 % | 0,302 | ≥ 0,211 |
| NIS trong dải 95 % | 0,935 | ≥ 0,743 |
| FDE của CV, gộp kiểu người và horizon (m) | 1,729 | ≤ 2,248 |
| HOTA / IDF1 | 0,328 / 0,401 | ≥ 0,204 / 0,207 |
| Độ đúng chẩn đoán | 4/4 | ≥ 0,4 |
| Trễ phát hiện (s) | 15,19 | ≤ 19,477 |
| Báo giả (lần/phút) | 0 | ≤ 4,006 |

## A · Offset thời gian

**Dự đoán** (ghi 02:09:26 ngày 11/12/2026, chạy A xong 02:16:29). Nội suy có bù offset cho ATE thấp nhất. Ba chế độ gần như nhau khi offset bằng 0. Từ 100 ms trở lên, nearest và interpolated xấu đi gần tuyến tính. Nearest gần bằng interpolated vì odometry 50 Hz. Gyro giảm ATE khi sạch nhưng có thể làm NEES xấu đi ở seed gyro trôi.

**Chọn trên tuning** theo ATE trung bình (4 seed × 5 offset = 20 lượt mỗi dòng):

| Chế độ pose | Gyro | ATE (m) | NIS trung bình (kỳ vọng 2) | NEES trong dải |
|---|---|---:|---:|---:|
| **compensated** | **không** | **0,0273** | 2,08 | 0,788 |
| compensated | có | 0,0336 | 3,92 | 0,604 |
| nearest | không | 0,0624 | 2,38 | 0,343 |
| interpolated | không | 0,0631 | 2,38 | 0,339 |
| nearest | có | 0,0705 | 7,57 | 0,228 |
| interpolated | có | 0,0712 | 7,64 | 0,226 |

**ATE (m) theo offset thật, tuning, không gyro:**

| Offset (ms) | 0 | 50 | 100 | 150 | 200 |
|---|---:|---:|---:|---:|---:|
| nearest | 0,0281 | 0,0388 | 0,0593 | 0,0803 | 0,1057 |
| interpolated | 0,0287 | 0,0393 | 0,0595 | 0,0822 | 0,1057 |
| compensated | 0,0288 | 0,0265 | 0,0269 | 0,0269 | 0,0274 |
| NEES trong dải, interpolated | 0,781 | 0,642 | 0,215 | 0,050 | 0,008 |
| NEES trong dải, compensated | 0,762 | 0,795 | 0,793 | 0,793 | 0,797 |

**Eval với cấu hình đã chốt (compensated, không gyro):** ATE 0,0396 m ở offset 0–150 ms và 0,0379 m ở 200 ms; NIS trung bình 2,13; NEES trong dải 0,606–0,643.

**Phép tính với Δt = 0,20 s** (hàng offset 200 ms). Giả định v = 0,5 m/s, ω = 0,4 rad/s, beacon cách r = 3 m:

- Đi thẳng: v·Δt = 0,5 × 0,20 = **0,10 m**. Cỡ này khớp với ATE 0,1057 m của interpolated ở 200 ms.
- Khi rẽ: ω·Δt·r = 0,4 × 0,20 × 3 = **0,24 m** ở vị trí beacon, gấp 2,4 lần phần tịnh tiến. Tính theo góc, ω·Δt = 0,08 rad, bằng 4σ của bearing (σ = 0,02 rad).

Phần do quay tăng theo r, phần tịnh tiến thì không, nên đoạn rẽ nhạy với offset hơn. Đây cũng là lý do `estimate_time_offset` dùng dữ liệu tới giây 18: lượt rẽ đầu ở khoảng giây 13–14 (quãng thẳng 6,8 m ở 0,5 m/s). Trên đoạn thẳng, offset gần như lẫn vào một độ lệch vị trí dọc đường. CSV chỉ có metric cả lượt, nên phần tách thẳng/rẽ là lập luận từ phép tính, không phải số đo riêng.

**Đối chiếu dự đoán**

- *Đúng:* compensated tốt nhất, ATE tăng gần tuyến tính theo offset khi không bù, và nearest bám sát interpolated (lệch tối đa 2 mm).
- *Sai:* tôi nghĩ gyro giảm ATE khi sạch. Ở seed tuning sạch, ATE là 0,0146 m có gyro và 0,0144 m không gyro, tức không có lợi. Beacon 10 Hz đã ghim hướng đủ tốt. Ở seed gyro trôi, gyro đưa ATE từ 0,0147 lên 0,0368 m và NIS trung bình từ 1,98 lên 6,67, vì EKF coi nhiễu gyro là trắng và không có trạng thái bias.
- *Chưa lường trước:* NIS khó thấy offset. Không gyro, offset 200 ms chỉ đưa NIS trung bình từ 2,09 lên 2,77, trong khi NEES trong dải rơi từ 0,781 xuống 0,008. Bộ lọc tự khớp với số đo trễ: innovation vẫn nhỏ nhưng pose bị lệch. Ngoài mô phỏng không có NEES, nên NIS đẹp chưa chứng minh pose đúng.

## B · Quỹ đạo và quyết định

**Dự đoán** (ghi 02:09:27, chạy B xong 02:19:58). CV tốt nhất cho người đi đều. CTRV tốt nhất cho người quay đều, khoảng cách tăng theo v·ω·T²/2. CTRV kém CV với người đi ngẫu nhiên. Đứng yên không thắng CV với người đi–dừng. Luật xấu nhất ít sót và nhiều thừa hơn luật dự đoán. Độ phủ 3σ dưới 99,87 % ở nhóm không đi đều.

**Chọn σ_a trên tuning** theo FDE của CV: 0,5 → 1,738 m; 1 → 1,621 m; **2 → 1,562 m**; 4 → 1,622 m.

**FDE (m) trên eval, σ_a = 2 m/s².** Số mẫu gộp 4 seed ghi trong ngoặc; chữ đậm là thấp nhất.

| Kiểu người | Mô hình | 1 s | 2 s | 3 s | Miss ở 1 s (FDE > 0,5 m) |
|---|---|---:|---:|---:|---:|
| Đi đều (337) | CV | **0,460** | **1,041** | **1,832** | 0,296 |
| | CTRV | 0,524 | 1,339 | 2,421 | 0,404 |
| | Đứng yên | 1,228 | 2,324 | 3,349 | 1,000 |
| Quay đều (439) | CV | 0,610 | 1,828 | 3,562 | 0,661 |
| | CTRV | **0,344** | **0,611** | **0,868** | 0,201 |
| | Đứng yên | 1,202 | 2,247 | 3,056 | 1,000 |
| Đi–dừng (300) | CV | **0,522** | **1,229** | **2,177** | 0,429 |
| | CTRV | 0,640 | 1,572 | 2,637 | 0,573 |
| | Đứng yên | 0,836 | 1,575 | 2,216 | 0,694 |
| Ngẫu nhiên (392) | CV | 0,841 | 2,069 | 3,466 | 0,715 |
| | CTRV | **0,787** | **1,888** | 2,950 | 0,690 |
| | Đứng yên | 1,246 | 2,198 | **2,864** | 1,000 |

**CV có phải baseline mạnh?** Schöller và cộng sự cho thấy CV cạnh tranh được với mô hình học trên dữ liệu người đi bộ thật. Trong world này, nhận định đó **chỉ đúng theo điều kiện**, xét FDE trên eval:

- CV thấp nhất ở mọi horizon với người đi đều và đi–dừng.
- Với người quay đều, CV thua rõ: 3,562 m so với 0,868 m của CTRV ở 3 s. Sai số lý thuyết v·ω·T²/2 với v = 1,2 m/s, ω = 0,65 rad/s, T = 3 s là 3,5 m, khớp số đo.
- Với người đi ngẫu nhiên ở 3 s, **đứng yên** (2,864 m) còn tốt hơn CV (3,466 m): người này đổi hướng sau mỗi 0,8–1,6 s nên vận tốc hiện tại hết giá trị dự báo.

Sự khác biệt đến từ dữ liệu. Phần lớn người trong dữ liệu thật đi gần thẳng ở horizon ngắn, còn world này cố ý cho 3/4 số người vi phạm CV. Kết quả ở đây không bác bỏ bài báo; nó cho biết khi nào giả định của bài báo mất hiệu lực.

**Luật dừng, gộp 4 seed, mẫu số 1792 cặp (người, thời điểm) mỗi split:**

| Split | C (m) | Luật | Dừng sót / số nguy hiểm | Dừng thừa | Thiếu track |
|---|---:|---|---:|---:|---:|
| tuning | 0,1 | xấu nhất | 16 / 40 | 372 | 281 |
| tuning | 0,1 | dự đoán | 16 / 40 | 345 | 281 |
| tuning | 1,2 | xấu nhất | 7 / 40 | 546 | 281 |
| tuning | 1,2 | dự đoán | 7 / 40 | 484 | 281 |
| eval | 0,1 | xấu nhất | 12 / 24 | 397 | 324 |
| eval | 0,1 | dự đoán | 14 / 24 | 375 | 324 |
| eval | 1,2 | xấu nhất | 2 / 24 | 552 | 324 |
| eval | 1,2 | dự đoán | 4 / 24 | 500 | 324 |

Mẫu thiếu track được xử lý bảo thủ là **dừng**, nên không bao giờ thành dừng sót nhưng góp phần lớn vào dừng thừa.

**Phân tích rủi ro**

- Trên eval, luật dự đoán bớt 22 (C = 0,1 m) và 52 lần dừng thừa (C = 1,2 m), nhưng thêm 2 lần sót ở mỗi mức C. Một lần sót có thể là va chạm, còn một lần dừng thừa chỉ mất thời gian, nên tôi không đổi theo hướng này khi chưa gán chi phí. Chênh lệch 2 trên 24 cũng quá ít để khẳng định thống kê.
- Tăng C có tác dụng lớn hơn đổi luật: luật xấu nhất giảm từ 12 xuống 2 lần sót, đổi lấy 155 lần dừng thừa.
- Cả luật xấu nhất vẫn sót vì nhãn nguy hiểm nhìn trước **2 s**, còn S_p chỉ tính T_r + T_s = **0,65 s**. Một người ở 2 m tiến lại với 1,2 m/s vẫn ngoài 1,59 m lúc này nhưng vào vùng 0,5 m trong 2 s. Với vòng kiểm tra liên tục, một số lần "sót" sẽ được bắt ở bước sau.

**Độ phủ một phía 3σ (lý thuyết 99,87 %):**

| Split | Đi đều (`cv_right`) | Ba kiểu còn lại (`cv_wrong`) |
|---|---:|---:|
| tuning | 99,69 % (n = 326) | 97,81 % (n = 1185) |
| eval | 97,92 % (n = 337) | 98,05 % (n = 1131) |

Trên eval, tỷ lệ vượt biên là khoảng 2 %, gấp khoảng 15 lần mức lý thuyết 0,13 %. Hiệp phương sai CV chỉ chứa nhiễu gia tốc trắng, không chứa việc người chủ động rẽ hay dừng. Z_d = 3σ vì thế không nên được đọc là "an toàn 99,87 %".

**Đối chiếu dự đoán**

- *Đúng:* người đi đều, người quay đều và hướng đánh đổi sót/thừa trên eval.
- *Sai:* CTRV không kém CV ở người đi ngẫu nhiên (2,950 so với 3,466 m ở 3 s, eval). World giới hạn tốc độ quay 1,5 rad/s nên mỗi cú rẽ kéo dài và ω đo được vẫn mang thông tin.
- *Đúng một phần:* với người đi–dừng ở 3 s, CV thắng trên eval (2,177 so với 2,216 m) nhưng thua trên tuning (2,272 so với 2,150 m), nên chưa kết luận được.
- *Sai một phần:* tôi nghĩ chỉ nhóm không đi đều bị hụt độ phủ. Trên eval, nhóm đi đều cũng chỉ đạt 97,92 %; người này vẫn phải lái khi gần tường và track mới có vận tốc chưa hội tụ.

## C · Chẩn đoán

**Dự đoán** (ghi 02:09:28, chạy C xong 02:20:12). CUSUM sớm hơn NIS cửa sổ ở trượt bánh và gyro trôi. LiDAR nhảy thì cả hai báo được, CUSUM gần như tức thì. Gyro trôi trễ nhất, khoảng 10–15 s. h = 5 trễ hơn h = 4 nhưng ít báo giả hơn.

**Trên tuning, cùng seed và cùng h** (onset thật 25 s):

| Lỗi (seed) | h | NIS cửa sổ: trễ (s) | CUSUM: trễ (s) |
|---|---:|---:|---:|
| Không lỗi (T0) | 4 / 5 | không báo / không báo | không báo / không báo |
| Trượt bánh (T1) | 4 | không phát hiện (chặn ở 35,0) | **3,11** |
| | 5 | không phát hiện (chặn ở 35,0) | **4,11** |
| Gyro trôi (T2) | 4 | **9,99** | 13,09 |
| | 5 | **10,89** | 13,79 |
| LiDAR nhảy (T3) | 4 | báo sai loại (chặn ở 35,0) | **0,14** |
| | 5 | báo sai loại (chặn ở 35,0) | **0,14** |

Báo giả là 0 lần/phút ở cả 16 lượt. `delay_censored`: cửa sổ 2/3 lượt có lỗi ở mỗi h, CUSUM 0/3. Số 35,0 s là phần còn lại của lượt chạy, không phải độ trễ đo được. Runner chọn **CUSUM, h = 4** theo loss trung bình trên tuning.

**Trên eval, cấu hình đã chốt.** `diagnose` lúc 02:20:21, commit `6339100`, `reveal` lúc 02:21:15:

| Seed eval | Chẩn đoán đã ghi | Báo động (s) | Nhãn sau reveal | Onset thật (s) | Trễ (s) |
|---|---|---:|---|---:|---:|
| 9705587530158529900 | wheel_slip | 34,19 | wheel_slip (×1,121) | 31,91 | 2,28 |
| 8439059074453703409 | gyro_drift | 33,49 | gyro_drift | 18,29 | 15,19 |
| 12330091026183307516 | lidar_jump | 18,53 | lidar_jump | 18,39 | 0,15 |
| 7537136016340972831 | lidar_jump | 32,25 | lidar_jump | 32,07 | 0,17 |

Đúng 4/4, không có báo giả, không có lượt bị chặn.

**Đối chiếu dự đoán**

- *Đúng:* trượt bánh. Beacon kéo pose về 10 lần mỗi giây nên sai lệch 8–15 % của Δs không kịp hiện trong NIS, còn residual vận tốc cùng dấu thì cộng dồn được trong CUSUM. Cũng đúng: gyro trôi trễ nhất, h = 5 trễ hơn h = 4.
- *Sai:* **gyro trôi**, cửa sổ sớm hơn CUSUM 3,1 s (h = 4). EKF dùng để tính NIS tích phân gyro với phương sai rất nhỏ, nên bias nhỏ cũng mâu thuẫn mạnh với beacon. CUSUM thì so gyro với tốc độ quay của bánh, có nhiễu khoảng 0,014 rad/s, bằng nửa bias tối đa 0,03 rad/s.
- *Sai:* LiDAR nhảy, cửa sổ có báo lúc 27,74 s nhưng gán nhầm cho gyro. Khoảng hở timestamp chỉ là một xung tại 25,14 s, đã ra khỏi cửa sổ 2 s khi NIS đủ cao.
- *Chưa kiểm được:* lợi ích ít báo giả của h = 5, vì cả hai mức đều có 0 báo giả trên tuning.

Kết luận theo điều kiện: CUSUM trên residual riêng thắng khi bộ lọc che được lỗi. NIS thắng khi chính bộ lọc tin quá mức vào cảm biến lỗi. Chạy song song cả hai sẽ hợp lý hơn chọn một.

## Bonus

Cả ba hàm bonus qua test. Bằng chứng định lượng bằng Monte Carlo (seed 24, mã ở cuối mục):

| Hàm | Điều kiện | Kết quả |
|---|---|---|
| `ci_heading` | Hai heading σ = 0,03 và 0,04 rad, tương quan 0,8, 20 000 mẫu | NEES (kỳ vọng 1): CI **1,004**; giả định độc lập 1,769, tức tự tin quá mức |
| `retrodict` | Số đo vị trí trễ 0,5 s, σ = 0,06 m, gia tốc 1 m/s², 5000 mẫu | RMSE: retrodict **0,291 m**; bỏ số đo 0,351 m; coi số đo cũ là mới 0,597 m |
| `cusum_delay` | Dốc 0,01 / 0,03 / 0,1 / 0,3 / 1 σ/s, 200 seed | Trễ trung vị 17,25 / 11,5 / 5,0 / 2,7 / 1,3 s, không lượt nào bị sót |

- Dùng một số đo trễ như số đo mới còn **tệ hơn bỏ nó đi**. Đây là cùng cơ chế với thí nghiệm A.
- Trong một chiều, CI chỉ chọn nguồn chính xác hơn. Nó không giảm phương sai, mà tránh tự tin sai.
- Với dốc rất nhỏ, một phần báo động sau onset có thể là báo giả trùng thời điểm, nên 17,25 s là ước lượng lạc quan.

<details><summary>Mã tạo bảng bonus (chạy từ <code>src/robot/</code>)</summary>

```python
import sys; sys.path.insert(0, '.')
import numpy as np
from robot_lab.solution import ci_heading, retrodict, cusum_delay
rng = np.random.default_rng(24)

# B1: hai heading dùng chung nguồn nhiễu (rho = 0,8), sigma 0,03 và 0,04 rad
cov = np.array([[.03**2, .8*.03*.04], [.8*.03*.04, .04**2]])
e = rng.multivariate_normal([0, 0], cov, 20000)
ci = np.array([ci_heading(a, .03**2, b, .04**2) for a, b in e])
w = (1/.03**2) / (1/.03**2 + 1/.04**2); var = 1 / (1/.03**2 + 1/.04**2)
naive = w*e[:, 0] + (1-w)*e[:, 1]
print('B1 NEES (ky vong 1): CI %.3f, gia dinh doc lap %.3f' % (np.mean(ci[:, 0]**2/ci[:, 1]), np.mean(naive**2)/var))

# B2: so do vi tri tre 0,5 s, trang thai [p, v]; bo so do, coi nhu moi, retrodict
dt, q = .5, 1.0
F = np.array([[1, dt], [0, 1.]]); G = np.array([dt*dt/2, dt]); Q = q*np.outer(G, G) + 1e-9*np.eye(2)
P0 = np.diag([.2**2, .5**2]); H = np.array([[1., 0]]); R = np.array([[.06**2]])
out = {'bo': [], 'coi nhu moi': [], 'retrodict': []}
for _ in range(5000):
    x0 = np.array([0, 1.2]); est = x0 + rng.multivariate_normal([0, 0], P0)
    now = F@x0 + rng.multivariate_normal([0, 0], Q); z = H@x0 + rng.normal(0, .06, 1)
    x, P = F@est, F@P0@F.T + Q
    out['bo'].append((x-now)[0])
    K = P@H.T/(H@P@H.T+R); out['coi nhu moi'].append((x + (K@(z-H@x)) - now)[0])
    out['retrodict'].append((retrodict(x, P, z, H, R, F, Q)[0]-now)[0])
print('B2 RMSE vi tri (m):', {k: round(float(np.sqrt(np.mean(np.square(v)))), 3) for k, v in out.items()})

# B3: do tre CUSUM theo doc troi (sigma/s), 200 seed
s = np.array([.01, .03, .1, .3, 1.])
D = np.array([cusum_delay(s, seed=k)['delay'] for k in range(200)])
print('B3 doc', s, 'tre trung vi (s)', np.median(D, 0).round(2), 'khong phat hien', np.isinf(D).sum(0))
```

</details>

## Giới hạn và tái lập

1. **Offset coi là hằng số**, ước lượng từ 18 s đầu. Khi LiDAR nhảy thêm 150 ms giữa lượt, EKF không bù lại: hai seed eval đó có ATE 0,059 và 0,051 m, NEES trong dải 0,304 và 0,512, so với 0,019–0,029 m và 0,723–0,913 ở hai seed còn lại.
2. **Chẩn đoán dựa vào dấu lỗi đã biết.** CUSUM một phía chỉ bắt trượt làm Δs tăng, gyro trôi dương và timestamp nhảy muộn. Gyro trôi âm sẽ bị bỏ sót; cần CUSUM hai phía và ngưỡng hiệu chỉnh lại.
3. **Tham số của `diagnose`** (σ sàn, độ dài tương quan, ν) được chỉnh trên 96 lượt mô phỏng phát triển với seed 5000–5071 và 6000–6023, tách khỏi seed tuning và eval. Trên bộ này với h = 4, trễ gyro trung bình là 14,9 s và phân vị 90 % là 19,3 s, nên kết quả eval 15,19 s không phải trường hợp xấu nhất.
4. **Cỡ mẫu nhỏ:** 4 seed eval, trong đó 2 seed cùng loại LiDAR nhảy. 4/4 không có nghĩa độ chính xác là 100 %.
5. **Mô phỏng:** beacon có danh tính sẵn, nhiễu Gauss, sàn phẳng, lỗi được nén thời gian. Luật dừng là bản rút gọn, không phải chứng nhận an toàn.

**Chạy lại** từ `src/robot/`:

```bash
python -m pip install -r requirements.txt
python verify.py --mssv 2A202603549 --rerun
```

**Dùng AI:** tôi dùng trợ lý AI lập trình để viết lời giải, soạn các dự đoán trước khi chạy, chạy thí nghiệm và soạn báo cáo cho cả hai nhánh. Số liệu lấy từ các tệp kết quả do CLI sinh và từ các script nêu trong báo cáo.

---

# Nhánh phụ: AV

- **Họ tên, MSSV, môi trường:** như trên
- **Commit lúc chạy A–C:** `6339100` (`solution_sha = 9640eaf5e4ef`) · **Commit chẩn đoán trước reveal:** `a2df8d4`
- **Verifier:** `--rerun` đạt 60/60 mục PASS, không FAIL, không WARN; pytest 30 passed, 1 skipped (cùng lý do)
- **Dữ liệu:** [results.json](../../src/av/results.json), [A.csv](../../src/av/results/A.csv), [B.csv](../../src/av/results/B.csv), [C.csv](../../src/av/results/C.csv), [runs.csv](../../src/av/results/runs.csv)

| Chỉ số eval (trung vị 4 seed, tracking sau khi sửa lỗi) | Kết quả | Ngưỡng |
|---|---:|---:|
| RMSE vị trí (m) | 0,618 | ≤ 0,894 |
| MOTA / HOTA / IDF1 | 0,830 / 0,711 / 0,882 | ≥ 0,677 / 0,560 / 0,703 |
| NIS trong dải · NIS/dof | 0,963 · 1,011 | ≥ 0,762 · [0,6; 1,6] |
| NEES trong dải | 0,771 | ≥ 0,540 |
| FDE@6 s (m) | 1,461 | ≤ 1,775 |
| Độ đúng chẩn đoán | 4/4 | ≥ 0,75 |

## A · Lag và độ tươi

**Dự đoán** (ghi 02:14:17, chạy A xong 02:22:49). RMSE thấp nhất ở lag 0,05–0,10 s. Điểm gãy ở 0,05 s vì đó là chênh trễ LiDAR–radar. Lag 0 làm số đo LiDAR bị bỏ. Lag lớn làm RMSE tăng dần. Dùng giờ đến gây lệch khoảng 1,1 m.

| Split | Thời gian | Lag (s) | RMSE (m) | NIS trong dải | HOTA | MOTA | Số đo bỏ |
|---|---|---:|---:|---:|---:|---:|---:|
| tuning | timestamp | 0,00 | 0,612 | 0,964 | 0,722 | 0,863 | 0 |
| tuning | timestamp | 0,05 | 0,615 | 0,964 | 0,713 | 0,832 | 0 |
| tuning | timestamp | **0,10** | **0,595** | 0,962 | 0,712 | 0,816 | 0 |
| tuning | timestamp | 0,15 | 0,615 | 0,962 | 0,704 | 0,815 | 0 |
| tuning | timestamp | 0,25 | 0,631 | 0,962 | 0,690 | 0,801 | 0 |
| tuning | timestamp | 0,40 | 0,659 | 0,962 | 0,669 | 0,787 | 0 |
| tuning | giờ đến | 0,15 | 0,644 | 0,963 | 0,672 | 0,835 | 0 |
| eval (có lỗi ẩn, chưa sửa) | timestamp | 0,10 | 0,897 | 0,954 | 0,558 | 0,593 | 0 |

Tiêu chí chọn là RMSE vị trí trung bình trên tuning, cho lag 0,10 s. Nếu chọn theo HOTA hoặc MOTA thì lag 0 thắng.

**Phép tính v·Δt và số đo bị bỏ**

- LiDAR và radar chênh trễ 0,10 − 0,05 = 0,05 s. Ở 11 m/s, ego đi 11 × 0,05 = **0,55 m** trong lúc đó.
- Tuy vậy **không số đo nào bị bỏ, kể cả ở lag 0**. Runner chạy theo bước 0,05 s, đúng bằng độ chênh. Khi LiDAR tới, tracker đang ở đúng timestamp của radar cùng thời điểm chụp, nên số đo LiDAR không cũ hơn tracker. Tôi ghi lại thứ tự xử lý trên seed tuning T0 để kiểm: lag 0 và 0,05 có cùng chuỗi quét (radar rồi LiDAR ở 1,00 s); từ lag 0,10 thì LiDAR đứng trước radar.
- Dùng giờ đến với LiDAR trễ Δt = 0,10 s, ego đi 11 × 0,10 = 1,1 m. Số đo nằm trong hệ ego nên sai số thế giới là (v_ego − v_mục tiêu)·Δt. Tốc độ tương đối dọc trung bình trên seed T0 là 1,70 m/s, cho khoảng **0,17 m**; xe vượt chênh 7,5 m/s thì 0,75 m.

**Đối chiếu dự đoán**

- *Đúng:* lag tốt nhất là 0,10 s và RMSE tăng dần tới 0,659 m ở 0,40 s do ngoại suy xa hơn. Giờ đến tệ hơn timestamp ở cùng lag 0,15 s.
- *Sai:* không có điểm gãy ở 0,05 s. Trễ chênh nằm trọn trong một bước của runner nên cơ chế bỏ số đo không xảy ra.
- *Sai:* mức hại của giờ đến chỉ là 0,644 so với 0,615 m, vì tôi dùng vận tốc tuyệt đối thay cho vận tốc tương đối. NEES trong dải cho thấy rõ hơn: 0,514 so với 0,717.

## B · Quỹ đạo và quyết định

**Dự đoán** (ghi 02:14:17, chạy B xong 02:23:17). Đa mode tốt nhất theo ADE và FDE@6 s, CTRV kém nhất. brier-minFDE cao hơn minFDE. p* tối ưu khoảng 0,3.

| Split | Mô hình | ADE (m) | FDE@1 s | FDE@3 s | FDE@6 s | Miss (FDE@6 s > 2 m) | minFDE | brier-minFDE |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| tuning | CV | 1,324 | 0,618 | 1,216 | 2,246 | 0,343 | 2,246 | 2,246 |
| tuning | CTRV | 2,350 | 0,680 | 1,959 | 4,805 | 0,550 | 4,805 | 4,805 |
| tuning | **Đa mode** | **0,743** | **0,399** | **0,688** | **1,202** | **0,188** | **0,785** | **0,940** |
| eval | CV | 1,576 | 0,858 | 1,464 | 2,528 | 0,403 | 2,528 | 2,528 |
| eval | CTRV | 2,728 | 0,931 | 2,287 | 5,398 | 0,621 | 5,398 | 5,398 |
| eval | **Đa mode** | **1,010** | **0,635** | **0,958** | **1,497** | **0,256** | **0,954** | **1,151** |

ADE và FDE của đa mode tính trên mode có xác suất cao nhất; minFDE chọn mode tốt nhất trong ba. CV và CTRV chỉ có một mode với p = 1, nên ba cột FDE@6 s, minFDE và brier bằng nhau.

**Chi phí cảnh báo của đa mode trên tuning** (4 × bỏ sót + báo giả, trung bình mỗi lượt 36 s):

| p* | Số seed được cảnh báo đúng | Báo giả mỗi lượt | Chi phí |
|---:|---:|---:|---:|
| 0,05 | 4/4 | 13,0 | 13,0 |
| **0,1 (chọn)** | 4/4 | 4,0 | **4,0** |
| 0,2 | 3/4 | 3,0 | **4,0** |
| 0,3 | 1/4 | 3,0 | 6,0 |
| 0,5 | 0/4 | 1,5 | 5,5 |

Trên eval với p* = 0,1: cảnh báo đúng 4/4, báo giả 8,0 mỗi lượt (13,3 lần/phút), chi phí 8,0, thời gian báo trước 0–0,40 s.

- **0,1 và 0,2 hòa chi phí** trên tuning; runner lấy giá trị nhỏ hơn. Hai lựa chọn khác bản chất: 0,1 không bỏ sót, 0,2 bớt một báo giả mỗi lượt nhưng sót một xe ở 1/4 seed. Nếu một lần sót đắt hơn 4 báo giả, 0,1 thắng rõ.
- **ADE tốt không đồng nghĩa phanh tốt.** Đa mode giảm ADE 36 % so với CV trên eval, chủ yếu nhờ bám tâm làn cho những xe *không* đổi làn. Chi phí phanh lại phụ thuộc một sự kiện hiếm là xe cắt làn. Chi phí eval gấp đôi tuning trong khi ADE chỉ tăng 36 %.
- **Báo trước quá ngắn.** Cửa sổ chấm coi cảnh báo tới đúng lúc xâm nhập là đúng, nên "4/4" gồm cả một seed có thời gian báo trước 0 s. Ở 11 m/s, 0,4 s chỉ là 4,4 m.
- **Xác suất chưa được hiệu chỉnh.** Prior 0,8 / 0,1 / 0,1 và σ_vd = 0,4 m/s là số viết tay. Hiệu brier-minFDE − minFDE bằng trung bình (1 − p_best)²: 0,155 trên tuning và 0,197 trên eval, tức mode đúng nhất thường không được gán xác suất gần 1. Số này chưa thay được một biểu đồ hiệu chỉnh. Trong luật này p* là ngưỡng điều chỉnh, không nên đọc là "xác suất cắt làn 10 %".

**Đối chiếu dự đoán.** *Đúng:* thứ hạng mô hình và quan hệ brier/minFDE. *Sai:* p* = 0,3 sót 3/4 seed. Vận tốc ngang chỉ tăng dần khi xe bắt đầu đổi làn, nên xác suất mode đổi làn vượt 0,3 quá muộn.

## C · Chẩn đoán

**Dự đoán** (ghi 02:14:18, chạy C xong 02:26:00). Dropout dễ nhất. Bias LiDAR và radar vượt ngưỡng nhanh. Latency khó nhất, onset muộn. Sau khi bù, NIS về gần 1 và MOTA tăng. Tinh chỉnh τ không tệ hơn τ của GLR.

`diagnose` lúc 02:26:00, commit `a2df8d4`, `reveal` lúc 02:27:19. **Eval**, cấu hình chọn trên tuning là `refine_tau = False`:

| Seed eval | Chẩn đoán | Nhãn | Sai onset (s) | NIS/dof trước → sau | MOTA trước → sau | RMSE trước → sau (m) |
|---|---|---|---:|---:|---:|---:|
| 9705587530158529900 | lidar bias | lidar bias | 0,02 | 0,977 → 0,992 | 0,685 → 0,862 | 0,824 → 0,623 |
| 8439059074453703409 | radar bias | radar bias | 0,00 | 1,109 → 1,029 | 0,288 → 0,915 | 1,110 → 0,529 |
| 12330091026183307516 | lidar bias | lidar bias | 0,05 | 0,980 → 0,981 | 0,618 → 0,798 | 0,664 → 0,613 |
| 7537136016340972831 | camera bias | camera bias | **16,07** | 1,051 → 1,047 | 0,782 → 0,774 | 0,990 → 0,991 |

- **Đúng cảm biến và loại 4/4, nhưng camera sai onset 16 s.** GLR hậu tố lấy điểm cực đại của |Σ nn|²/n. Sai tầm của camera tỉ lệ với khoảng cách, nên thống kê đạt đỉnh muộn. Bản sửa chỉ áp sau giây 25 và vì thế không giúp gì: RMSE và MOTA gần như không đổi.
- **NIS sau cổng không thấy lỗi.** NIS/dof trước khi sửa đã là 0,98–1,11 dù MOTA chỉ 0,288 ở seed radar. Số đo lệch bị cổng χ² loại trước khi vào thống kê, còn số đo lọt cổng thì trông bình thường. Vì vậy chẩn đoán phải dùng innovation bỏ-một-cảm-biến với cổng giám sát rộng (`loo_innovations` trong [scaffold.py](../../src/av/av_lab/scaffold.py)) và GLR trong `diagnose` ([solution.py](../../src/av/av_lab/solution.py)). Bản `diagnose` này không dùng kiểm độ trắng; hàm đó chỉ được cài và qua test.
- **Dropout (seed tuning T2).** Trước và sau giống hệt nhau: RMSE 0,582 m, MOTA 0,875. Không có số đo thì không có gì để bù. Coast tối đa 1,5 s trong khi cửa sổ mất 2,2–3,0 s, nên track sống nhờ hai cảm biến kia. Xe chỉ LiDAR thấy sẽ mất track, và hiệp phương sai nở ra khi coast làm cổng rộng hơn, dễ nhận nhiễu.

**Đối chiếu dự đoán**

- *Đúng:* dropout tìm được ngay (sai onset 0,10 s); bias LiDAR và radar có onset sai không quá 0,05 s; MOTA tăng mạnh ở ba seed eval đó.
- *Sai:* lỗi khó định thời nhất là **camera bias**, không phải latency. Seed latency tuning chỉ sai onset 0,05 s.
- *Sai:* NIS "giảm về gần 1" không xảy ra vì nó đã gần 1 từ đầu.
- *Sai:* tinh chỉnh τ không giảm RMSE trung bình trên tuning (0,616 so với 0,612 m). Ở seed latency, τ̂ = 0,456 s gần giá trị thật 0,50 s hơn τ của GLR (0,313 s) và tăng MOTA từ 0,809 lên 0,853, nhưng cần bộ đệm dài hơn 0,14 s nên ngoại suy xa hơn. Ước lượng đúng hơn không tự động cho RMSE thấp hơn.

## Giới hạn và tái lập

1. **Nhiễu radar mô phỏng so với thực tế.** Radar ở đây có nhiễu Gauss độc lập, tăng nhẹ theo tầm, và clutter Poisson. Radar thật có multipath, mục tiêu ma tương quan theo thời gian, nhiều điểm phản xạ trên một xe và độ phân giải góc hạn chế. Ngưỡng GLR và cổng χ² phải hiệu chỉnh lại trước khi dùng ngoài mô phỏng.
2. **Chỉ một lỗi mỗi lượt, pose ego không nhiễu.** Hai cảm biến cùng lỗi sẽ phá giả định của phương pháp bỏ-một-cảm-biến. Ngưỡng `diagnose` được chỉnh trên seed 7000–7023 (sạch) và 7100–7156 (có lỗi), rồi kiểm trên 45 seed khác (8000–8044) và đúng 45/45. Các seed này vẫn từ cùng một mô phỏng.
3. **Đường thẳng, làn đã biết, kịch bản cố định.** Đa mode được lợi vì bản đồ làn đúng tuyệt đối và CTRV bị thiệt vì không có khúc cua. Thứ hạng ở mục B không suy ra cho đường cong hay nút giao.

**Chạy lại** từ `src/av/`: `python verify.py --mssv 2A202603549 --rerun`. Chỉ cài `requirements.txt`: nếu có SciPy, `chi2_ppf` cho cổng ba chiều hơi khác và số liệu có thể lệch.

## So sánh hai nhánh: sai lệch thời gian ảnh hưởng quỹ đạo dự đoán thế nào

| | Robot (offset chưa biết) | AV (lag biết trước) |
|---|---|---|
| Điều kiện | tuning, không gyro, interpolated, offset 0 → 200 ms | tuning sạch, timestamp, lag 0,10 → 0,40 s |
| Sai số điểm xuất phát | ATE 0,029 → 0,106 m (**×3,7**) | RMSE 0,595 → 0,659 m (**+11 %**) |
| Sau khi xử lý đúng | compensated, 200 ms: 0,027 m | lag 0,10 s: 0,595 m |

Hai dạng sai lệch khác bản chất. **Offset ở Robot là sai timestamp:** bộ lọc đặt số đo vào sai thời điểm, gây sai lệch có hệ thống v·Δt và ω·Δt·r mà hiệp phương sai không biết (NEES trong dải 0,781 → 0,008). **Lag ở AV là thông tin cũ nhưng đúng giờ:** track phải ngoại suy thêm, sai số tăng nhưng hiệp phương sai nở theo (NEES trong dải chỉ 0,723 → 0,695). Khi AV bỏ timestamp và dùng giờ đến, nó mắc đúng kiểu lỗi của Robot và NEES trong dải giảm còn 0,514.

Với quỹ đạo dự đoán, sai vị trí ban đầu được cộng gần như nguyên vẹn vào mọi horizon, còn sai hướng hoặc vận tốc nhân với horizon. Ví dụ ở Robot, ω·Δt = 0,4 × 0,2 = 0,08 rad làm lệch người đi 1,2 m/s khoảng 1,2 × 3 × 0,08 = 0,29 m sau 3 s, nhỏ so với FDE 1,832 m của CV với người đi đều trên eval. Ở AV, lag thêm 0,30 s tương đương dự đoán 6,3 s thay vì 6 s, trong khi FDE@6 s của đa mode trên eval là 1,497 m. Cả hai nhánh chỉ đo FDE ở một thiết lập thời gian đã chốt, nên đoạn này là suy luận từ sai số điểm xuất phát, không phải phép đo FDE theo offset hay lag. Bài học chung: trễ đã biết thì trả giá bằng độ tươi, còn trễ chưa biết phải được ước lượng trước, vì bộ lọc không tự báo rằng nó đang sai.
