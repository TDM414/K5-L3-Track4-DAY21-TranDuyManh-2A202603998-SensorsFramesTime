# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số lắp đặt hình học (extrinsics) giữa LiDAR và camera (lệch góc xoay θ quanh trục thẳng đứng hoặc lệch vị trí tịnh tiến d giữa vị trí khai báo và thực tế). |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch đồng bộ thời gian (độ trễ timestamp τ của LiDAR so với thời điểm đo thật hoặc ghép lệch mốc thời gian với camera) khiến pose robot bị dịch chuyển trong khoảng thời gian lệch đó. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến (d) gây sai số góc chiếu tỉ lệ nghịch với khoảng cách Z ($\Delta u \approx f \cdot d / Z$, vật càng gần lệch càng nhiều); còn lệch xoay (θ) gây sai số pixel gần như không đổi theo Z ($\Delta u \approx f \tan\theta$). |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian (τ) gây sai số vị trí tỉ lệ thuận với vận tốc ($\Delta x \approx v \cdot \tau$ hoặc $\Delta\psi \approx \omega \cdot \tau$): chạy càng nhanh hoặc quay càng nhanh thì điểm chiếu lệch càng nhiều. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 quay tại chỗ 90°/s đo rõ nhất vì góc quay làm mọi điểm (cả ở xa) dịch ngang mạnh trên ảnh ($\Delta u \approx f \tan(\omega\tau)$ không bị suy giảm theo $1/Z$ như khi tịnh tiến). |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất vì sai số tăng chậm (chủ yếu theo sai số tỉ lệ quãng đường/trượt bánh), trong khi tích phân kép gia tốc IMU có bias khiến sai số trôi bậc hai theo $t^2$, còn giữ mẫu GNSS cuối sẽ đứng yên và sai đúng bằng cả quãng đường đi được. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30.00 | [7.174 s, 0.066 s], [12.074 s, 0.067 s] (mất 2 khung đơn lẻ) | — |
| LiDAR | 10.00 | không có | 76.68 |
| odom | 100.00 | không có | 9.85 |
| GNSS | 10.00 | [11.950 s, 3.100 s] (mất tín hiệu ~3 s) | 2052.14 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 21.74, encoder 0.45, giữ mẫu GNSS cuối 45.00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc kế có bias không đổi $b_a$ (cỡ ~0.048 m/s² trên log này). Tích phân lần 1 tạo sai số vận tốc tăng tuyến tính $\Delta v(t) = b_a t$; tích phân lần 2 tạo sai số vị trí tăng bậc hai $\Delta p(t) = \frac{1}{2} b_a t^2$, nên gấp đôi thời gian thì sai số tăng gấp 4 (21.74 m sau 30 s).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch RMS 23.31 px (`du` từ −26.42 đến −21.62 px) | Sai số lắp đặt hình học extrinsics giữa LiDAR và camera (lệch xoay $\theta$ và lệch ngang $d$) | Fit $\Delta u = a + b/Z$ trên đoạn S0 (`fig_cp4_du_vs_Z.png`): so `du` ở cọc gần ($Z=5.72\text{ m}$, $\Delta u = -26.42\text{ px}$) và cọc xa ($Z=29.76\text{ m}$, $\Delta u = -21.62\text{ px}$) để tách phần hằng số ($a \propto \theta$) và phần tỉ lệ $1/Z$ ($b \propto d$) | θ = −1.466°, d = −3.11 cm; RMS tái chiếu trước/sau khi sửa: 23.31 / 0.043 px | Cập nhật `T_B_L` theo quy ước `make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))` và quét lưới tinh chỉnh | Tệp hiệu chuẩn extrinsics (`calib_corrected.json` / `T_B_L`), sau va chạm phải hiệu chuẩn lại trên đoạn đứng yên |
| Khi chạy: lệch 0.126 m ở S1 (8.48 px) và 138.43 px khi quay ở S3 | Độ trễ timestamp $\tau$ của driver LiDAR (`scan_stamp` trễ hơn thời điểm bắt đầu vòng quét thật) và méo trong vòng quét (motion skew) | 1) Đổi tốc độ chạy thẳng: đo độ dịch cọc `world_shift` ở S1 (1.5 m/s) so với S2 (0.75 m/s); 2) Quét hàm cost theo $\tau$ giữa S0 đứng yên và S3 quay 90°/s (`fig_cp5_cost.png`) | τ = 84.25 ms; độ dịch ở S1/S2 = 0.1265 m / 0.0622 m (tỉ số 2.03 ≈ 1.5/0.75); RMS S3 giảm từ 138.43 px xuống 1.12 px | Bù `t_point = scan_stamp − τ + t_rel`, ghép ảnh theo `t_meas`, nội suy pose từ `odom` tại `t_point` và `t_cam` (slide 49), deskew từng tia trong vòng quét | Driver LiDAR (gắn đúng `scan_stamp` phần cứng/PTP thay vì thời điểm nhận), bước nội suy/bù chuyển động trong pipeline nhận thức (`project_center_at_camera_time`, `deskew_scan`) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Camera và LiDAR chỉ quan sát lẫn nhau (cùng nhìn các cọc trong cảnh) mà không có phép đo độc lập nối từng cảm biến trực tiếp về khung đế {B} khi đứng yên; phép chiếu chỉ phụ thuộc tích ${}^C T_L = ({}^B T_C)^{-1} {}^B T_L$. Do đó mọi cặp $({}^B T_L', {}^B T_C')$ giữ nguyên ${}^C T_L$ đều cho cùng sai số tái chiếu, nên lab quy ước cố định ${}^B T_C$ và dồn toàn bộ hiệu chỉnh vào ${}^B T_L$.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Ở `S0`, robot đứng yên nên pose không đổi theo thời gian, làm `curves.S0` phẳng trên toàn dải $[-50, 250]\text{ ms}$ (dao động quanh `0.85–0.96 px`, tại `0 ms` là `0.87 px`, tại `84.25 ms` là `0.93 px`). Ở `S2` (chạy thẳng chậm `0.75 m/s`), sai số vị trí $\Delta x = 0.75 \cdot \Delta\tau$ nhỏ và chủ yếu gây lệch ngang tỷ lệ $1/Z$ nên đáy thoải (`1.73 px` tại `-50 ms` → đáy `~1.28 px` → `1.83 px` tại `250 ms`), khó chốt chính xác $\tau$. Ở `S1` (`1.5 m/s`) đáy rõ hơn (`12.92 px` → `0.99 px` → `20.41 px`). Ở `S3` (quay tại chỗ `90°/s`), sai số góc $\Delta\psi = \omega\Delta\tau$ tác động trực tiếp lên toàn bộ trường nhìn không suy giảm theo $1/Z$, tạo chữ V rất nhọn (`223.60 px` tại `-50 ms` → đáy `1.23 px` quanh `84 ms` → `289.67 px` tại `250 ms`), cho phép định vị $\tau$ chính xác dưới 1 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên chỉ hiệu chuẩn được extrinsics tương đối ${}^C T_L$ ($\theta, d$) vì $\tau$ không làm thay đổi pose khi đứng yên, nên hoàn toàn không đo được $\tau$. Sau va chạm (có thể lệch cả gá lắp cảm biến lẫn rung/lệch đồng bộ), log hiệu chuẩn lại cần tối thiểu: (a) một đoạn đứng yên trước các vật mốc ở nhiều khoảng cách khác nhau để tách $\theta$ và $d$; (b) một đoạn quay tại chỗ (hoặc cua gắt với tốc độ góc cao) để đo $\tau$ sắc nét và một đoạn chạy thẳng để kiểm tra chéo `world_shift` và tỷ lệ $v \cdot \tau$.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 102.0 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 17.75 ms. Giải thích kết quả: khi dùng calib ban đầu chưa sửa sai số xoay $\theta = -1.466^\circ$, trong đoạn S3 robot quay với tốc độ $\omega = 90^\circ/\text{s}$, lệch góc hình học $\theta$ tạo ra độ dịch góc ngang tương đương với một độ trễ thời gian giả $\Delta\tau \approx -\theta/\omega = 1.466^\circ / 90^\circ/\text{s} \approx 16.3\text{ ms}$ (cộng thêm ảnh hưởng nhỏ của lệch tịnh tiến $d = -3.11\text{ cm}$ và các cặp ở S1, S2). Vì vậy `estimate_tau` bị kéo lệch thêm `+17.75 ms` thành `102.0 ms` để "gánh" hộ sai số extrinsics; chỉ sau khi sửa `T_B_L` ở CP4 thì $\tau$ mới trở về đúng `84.25 ms` (khớp với `tau_S1 = 84.35 ms` và `tau_S2 = 82.98 ms` từ `world_shift`).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` (trả `[0.45, -0.3]` thay vì `[0.1, 0.05]`) | Đọc nhầm `K[1, 2]` (cy = 360) để trừ cho `u`, và `K[0, 2]` (cx = 640) để trừ cho `v` (không lộ nếu ảnh vuông $c_x = c_y$) | Sửa thành `(uv[:, 0] - K[0, 2]) / K[0, 0]` và `(uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước` (tịnh tiến trả `(1.0, 2.0)` thay vì `(-1.0, 0.0)`) | Vòng lặp nhân `T @ out` làm đảo ngược thứ tự nhân ma trận (`chain(A, B)` thành `B @ A`) | Đổi thành `out = out @ np.asarray(T, float)` |
| B3 `frames.R_B_from_C` | `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}` (trả `[10., 1., -0.5]` thay vì `[10., -1., -0.5]`, `det = -1`) | Hàng thứ hai ($y_B = -x_C$) bị ghi sai dấu thành `+1.0` thay vì `-1.0` | Đổi hàng thứ hai thành `[-1.0, 0.0, 0.0]` để đảm bảo $y_B = -x_C$ và $\det(R) = +1$ |
| B4 `timing.camera_time` | `AssertionError: ghép theo thời điểm đo, không theo lúc nhận` (trả `[1.03, 2.03]` thay vì `[1.0, 2.0]`) | Trả về `cam["t_recv"]` (trễ truyền 30 ms) thay vì `cam["t_meas"]` (giữa lúc phơi sáng) | Đổi thành `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).
- **Câu 1 (Đúng):** Lệch khi đứng yên ở S0 (`RMS = 23.31 px`) hoàn toàn do sai số extrinsics `T_B_L` ($\theta = -1.466^\circ, d = -3.11\text{ cm}$); sau khi hiệu chuẩn ở CP4, RMS giảm còn `0.043 px`.
- **Câu 2 (Đúng):** Lệch thêm khi chạy là do `scan_stamp` trễ `τ = 84.25 ms` (cùng độ trễ truyền ảnh 30 ms nếu dùng `t_recv`) và méo trong 1 vòng quét 100 ms; khi chưa bù $\tau$, S1 lệch `0.1265 m` (`8.48 px`) và S3 lệch `138.43 px`.
- **Câu 3 (Đúng):** `fig_cp4_du_vs_Z.png` xác nhận phần lệch xoay $a = -20.50\text{ px}$ gần như không đổi theo khoảng cách, còn phần lệch tịnh tiến $d = -3.11\text{ cm}$ làm `du` thay đổi theo $1/Z$ rõ ở cọc gần (`-26.42 px` tại $Z=5.72\text{ m}$ so với `-21.62 px` tại $Z=29.76\text{ m}$). Lưu ý thêm: `classify_offset` xấp xỉ $d \approx -4.25\text{ cm}$ do bỏ qua offset $0.3\text{ m}$ theo trục $x$ giữa LiDAR và camera; `refine_extrinsics` giải chính xác hơn ra `-3.11 cm`.
- **Câu 4 (Đúng):** Ở `tau = 0`, `world_shift` đo được `dx_S1 = 0.1265 m` ở `1.50 m/s` và `dx_S2 = 0.0622 m` ở `0.75 m/s`, tỉ số `2.03` khớp gần đúng tỉ số vận tốc `2.0`.
- **Câu 5 (Đúng):** Đường cost trên `S3` tạo đáy chữ V sắc nét nhất (`223.60 px → 1.23 px → 289.67 px`), trong khi `S2` rất thoải (`1.73 px → 1.28 px → 1.83 px`) và `S0` phẳng (`~0.9 px`).
- **Câu 6 (Đúng):** Trong `outage.npz` (30 s, đi `45.0 m`), encoder sai ít nhất (`0.45 m`), IMU trôi bậc hai (`21.74 m`), còn giữ mẫu GNSS cuối sai toàn bộ quãng đường (`45.00 m`).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.1401 / 0.0167 m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: Deskew đưa từng tia trong cùng một vòng quét (100 ms) về chung một mốc thời gian $t_0$ bằng quỹ đạo odom, nên sửa được độ cong/xoắn hình học của các vật thể tĩnh (như bức tường thẳng trong S3 giảm RMS từ 14.0 cm xuống 1.67 cm) gây ra bởi chuyển động của robot trong lúc LiDAR đang quay quét. Tuy nhiên deskew **không** tự sửa được sai số extrinsics ${}^C T_L$, **không** sửa được độ trễ tổng thể $\tau$ của `scan_stamp` nếu `t0 = scan_stamp − τ` sai (khi đó cả vòng quét vẫn đứng đúng hình nhưng bị dịch sai vị trí trong thế giới), và không sửa được méo của vật thể tự chuyển động (người đi bộ, xe cộ) vì mô hình chỉ bù chuyển động riêng của ego-robot.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Cảnh và phân đoạn lý tưởng:** Log dùng cọc đứng yên có nhãn phân đoạn sẵn và tường phẳng; ngoài thực tế có vật thể chuyển động (người, xe), che khuất động, nhiễu đa đường và sai số phát hiện tâm cọc/bounding box từ detector 2D và thuật toán clustering LiDAR.
- **Odometry gần như chuẩn tuyệt đối:** Log coi odom 100 Hz có nhiễu rất nhỏ (2 mm, 0.03°) và không trượt bánh; robot thật khi quay tại chỗ 90°/s trên nền trơn sẽ trượt bánh mạnh làm odom lệch, khiến hiệu chuẩn $\tau$ và deskew bị nhiễu theo.
- **Camera không biến dạng và rolling shutter:** Ma trận `dist` toàn 0 và camera không có rolling shutter hay biến thiên thời gian phơi sáng; ngoài thực tế cần hiệu chuẩn nội tham số (intrinsics + distortion) tốt trước khi khớp chiếu, nếu không sai số méo ống kính ở rìa ảnh sẽ lẫn vào ước lượng $\theta, d$.
- **Độ trễ cố định:** Mô phỏng giả định $\tau$ và độ trễ nhận ảnh (30 ms) là hằng số cứng; hệ thống thật có jitter mạng/driver, mất đồng bộ đồng hồ (clock drift) giữa các node nếu không có PTP/PPS phần cứng.
