# Stretch (ST2 & ST3)

> Ghi chú: `ST1` (`stretch/nuscenes_project.py`) yêu cầu tải bộ dữ liệu ngoài nuScenes v1.0-mini và cài `nuscenes-devkit` + `opencv-python-headless` ngoài `.venv` đã ghim của lab, nên không thực hiện trong môi trường offline/khép kín này. Phần dưới hoàn thành trọn vẹn `ST2` (+5) và `ST3` (+3).

---

## ST2 · Ước lượng $\tau$ bằng cross-correlation không dùng camera

- **Mã nguồn:** `stretch/xcorr_offset.py`
- **Kết quả:** `results/stretch_ST2.json`, `results/fig_stretch_ST2.png`

### Phương pháp
1. Trên mỗi vòng quét LiDAR `s`, trích xuất các điểm tường tĩnh (`label == 0`), dùng SVD tìm hướng tiếp tuyến của tường trong `{L}` (giữ liên tục chiều vector giữa hai vòng liên tiếp) và quy đổi thời điểm hiệu dụng của tường bằng trung bình tuần hoàn `t_rel` (chu kỳ `0,1 s`, tránh nhảy biên `-180° / +180°`).
2. Tính tốc độ quay của robot từ LiDAR: $\omega_{\text{LiDAR}}(t_{\text{mid}}) = -\Delta\alpha_{\text{tường}} / \Delta t_{\text{eff}}$.
3. Quét $\tau \in [-50, 250]\text{ ms}$ (bước `0,25 ms`) tìm độ dịch làm $\omega_{\text{LiDAR}}(t)$ khớp $\omega_{\text{odom}}(t - \tau)$ nhất trên cùng tập 207 mẫu hợp lệ.

### Số đo trên log `2A202603998`
| Phương pháp | $\tau$ ước lượng (ms) | Chỉ số khớp | Chênh so với CP5 (`84.25 ms`) |
|---|---|---|---|
| Cross-correlation cực đại (Pearson $r$) | **84.00** | $r = 0.99343$ | **−0.25 ms** |
| RMSE tốc độ quay cực tiểu | **84.00** | $\text{RMSE} = 0.0691\text{ rad/s}$ | **−0.25 ms** |

### Vì sao cách này chỉ dùng được khi robot quay
- Khi robot đứng yên (`S0`) hoặc chạy thẳng (`S1`, `S2`), $\omega(t) \equiv 0$, tín hiệu tốc độ quay bị triệt tiêu (chỉ còn nhiễu đo của tường), nên mọi phép dịch thời gian $\tau$ đều cho $\omega_{\text{odom}}(t - \tau) \approx 0$ và không phân biệt được độ trễ.
- Chỉ khi có chuyển động quay (như đoạn `S3` quay $90^\circ/\text{s}$ và các đoạn tăng/giảm tốc góc quanh $t = 17\text{ s}$ và $21\text{ s}$), $\omega(t)$ mới có biến thiên rõ rệt để khóa pha giữa LiDAR và odometry chính xác dưới 1 ms.

---

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

- **Mã nguồn:** `stretch/calib_coverage.py`
- **Kết quả:** `results/stretch_ST3.json`, `results/fig_stretch_ST3.png`

### Thiết lập mô phỏng
- Camera chuẩn $1280 \times 720$, nội tham số thật $f_x = f_y = 800\text{ px}$, $(c_x, c_y) = (640, 360)$.
- Bàn cờ phẳng $8 \times 6$ ô vuông `0.06 m`, `12` góc chụp/lượt, nhiễu pixel $\mathcal{N}(0, 0.5^2)\text{ px}$, lặp `10` lần Monte Carlo cho hai cấu hình chụp:
  1. `center_only`: các góc bàn cờ chỉ nằm gọn ở vùng trung tâm `[440..840] × [220..500]` px và ít nghiêng.
  2. `full_coverage`: bàn cờ phủ đều toàn ảnh (ra sát biên và các góc), góc nghiêng $\pm 0.55\text{ rad}$ và đa dạng khoảng cách $Z \in [0.95, 2.40]\text{ m}$.
- Tối ưu đồng thời $(f_x, f_y, c_x, c_y)$ và $12$ tư thế bằng Levenberg–Marquardt từ giá trị khởi tạo lệch (`-60 px` ở tiêu cự).

### So sánh kết quả (trung bình 10 lượt)
| Chế độ chụp | RMS tái chiếu TB (px) | Sai số $|\Delta f|$ TB (px) | Sai số $|\Delta f|$ tối đa (px) | Độ lệch chuẩn $f_x$ (px) |
|---|---|---|---|---|
| `center_only` (giữa ảnh) | **0.686** | **104.36** | **242.94** | 129.26 |
| `full_coverage` (phủ đều) | **0.685** | **7.05** | **21.14** | 8.86 |

### Kết luận
- Cả hai cách chụp đều đạt RMS tái chiếu gần bằng đúng sàn nhiễu đo ($\approx 0.685\text{ px}$), nên chỉ nhìn vào RMS tái chiếu sẽ lầm tưởng hai bộ tham số tốt ngang nhau.
- Khi bàn cờ chỉ nằm ở giữa ảnh với ít phối cảnh, sự nhập nhằng giữa tiêu cự $f$ và khoảng cách $Z$ ($u \approx f X / Z + c_x$) không được phá vỡ: optimizer tăng/giảm $f$ hàng trăm pixel rồi bù bằng cách kéo $t_z$ của bàn cờ theo, giữ nguyên điểm ảnh nhưng làm sai lệch $f$ trung bình **104.36 px** (gấp ~15 lần so với **7.05 px** khi phủ đều cả ảnh).
