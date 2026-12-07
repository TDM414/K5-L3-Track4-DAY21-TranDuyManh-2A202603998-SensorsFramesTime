# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini 4 Hydrogen) | Hỗ trợ triển khai 21 TODO trong `starter/*.py`, đối chiếu công thức slide (pinhole, $\text{SE}(3)$, nội suy pose, deskew), chạy kiểm thử và tổng hợp số liệu từ `results/` sang `submission/REPORT.md`. | Chưa phát hiện lỗi sinh mã sai trên bộ test vì đã khóa từng bước bằng test đơn vị và kiểm chứng định lượng (chi tiết bên dưới). |

**Kết quả tự kiểm chứng và cách kiểm tra:**
1. **Hàm nghịch đảo cứng `inv_T` và chuỗi biến đổi `lidar_to_camera_T`:** Tự kiểm tra qua `test_inv_T_closed_form` (cấm `np.linalg.inv` bằng monkeypatch), kiểm tra tính trực giao $T^{-1} T = I_4$ (sai số $< 10^{-12}$) và đối chiếu ví dụ slide 36 (`(6; -1; -0.6)` $\to$ `(1.0; 0.3; 5.7)`).
2. **Độc lập kiểm tra $\tau$ giữa 2 phương pháp khác nhau:** So sánh `tau_ms = 84.25 ms` từ `estimate_tau` (tối ưu tái chiếu trên S1–S3) với `tau_S1_ms = 84.35 ms` và `tau_S2_ms = 82.98 ms` suy ra từ độ dịch vị trí `world_shift` ở `tau = 0`; đồng thời chạy `world_shift` lại tại `tau = 84.25 ms` thấy độ dịch dọc x giảm về `0.0005 m` (S1) và `-0.0007 m` (S2), xác nhận không có lỗi dấu hoặc nhầm lẫn quy ước thời gian.
3. **Chạy toàn bộ bộ test (`run.py test`), `evaluate.py` (70.0/70.0 trên log công khai P1, P2) và `run.py all` trên log riêng `2A202603998`.**

## Việc tốn nhiều thời gian nhất

Thiết lập và kiểm chứng chính xác hai chuỗi biến đổi có thời gian khác nhau trong CP5 (`project_center_at_camera_time` đưa điểm từ `{L}(t_point)` $\to$ `{B}` $\to$ `{W}` $\to$ `{B}(t_cam)` $\to$ `{C}` và `deskew_scan` đưa toàn bộ tia về `{B}(t_0)`), đảm bảo unwrap góc `yaw` qua $\pm\pi$ và kiểm soát ngoại suy `odom` khi quét lưới $\tau$.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ phần cứng (PTP/PPS hoặc trigger phần cứng giữa LiDAR, camera và encoder/odometry) và đo trực tiếp độ trễ truyền/phơi sáng từng luồng trước khi thu dữ liệu hiệu chuẩn, vì nếu để jitter hoặc clock drift trôi theo thời gian thì một hằng số $\tau$ tĩnh sẽ không bù hết được khi robot chạy hoặc quay nhanh.
