# Bonus Day 21 · Lê Hiền Hiếu · 2A202603940

## ST1 · Bù chuyển động ego trên nuScenes-mini

Tôi lấy keyframe ở giữa mỗi scene trong 10 scene của v1.0-mini. Với cùng một điểm `LIDAR_TOP`, lần chiếu (a) dùng chung ego-pose tại thời điểm LiDAR cho cả hai cảm biến, nên chỉ còn chuỗi extrinsics `T_C_B @ T_B_L`. Lần chiếu (b) dùng `T_C_B @ inv(T_W_B_camera) @ T_W_B_lidar @ T_B_L`. Sau khi chiếu bằng `K` của `CAM_FRONT`, tôi tính `‖uv_b − uv_a‖₂` trên cùng các điểm có độ sâu dương và nằm trong biên ảnh ở cả hai lần chiếu. Tôi lấy tốc độ từ chênh vị trí ego theo phương ngang chia thời gian giữa hai lần đo LiDAR liền kề quanh keyframe. [Schema chính thức của nuScenes](https://github.com/nutonomy/nuscenes-devkit/blob/master/docs/schema_nuscenes.md)

| Scene | Tốc độ (m/s) | Camera − LiDAR (ms) | Điểm chung | Trung vị độ dịch (px) |
|---|---:|---:|---:|---:|
| scene-0061 | 4,383 | −36,222 | 3.049 | 11,729 |
| scene-0103 | 2,432 | −35,616 | 2.950 | 2,814 |
| scene-0553 | 0,000 | −34,615 | 2.306 | 0,040 |
| scene-0655 | 7,777 | −35,240 | 2.622 | 9,436 |
| scene-0757 | 0,008 | −37,212 | 3.161 | 0,229 |
| scene-0796 | 12,034 | −34,988 | 2.874 | 15,682 |
| scene-0916 | 4,835 | −33,872 | 2.848 | 8,805 |
| scene-1077 | 12,956 | −35,673 | 2.649 | 20,368 |
| scene-1094 | 6,971 | −37,269 | 2.622 | 12,144 |
| scene-1100 | 0,020 | −36,076 | 3.323 | 0,693 |

Trung vị của 10 trung vị là **9,120 px**. Ở scene-0553, xe gần đứng yên và chênh lệch chỉ 0,040 px. Ở scene-1077, tốc độ gần 13 m/s và chênh lệch là 20,368 px. Độ dịch giữa các scene còn phụ thuộc góc quay, độ sâu của điểm, hướng dịch và chênh timestamp. Tôi đo chênh lệch giữa hai phép chiếu tại cùng chỉ số điểm LiDAR. Độ chính xác căn chỉnh với vật thể trong ảnh cần thêm nhãn đối chiếu, đặc biệt khi vật thể tự chuyển động. [Số liệu ST1](../results/stretch_ST1.json) · [Mức dịch theo tốc độ xe](../results/stretch_ST1_speed.png)

Tôi đọc trực tiếp các bảng metadata và tệp điểm theo định dạng nuScenes. Các ảnh phủ điểm trước và sau bù được xuất để xem cục bộ trong `.work/ST1-overlays/`. [Mã ST1](../stretch/nuscenes_project.py)

## ST2 · Ước lượng τ từ LiDAR và odometry

Tôi ghép tâm của cùng một cọc qua hai vòng quét LiDAR liên tiếp, rồi tính bearing `atan2(y, x)` tại mỗi lần đo. Robot quay ngược với hướng biến thiên bearing của cọc tĩnh. Tôi lấy sai phân góc theo cung ngắn nhất, đổi dấu và chia cho khoảng giữa hai lần đo. Với mỗi τ thử, tôi dùng pose odometry ở hai đầu cửa sổ đã trừ τ để tính tốc độ yaw trung bình tương ứng. Quét −50–250 ms với bước 0,25 ms và tối đa hóa tương quan Pearson trên cùng 261 cặp có pose hợp lệ. Dữ liệu ảnh chỉ xuất hiện ở bước đối chiếu cuối với kết quả CP5.

| Phép đo | Giá trị |
|---|---:|
| τ bằng tương quan LiDAR–odom | 106,75 ms |
| τ từ tái chiếu ở CP5 | 107,50 ms |
| Chênh lệch ST2 trừ CP5 | −0,75 ms |
| Tương quan tại τ = 0 | 0,95502 |
| Tương quan cực đại | 0,99866 |

Pha bắt đầu và giảm tốc quay tạo biến thiên yaw-rate để nhận ra độ dịch. Khi đứng yên, chạy thẳng hoặc chỉ quan sát phần quay đều dài với yaw-rate gần hằng, tương quan ít thông tin để định vị độ trễ. Chuyển động tịnh tiến cũng làm bearing đổi theo thị sai, nên giả thiết của phép đo tốt nhất trong cửa sổ quay tại chỗ. [Số liệu ST2](../results/stretch_ST2.json) · [Tín hiệu và đường tương quan](../results/stretch_ST2_xcorr.png)

Trong kiểm tra đối chứng, tăng timestamp LiDAR thêm 20 ms làm kết quả chuyển từ 106,75 lên 126,50 ms. Mức tăng 19,75 ms kiểm tra đúng chiều và gần đúng độ lớn của độ trễ thêm vào.

## ST3 · Độ phủ ảnh và sai số tiêu cự

Tôi mô phỏng 24 cặp phép hiệu chuẩn, mỗi phép có 12 ảnh và 54 góc bàn cờ. Kích thước ảnh là 1.280 × 720 px, ô cờ 35 mm, `fₓ = 800 px`, `fᵧ = 820 px` và độ lệch chuẩn nhiễu góc theo mỗi trục là 0,30 px. Trong mỗi cặp, hai cách chụp dùng cùng độ sâu, góc nghiêng tương đối với tia nhìn và mẫu nhiễu. Tôi chỉ thay vị trí tâm bàn cờ, từ vùng giữa sang lưới 4 × 3 trên ảnh. Cả hai dùng cùng khởi tạo từ FOV ngang danh định 70° và cùng mô hình hai hệ số méo xuyên tâm của OpenCV.

| Cách chụp | Độ phủ bao lồi các góc | RMS tái chiếu (px) | Sai số tuyệt đối `fₓ` (px) | Sai số tuyệt đối `fᵧ` (px) |
|---|---:|---:|---:|---:|
| Tập trung ở giữa | 4,46% | 0,4080 | 10,86 | 10,79 |
| Phủ đều ảnh | 62,51% | 0,4087 | 4,16 | 4,25 |

Các giá trị là trung vị trên 24 lần chạy mỗi cách. Hai RMS chỉ chênh khoảng 0,0006 px, trong khi sai số `fₓ` giảm khoảng 62% với cách phủ đều. Khi chỉ nhìn ở gần tâm, nhiều tổ hợp tiêu cự, méo kính và pose của bàn cờ có thể giải thích các góc đã đo với RMS gần nhau. Góc ở nhiều vị trí và nhiều bán kính ảnh ràng buộc thêm các tham số. [Số liệu ST3](../results/stretch_ST3.json) · [Độ phủ và sai số theo từng lần](../results/stretch_ST3_coverage.png)

Phủ đều cho sai số `fₓ` thấp hơn trong 13/24 cặp. Một lần phủ đều có sai số 72,58 px và RMS 0,4866 px, nên kết luận giảm sai số ở đây áp dụng cho trung vị của thí nghiệm. Trong lượt đối chứng không có nhiễu góc, phép hiệu chuẩn phủ đều khôi phục cả `fₓ` và `fᵧ` với sai số dưới 0,01 px.

## Chạy lại từ thư mục gốc

ST1 cần thư mục chứa `v1.0-mini/` và dữ liệu khung chính `samples/LIDAR_TOP/`, `samples/CAM_FRONT/`. ST2 dùng log cá nhân và `results/cp5_time.json` từ `python run.py all`. ST3 dùng OpenCV 5.1.0 trong lần chạy này.

```powershell
python -m stretch.nuscenes_project --dataroot .work/nuscenes --overlays .work/ST1-overlays
python -m stretch.xcorr_offset
python -m stretch.calib_coverage
```
