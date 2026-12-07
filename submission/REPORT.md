# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

**Lê Hiền Hiếu · L3 Track 4 · MSHV 2A202603940**

## 1. Dự đoán

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Dự đoán extrinsics LiDAR–camera bị lệch. Ở trạng thái đứng yên, độ chênh thời điểm không làm đổi pose. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Dự đoán timestamp LiDAR trễ và làm pose dùng để chiếu tiến xa hơn pose lúc đo. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Dự đoán thành phần dịch ngang biến thiên gần theo `1/Z`. Lệch do yaw gần như giữ nguyên quanh trục quang. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Dự đoán sai lệch dọc đường do timestamp xấp xỉ `v·τ`. Khi giảm một nửa vận tốc thì độ dời gần bằng một nửa. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Chọn S3 vì khi quay, một sai số thời gian nhỏ cũng làm thay đổi hướng quan sát rõ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Chọn encoder nếu bánh bám đường tốt. Bias IMU tích lũy qua hai lần tích phân, còn giữ mẫu GNSS làm vị trí đứng yên trong lúc robot chạy. |

## 2. Cảm biến (CP1)

Dùng nghịch đảo của chu kỳ trung vị để tính tần số. Một khoảng cách giữa hai mẫu được ghi là mất mẫu khi vượt 1,5 lần chu kỳ trung vị. Độ cũ tại mỗi khung ảnh tính từ mẫu gần nhất có timestamp nhỏ hơn hoặc bằng `t_meas`. [Số liệu CP1](../results/cp1_sensors.json)

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| Camera | 30,009 | (9,173 s, 0,0673 s) và (15,507 s, 0,0666 s) | — |
| LiDAR | 10,002 | Không phát hiện | 86,74 |
| Odometry | 100,000 | Không phát hiện | 9,85 |
| GNSS | 10,000 | (11,950 s, 3,100 s) | 2.052,23 |
| IMU | 200,000 | Không phát hiện | — |

Sau 30 s mất GNSS, quãng đường thật là 45 m. Sai số vị trí cuối của IMU, encoder và giữ mẫu cuối GNSS lần lượt là **22,747 m**, **0,621 m** và **45,000 m**. Khi gia tốc có bias hằng `bₐ`, tích phân lần thứ nhất tạo sai số vận tốc `bₐt`, rồi lần thứ hai tạo sai số vị trí `½bₐt²` nếu điều kiện đầu đúng. Tăng thời gian gấp đôi làm sai số do bias tăng gấp bốn. [Đồ thị trôi vị trí](../results/fig_cp1_drift.png)

Ở S0, bias gyro trung bình là −0,01467 rad/s. Góc yaw tích phân trôi −0,06741 rad trong cửa sổ 0,202–4,797 s. Nếu bias giữ nguyên trong 60 s, mức trôi ngoại suy là −50,43°.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên, RMS lệch 10,689 px | Extrinsics có cả lệch yaw và dịch ngang. | Ở S0, tôi khớp `Δu = a + b/Z`. Cọc gần ở 5,68 m lệch +6,53 px, cọc xa ở 29,64 m lệch +12,55 px. `a = +13,84 px`, `b = −41,91 px·m`. | `θ = +0,991°`, `d = −6,059 cm`. RMS giảm từ **10,689 xuống 0,070 px**. [Đồ thị theo độ sâu](../results/fig_cp4_du_vs_Z.png) | Áp `R_mới = Rz(θ)R_cũ` và `t_mới = t_cũ + (0,d,0)` theo quy ước của lab. | Hiệu chuẩn `T_B_L` trong [calib đã sửa](../results/calib_corrected.json). |
| Khi chạy, tâm cọc dịch dọc đường khoảng 0,162 m ở S1 | Timestamp LiDAR trễ so với đầu vòng quét thực. | Với `τ = 0`, S1 chạy 1,500 m/s cho độ dịch +0,1618 m, S2 chạy 0,749 m/s cho +0,0798 m. Tỉ số 2,028 gần với tỉ số vận tốc. Tôi kiểm tra thêm độ nhạy của RMS ở S0 và S3. | `τ = 107,50 ms`. Sau bù, độ dịch còn **+0,00036 m** ở S1 và **−0,00104 m** ở S2. [Đồ thị cost](../results/fig_cp5_cost.png) | Dùng thời điểm đo của camera. Đưa timestamp LiDAR về đầu vòng thực, cộng `t_rel` từng điểm, rồi nội suy pose tại thời điểm của cả hai cảm biến. | Driver gắn timestamp từ đồng hồ đo đã đồng bộ. Pipeline xử lý offset còn dư, nội suy pose và đưa điểm về mốc ảnh. |

Ở log này, phần `b/Z` âm nên nó triệt bớt thành phần yaw dương ở cọc gần. Khi cọc xa hơn, phần triệt giảm và tổng `Δu` tăng dần về `a`. Giá trị `d` âm ứng với dịch sang phải của robot theo quy ước hệ body. [Số liệu CP4](../results/cp4_extrinsics.json)

## 4. Đo được và không đo được

1. Phép chiếu cọc ở S0 dùng tích `T_C_L = inv(T_B_C) @ T_B_L`. Nếu cùng nhân bên trái cả hai extrinsics với một phép biến đổi cứng `G` trong hệ body, `G⁻¹G` triệt tiêu trong tích và pixel giữ nguyên. Vì vậy hiệu chuẩn tĩnh giữa hai cảm biến chỉ ràng buộc `T_C_L`. Tôi cần một mốc gắn với body hoặc phép đo lắp đặt độc lập để quy lỗi riêng cho từng cảm biến. Lab dùng `T_B_C` làm mốc.
2. S0 có 685 cặp chung trên toàn dải τ và RMS chỉ dao động **0,840–0,931 px** vì pose gần cố định, với một phần dao động nhỏ do nhiễu odom. S2 tịnh tiến chậm và chủ yếu theo chiều sâu nên thay đổi tỷ lệ phối cảnh ít, tạo đáy rộng. S1 chạy nhanh hơn, có các cọc gần hơn trong ảnh nên nhạy hơn S2. Trong S3, một thay đổi 20 ms tương ứng khoảng 1,8° ở tốc độ quay 90°/s, làm tia nhìn đổi hướng rõ và cost tăng nhanh. [Số liệu CP5](../results/cp5_time.json) · [Đồ thị S0–S3](../results/fig_cp5_cost.png)
3. Với log đứng yên, tôi dùng cọc ở nhiều độ sâu để ước lượng `T_C_L` theo mô hình hai tham số của lab. τ không quan sát được vì thay timestamp gần như không đổi pose. Sau va chạm, tôi sẽ ghi một đoạn tĩnh có mục tiêu gần và xa, các đoạn chạy thẳng ở ít nhất hai tốc độ và một đoạn quay có đầu vào/ra rõ, với pose bao phủ toàn bộ các thời điểm đo. Tôi sẽ kiểm lại RMS tĩnh, tỉ lệ độ dời theo vận tốc, cost theo τ và RMS tường sau deskew trên log mới.
4. Calib ban đầu cho `tau_initial_calib_ms = 103,00 ms`. Sau sửa extrinsics, τ là **107,50 ms**, chênh lệch ban đầu trừ đã sửa là **−4,50 ms**. Khi dùng calib ban đầu, quét τ đồng thời dịch hình chiếu qua pose nên có thể hấp thụ một phần dư hình học. Dấu và độ lớn của chênh lệch phụ thuộc vào hướng chuyển động và phần dư của log. Tôi hiệu chuẩn trên S0 trước rồi dùng S1–S3 để đo thời gian.

| RMS tái chiếu (px) | τ = 88 ms | τ = 108 ms | τ = 128 ms |
|---|---:|---:|---:|
| S0 · đứng yên | 0,911 | 0,901 | 0,896 |
| S1 · 1,5 m/s | 2,258 | 0,983 | 2,604 |
| S2 · 0,75 m/s | 1,306 | 1,286 | 1,267 |
| S3 · quay tại chỗ | 31,767 | 1,566 | 33,662 |

Ba mốc trên nằm trên lưới thô. S2 đạt đáy 1,252 px tại 122 ms trên lưới đó. Giá trị 107,50 ms là cực tiểu tổng bình phương có trọng số theo số cặp sau bước quét mịn trên S1–S3.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `normalize sai với ảnh 1280×720`. Pixel `(720, 400)` cho `(0,45; −0,30)`, kỳ vọng `(0,10; 0,05)`. | Đảo `cx` với `cy`. Test dùng ảnh vuông với tâm ở giữa có `cx = cy` nên che mất lỗi. | Trừ `K[0,2]` khỏi `u` và `K[1,2]` khỏi `v`, rồi chia theo `fx` và `fy`. |
| B2 `frames.chain` | `chain(A, B) phải bằng A @ B`. Cột tịnh tiến thu được `(1, 2, 0)`, kỳ vọng gần `(-1, 0, 0)`. | Nhân dồn ở bên trái làm đảo thứ tự. | Dùng `out = out @ T` để `chain(A, B)` trả `A @ B`, áp `B` vào điểm trước. |
| B3 `frames.R_B_from_C` | Test đổi trục nhận `(10; 1; −0,5)`, kỳ vọng `(10; −1; −0,5)`. | Trục x phải của camera bị ánh xạ sang trái của body. | Đặt `y_B = −x_C`, đồng thời kiểm tra định thức ma trận xoay bằng +1. |
| B4 `timing.camera_time` | `ghép theo thời điểm đo, không theo lúc nhận`. Test nhận `(1,03; 2,03) s`, kỳ vọng `(1,00; 2,00) s`. | Driver nhận ảnh muộn 30 ms trong ca thử. | Ghép theo `t_meas`, thời điểm giữa phơi sáng. |

Tôi dùng phép chiếu `(1; 0,5; 10) → (720; 400)` và hai mẫu độ sâu mặt đất 12 m, 6 m để đối chiếu CP2. Ở CP3, xoay rồi dịch `(2; 0; 0,5)` thành `(10; 7; 0,5)` và phép nghịch đảo đưa điểm về mốc ban đầu. [Kết quả CP2](../results/cp2_camera.json) · [Kết quả CP3](../results/cp3_frames.json)

## 6. Đối chiếu dự đoán

1. **Đúng.** Sau khi cập nhật extrinsics từ S0, RMS của tâm cọc trung bình giảm từ 10,689 xuống 0,070 px.
2. **Đúng.** Với extrinsics đã sửa, bù τ đưa hai độ dịch cỡ 16,18 cm và 7,98 cm về gần 0. Dấu dương trước bù khớp với việc dùng pose muộn hơn thời điểm đo.
3. **Đúng.** Thành phần dịch ngang khớp với `b/Z`, từ khoảng −7,38 px ở cọc gần đến −1,41 px ở cọc xa. Thành phần yaw xấp xỉ +13,84 px. Vì hai thành phần trái dấu nên độ lệch tổng ở cọc gần nhỏ hơn.
4. **Đúng.** Tỉ số độ dời S1/S2 là 2,028, gần tỉ số tốc độ 1,500/0,749. Ước lượng riêng từ `Δx/v` là 107,89 ms và 106,49 ms.
5. **Đúng.** Trên lưới thô, xê dịch từ 108 ms đến 128 ms làm RMS S3 tăng từ 1,566 lên 33,662 px. RMS S0 gần như giữ nguyên trong cùng khoảng.
6. **Đúng với đoạn đi thẳng mô phỏng.** Encoder sai 0,621 m, thấp hơn IMU tích phân 22,747 m và giữ mẫu GNSS cuối 45,000 m. Nếu bánh trượt, thứ hạng đó có thể đổi.

## 7. Deskew

Trên 32 vòng quét S3, trung vị RMS khoảng cách điểm tường tới đường thẳng giảm từ **0,14052 m** xuống **0,01661 m**, tức giảm khoảng 88,2%. [Số liệu deskew](../results/cp5_deskew.json) · [Hình tường trước và sau deskew](../results/fig_cp5_deskew.png)

Trong một vòng quét, các tia đo ở thời điểm khác nhau nên cùng một mặt tường có thể thành đường cong khi tôi dùng chung một pose. Deskew đưa từng điểm về hệ body tại đầu vòng quét để xử lý chuyển động ego trong vòng. Việc so với ảnh vẫn cần mốc thời gian camera và extrinsics đúng. Vật thể chuyển động độc lập cần mô hình riêng.

## 8. Giới hạn

Log mô phỏng có cọc và tường cố định, bán kính cọc đã biết, nhãn LiDAR và phát hiện camera có sẵn. Trên robot thật, che khuất, phản xạ và nhầm ghép có thể làm tâm bị lệch ngay cả khi calib tốt. Pose odometry trong lab gần chuẩn, còn sai số do trượt bánh hoặc nhiễu định vị trên robot thật có thể lẫn vào ước lượng τ và deskew. Camera mô phỏng dùng pinhole, độ méo bằng 0 và một timestamp giữa phơi sáng. Méo ống kính, rolling shutter, jitter và trôi đồng hồ ngoài thực tế có thể cần mô hình theo hàng ảnh hoặc theo thời gian. Các số ở đây đo được với quỹ đạo và mô hình lỗi của log cá nhân. Khi áp dụng lên robot, tôi sẽ đo lại trên mục tiêu tĩnh và các đoạn chạy có kích thích chuyển động đủ rõ.
