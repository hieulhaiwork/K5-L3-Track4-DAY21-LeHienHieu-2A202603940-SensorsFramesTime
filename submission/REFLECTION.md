# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Dùng Codex để đọc đề, phân tích yêu cầu đề bài, hỗ trợ viết mã CP1–CP5 và ST1–ST3. | Trong lượt chạy ST2 đầu, cửa sổ quanh S3 chứa các cặp mà timestamp đã dịch vượt cuối odometry. `ExtrapolationError` chỉ ra thiếu pose. Codex lọc các cặp theo phần dữ liệu có pose hợp lệ trên toàn dải τ để so tương quan trên cùng tập cặp. |

## Việc tốn nhiều thời gian nhất

Phần cần nhiều lượt kiểm tra nhất là tách sai lệch hình học và thời gian. Codex đã hỗ trợ tôi xử lý bước này. Trước hết dùng đoạn tĩnh để hiệu chuẩn vì thay timestamp ở S0 gần như không đổi pose. Sau đó, giữ extrinsics đã sửa khi quét τ trên các đoạn chuyển động và đối chiếu bằng độ dời `Δx/v`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra timestamp của camera và LiDAR bằng cùng một mốc đồng hồ trước. Cụ thể, tôi sẽ ghi timestamp đo, timestamp nhận và độ trễ của chúng trong một đoạn đứng yên rồi quay. Việc này giúp tôi biết timestamp nào cần dùng khi ghép ảnh với điểm LiDAR và hai stream có đủ pose để nội suy hay không.
