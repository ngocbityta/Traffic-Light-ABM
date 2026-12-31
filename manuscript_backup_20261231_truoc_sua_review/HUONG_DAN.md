# Hướng dẫn cho bản thảo (27/12/2026)

Giới hạn **20 trang**, tính cả tài liệu tham khảo. Sửa trực tiếp các tệp trong `sections/`. Bài đã được sắp lại theo phản biện: dữ liệu và quy tắc "ai đi trước" đứng trước, mô hình đứng sau.

## Còn thiếu gì (chữ đỏ trong PDF)

| Chỗ trong bài | Cần | Ai |
|---|---|---|
| Mục 3.2 | Độ chính xác nhận dạng: P, R, mAP50, mAP50–95; so với đếm tay: N, E, Emc, Ecar, Ehv, W, G; kiểm mẫu: M, Acls, Apair | Phong |
| Mục 3.1 | Đèn được điều khiển thế nào (chương trình cố định, bằng tay, có công an đứng nút không), vì chiều dài xanh đổi theo chu kỳ | Khải |
| Mục 3.2 | Máy quay đặt ở đâu (tòa nhà hay cột) | Khải |
| Mục 5.3.2 và phụ lục trực tuyến S1 | Đọc lại phần quay đầu; bảng "giữ gì, đổi gì" nằm trong `GHI_CHU_PHAN_QUAY_DAU.md` | Duy |
| Trang đầu và phần cuối bài | E-mail tác giả liên hệ, đơn vị, vai trò từng người, DOI của kho dữ liệu | Khải |

## Các mục

| Tệp | Mục |
|---|---|
| `01_introduction`, `02_related_work` | 1, 2 |
| `03_site_data` | 3 Địa điểm và dữ liệu (phần xử lý hình ảnh của Phong ở 3.2) |
| `04_who_first` | 4 Ai đi trước (câu hỏi 1) |
| `05_model`, `03b_uturn` | 5 Mô hình mô phỏng (phần của Duy ở 5.3.2) |
| `06_calval` | 6 Hiệu chỉnh và kiểm tra (câu hỏi 2) |
| `07_experiment` | 7 Thí nghiệm (câu hỏi 3) |
| `08` đến `10` | Thảo luận, kết luận, phần khai báo cuối bài |
| `supplement.tex` | Phụ lục trực tuyến, nộp riêng |

## Số trong bài lấy từ đâu

Mọi con số phụ thuộc dữ liệu viết dưới dạng `\val{Tên}`. Số chưa có thì PDF hiện chữ đỏ. Tệp đọc sau ghi đè tệp đọc trước.

| Tệp | Nội dung |
|---|---|
| `values_moi.tex`, `values_v4.tex` | Số đo từ video, hai giờ |
| `values_tham.tex` | Tham số, công sức hiệu chỉnh, các phép kiểm tra |
| `values_sim4.tex` | Kết quả mô hình, SUMO và thí nghiệm |
| `values_v5.tex` | Số của bản sửa 27/12: các mốc so sánh của quy tắc, ưu tiên tuyệt đối theo từng đoạn video, độ bền, năng lực rẽ trái |

| Tiền tố | Nghĩa |
|---|---|
| `T`, `F`, `W`, `H`, `U` | Video (quy tắc đi trước, giờ 1, giờ 2, kiểm tra quy tắc trên giờ 2, quay đầu) |
| `Q` | Video: mốc so sánh (cặp xe không hề gặp nhau, khe hở, nhóm đối chứng) |
| `K`, `V` | Mô hình trên giờ 1, giờ 2 |
| `B`, `BV` | SUMO trên giờ 1, giờ 2 |
| `X` | Thí nghiệm (mục 7) |
| `Cap`, `Lt` | Năng lực và thời điểm rẽ trái, so với HCM (mục 3.3, 7.4) |
| `Rb`, `Num` | Độ bền và kiểm tra số (mục 7.6) |

## Màu hướng đi, giống nhau ở mọi hình

Rẽ trái cam `#C85200`, đi thẳng xanh dương `#2268A6`, rẽ phải vàng `#C9A400`, quay đầu xanh lá `#2E8B57`.

## Trên Overleaf

Tải cả tệp zip lên thành một dự án mới, chọn `manuscript.tex` làm tệp chính, trình biên dịch pdfLaTeX. `supplement.tex` dịch riêng thành tệp phụ lục. `highlights.txt` và `cover_letter.txt` nộp riêng, không in trong bài.
