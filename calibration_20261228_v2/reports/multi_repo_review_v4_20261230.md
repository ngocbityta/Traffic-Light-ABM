# Chấm vòng 4 (30/12/2026) — bản manuscript.pdf 03:00 ngày 30/12, 22 trang
5 agent độc lập (Claude), không được xem điểm cũ; mỗi agent theo rubric một repo. Điểm và % là phán đoán của mô hình, không phải điểm chính thức của repo hay tạp chí.

| Rubric | Hiện tại | Chỉ điền chỗ trống | P(nhận) sau khi điền |
|---|---|---|---|
| PaperSpine | 5,3 | 6,0 | 40-55% |
| AgentLaboratory | 4,3 | 5,0 | 35-50% |
| AgentReview | 5,0 | 5,5 | 45-60% |
| DeepReviewer-v2 | 5,8 | 6,3 | 50-65% |
| Researcher (CycleReviewer) | 4,0 | 5,5 | 40-55% (gồm sửa chữ) |
| Trung bình | 4,9 | 5,7 | khoảng 40-55% |

## Việc cần làm
A. Trước khi nộp: điền [P] [R] [mAP50] [mAP50-95] [Apair] bằng số đo thật; DOI kho mã; e-mail; cắt còn 20 trang.
B. Sửa chữ: (1) báo chênh lệch tuyệt đối thay cho "gấp 10 lần", nêu nền mô phỏng 0,8 s so với video 1,6 s; (2) hạ claim "không có đặc quyền" (beta0=-2,40; phép ghép cặp hấp thụ ~67%); (3) bỏ "fairly calibrated"; (4) đặt baseline "đoán bằng giờ 1" (25/27) vào bảng chính; (5) bỏ nhãn nội bộ Z6/v2; (6) Fig. 6 caption có "HCM capacity" dotted - kiểm lại hình; (7) Table 1 và 5 lệch lưu lượng NE 4188/4193, SW 3770/3766; (8) định nghĩa yielding detection (trỏ tới 4.3); (9) viết lại câu "Z6 cuts error" ở 6.6 (mean through: SUMO tốt hơn).
C. Phân tích trên dữ liệu có sẵn: độ nhạy cửa sổ encounter 6/10/15 s; lead không dùng quỹ đạo tương lai.
D. Thí nghiệm: strict priority có gap acceptance hiệu chỉnh; SUMO cùng ngân sách; baseline 2D.
E. Dữ liệu mới: test mù 15:30-17:30; nút thứ hai.

Ghi chú: 2 agent nghi Table 2 cột U-turn chép nhầm (beta_g = beta0 = 0,28). Hệ số trong logit_new.json (U_sf0) là 0,275 và 0,279 nên trùng là thật; riêng SE 0,47 chưa kiểm.
