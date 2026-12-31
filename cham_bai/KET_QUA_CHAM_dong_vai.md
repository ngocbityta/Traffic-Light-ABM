# Kết quả chấm bài theo 6 phiếu review (31/12/2026)

**Không công cụ nào chạy thật.** Claude đọc bài rồi chấm theo phiếu và quy trình gốc của từng công cụ. Lý do: AgentReview, AgentLab và Sakana cần API key; trang DeepReviewer-v2 đang bảo trì và trang CycleReviewer không kết nối được (kiểm tra 22h36 ngày 30/12); PaperSpine chỉ được đọc phần hướng dẫn chấm, không cài. Claude cũng là bên đã sửa bản mới, nên điểm có thể thiên vị; danh sách lỗi đáng tin hơn điểm số.

- Bản cũ: `bai_CU_truoc_baseline.pdf`. Bản mới: `bai_MOI.pdf`. Cả hai dài 20 trang.
- Các lỗi dưới đây đã được đối chiếu với PDF. Số trang là của bản mới.

## Điểm

| Công cụ | Thang | Bản cũ | Bản mới | Ghi chú |
|---|---|---|---|---|
| Sakana AI | 1–10 | 5, Reject | 6, Accept sát ngưỡng | Soundness 2 → 3, Presentation 2 → 2, Contribution 3 → 3 (thang 1–4) |
| AgentLab, 3 reviewer | 1–10 | 5 / 5 / 6 | 6 / 5 / 6 | lần lượt chú trọng thí nghiệm / tầm ảnh hưởng / tính mới |
| AgentReview, 3 reviewer + area chair | 1, 3, 5, 6, 8, 10 | 5 / 5 / 3, reject | 6 / 5 / 5, borderline | điểm trước rebuttal |
| DeepReviewer-v2 | /10 | 5,5 | 6,0 | sau khi sửa các lỗi dưới: 6,5–7,5 |
| CycleReviewer | 1–10 | 5 | 6 | không tìm thấy phiếu gốc, chấm theo kiểu ICLR |
| PaperSpine | không cho điểm | 0 CRITICAL, 9 MAJOR | 0 CRITICAL, 8 MAJOR | |

Điểm tăng nhờ ba thứ mới: SUMO được hiệu chỉnh kỹ hơn (96 thay vì 32 lần đánh giá), có thêm một mô hình 2D, và ưu tiên theo luật đã được hiệu chỉnh riêng. Điểm chưa vượt 6 vì các lỗi 1–3 không sửa được bằng câu chữ.

## Lỗi nặng (MAJOR)

1. **Giờ 2 không phân biệt được mô hình tốt với việc chép lại giờ 1 (tr. 14).** Với 27 tiêu chí không phải lưu lượng, mô hình đạt 25/27, còn lấy nguyên số liệu giờ 1 làm dự báo cũng đạt 25/27. Phần hơn (29 so với 25 trên 31) nằm ở 4 tiêu chí lưu lượng, mà nhu cầu xe là dữ liệu đầu vào. Bài có nói ở tr. 14, nhưng tóm tắt, highlights và kết luận không nhắc.
   *Sửa:* chạy kiểm tra mù trên video 15:30–17:30. Trước mắt thêm một câu vào tóm tắt hoặc kết luận.
2. **Chỉ có một nút giao và hai giờ đầu chiều giống nhau (tr. 18).** Câu cuối tóm tắt lại nói về "such intersections" nói chung.
   *Sửa:* thêm nút khác hoặc giờ cao điểm; nếu không thì thu hẹp câu kết.
3. **Chưa đo sai số vị trí của quỹ đạo (tr. 18, 19).** Kết quả "through vehicles có lợi thế 0,69 s" phụ thuộc trực tiếp vào sai số này, nhất là khi camera nhìn xiên từ một phía.
   *Sửa:* đo vài chục điểm mốc trên mặt đường, rồi báo sai số theo vùng ảnh.
4. **Con số chính 1,0 → 10,5 s dùng tham số chỉnh cho luật của mình (tr. 1, 16).** Khi ưu tiên theo luật có tham số riêng, thời gian đứng chỉ còn 4,2 s ở giờ 1 (chưa chỉnh: 8,1 s) và 6,9 s ở giờ 2. Tóm tắt không nói điều này. Các lần chạy tăng nhu cầu (kẹt 12/18) cũng chưa thử với bộ đã chỉnh.
   *Sửa:* thêm khoảng này vào tóm tắt, và chạy lại phần tăng nhu cầu với bộ đã chỉnh.
5. **Bảng 4 và Hình 4 vẫn dùng SUMO bản yếu (tr. 13, 14).** SUMO tốt nhất chỉ có trong Bảng 5, nên phần so chi tiết nhất đang so với đối thủ yếu hơn.
   *Sửa:* cần `sumo_runner.py` và `sumo_geom.json` để xuất số từng dòng.
6. **So sánh chưa cân sức (tr. 11, 12, 14).** Công sức tìm tham số khác nhau: mô hình của mình khoảng 2.000 lượt cộng 34 lần đánh giá, mô hình 2D 1.000 lượt, SUMO 96 lần đánh giá (mỗi lần 3 clip). Mô hình 2D dùng luật của mình và phần mở rộng do mình viết. Điểm giờ 2 của nó bỏ ra 3/16 lượt bị kẹt, tức là đang có lợi cho nó. Bài đã nói rõ các điểm này, nhưng reviewer vẫn sẽ hỏi.
7. **Bộ 31 tiêu chí do nhóm tự đặt (tr. 13).** 13 tiêu chí được thêm sau khi xem giờ 1, và chỉ 7 tiêu chí đo trực tiếp việc nhường nhau.
   *Sửa:* báo riêng kết quả của 18 tiêu chí đặt từ đầu và của 7 tiêu chí tương tác, cho cả bốn mô hình.
8. **Code và dữ liệu chỉ cung cấp khi được yêu cầu (tr. 8, 19).** Mô hình có 46 tham số hiệu chỉnh và 93 hằng số đặt tay, nên người đọc không tự lặp lại được.
   *Sửa:* đưa code, tham số và bảng các cặp xe lên Zenodo; video gốc vẫn giữ kín.

Bản cũ có thêm một lỗi nặng mà bản mới đã sửa: chỉ có một đối thủ, và đối thủ đó được hiệu chỉnh rất ít.

## Lỗi nhẹ (MINOR)

- **Thiếu tài liệu liên quan (tr. 2–3):** Rahmani và cộng sự mô phỏng xe chạy 2D ngay tại nút giao (ITSC 2023, DOI 10.1109/ITSC57777.2023.10422492; bản tiếp theo arXiv 2507.21547). Mới đọc tóm tắt, cần đọc toàn văn trước khi trích.
- **"transferring cleanly" (tr. 19) nói hơi quá:** hằng số của luật và hệ số cho xe đối diện đi chậm đều đổi có ý nghĩa thống kê ở giờ 2 (p = 0,021 và 0,002, tr. 15).
- **"Ranking is invariant" (tr. 14)** mới kiểm với SUMO_cal, chưa kiểm với SUMO_ext và mô hình 2D.
- **Highlight 5** ghi ưu tiên theo luật kẹt 12/18 nhưng không ghi luật của mình cũng kẹt 3/18.
- **Khó đọc (tr. 16, 17):** nhiều đoạn dồn quá nhiều số, nặng nhất là mục 7.4 về năng lực rẽ trái. Nên chuyển bớt sang phụ lục.
- **Câu kể quá trình làm việc (tr. 4):** "updated dataset prior to this calibration" không có nghĩa với người đọc ngoài nhóm.
- **Hình 4** ghi chú giải "SUMO 1.27.1", trong khi chữ ghi SUMO_cal.
- **Không có câu nào về đạo đức nghiên cứu,** dù quay phim người đi đường. Cần xem tạp chí có yêu cầu không.
- **Khai báo dùng AI (tr. 19)** mới nhắc phiếu của Sakana. Cần thêm các phiếu đã dùng ở vòng này.

## Lỗi phát hiện khi chấm và đã sửa trong bản mới

- Mục 7.2 so 4,2 s (4 lần chạy ngẫu nhiên) với 7,8 s (2 lần). Đã chạy lại cho cùng 4 lần: 8,1 s, và J31 là 2,89 thay vì 2,80.
- Mục 7.2 viết rằng hiệu chỉnh lại thì hết kẹt. Kẹt quá hiếm (1/12 lượt, chạy lại thì 0/12) nên không kết luận được; đã bỏ câu này.
- Tóm tắt dài 271 từ, đã rút còn 249. Chưa tra được giới hạn chính thức của tạp chí.

## Nên làm theo thứ tự

1. Sửa câu chữ, không cần chạy thêm: lỗi 1, 2, 4 trong tóm tắt và kết luận, cùng các lỗi nhẹ.
2. Lấy file SUMO để thay Bảng 4 và Hình 4 (lỗi 5).
3. Kiểm tra mù trên video 15:30–17:30 (lỗi 1, 2). Đây là việc nâng điểm nhiều nhất.
4. Đo sai số vị trí (lỗi 3) và đưa code lên Zenodo (lỗi 8).
