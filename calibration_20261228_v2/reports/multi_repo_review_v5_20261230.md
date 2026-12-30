# Chấm vòng 5 (30/12/2026): sau khi điền số, sửa chữ và cắt còn 20 trang

5 agent độc lập, cùng rubric như vòng 4. Cùng một mô hình ngôn ngữ đóng vai, rubric gốc viết cho hội nghị ML: điểm và xác suất chỉ để tham khảo.

| Rubric | Vòng 4 (nguyên trạng) | Vòng 4 (giả định đã điền + sửa chữ) | Vòng 5 | P(được nhận) vòng 5 |
|---|---|---|---|---|
| PaperSpine | 5,3 | 6,0 | 5,5 | ~50% |
| AgentLaboratory | 4,3 | 5,0 | 5,3 | ~55% |
| AgentReview | 5,0 | 5,5 | 5,0 | ~55% |
| DeepReviewer-v2 | 5,8 | 6,3 | 6,0 | ~65% |
| Researcher | 4,0 | 5,5 | 5,3 | ~50% |
| **Trung bình** | **4,9** | **5,7** | **5,4** | **~55%** |

Cả 5: major revision. Sau vòng chấm đã sửa thêm 2 câu lệch bảng phụ lục (quét horizon H; "earlier gridlock" -> "more frequent gridlock"); điểm trên chấm bản trước hai sửa này.

## Vấn đề lặp lại ở nhiều agent
1. (5/5) Kiểm định giờ 2: chép số giờ 1 đạt 25/27 tiêu chí ngoài lưu lượng, bằng mô hình; phần hơn đến từ lưu lượng (đầu vào); giờ 2 không mù. Cần: nêu ngay ở Abstract (sửa chữ) và test mù 15:30-17:30 (thí nghiệm).
2. (5/5) SUMO được hiệu chỉnh ít hơn (32 lượt cho 41 tham số, so với ~2.000 LHS + chỉnh cấu trúc). Cần: ngân sách tương đương; bỏ "cannot" ở Conclusions.
3. (5/5) Phản thực strict priority: không hiệu chỉnh lại; standing mô hình 0,8 s so video 1,6 s. Cần: biến thể gap-acceptance / chờ tại vạch.
4. (4/5) "Hơn 9/10" dùng mốc thời gian phụ thuộc kết cục; mốc 12 m chỉ 81,6%; cặp chưa từng gặp 88,4%.
5. (4/5) Chưa đo sai số vị trí.
6. (4/5) Chưa công bố kho mã / DOI.
7. (3/5) Một nút giao, hai giờ: thu hẹp khuyến nghị.
8. (3/5) Giọng "nhật ký phát triển" và quá dày số ở §3.2, §6.

## Chưa kiểm chứng
- Gợi ý bổ sung Ma, Sun & Wang (2017, TR-C) vào Related work (agent DeepReviewer tìm trên web).
