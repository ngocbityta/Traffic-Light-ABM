# Chấm vòng 6 (30/12/2026): sau khi điền số đánh giá detector

5 agent độc lập, cùng rubric và câu lệnh như vòng 5. Cùng một mô hình ngôn ngữ đóng vai: điểm và xác suất chỉ để tham khảo.

| Rubric | Trước khi sửa | Vòng 5 | Vòng 6 | P(được nhận) vòng 6 |
|---|---|---|---|---|
| PaperSpine | 5,3 | 5,5 | 6,5 | ~60% |
| AgentLaboratory | 4,3 | 5,3 | 5,9 | ~55% |
| AgentReview | 5,0 | 5,0 | 5,5 | ~55% |
| DeepReviewer-v2 | 5,8 | 6,0 | 6,0 | ~60% |
| Researcher | 4,0 | 5,3 | 5,5 | ~50% |
| **Trung bình** | **4,9** | **5,4** | **5,9** | **~56%** |

Cả 5: major revision. Bản vòng 6 chỉ khác vòng 5 ở câu số detector và 2 câu sửa theo bảng phụ lục, nên phần lớn mức tăng 5,4 -> 5,9 có thể là dao động giữa các lượt chấm (xác suất 55% -> 56%). Sau vòng 6 sửa thêm 1 chỗ trong Supplement S4 ("in the repository" -> "available on request").

## Sửa chữ còn làm được
- Abstract: nêu baseline chép giờ 1 đạt 25/27 tiêu chí ngoài lưu lượng; nêu mốc 3,5 s và 81,6% ở mốc 12 m.
- Head start 0,69 s chỉ đúng trên LVL (HDT 0,05 s; U-turn 0,00 s).
- "overhead" -> "elevated oblique" (camera nghiêng 38,5 độ).
- Mô tả detector: chỉ số trên 6 lớp gốc, bài dùng 3 lớp; chưa nói 30 ảnh test độc lập với ảnh train.
- Lập thứ tự thời gian việc dùng giờ 2 và thêm tiêu chí; bỏ lời kể lịch sử bản nháp.

## Cần thí nghiệm / dữ liệu mới
- Test mù 15:30-17:30; SUMO hiệu chỉnh với ngân sách tương đương; strict priority hiệu chỉnh riêng / chờ tại vạch; đo sai số vị trí.

## Cần nhóm thực hiện
- Công bố kho mã, lấy DOI rồi thay "on request" (Data availability, Section 5, S4, STRESS).
