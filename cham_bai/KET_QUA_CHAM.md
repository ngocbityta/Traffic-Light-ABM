# Kết quả chấm lại bằng công cụ (31/12/2026)

Bài chấm: `bai_MOI.pdf` (trùng `manuscript/manuscript.pdf`, 20 trang). Kết quả gốc của từng tool nằm ở `chay_tool/`. Bản chấm đóng vai trước đó: `KET_QUA_CHAM_dong_vai.md`.

## Chạy như thế nào

- Model cho mọi tool: Claude Opus, không phải model mặc định của chúng.
- Mỗi lượt là một phiên Claude sạch, không biết lịch sử sửa bài hay điểm cũ.
- **Sakana, AgentLab, PaperSpine:** prompt lấy từ repo, không chạy chương trình gốc.
- **AgentReview:** prompt lấy từ repo, luồng review → phản hồi → sửa điểm → area chair do mình viết lại.
- **DeepReviewer-v2:** chương trình gốc (bộ đọc PDF local, tìm bài qua OpenAlex, bật kiểm tra trước khi nộp).
- **CycleReviewer:** chưa chạy model thật. Dòng "prompt CycleReviewer" chỉ mượn prompt.
- Đa số phiếu viết cho hội nghị ML, không phải tạp chí giao thông.

## Điểm

| Công cụ | Thang | Điểm lần này | Đóng vai trước đó |
|---|---|---|---|
| Sakana AI | 1–10 | **3, Reject** (Soundness 2, Presentation 2, Contribution 2, thang 1–4) | 6 |
| AgentLab, 3 reviewer | 1–10 | **4 / 4 / 4, Reject** | 6 / 5 / 6 |
| AgentReview, 3 reviewer + area chair | 1–10 | **5 / 5 / 5, area chair 5, nghiêng reject** (sau phản hồi vẫn 5) | 6 / 5 / 5 |
| Prompt CycleReviewer, 4 reviewer | 1–10 | **6 / 5 / 5 / 6**, chia đôi: sửa lớn / nộp lại | 6 |
| DeepReviewer-v2 (chương trình gốc) | /10 | **5,5**; mục tiêu sau sửa 7,0–8,0; 42 ghi chú trên PDF | 6,0 |
| PaperSpine, 3 reviewer | không cho điểm | 0 CRITICAL; MAJOR: bằng chứng 13, phương pháp 9, văn phong 9 (có trùng nhau) | 0 CRITICAL, 8 MAJOR |

Điểm thấp hơn lần đóng vai. Hai lần khác nhau cả prompt, cách chạy lẫn người chấm, nên không kết luận được riêng phần nào do lần trước thiên vị. Các tool dùng chung một model, nên việc chúng đồng ý với nhau không phải là nhiều ý kiến độc lập.

## Lỗi nhiều tool cùng nêu

Số liệu trong các mục này mình đã đối chiếu với PDF, riêng con số 25/27 lấy từ lần kiểm tra trước.

1. **"Over nine of ten" mạnh hơn bằng chứng** (tr. 1, 6, 7). Chỉ riêng lead đã đoán đúng 88,4% các cặp chưa từng gặp nhau, so với 90,6% cặp thật. Mốc đo 3,5 s phụ thuộc vào kết quả; đo ở 12 m trước điểm cắt còn 81,6% (chỉ dùng thời gian đến của xe đi thẳng: 75,3%), đo ở 6,5 s còn 77,3%. Câu "ai đến trước đi trước" theo nghĩa đen đúng 82,3%. **Mới so với lần trước.**
   *Sửa:* đưa các con số này và bằng chứng về khoảng cách/cặp kề nhau (85,5% so với 58,2%) lên tóm tắt.
2. **Giờ 2 không phân biệt được với việc chép lại giờ 1.** 25/27 tiêu chí ngoài lưu lượng cho cả hai.
   *Sửa:* kiểm tra mù trên video 15:30–17:30.
3. **Con số 1,0 → 10,5 s dùng tham số chỉnh cho luật của mình.** Hiệu chỉnh riêng thì giờ 1 còn 4,2 s (chưa chỉnh: 8,1 s). Bản ưu tiên theo luật còn tắt thêm ngoại lệ (iii) (tr. 9), nên chữ "chỉ đổi luật" chưa chính xác.
4. **Mô phỏng chưa tái hiện đúng hành vi.** Phanh gấp khi nhường 9,4% so với 3,3%; dừng nhường 2,4% so với 0,7% (tr. 12). Hồi quy lại trên quỹ đạo mô phỏng cho hệ số lệch xa: γs 0,29 so với 2,76, γc −0,59 so với −1,96 (tr. 6).
5. **So sánh chưa cân sức:** khoảng 2.000 lượt cộng 34 lần đánh giá và kiểm tra cấu trúc, so với tối đa 96 lần của SUMO.
6. **31 tiêu chí phân biệt kém:** bỏ β0 hoặc bỏ vài cơ chế vẫn đạt gần như cũ; 13 tiêu chí thêm sau khi xem giờ 1.
7. **Phạm vi hẹp:** một nút giao, hai giờ liền nhau; 46 tham số hiệu chỉnh, 93 hằng số đặt tay.
8. **Chưa đo sai số vị trí,** trong khi lợi thế 0,69 s phụ thuộc trực tiếp vào nó.
9. **Bằng chứng kẹt xe khi tăng nhu cầu mỏng:** 2 seed mỗi clip, chưa chạy với bộ tham số đã chỉnh.
10. **"Transferring cleanly" (tr. 19) nói quá:** trên đường cắt, β0 đổi dấu và lợi thế còn 0,05 s.
11. **Bài quá dày, code và dữ liệu chỉ cấp khi được yêu cầu.**

## Lỗi chỉ PaperSpine nêu, mình đã kiểm tra

- **"calibrated alike" trong tóm tắt (tr. 1) mâu thuẫn với mục 6.4 (tr. 12),** nơi ghi ngân sách tìm tham số khác nhau và chỉ mô hình của mình được kiểm tra cấu trúc.
  *Sửa:* bỏ "alike"; ghi là hiệu chỉnh trên cùng giờ, cùng mục tiêu, với ngân sách nhỏ hơn.
- **So với HCM giả định một làn rẽ trái (tr. 5, chú thích 1),** trong khi tr. 3 nói xe máy rẽ từ làn BRT còn ô tô rẽ từ làn hỗn hợp trong cùng. Vậy các tỉ số 1,36× và 1,91× (tr. 17) có thể một phần do giả định làn.
  *Sửa:* giải thích vì sao chọn một làn, hoặc tính lại.

Báo cáo đầy đủ của DeepReviewer-v2: `chay_tool/deepreviewer_goc/jobs/15c8ae21-2ff3-4dba-8aa5-0895bbfa41c6/final_report.pdf`. Nó cũng xếp lỗi 1 và 2 là nghiêm trọng nhất và nêu "calibrated alike".

## Nên làm theo thứ tự

1. Sửa câu chữ, không cần chạy thêm: "calibrated alike", rồi lỗi 1, 2, 3, 10 trong tóm tắt và kết luận.
2. Chạy thêm ít: bỏ riêng ngoại lệ (iii); chạy tăng nhu cầu với bộ đã chỉnh; thêm seed.
3. Kiểm tra mù trên video 15:30–17:30. Đây là việc được nhắc nhiều nhất.
4. Đo sai số vị trí và đưa code, tham số lên Zenodo.
