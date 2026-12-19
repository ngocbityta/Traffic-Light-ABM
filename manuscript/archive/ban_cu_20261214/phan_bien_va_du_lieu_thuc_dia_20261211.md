# Phản biện bản thảo và danh mục dữ liệu thực địa cần trích xuất (11/12/2026)

Bản thảo: `manuscript/elsevier/manuscript.tex` (17 trang). Bản sửa: `manuscript_v2.tex` / `manuscript_v2.pdf` (19 trang). Bản gốc giữ nguyên.

## 0. Cách review

Tôi làm lại hai giao thức bằng tay, không chạy script.

**Sakana AI Scientist** (`AI-Scientist/ai_scientist/perform_review.py`):
- dùng mẫu NeurIPS và vai phản biện khắt khe (prompt "negative");
- chấm 4 tiêu chí Originality / Quality / Clarity / Significance, 3 tiêu chí Soundness / Presentation / Contribution, và điểm tổng 1–10;
- tổng hợp nhiều lượt phản biện thành một meta-review.

**DeepReviewer-v2:**
- mỗi nhận xét gắn với dòng cụ thể trong file `.tex` gốc;
- tra ít nhất 3 truy vấn tài liệu để kiểm tra tính mới;
- có ít nhất 10 chú thích.

## 1. Điểm số

Ba cột tương ứng ba trạng thái: bản hiện tại; bản v2 (đã sửa văn bản, chưa có dữ liệu thực); bản v2 có thêm dữ liệu thực, đã hiệu chỉnh và kiểm định trên tập giữ riêng.

| Tiêu chí (thang Sakana) | Hiện tại | v2, chưa có dữ liệu thực | v2 + dữ liệu thực + hiệu chỉnh |
|---|---|---|---|
| Originality (1–4) | 2 | 2–3 | 3 |
| Quality / Soundness (1–4) | 2 | 2–3 | 3 |
| Clarity / Presentation (1–4) | 2 | 3 | 3 |
| Significance / Contribution (1–4) | 2 | 2 | 3 |
| **Overall (1–10)** | **4** (borderline reject) | **5** | **7** (accept), lên **8** nếu làm thêm mục 8.B |
| Quyết định tương ứng ở tạp chí | Major revision / nguy cơ reject | Major revision | Minor revision |

**Về mục tiêu 9/10:** trên thang này, 9 nghĩa là "groundbreaking, flawless". Bài Q1 tốt thường được 6–7. Chỉ sửa câu chữ không thể đẩy bài lên 9. Điểm nghẽn là bằng chứng: cơ chế đang nghiên cứu (chấp nhận khe rẽ trái) chính là chỗ benchmark A01 cho thấy mô hình lệch thực tế.

Mục tiêu thực tế:
- đạt 7–8 sau khi có dữ liệu Hà Nội;
- vào được Q1 như *Simulation Modelling Practice and Theory*, với khả năng minor revision.

## 2. Tóm tắt bài báo (theo mẫu Sakana)

- **Mô hình:** mô phỏng sublane 4 lớp cho nút Lê Văn Lương – Hoàng Đạo Thúy, đèn cố định 90 s.
- **Thiết kế thí nghiệm:** nhân tố 2×2 với CRN, bật/tắt hai quy tắc là `group_claim` và `left_keep_clear`; 8 seed ở mỗi mức tải 1.800 và 3.000 xe/h/nhánh.
- **Kết quả chính:**
  - thời gian dừng của xe rẽ trái trong nút giảm ở 16/16 cặp;
  - đổi lại, dòng đi thẳng đối diện chịu thêm thời gian dừng, và số cặp có PET < 1 s tăng;
  - tương tác dương +46,6 chuyến ở tải cao.
- **Độ bền:** kết quả giữ được khi kéo dài lên 12 chu kỳ, đổi pha sang 53/37 và đổi tham số hành vi thận trọng hơn.
- **Đối chiếu ngoài:** so với AMIT-SI A01 cho thấy cần hiệu chỉnh tham số phanh và khe chấp nhận.

## 3. Điểm mạnh

1. **Thiết kế CRN ghép cặp và nhân tố 2×2 sạch:**
   - kiểm tra SHA-256 cho cùng lịch xe đến;
   - CI ghép cặp;
   - tách riêng tác động chính và tương tác.
2. **Kiểm chứng nội bộ chặt:**
   - bảo toàn xe, không xóa xe, không chồng thân;
   - replay khớp 33/33 bản ghi;
   - bổ đề quintic đúng (tôi đã kiểm lại: 15/8 và 10/√3);
   - hình học tractrix khớp SU-30 (R_r = 9,87 m; bánh trong 8,65 m).
3. **SSM được chuẩn hóa theo phơi nhiễm** và có kiểm tra độ nhạy theo ngưỡng (1,0 / 1,5 s) và theo mẫu số.
4. **Trung thực về giới hạn.** Benchmark A01 được báo cáo cả phần không khớp.
5. **Tái lập tốt:** có script sinh bảng và pipeline `field_results.py` đã viết sẵn.

## 4. Điểm yếu lớn, gắn dòng trong `manuscript.tex` gốc

| # | Dòng | Vấn đề | Đã xử lý trong v2? |
|---|---|---|---|
| M1 | 276, 264, 151 | **Mọi đầu vào đều là giả định:** cầu đối xứng; rẽ 20/20/6,67 %; đội xe 85/13,5/1,5; kế hoạch đèn 43/47 không có đỏ chung là tự chọn; không có làn BRT; không có vượt đèn đỏ. Như vậy "nghiên cứu điển hình một nút thật" mới chỉ là hình học thật. | Một phần: đã nêu rõ trong Threats to validity và Limitations. **Cần dữ liệu thực để xử lý dứt điểm.** |
| M2 | 225, 441–444 | **Cơ chế chính dựa trên mô hình khe chưa hiệu chỉnh.** A01 cho thấy mô hình chấp nhận khe quá dễ (T50 4,50 so với 6,08 s), trong khi stress test chỉ dịch +1,0 s, chưa phủ hết chênh lệch 1,58 s. | Đã nêu thẳng. **Cần chạy lại sau khi hiệu chỉnh logit bằng dữ liệu Hà Nội.** |
| M3 | 75–81 | **Hai quy tắc là hành vi quan sát được hay là can thiệp chính sách?** Bài chưa nói, nên người đọc không biết kết quả trả lời câu hỏi nào. | **Đã sửa:** gọi là "counterfactual behavioral regimes", thêm mục 5.3 về cách xác định regime nào đúng với Hà Nội. |
| M4 | 328 | **Chỉ số chính có thể bị "dời chỗ":** keep-clear bắt xe dừng phía trước nút thay vì trong nút, nên thời gian dừng trong nút giảm "theo định nghĩa". | **Đã phân tích thêm từ dữ liệu sẵn có** (`system_time_s`): tổng thời gian xe ở trong mạng không đổi có ý nghĩa (1.800: −1,14 [−4,15; +1,88] xe-phút; 3.000: −34,7 [−148,2; +78,8]). Kết luận được viết lại cho trung thực: quy tắc giảm số xe đứng chắn ngang luồng đối diện và phân bổ lại trễ, **không** tăng năng lực. |
| M5 | 276, 300 | Chỉ 8 seed, quan sát 6 chu kỳ (9 phút); nhiều chỉ số; không có lý giải cỡ mẫu. | **Đã thêm:** chỉ số chính được nêu đích danh, half-width CI, các chỉ số phụ chỉ ước lượng. Nên tăng lên 20 seed nếu có thời gian chạy. |
| M6 | 365 | **PET trong mô phỏng chưa chứng minh được rủi ro va chạm**, và hướng chính sách bị mâu thuẫn (hiệu quả tăng nhưng PET ngắn cũng tăng). | **Đã thêm** mục 5.2: đánh đổi hiệu quả – an toàn và hàm ý về vạch kẻ ô/cưỡng chế keep-clear. |
| M7 | 235–237 | **Cơ chế phá deadlock** (DFS, squeeze, knot-escape) không có đối ứng ngoài thực tế. Nếu tần suất kích hoạt khác nhau giữa các biến thể, chính chúng có thể tạo ra hiệu ứng. | Một phần: đã nêu trong Threats. **Cần báo cáo số lần kích hoạt cycle-break, squeeze và knot-escape theo từng biến thể** (hiện chưa có số). |
| M8 | 72–73 | Tổng quan thiếu công trình 2023–2026: calibration theo chu kỳ bằng UAV, bộ dữ liệu UAV giao thông hỗn hợp, mô hình xe máy trong Vissim. | **Đã thêm 5 trích dẫn.** Cần kiểm tra lại metadata, nhất là danh sách tác giả của Wichitphongsa 2025. |
| M9 | 82, 207, 300 | Văn bản lẫn quá nhiều chi tiết lập trình (tên hàm, hash commit, phiên bản Cython, `figures.py`), làm giảm tính học thuật. | **Đã sửa:** chuyển sang Phụ lục A. |
| M10 | 415 | Mục video viết ở thì tương lai ("will be captured"), nên phản biện sẽ coi là "work in progress". | **Đã sửa:** viết ở thì quá khứ, chừa ô đỏ `\fieldtodo{}` cho các số liệu thật. |
| M11 | — | **Không có mục Discussion.** Bài Q1 gần như bắt buộc phải có. | **Đã thêm Mục 5** (4 tiểu mục). |

## 5. Lỗi nhỏ

- **Dòng 308:** "1,295 veh/h/ln" không ghi rõ làn quy đổi 3,375 m. Tôi đã kiểm lại số liệu thì khớp và đã thêm định nghĩa.
- **Dòng 308:** trễ mô phỏng gấp khoảng 2 lần Webster (+8,23 so với +3,77 s) nhưng bài vẫn gọi là "verification". Đã thêm giải thích phạm vi áp dụng của công thức Webster.
- **Dòng 225:** hệ số EWT của xe máy âm (−0,045), tức chờ lâu lại ít chấp nhận khe hơn. Phản biện có thể hỏi; nên thêm một câu giải thích theo Tuan & Shimizu.
- **Dòng 151, 264:** tỷ lệ xe tải : xe buýt 59:41, đội xe 85/13,5/1,5 và "zero all-red" không có nguồn.
- **Dòng 300:** 144/145 test chạy trên revision hiện tại, trong khi kết quả lấy từ snapshot `27286d7`. Nên chạy test trên đúng snapshot đó.
- Thiếu `\ead{}`: đã chừa ô đỏ. Data availability cần URL kèm DOI (Zenodo): đã chừa ô đỏ.
- Highlights đã viết lại; mỗi dòng ≤ 85 ký tự.

## 6. Tra cứu tài liệu (DeepReviewer)

Ba truy vấn:
1. Nhóm rẽ trái xe máy và chấp nhận khe theo nhóm.
2. Mô phỏng giao thông hỗn hợp không làn, có hiệu chỉnh bằng UAV.
3. Keep-clear / box blocking kết hợp PET.

**Kết quả:**
- Không thấy bài nào cô lập được cơ chế "group claim × keep-clear" bên trong nút. Điểm mới của bài vẫn đứng vững nếu được trình bày đúng như một phân tách cơ chế.

**Trích dẫn mới đã thêm:**
- Tsioutis et al. (SUMO Conf. 2026): hiệu chỉnh theo chu kỳ bằng UAV.
- Barmpounakis & Geroliminis (2020): pNEUMA.
- Hollander & Liu (2008).
- Ali et al. (arXiv 2512.11898).
- Wichitphongsa et al. (Infrastructures 2025).

## 7. Những gì đã thay đổi trong `manuscript_v2.tex`

- Viết lại Abstract cho rõ, đưa vào phát hiện về tổng thời gian trong mạng, và trình bày thẳng giới hạn về hiệu chỉnh.
- Viết lại Highlights và Keywords.
- Intro:
  - thêm đoạn tổng quan 2023–2026;
  - thêm khung "counterfactual regimes";
  - thêm 3 đóng góp đánh số;
  - rút gọn đoạn kỹ thuật.
- Mục 3: chuyển phần audit sang Phụ lục A; thêm lý giải cỡ mẫu và nêu đích danh chỉ số chính.
- Exp 1: định nghĩa làn quy đổi; giải thích độ lệch so với Webster.
- **Mục 5 Discussion (mới):**
  - dời chỗ hay giảm trễ thật;
  - đánh đổi hiệu quả – an toàn;
  - regime nào đúng với Hà Nội;
  - threats to validity.
- Mục 6: viết lại phần video ở thì quá khứ, chừa ô `\fieldtodo{}`; **thêm Bảng 9: 16 đại lượng thực địa**, mỗi đại lượng gắn vai trò I/C/V và tham số mô hình tương ứng.
- Limitations: mở rộng từ 4 lên 6 điều kiện.
- Data availability: thêm chỗ cho DOI. Thêm `\ead`.
- `references_v2.bib`: thêm 5 mục.

**Các ô đỏ `\fieldtodo{}` phải điền hoặc xóa trước khi nộp.**

## 8. Việc còn lại để đạt 7–8/10

**A. Bắt buộc (đạt khoảng 7/10)**
1. **Thay mọi đầu vào giả định bằng số đo** (mục 9.A) rồi chạy lại toàn bộ Exp 2 và 2b.
2. **Ước lượng lại logit chấp nhận khe** từ dữ liệu Hà Nội. Báo cáo T50 trước và sau, cùng CI.
3. **Chạy pipeline `field_results.py`** trên các phiên giữ riêng. So sánh mô hình nhóm với baseline cá thể bằng Brier score và số xe qua mỗi khe.
4. **Xác định regime:** báo cáo tỷ lệ nhường của xe đối diện và tần suất xe đi thẳng dừng chắn đường rẽ trái. Đây là kết quả "đinh" để bài có giá trị thực tiễn.
5. **Báo cáo số lần kích hoạt cơ chế phá deadlock** theo từng biến thể (M7).

**B. Nên làm (8/10)**
6. Tăng lên 20 seed và chạy 12 chu kỳ cho toàn bộ Exp 2.
7. **Phân tích độ nhạy toàn cục** (Morris rồi Sobol) cho khoảng 8 tham số nhạy nhất, thay cho stress test gộp hai tham số.
8. **Baseline ngoài:** chạy SUMO sublane trên cùng nút và cùng đầu vào, rồi so sai số theo cổng kiểm định.
9. **Có ít nhất 2 phiên quay khác ngày,** hoặc một nút thứ hai. Như vậy mới có bootstrap theo phiên, thay vì chỉ ước lượng điểm.
10. Công bố code và các đại lượng đã trích xuất kèm DOI (Zenodo).

## 9. Dữ liệu thực địa: đã có gì, còn thiếu gì

Anh đang định trích 6 nhóm:
1. lưu lượng theo hướng;
2. tỷ lệ trái / phải / thẳng;
3. thành phần xe;
4. thời gian qua nút;
5. thời gian trung bình và lớn nhất xe nằm giữa nút;
6. thời gian chờ đèn đỏ theo loại xe.

Sáu nhóm này **đủ cho đầu vào cơ bản và một phần kiểm định**, nhưng **chưa đo được cơ chế mà bài báo nghiên cứu**. Năm chỉ số kiểm định đã cài sẵn trong `field_blocks.csv` (`left_stopped`, `through_stopped`, `short_pet`, `riders_per_gap`, `yielding`) đều chưa có trong danh sách.

### 9.A Đầu vào thay giả định (I). Thiếu → phải bổ sung

| Cần thêm | Vì sao | Cách trích |
|---|---|---|
| **Tỷ lệ quay đầu (U-turn)** theo từng nhánh | Mô hình có 6,67 % U-turn và quy tắc U-turn riêng; danh sách hiện chỉ có trái/phải/thẳng | Đếm theo vạch vào/ra |
| **Ma trận hướng × loại xe** (không chỉ hai tỷ lệ riêng rẽ) | Xe máy và ô tô rẽ trái với tỷ lệ khác nhau, nhập chung sẽ sai | Bảng nhánh × hướng × loại xe |
| **Lưu lượng theo khoảng 15 phút** (không chỉ trung bình giờ) | Dùng cho kiểm định GEH và tách cao điểm / thấp điểm | Theo bin 15 phút |
| **Kế hoạch đèn thật:** chu kỳ, xanh, vàng, đỏ chung, có đếm ngược không, có đổi theo giờ không | Mô hình đang tự chọn 43/47 và đỏ chung = 0. **Đây là thiếu sót nghiêm trọng nhất** | Đọc từ đầu đèn trong video, ghi mốc thời gian để đồng bộ |
| **Xe nặng tách loại:** tải / buýt thường / buýt BRT, và việc dùng làn BRT | Tỷ lệ 59:41 chưa có nguồn; làn BRT trên LVL chưa mô hình hóa | Phân loại tay trên mẫu |
| **Phân bố đến:** đếm theo phút hoặc headway tại vạch đầu đoạn | Xe đến theo đoàn do đèn thượng lưu, không theo Poisson | Thời điểm qua vạch cách nút khoảng 100 m |
| **Hình học hiện trạng:** bề rộng, số làn, vạch dừng, dải phân cách, lối quay đầu, hướng cấm | LVL / HĐT đang có dự án mở rộng 2025–2027 | Đo trên ảnh đã chiếu homography |
| **Vi phạm:** vượt đỏ, rẽ phải khi đỏ, đi ngược chiều, đi trên vỉa hè | Mô phỏng hiện đặt 0 %, trong khi AMIT ghi nhận 1,4–9,1 % | Đếm theo loại xe |
| Người đi bộ qua đường (đếm thô) | Chưa có trong mô hình, nhưng phản biện sẽ hỏi | Đếm theo chu kỳ |

### 9.B Đo cơ chế rẽ trái (C/V): quan trọng nhất cho bài báo

| Cần thêm | Đơn vị ghi | Dùng cho |
|---|---|---|
| **Từng khe của dòng đối diện** mà xe rẽ trái đứng đầu gặp: độ dài khe T_g, chấp nhận hay từ chối, số xe trong nhóm chờ, thời gian đã chờ (EWT), loại xe dẫn đầu, tốc độ | 1 dòng cho mỗi khe | Ước lượng lại logit (Eq. 3) và T50 |
| **Số xe rẽ trái đi qua mỗi khe được chấp nhận** (tính cả khe 0 xe) và khoảng cách thời gian giữa các xe trong nhóm | Xe/khe; giây | `riders_per_gap`, `group_gap`, τ_claim |
| **Xe đi thẳng đối diện có nhường nhóm rẽ trái không** (giảm tốc hoặc dừng) | 0/1 cho mỗi cơ hội | `yielding`, `yield_brier` |
| **Xe đi thẳng có dừng hoặc chen vào giữa đường đi của nhóm rẽ trái đang chờ không** | 0/1 cho mỗi chu kỳ hoặc mỗi sự kiện | **Xác định regime Full hay No-Claim** |
| Số xe rẽ trái **bị kẹt** giữa nút lúc pha đổi, và số xe còn trong nút khi pha xung đột bắt đầu xanh | Xe/chu kỳ | `box_clear`, so với Hình 6 |
| Hành vi U-turn: chờ trước rồi đi một mạch, hay nhích từng vùng | Phân loại cho mỗi xe | So Full với Ref-UTurn |

### 9.C Chỉnh lại định nghĩa của các mục anh đã có

- **Mục 4 (thời gian qua nút):** tính theo **từng hướng rẽ** (trái / thẳng / phải / U-turn) **× loại xe**, không chỉ theo nhánh. Định nghĩa rõ vạch vào là vạch dừng, vạch ra là mép nút. Báo cáo p15 / p50 / p85 thay vì chỉ trung bình.
- **Mục 5 (thời gian nằm giữa nút):** chỉ số chính của bài là **tổng xe-phút đứng yên trong nút (v < 1 km/h) theo chu kỳ, tách xe rẽ trái và xe đi thẳng** (`left_stopped`, `through_stopped`). Thời gian trung bình và thời gian lớn nhất cho mỗi xe vẫn giữ làm số phụ. Riêng giá trị "lâu nhất" rất nhạy với ngoại lai, nên báo cáo thêm p95.
- **Mục 6 (chờ đèn đỏ):** nên đo thêm **trễ điều khiển (control delay)** cho mỗi xe theo hướng × loại xe: thời gian thực tế qua đoạn cách nút khoảng 100 m tới mép ra, trừ thời gian chạy tự do. Lý do: xe đến lúc xanh cũng bị trễ. Ghi kèm số lần dừng.

### 9.D Xả hàng và động học (C)

- **Dòng bão hòa:** đo theo xe/h/m bề rộng, thời gian tổn thất khởi động, và headway theo vị trí trong hàng (dùng cho IDM a, T, s0).
- **Hàng đợi:** chiều dài hàng cuối pha đỏ và hàng lớn nhất mỗi chu kỳ (m).
- **Tốc độ:**
  - tốc độ tự do theo loại xe (v0);
  - tốc độ qua vạch dừng của xe không phải dừng.
- **Gia tốc:** gia tốc và giảm tốc mạnh nhất (p1 / p99) theo loại xe. Đây là chỗ A01 lệch: −2,68 so với −1,26 m/s².
- **Vị trí và quỹ đạo:**
  - phân bố vị trí ngang của xe máy;
  - độ phân tán quỹ đạo rẽ trái;
  - tốc độ trong nút.

### 9.E An toàn (V)

- **PET:** với cặp rẽ trái × đi thẳng đối diện, lấy mẫu số là số cặp đủ điều kiện, theo đúng định nghĩa trong `FIELD_RESULTS.txt`.
- **Né tránh:** số xe có ít nhất một lần né, tức phanh gấp hoặc đánh lái (`evasion`).

### 9.F Metadata và chất lượng (bắt buộc cho mục 6.1)

- Ngày, giờ, thời tiết.
- Vị trí và độ cao camera hoặc drone, fps, số chu kỳ đầy đủ, số phiên độc lập.
- GCP: số điểm và tọa độ. Sai số chiếu homography (RMSE).
- Chất lượng nhận dạng:
  - detector và tracker đã dùng;
  - recall theo loại xe trên mẫu gán tay;
  - chênh lệch giữa đếm tự động và đếm tay trên khoảng 15 phút;
  - tỷ lệ track bị loại, kèm lý do.
- **Chia tập hiệu chỉnh / kiểm định theo phiên hoặc ngày** trước khi nhìn kết quả.

### 9.G Định dạng xuất nên dùng

Xuất **bảng mức sự kiện**, không chỉ số tổng hợp, để sau này tính lại chỉ số nào cũng được:
1. `vehicles.csv`:
   - id, loại xe, nhánh vào, hướng;
   - thời điểm qua vạch đầu đoạn, vạch dừng, mép ra;
   - số lần dừng;
   - thời gian đứng yên trong từng vùng.
2. `gaps.csv`: mỗi khe là một dòng (mục 9.B).
3. `cycles.csv`: mỗi chu kỳ là một dòng, gồm mốc pha, hàng đợi, số xe xả, xe còn trong nút, xe-phút đứng yên trong nút theo hướng.
4. `trajectories` 5 Hz (hoặc 10 Hz theo định dạng AMIT `_TRJ.csv`), để chạy chung bộ trích xuất với mô phỏng.

Sau đó điền vào `field_blocks.csv` theo hướng dẫn trong `FIELD_RESULTS.txt`.

**Ưu tiên nếu thời gian hạn chế:**
1. kế hoạch đèn thật;
2. bảng khe rẽ trái (9.B);
3. tỷ lệ nhường và tần suất chắn đường của xe đối diện;
4. xe-phút đứng yên trong nút theo chu kỳ;
5. U-turn và ma trận hướng × loại xe.

Thiếu ba mục đầu thì bài chưa thể bảo vệ được cơ chế chính.
