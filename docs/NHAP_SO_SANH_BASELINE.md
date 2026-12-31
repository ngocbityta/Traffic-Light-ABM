# Bản nháp phần so sánh baseline (30/12/2026, chờ Duy duyệt)

**Đã đưa vào `manuscript/` lúc 22h20 ngày 30/12**, bản trong bài là bản mới nhất (câu chữ có rút gọn, thêm Bảng 5 tổng hợp và phụ lục S4). Bản trước khi sửa: `manuscript_backup_20261230_truoc_baseline/`. Số còn thiếu hiện chữ đỏ TBD, điền ở `manuscript/values_baseline.tex`.

- `⟦...⟧` = số chưa có, điền khi chạy xong. Không điền trước, kể cả số tạm.
- `[KHẢI]` = cần `sumo_runner.py`, `sumo_geom.json` hoặc số liệu từng lượt của Khải.

## 1. Thông điệp chính

Mô hình của mình được so với hai đối thủ, cả ba đều chấm theo video bằng cùng 31 tiêu chí:

1. **SUMO** (chia làn con): đối thủ phổ biến nhất.
2. **2D Kanagaraj & Treiber (2018)**: cũng chạy tự do trên mặt phẳng và được cho dùng đúng luật nhường của mình. Khác biệt còn lại nằm chủ yếu ở cách xe di chuyển.

## 2. Outline

Số trang tính theo `manuscript.pdf` (20 trang) và `supplement.pdf` (8 trang) hiện tại, bản dựng 14:04 ngày 30/12. Sau khi sửa bài, số trang có thể xê dịch.

| Mục | Trang | Ý chính | Thay đổi | Trạng thái |
|---|---|---|---|---|
| 2 Related work | 2 | Mô hình 2D đã có, nhưng cho đoạn đường | Thêm 1 câu | Viết được |
| 6.4 Baselines | 11–12 | (a) SUMO, (b) mô hình 2D, (c) ngân sách hiệu chỉnh | Viết lại, đổi tên mục | (a) xong; (b) chờ số |
| 6.5 Giờ 1 | 12–13 | SUMO và 2D trượt ở đâu | Thay đoạn SUMO, thêm đoạn 2D | SUMO xong; 2D chờ |
| Bảng 4 | 13 | Video, mô hình, SUMO, 2D | Thay cột SUMO, thêm cột 2D | SUMO `[KHẢI]`; 2D chờ |
| 6.6 Giờ 2 | 13–14 | Giữ nguyên tham số, chạy một lần | Thay số SUMO, thêm 2D | SUMO xong; 2D chờ |
| 7.2 Strict priority | 15–16 | Vẫn kém khi được hiệu chỉnh riêng | Thêm 1 đoạn | Giờ 1 xong; giờ 2 chờ |
| 8 Discussion | 18–19 | Mỗi đối thủ hỏng theo kiểu nào | Sửa đoạn "What aggregate validation misses", bỏ câu chưa so 2D | Chờ số 2D |
| 9 Conclusions | 19 | Số mới | Sửa số, bỏ "benchmarking alternative 2D planar models" | Sau cùng |
| Abstract | 1 | Số mới | Sửa số | Sau cùng |
| Phụ lục | 2 (S4, Bảng S3), 4 (Bảng S7), 5–6 (chẩn đoán va chạm, Bảng S10) | Thiết lập và số của SUMO | Sửa số, thêm phần mô hình 2D | Sau cùng |
| Highlights, cover letter | file riêng, không nằm trong PDF | Số mới | Sửa số | Sau cùng |

Bài phải giữ 20 trang. Mục 6.4 hiện dài, nên phần chi tiết của SUMO chuyển sang phụ lục S4.

## 3. Nội dung nháp

### 3.1 Mục 2, thêm vào cuối câu về mô hình 2D (tr. 2)

> We benchmark one of these planar models~\cite{kanagaraj2018} inside the junction in Section~\ref{sec:baseline}.

### 3.2 Mục 6.4, tên mới: *Baselines: SUMO and a planar particle model* (tr. 11–12)

**(a) SUMO**

> As a first external benchmark, SUMO~1.27.1 with the SL2015 sublane model~\cite{lopez2018} (0.8~m lateral resolution, 0.2~s step) receives the same cycle-by-cycle signals, arrivals, classes, movements and measurement code as our model. Forty-one parameters were tuned on hour~1 against the same composite objective, in 96~evaluations on seed~101: 32 from a first evolutionary search, 16 random wide-range candidates and 48 from a second evolutionary search (Section~S4, Table~S3). The selected set (SUMO\textsubscript{cal}) meets 27/31 criteria on hour~1 (seeds~101--104, pooled $J_{31}=1.01$) and 26/31 on fresh seeds~201--204 ($J_{31}=1.05$). It does so by ignoring right of way with probability~0.96. In a separate sweep over the three hour-1 clips (first-search settings, junction-collision checks on), lowering this probability from 0.96 to 0.90, 0.75, 0.50 and 0.25 cut the number of criteria met from 21 to 12, 7, 5 and 5, and at zero no run finished within the time limit; overlaps stayed above 4{,}500 per hour throughout.

*Ghi chú:* bản cũ là 32 lần đánh giá, 26/31. Hai biến thể phụ (canh giữa làn; bước và làn con nhỏ hơn) được tính với bộ tham số cũ, nên chuyển xuống phụ lục và ghi rõ như vậy.

**(b) Mô hình 2D**

> As a second benchmark, we implemented the self-driven particle model of Kanagaraj and Treiber~\cite{kanagaraj2018}, a planar model proposed for mixed, lane-free traffic. Each vehicle follows the strongest interaction with the vehicles ahead through an adaptive-cruise-control car-following law, and steers sideways under a repulsion that decays with lateral clearance. The published model covers traffic moving in one direction, so we added what a junction needs: our hour-1 reference paths as the longitudinal axis, a weak pull toward that path, the signals and stop-line behavior of our model, and a rule for crossing streams. For that rule we gave it our own Eq.~\eqref{eq:order} with the coefficients of Table~\ref{tab:logit}, so that the comparison mainly concerns how vehicles move, not who goes first. These additions are ours and should not be attributed to the original authors.
>
> The published model does not forbid contact, and we kept it that way: with a hard non-overlap constraint, 13 of 14 tested parameter sets locked the junction on one hour-1 clip at the observed demand. Thirty-seven parameters were tuned on hour~1 (seed~101) against the same objective, within a budget of 1{,}000 clip runs (⟦số bộ tham số⟧ parameter sets; runs that locked were stopped early and penalized), over ranges that contain the published values. The selected set was then checked on seeds~101--104 and on fresh seeds~201--204.

*Ghi chú:* con số 13/14 là các bộ **chưa hiệu chỉnh riêng cho bản không chồng**, một clip, nên câu trên chỉ nói đúng phạm vi đó, không kết luận "mô hình 2D luôn khóa".

**(c) Ngân sách, nói thẳng**

> The search budgets differ: about \val{CnRuns}~global-search runs and 34~evolutionary evaluations for our model, 96~evaluations for SUMO and 1{,}000~clip runs for the planar model. None of the searches guarantees a global optimum, and only our model went through rounds of structural inspection. The benchmarks therefore show what these models reached under the stated effort, not the best they could reach. The objective does not penalize body overlaps, which are reported separately.

### 3.3 Mục 6.5, giờ 1 (tr. 12–13)

**SUMO** (thay đoạn hiện tại)

> SUMO\textsubscript{cal} misses four criteria on hour~1. Ninety-one percent of left turners pass within 1~s of an opposing vehicle (video 20\%), the median gap they pass through is 75\% shorter than observed, cars and heavy vehicles take 17\% less time to turn left, and the SE flow is 5.7\% low. Bodies overlap in 4{,}531 pairs per hour, and 5.3~vehicles per hour are removed by teleporting.

**2D**

> The planar model meets ⟦n⟧/31 criteria on hour~1 (pooled $J_{31}=$~⟦J⟧; fresh seeds ⟦n⟧/31, ⟦J⟧), with ⟦chồng/h⟧ overlapping pairs per hour and ⟦khóa⟧ of ⟦24⟧ runs locked. It reproduces ⟦các tiêu chí đạt⟧ but misses ⟦các tiêu chí trượt⟧.

*Ghi chú:* số tạm lúc 21h37 là 21/31, J31 1,41 trên một seed, mới chạy 133/1.000 lượt. Chưa đưa vào chữ của bài.

### 3.4 Bảng 4 (tr. 13)

| Measure | Video | Model | SUMO | Planar | Criterion |
|---|---|---|---|---|---|
| Criteria met, hour 1 | | 31/31 | 27/31 | ⟦ ⟧ | |
| $J_{31}$, hour 1 | | 0.20 | 1.01 | ⟦ ⟧ | |
| Overlapping pairs per hour, hour 1 | | 0 | 4,531 | ⟦ ⟧ | |
| Criteria met, hour 2 | | 29/31 | 19/31 | ⟦ ⟧ | |
| $J_{31}$, hour 2 | | 0.27 | 1.57 | ⟦ ⟧ | |
| Overlapping pairs per hour, hour 2 | | 0 | 5,622 | ⟦ ⟧ | |
| 31 dòng chi tiết | có | có | `[KHẢI]` | tự tính được | |

Thêm cột thì bảng có 9 cột số và chữ, sẽ chật. Đề xuất: Bảng 4 giữ các dòng chính, bảng đủ 31 dòng chuyển sang phụ lục.

### 3.5 Mục 6.6, giờ 2 (tr. 13–14)

> With all parameters unchanged, our model meets 29/31 criteria on hour~2 ($J_{31}=0.27$), SUMO\textsubscript{cal} 19/31 ($J_{31}=1.57$, 5{,}622 overlapping pairs per hour) and the planar model ⟦n⟧/31 ($J_{31}=$~⟦J⟧, ⟦chồng/h⟧). SUMO\textsubscript{cal} misses all four entering flows, by up to 10.6\%. For reference, repeating the hour-1 observations meets 25/31.

*Ghi chú:* phải giữ câu cuối. SUMO (19) thấp hơn cả cách "chép giờ 1" (25), và câu "hour 2 is not a blind test" cũng giữ nguyên. Các số theo từng chu kỳ đèn, đường SUMO trong Hình 4 (tr. 14) và số nới/siết dung sai đang tính với SUMO cũ: `[KHẢI]`.

### 3.6 Mục 7.2, thêm một đoạn về strict priority (tr. 15–16)

> The contrasts above change only the rule and keep the parameters that were calibrated for order of arrival, so part of the penalty could come from parameters that do not suit strict priority. We therefore recalibrated 45~parameters for strict priority on hour~1 (300~clip runs, 107~parameter sets, starting from the locked set, with search ranges about 50\% wider). The fit improves from 17/31 to 21/31 criteria ($J_{31}$ from 2.80 to 2.20; 21/31 and 2.19 on fresh seeds) and no hour-1 run locks, but it stays far from the 31/31 and 0.20 of order of arrival. Left turners still stand for 4.2~s, against 7.8~s without recalibration and 0.8~s under order of arrival, and go first in 34\% of the crossings (video 45\%). Hour~2: ⟦n/31, J31, số lượt khóa⟧. Tuning thus removes about half of the added standing, not the mismatch with the video.

*Ghi chú:*
- Đây là điểm làm **yếu bớt** khẳng định cũ, nhưng nên nói ra. Các con số "1,0 lên 10,5 s" ở abstract (tr. 1), mục 7.2 (tr. 15), kết luận (tr. 19) và highlights phải thêm "with all other parameters fixed".
- 4,2 / 7,8 / 0,8 s lấy từ bộ chấm 31 tiêu chí. Bảng 5 dùng cách tính theo cặp lượt (0,8 s cộng 7,62 s). Trước khi đưa vào bài phải tính lại bằng cùng một cách.

### 3.7 Mục 8 (tr. 18–19)

Thay phần đầu đoạn *What aggregate validation misses* (tr. 18):

> Entering flows often fail to expose invalid yielding assumptions. SUMO\textsubscript{cal} carries most of the traffic, but only by ignoring right of way 96\% of the time and letting bodies overlap. ⟦Câu về mô hình 2D, chọn một trong hai bản dưới⟧

- **Bản A, nếu 2D còn kém rõ:**
  > The planar model, although it moves freely in the plane and uses our own order rule, still misses ⟦...⟧ and lets ⟦...⟧ pairs of bodies overlap per hour. Lane-free motion and the right rule are thus not sufficient by themselves; how vehicles anticipate and brake at the crossing also matters.
- **Bản B, nếu 2D tiến gần mô hình của mình:**
  > The planar model, once given our order rule, comes close to our model on ⟦...⟧. Much of the fit therefore comes from the rule rather than from our particular motion layer, which mainly adds ⟦chuyển động không chồng thân⟧.

Mục *Limitations* (bắt đầu tr. 18, câu cần thay ở tr. 19), thay câu "competing 2D planar engines ... were not benchmarked":

> only one planar model was benchmarked, with our own extension to crossing streams, and motorcycle-calibrated analytical capacity models were not tested.

### 3.8 Mục 9, abstract, highlights (tr. 19, tr. 1, file riêng)

- Kết luận, RQ2:
  > whereas calibrated SUMO~1.27.1 (SL2015) meets 19 and a planar particle model ⟦n⟧ of the 31 criteria on hour~2, both with overlapping bodies.
- Câu cuối của kết luận: bỏ "benchmarking alternative 2D planar models" khỏi việc cần làm tiếp.
- Highlight: `Tuned SUMO 1.27.1 meets 27/31 (hour 1) and 19/31 (hour 2; 5,622 overlaps/h)`
- Highlight về 2D: thêm khi có số; tạp chí chỉ cho 5 dòng nên phải gộp với dòng SUMO.

## 4. Bốn điểm cần Duy quyết

1. **Cột SUMO trong Bảng 4.** Khuyên: chờ file của Khải để thay cả cột bằng bản 27/19. Nếu không có file, giữ cột cũ (26/16) và thêm một câu: tìm kiếm rộng hơn, 96 lần đánh giá, cũng chỉ đạt 27 và 19. Không trộn số hai bản trong một cột.
2. **Bảng 4** rút gọn, bảng đủ 31 dòng sang phụ lục?
3. **Đoạn strict priority hiệu chỉnh riêng (3.6)** có đưa vào không? Khuyên: có, vì phản biện các vòng trước đã yêu cầu.
4. **Tên gọi mô hình 2D trong bài:** đề xuất "planar model (KT)".

## 5. Nguồn số liệu

| Số | File trong `calibration_20261228_v2/` |
|---|---|
| SUMO 27/26/19, J31, chồng thân, quét xác suất bỏ qua nhường | `runs_sumo_ext/sumo_ext_summary.json`, `pareto_3clip.json`, `history_ext.jsonl` |
| Strict priority hiệu chỉnh riêng | `runs_strict_v2/strict_xac_nhan.json`, `strict_tot.json` |
| Strict priority giữ tham số | `REPORT_v2.md` |
| Mô hình 2D | `runs_kt_2d/mem2.jsonl` (đang chạy), sau đó `mem2_xac_nhan.json` |
| Mô hình của mình | `locked_Z6_h1.json`, `sections/06_calval.tex` |
