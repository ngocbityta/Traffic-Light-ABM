# Kế hoạch: lách, dàn hàng, bám xe và đi theo nhóm cho xe quay đầu

Ghi ngày 01/12/2026, sau khi merge `main` (`b262917`) vào `feat/uturn-model`.
Bổ sung 03/12/2026 từ một ảnh chụp UI: mục 1a và hai ý trong "Việc nhỏ kèm theo".
Bổ sung 04/12/2026: kiểm lại trên `main` (`0f90c08`), thêm việc 0, và chốt hướng thiết kế lại giai đoạn 2 (việc 1).
Mô hình: `MO_HINH_QUAY_DAU.md`. Lỗi đã biết: `python-simulation/LOI_DA_BIET.md`.

Ký hiệu: `SIM` = `python-simulation/simulation/python_simulation/python_sim.py`,
`JN` = `python-simulation/simulation/python_simulation/junction_negotiation.py`.

Số đo ở việc 1 cũ đến việc 6 và ở "Số đo mốc" lấy trên code `6411f09`, trước hai commit của Khai Tran ngày 02/12
(`0828cc1`, `6222dc5`). Trên probe hàng chờ, seed 1, code hiện tại tắt riêng luật chờ ở vạch (việc 0) cho đúng từng số
của code cũ. Các số khác chưa đo lại.

## Kiểm lại 04/12/2026

### Luật chờ ở vạch của `6222dc5` làm tắc cả nhánh

- `6222dc5` thêm `Agent.uturn_wait_line` trong `JN`. `SimulatorAdapter.step` đặt nó bằng 0 (vạch dừng) cho ô tô có
  `uturn_exit > uturn_k`, tức `j ≥ 1`: mọi ô tô quay đầu ở SE, NW và ô tô ra làn 2 ở NE, SW. Xe đó chờ trước vạch tới
  khi nhận được cả đường. Đây chính là hướng sửa ghi ở việc 1 cũ.
- `test_no_uturner_stands_in_the_stream` qua, nhưng test chỉ đếm xe đứng trên connector (`v.road == v.conn_road`),
  nên không thấy xe đứng trước vạch.
- Đo bằng probe `screen_long.py`: kịch bản UI (3.000 xe/h mỗi nhánh, cấu hình mặc định), 7.180 tick = 1.436 s, đo mỗi
  lần HDT bắt đầu vàng.

| Seed 1 | `6411f09` (lúc viết kế hoạch) | `0f90c08` (`main`) | `0f90c08`, tắt riêng dòng gán `uturn_wait_line` |
| --- | --- | --- | --- |
| Hàng sát dải phân cách dài nhất, NW / SE | 26 / 35 m | 234 / 254 m | 26 / 35 m |
| Trung vị, NW / SE | 0 / 0 m | 159 / 83 m | 0 / 0 m |
| Xe chờ ngoài đầu nhánh (vị trí âm), lúc đông nhất | 0 | 104 | 0 |
| Ô tô quay đầu đứng ở vạch lâu nhất | 1 s | 306 s | 1 s |
| Xe qua nút tới giây 1.346 | 4.321 | 4.017 | 4.321 |

- Seed 3 trên `0f90c08`: hàng NW dài tới 210 m, 65 xe chờ ngoài nhánh, một ô tô ở SE đứng ở vạch 198 s. Trên code cũ
  hàng này dài 22–45 m rồi tự xả (mục 1a).
- Nguyên nhân, đọc từ code và khớp số đo: trong pha xanh, dòng đi thẳng đối diện chạy kín. Sang vàng, ô tô vẫn đứng
  trước vạch nên phải dừng. Code cũ cho nó vào nút trước, nên nó quay đầu được lúc đèn vàng cắt dòng đối diện. Giờ nó
  chỉ đi được khi dòng đối diện tình cờ có khe.

### Những chỗ khác đã đổi

- Việc 6, ý cuối: `6222dc5` đã đổi `test_uturners_filter_and_are_evaded` sang cộng dồn seed 3, 5, 6.
- `scripts/test_lvl_observer_ui.py`: cả 7 test đều qua, có 1 test bỏ qua vì cần server chạy sẵn. `6222dc5` đã sửa
  danh sách id phần tử.
- `0828cc1` sửa cách đổi vị trí ngang qua mối nối (`_inverse_seam_shift` trong `SIM`). Thay đổi này không làm đổi số đo
  hàng chờ ở seed 1.
- `6222dc5` thêm một trường vào `junction_negotiation.pxd`; bản native phải build lại. Checkout hiện không có bản native.

## Thứ tự làm

| # | Việc | Độ khó |
| --- | --- | --- |
| 0 | Gỡ hoặc đổi luật chờ ở vạch của `6222dc5` (gấp, UI đang tắc) | dễ |
| 1 | Thiết kế lại giai đoạn 2: nhích dần, lấn làn, lách tới làn ra. Viết mô hình trước, code sau | khó |
| 2 | Bám xe giữa hai connector khác nhau. Xét lại sau việc 1 | vừa |
| 3 | Dàn hàng ở vạch dừng (xe máy) | dễ |
| 4 | Đi theo nhóm theo nhánh | vừa |
| 5 | Dàn hàng trong nút (xe máy). Gộp vào việc 1 | — |
| 6 | Lách trong nút (xe máy). Gộp vào việc 1 | — |

### Thứ tự mới (chốt 04/12/2026)

Chủ dự án chọn bỏ cung tròn cố định, chuyển sang quay đầu theo động học: mỗi tick xe tự chọn độ cong trong giới hạn
$|\kappa| \le \min(1/R_{min},\ \omega_{max}/v,\ a_{lat}/v^2)$ và tốc độ bẻ lái (`GIOI_HAN_QUAY_DAU.md`). Vì vậy:

| # | Việc | Trạng thái |
| --- | --- | --- |
| A | Bước 2 (`uturn_retarget`) đặt mặc định tắt: bật lên thì kém hơn bước 1 (xem "Bước 2") | đang làm |
| B | Sửa 3 lỗi động học có từ `9408844`: hệ số quãng đường trên connector bị chặn ở 1,6 (xe quay đầu chạy nhanh hơn tốc độ của nó tới ×1,9); trần tốc độ ±4 m quá lỏng trên cung ngắn và đoạn chữ S; xe máy đang chạy vẫn được trượt ngang 0,5 m/s. Công tắc `curve_kinematics_fix`. Chạy lại seed 1, 3, 5, 6 làm mốc | xong (04/12), xem MO_HINH 3.1. Lỗi 1, 2 sửa, mặc định bật; trần mới áp cho quay đầu và rẽ phải. Lỗi 3 để công tắc riêng, mặc định tắt (luật cũ là nón phụ thuộc tốc độ, khớp AMIT). Trung bình 4 seed: xe qua nút 4.525 → 4.440, phanh gấp 124 → 160. Test kịch bản UI: 3 xe đứng ≥ 20 s (tắt công tắc: 1). Mốc so sánh cho F là bản này |
| C | Đo tham số quay đầu từ dữ liệu AMIT: $R_{min}$, $\omega_{max}$, $a_{lat}$, tốc độ bẻ lái, độ ôm cua | xong một phần (04/12): 2/6 nút, 37 xe máy, 4 ô tô; số ở `GIOI_HAN_QUAY_DAU.md` 3.5 |
| D | Viết mô hình quay đầu theo động học: `MO_HINH_QUAY_DAU_DONG_HOC.md`. Chủ dự án duyệt trước khi code | đã viết (04/12), chờ duyệt 10 câu hỏi ở mục 10 |
| E | Việc còn cần với mọi cách quay: việc 3, việc 4, câu chốt 3 (xe đi thẳng phản ứng khi bị lấn), các việc nhỏ ở UI | sau B |
| F | Cài quay đầu theo động học, nhiều bước nhỏ, công tắc `uturn_kinematic` | sau D |
| G | (05/12) Xe quay đầu nhích dần và xin làn của xe rẽ phải, công tắc `uturn_creep_claim`. Lý do: ô tô #215 ở SE đứng ở vạch 276 s, 35 xe kẹt sau | đã làm (05/12), mặc định tắt; xem MO_HINH 11.3 "Nhích và xin làn". Trung bình 4 seed so với hiện tại: xe qua nút +160; hàng SE lớn nhất từ 84–255 m còn 43–67 m. Nhưng so với chỉ bật `uturn_force_right`: xe rẽ trái bị chặn ≥ 5 s tăng từ 20 lên 53 lần, xe đứng lâu trong nút từ 75 lên 204. **Vòng 3–4 (05/12):** sửa thành "bản gộp": xe rẽ phải nhường sớm và êm, đã xin thì giữ, không nhích muộn, vá lỗi đèn vàng `yellow_go_lapse`. Chủ dự án chọn bản gộp làm **mặc định**. Tổng 4 seed so với ép rẽ phải: xe qua 18.355 / 18.334; xe đứng ≥ 20 s trong nút 89 / 121; rẽ trái bị chặn ≥ 5 s 38 / 18. Xe máy rẽ trái lách (`uturn_left_shift`) làm xấu đi nên để tắt. Xem MO_HINH 11.3 "Bản gộp" |

Bỏ, vì mô hình động học thay thế: việc 2, 5, 6; bước 3 "đồng bộ trong nút"; connector ôm cua thêm từ $j = 0$.

Bám xe trên cùng connector đã tốt (phanh tối đa 2,7 m/s² với xe máy), không cần làm.
Ô tô không dàn hàng ở vạch. Ô tô có lách trong giai đoạn 2 hay không là câu hỏi 5 của việc 1, vì bán kính quay phải ≥ 6,4 m.

### 0. Luật chờ ở vạch

- Báo Khai Tran trước: đây là code của anh ấy.
- Hai cách tạm, chưa chốt:
  - gỡ dòng gán `ag.uturn_wait_line = 0.0` trong `SimulatorAdapter.step`. Kết quả quay về như code cũ: ô tô chắn xe rẽ
    trái 26,4 s trong nút (việc 1 cũ), và `test_no_uturner_stands_in_the_stream` sẽ rớt lại;
  - giữ luật, nhưng khi đèn sắp hết xanh thì cho ô tô vào chỗ chờ cũ trong nút, để quay đầu lúc đèn vàng như trước.
    Chưa thử.
- Dù chọn cách nào, test việc 1 phải đo cả xe đứng trước vạch.
- Việc 1 sẽ thay hẳn luật này.

### 1. Thiết kế lại giai đoạn 2 của quay đầu

Hướng chốt 04/12/2026. Lỗi ở việc 0 và ở việc 1 cũ đều đến từ chính hành vi: giai đoạn 2 là một nửa vòng tròn đều trên
một sublane cố định, và xe chỉ đi khi nhận được cả đường (`MO_HINH_QUAY_DAU.md` 11.3). Khi dòng đi thẳng chạy kín, xe
chỉ có hai chỗ đứng. Đứng trong nút thì chắn xe rẽ trái (việc 1 cũ). Đứng trước vạch thì chắn cả hàng (việc 0).

| Giai đoạn | Hiện tại (`MO_HINH` 2.1) | Hướng mới |
| --- | --- | --- |
| 1 | Đoạn thẳng vào, từ vạch tới qua mũi dải phân cách | Giữ nguyên |
| 2 | Nửa vòng tròn đều, bán kính cố định theo `(j, k)`. Làn ra `e` rút lúc sinh xe. Luật cả đường | Lách như Vu & Shimizu (2010): có luật di chuyển và lấn làn, nhích dần vào dòng, đổi làn khi đang chạy. Tới mũi dải phân cách thì lách dần sang làn muốn ra, không đứng chờ ở vạch suốt pha |
| 3 | Đoạn thẳng ra | Đi theo làn bình thường |

Phần mô hình bị thay hoặc bổ sung:

- `MO_HINH` 2.2–2.4 (sublane là cung đồng tâm, mỗi `k` một connector), 4.2 (làn ra rút lúc sinh xe), 11.3 (luật cả
  đường), 12.3 (lách của xe máy quay đầu).
- Bốn ý "chưa làm" ở Phụ lục B: nhích dần vào dòng; xe đi thẳng phản ứng theo cỡ khe (đi tiếp, né, nhường); chọn làn ra
  theo tình trạng lúc tới nút; chỗ chờ của ô tô ở SE, NW. Thêm giới hạn ở mục 15: hiện chỉ có kiểu nhập dòng "nhanh",
  chưa có kiểu nhích dần mà Sil và cs. (2018) quan sát.
- Việc 5 và 6 gộp vào đây. Việc 2 xét lại sau.

Ràng buộc hình học, từ `MO_HINH` 2.1–2.3:

- Mũi dải phân cách cách vạch dừng: NE 2,4 m, SW 3,1 m, SE 0,2 m, NW 1,7 m. Ở SE và NW, đứng ở mũi dải phân cách gần
  như là đứng ở vạch. Chỗ khác nhau: xe đã qua vạch nên khi hết xanh nó là xe sót pha và được đi nốt (trạng thái S8).
  Vì vậy nó không kẹt như ở việc 0.
- Ô tô cần bán kính ≥ 6,4 m. Một lần quay 180° vì thế chiếm bề ngang ít nhất 2R ≈ 12,8 m, dù đường có tròn đều hay
  không. Ở SE (đường ra 8 sublane) và NW (9 sublane), ô tô chỉ ra được làn 6 hoặc 7, tức sát lề, nên thân xe buộc phải
  đi ngang qua cả dòng đi thẳng. Ở hai nhánh này, giai đoạn 2 của ô tô chủ yếu là nhích và lấn dần vào dòng; lách sang
  làn khác chỉ có nghĩa sau khi đã quay xong.
- Xe máy không có bán kính tối thiểu. Nó quay gọn vào sublane 0–2 sát dải phân cách, chỗ dòng đi thẳng gần như không
  chạy (`MO_HINH` 15, ý 6), rồi lách dần ra làn muốn.

Cần chốt trước khi viết code. Viết vào `MO_HINH_QUAY_DAU.md` trước:

1. Đường đi ở giai đoạn 2. Cách thứ nhất: một đường tham chiếu (cung chặt nhất đi được) cộng dịch ngang, dùng lại cơ chế
   dịch ngang trên connector đang có. Cách thứ hai: đường tự do, có giới hạn độ cong. Đề xuất cách thứ nhất: ít code
   mới, và bám xe, vùng xung đột vẫn tính được như cũ.
2. Luật nhích. Cần chốt: khi nào xe được tiến thêm một đoạn dù khe chưa đủ cho cả đường; được lấn vào bao nhiêu sublane
   của dòng đi thẳng, theo cỡ khe; và được đứng chờ ở đâu. Chỗ chờ không được nằm trên đường của xe rẽ trái cùng nhánh
   (lỗi của việc 1 cũ), và phải kiểm bằng hình học ở từng nhánh.
3. Xe đi thẳng phản ứng với xe đã lấn vào dòng: đi tiếp, né hay nhường, theo cỡ khe (Vu & Shimizu 2010). Hiện mới có né
   ngẫu nhiên với `p_cut`, `p_front` (`MO_HINH` 12.2).
4. Làn ra. Cách thứ nhất: vẫn rút làn đích lúc sinh xe, rồi lách dần tới. Cách thứ hai: chọn làn khi tới nút. Cả hai
   cách đều cần chốt khi nào xe bỏ làn đích và nhận làn gần nhất.
5. Ô tô có lách trong giai đoạn 2 không, hay chỉ nhích, lấn dòng, rồi đổi làn ở giai đoạn 3.
6. Khoá nút. `MO_HINH` 11.3 cấm nhích từng vùng vì xe đứng giữa dòng sẽ giữ chính các xe nó đang chờ. Với hướng mới,
   vòng chờ đó phải được gỡ bằng phản ứng nhường, né của xe đi thẳng (ý 3) và bằng luật phá vòng chờ (`MO_HINH` 12.7).
   Cần chứng minh hoặc đo.
7. Số liệu. Vu & Shimizu (2010) đo xe rẽ trái ở Hà Nội; Sil và cs. (2018) đo xe quay đầu ở chỗ mở dải phân cách. Dùng
   cho xe quay đầu ở nút này vẫn là giả định, cần video.

#### Bước 1 đã làm (04/12/2026, chưa commit): luật đoạn và lấn dòng

Công tắc `uturn_creep` (mặc định bật), mô tả ở `MO_HINH` 11.3. Bước này chỉ đổi phần đàm phán; đường đi vẫn là cung cố
định. Tắt công tắc thì kết quả seed 1 giống hệt HEAD. Đo trên kịch bản UI, 7.180 tick:

| | Mốc `6411f09`, seed 1 / 3 | HEAD, seed 1 | Bước 1, seed 1 / 3 |
| --- | --- | --- | --- |
| Số xe qua nút | 4.587 / 4.644 | 4.327 | 4.528 / 4.626 |
| Hàng sát dải phân cách NW / SE lâu nhất (m) | 66 / 53; 46 / 50 | 234 / 254 | 144 / 195; 57 / 50 |
| Số xe phải chờ ngoài đầu nhánh | 2 / 1 | 104 | 49 / 1 |
| Ô tô quay đầu đứng ở vạch lúc xanh, lâu nhất (s) | 29,6 / 29,2 | 194,6 | 59,2 / 61,4 |
| Xe rẽ trái bị chắn lâu nhất (s); số lần ≥ 5 s | 24,8; 8 / 38,6; 29 | 26,8; 7 | 3,8; 0 / 23,4; 4 |
| Phanh > 8 m/s² | 157 / 185 | 211 | 150 / 106 |

Chưa đạt:

- Seed 1 vẫn tắc một phần ở SE và NW. Ô tô chờ ở vạch phần lớn là do xe rẽ phải nhập vào làn ra (khoảng 2/3 số tick),
  rồi đến xe rẽ trái (khoảng 1/4). Chỉ khoảng 10 % là do khe của dòng đi thẳng, mà luật lấn dòng chỉ ép được dòng này.
  Công tắc thử `uturn_force_right=True` (tắt) cho ép thêm xe rẽ phải chưa cam kết. Seed 1 khi đó về gần mốc: hàng
  66 / 48 m, 2 xe ngoài nhánh. Nhưng xe rẽ trái lại bị chắn tới 18–21 s, và đứng ở vạch lúc xanh ở seed 3 vẫn là 68 s.
  Cần chủ dự án chốt: xe quay đầu có được ép xe rẽ phải không.
- Seed 3: xe 819 vào hành lang rồi bị chặn, đứng trên lối rẽ trái 23 s.
- Test `test_no_uturner_stands_in_the_stream` hỏng: xe máy rẽ trái 325 (không phải xe quay đầu) đứng 23,6 s trong nút.

#### Bước 2 (chốt 04/12/2026): làn đích động và ôm cua rộng

Mô hình ở `MO_HINH` 4.5. Bước này trả lời các câu 1, 4 và 5 trong danh sách cần chốt ở trên. Chủ dự án đã chốt:

1. Bị chặn quá $t_d = 2$ s ở chỗ chờ 1 lúc xanh thì làn đích lùi một bậc về phía dải phân cách.
2. Quay xong, xe lách dần về làn muốn bằng luật đổi làn chung.
3. Ô tô mở cua sang phải trong nút, xuất phát từ làn cũ. Ở SE và NW, xe ra được làn 5 hoặc 4 thay vì chỉ làn 6. Đây
   là hành vi thực tế, khiến xe linh hoạt hơn.

Code do Sonnet làm. Công tắc `uturn_retarget`; tắt thì kết quả giống bước 1 từng bit. Các việc:

- **a.** `scripts/build_layout.py`: dựng connector mở cua `{a}_{a}_k{k}_s{Δ}` theo `MO_HINH` 4.5, với $d$ theo (22a).
  - Kiểm bán kính, mặt đường, dải phân cách và chỗ trong nút.
  - Feature cũ giữ nguyên từng byte; bản GAMA tự lọc bỏ connector quay đầu.
- **b.** Bảng làn ra (`python_sim.py`, khoảng dòng 1613): thêm các lựa chọn mở cua. Làn muốn vẫn rút từ bảng cũ, nên
  nhu cầu và làn muốn không đổi.
- **c.** Ở chỗ chờ 1: đếm thời gian bị chặn lúc xanh. Quá $t_d$ thì đổi sang lựa chọn gần dải phân cách kế tiếp, cùng làn
  xuất phát, và chỉ khi chưa vào connector.
- **d.** Vùng xung đột và hành lang rẽ trái (`_left_span`) tính lại theo band mới; bộ nhớ đệm theo movement id đã có.
- **e.** Đường ra: dùng làn muốn làm đích đổi làn.
- **f.** Observer vẽ đúng.

Kiểm trên seed 1, 3, 5, 6, theo các tiêu chí "Xong khi" bên dưới. Đo thêm:

- số lần đổi làn đích;
- làn ra thực tế theo nhánh;
- số lần dùng từng connector mở cua.

Rủi ro:

- Lúc mở cua, ô tô phải nhường xe đi thẳng ở làn kế bên; dòng này dày thì nó vẫn chờ.
- Cung nằm sâu hơn vào nút tới 9 m, nên có thể chạm thêm luồng khác.

Còn treo: `uturn_force_right` (ép xe rẽ phải). Đo lại sau bước 2; có thể không cần.

**Kết quả bước 2 (04/12/2026, chưa commit).** Đã cài đủ a–f: 8 connector ôm cua, mọi connector có bán kính ≥ 6,4 m và
nằm trên mặt đường; tắt công tắc thì giống bước 1 từng bit. Bật lên thì không đạt tiêu chí nào và kém hơn bước 1:

| Seed | Qua nút | Hàng chờ NW/SE (m) | Đứng ở vạch lúc xanh, lâu nhất | Chắn xe rẽ trái, lâu nhất / số lần ≥ 5 s |
| --- | --- | --- | --- | --- |
| 1, tắt (= bước 1) | 4528 | 144/195 | 59,2 s | 3,8 s / 0 |
| 1, bật | 3972 | 261/250 | 322,8 s | 33,4 s / 5 |
| 3, bật | 4643 | 87/50 | 64,2 s | 25,8 s / 5 |
| 5, tắt / bật | 4539 / 4494 | 51/54 / 53/36 | 63,8 / 43,2 s | 25,4 / 20,6 s |
| 6, bật | 4407 | 188/146 | 56,2 s | 30,8 s / 12 |

Nguyên nhân chính: đường ôm cua đi chung hành lang rẽ trái 18–24 m (connector thường chỉ 7–11 m), nên luật đoạn của
bước 1 thành luật cả đường; xe đổi đường xong đứng ngay đầu connector, nhường xe rẽ trái đang bò, và có lúc khoá nhau
(seed 1). Connector rộng cả bề ngang làm xe chạy nhanh gấp 3 trên cung vì hệ số quãng đường bị chặn (lỗi B ở trên),
nên phải dùng connector hẹp 2 sublane. Đặt mặc định tắt (việc A).

Xong khi, ở seed 1–3 và thêm 5, 6; kịch bản UI; 1.436 s:

- không xe quay đầu nào đứng ở vạch hay ở mũi dải phân cách quá một chu kỳ đèn;
- hàng sát dải phân cách NW, SE lúc đèn vàng không dài thêm qua 3 chu kỳ liên tiếp, và không xe nào phải chờ ngoài
  đầu nhánh;
- xe rẽ trái cùng nhánh bị xe quay đầu chắn < 5 s;
- số xe qua nút không thấp hơn mốc (seed 1: 4.321 xe tới giây 1.346, đo trên `6411f09`);
- số lần phanh > 8 m/s² không tăng so với mốc, thân xe không chồng nhau, `jam_removed = 0`.

#### Ghi chép của việc 1 cũ: ô tô quay đầu chắn xe rẽ trái cùng nhánh (đo trên `6411f09`)

- `test_uturn_20261129.py::UiScenarioTests::test_no_uturner_stands_in_the_stream`.
- Ô tô 565, `SE_SE_k4` (`j = 2`), đứng từ giây 238, đầu xe ở 6,5 m trên 13,5 m, đèn xanh suốt. Nó chờ dòng đi thẳng
  từ NW chạy kín (`minor_wait`), và thân nó chắn xe rẽ trái SE.
- Đây là giới hạn đã ghi ở `MO_HINH_QUAY_DAU.md`, Phụ lục B (chỗ chờ của ô tô ở SE, NW).
- Không phải do merge làm hỏng code. Cùng kịch bản, seed 1:

| | Chắn lâu nhất | Số xe đứng ≥ 20 s |
| --- | --- | --- |
| Trước merge, 3 % xe nặng | 1,6 s | 13 |
| Sau merge, 3 % xe nặng | 1,6 s | 1 |
| Sau merge, 1,5 % xe nặng (mặc định) | 26,4 s | 8 (7 rẽ trái NW, 1 quay đầu SE) |

- Hướng sửa cũ: ô tô quay đầu chờ **trước** vùng cắt rẽ trái cùng nhánh đầu tiên, kể cả khi vùng đang trống, trừ khi
  đi được hết đường. `6222dc5` đã làm đúng hướng này (chờ ở vạch) và gây tắc (việc 0). Thay bằng việc 1 mới.

#### 1a. Bổ sung 03/12/2026: ảnh UI, hàng sát dải phân cách NW và SE dài hết nhánh (đo trên `6411f09`)

Ảnh chụp lúc NW, SE đèn vàng. Hàng ở dải sublane rẽ trái (sát dải phân cách) của NW và SE dài gần hết nhánh
(khoảng 125 m), gồm ô tô, xe máy một cột và 4–5 xe buýt ở SE. Các sublane còn lại vẫn chạy. NE, SW bình thường.
Đây là dạng dồn hàng của việc 1: ô tô quay đầu không chỉ chắn rẽ trái lúc đứng trong nút, mà còn chắn từ trước vạch dừng.

Đo trên kịch bản của UI (3.000 xe/h mỗi nhánh, cấu hình mặc định, kế hoạch cố định 43/47):

- **Seed 1, lần vết SE.** Ô tô quay đầu 565 (`SE_SE_k4`, sublane 8–9) tới vạch lúc pha HDT sắp hết. Nó đứng 7,0 m
  trước vạch (tính từ tâm xe) suốt đèn đỏ. Sang xanh nó còn chờ thêm 8 s trước vạch (`minor_wait`, luật cả đường), vào
  connector được 4,5 m rồi đứng 26 s. Ô tô quay đầu 575 bám nó (`seam_follow`) và đứng ở vạch suốt phần còn lại của pha.
  Cả hai chỉ quay đầu được khi đèn vàng cắt dòng đi thẳng từ NW. Từ lúc 575 đứng ở vạch tới hết pha xanh, hàng sát
  dải phân cách SE dài 32–35 m và trong nút chỉ có 0–1 xe rẽ trái SE. Sau pha, hàng dài 48 m.
- **Seed 3, NW.** Hàng sát dải phân cách lúc NW đèn vàng dài dần 22 → 33 → 45 → 39 m (t = 536–806 s). Ở hai lần đầu,
  một ô tô quay đầu đứng 25–27 s trên `NW_NW_k4`. Ở lần thứ hai, ba xe rẽ trái đầu hàng đứng ở vạch 22–25 s. Sau đó
  hàng tự xả.
- **Đối chứng, seed 1, `p_uturn = 0`.** Hàng sát dải phân cách NW, SE lúc đèn vàng dài 0 m ở 29/32 lần đo. Lần dài nhất
  53 m, xả hết ở pha sau.
- Chưa dựng lại đúng cảnh trong ảnh. Seed 1, 2, 3 chạy 1.436 s (UI chỉ sinh demand cho 8.000 tick = 1.600 s), và lần nào
  hàng cũng tự xả. Cần seed, lưu lượng và thời điểm của lần chạy trong ảnh. Chỉ cần chụp ô thông tin của UI.
- Trong sim, thân xe không chồng nhau lần nào ở seed 1–3 (kiểm mỗi 25 tick). Các thân chồng nhau trong ảnh là lỗi vẽ,
  xem "Việc nhỏ kèm theo".
- Ô tô quay đầu **thứ hai** đứng ở vạch, trên sublane 8–9 của SE, nên chắn xe rẽ trái dù chưa vào nút. Hai cách đã nêu,
  chưa thử: không cho ô tô quay đầu thứ hai lên vạch khi xe trước còn chờ trong nút; cho xe rẽ trái đứng sau ô tô quay
  đầu vượt lên bằng sublane 10–11. Việc 1 mới phải giải được cả cảnh này.
- Chưa rõ vì sao 565 đứng cách vạch 7,0 m suốt đèn đỏ. Điểm dừng theo `_stop_position` cho ô tô vào khoảng 2,75–3,95 m
  (đã kiểm lại 04/12: `length/2 + STOP_MARGIN + queue_stop_offset`, `queue_stop_offset` của ô tô rút trong 0–1,2 m).

### 2. Bám xe giữa hai connector khác nhau

Xét lại sau việc 1: nếu giai đoạn 2 dùng một đường tham chiếu cho mỗi nhánh và loại xe, các cặp khác `k` có thể không
còn.

Hai xe quay đầu cùng nhánh, khác `k`, xe sau nhanh hơn (đo trên `6411f09`):

| Nhánh | k xe trước, k xe sau | Phanh lớn nhất của xe sau (m/s²) |
| --- | --- | --- |
| NE | 0, 1 | 18,0 |
| NE | 0, 2 | 10,5 |
| NE | 1, 0 và 2, 0 | 7,5 |
| SW | 0, 1 | 18,1 |
| SE | 1, 0 | 13,8 |
| NW | 1, 0 | 13,9 |

Lỗi có từ trước merge (nhánh cũ cho cùng số ở NE và SE).

Hướng sửa, từ đọc code, chưa chứng minh: `SimulatorAdapter.step` trong `JN` thay điểm dừng cố định bằng đuôi xe dẫn
đang chạy, nhưng chỉ với quyết định `seam_follow` (vòng `seam_targets`, đã kiểm lại 04/12). Cặp khác `k` nhận lý do
`diverge` nên vẫn dừng ở điểm cố định. Khi mở cho `diverge`, cần thêm:

- hai xe chạy trên hai connector khác nhau, nên `leader.position` không so thẳng với vị trí xe sau được; phải chiếu đuôi
  xe dẫn sang connector của xe sau;
- `diverge_followers` giờ còn dùng trong luật cam kết của `6222dc5` (`JN`, quanh dòng 1509), nên sửa ở đây sẽ đụng
  luật đó.

Xong khi: không cặp nào ở bảng trên phanh quá 7,5 m/s², không thân nào chồng nhau.

### 3. Dàn hàng ở vạch dừng

Hiện mọi xe máy quay đầu bị ghim vào một sublane: `_route_target_lane` trong `SIM` trả về đúng
`option["lane"]`, nên sublane bên cạnh không hợp lệ với mọi luật tìm chỗ trống (đã kiểm lại 04/12).

Cần sửa trong `SIM`:

- `_route_target_lane`: xe máy được đứng ở `option["lane"]` hoặc lùi ra ngoài tối đa 2 sublane, không quá `option["conn_lane"]`;
- `_choose_lane`: hai chỗ chỉ xét `maneuver == "left"` (lấp hàng khi đèn đỏ, và `left_queue`) cần nhận thêm xe máy `"uturn"`.

Xong khi: cột 3 xe máy ở đèn đỏ chiếm 2 sublane ở cả 4 nhánh, bằng rẽ trái (bản thử đã đạt).

Nếu việc 0 giữ luật chờ ở vạch: luật đó bỏ qua xe máy (`not ag.motorbike`). Xe máy dàn ra `j ≥ 1` cắt đường rẽ trái
cùng nhánh nhưng vẫn không phải chờ ở vạch. Theo số đo ở việc 0, không nên bắt chúng chờ.

### 4. Đi theo nhóm

- Đã có: theo xe dẫn (`MO_HINH_QUAY_DAU.md` 8.4).
- Thiếu: `group_size` và `group_moto` gom theo `(arm, corridor)`, nên hai xe khác `k` không cùng nhóm. Cần gom theo nhánh.
- Luật `group_claim` (nhóm giữ khe) của `main` chỉ cho rẽ trái. Không mở cho quay đầu: quay đầu là luồng ưu tiên thấp nhất.
- Nhóm theo Vu & Shimizu (2010) cũng là phần của giai đoạn 2 mới (việc 1): nhóm xe quay đầu nhích, lấn dòng cùng nhau.

### 5. Dàn hàng trong nút

Gộp vào việc 1 (04/12/2026). Ghi chép cũ để tham khảo:

- `_spread_left_queue` chỉ gọi khi `members[0].turn == "left"`. Gọi `_spread_rows` cho xe máy quay đầu, dải 3 sublane sát dải phân cách, `cars=False`.
- Hàng chỉ gồm xe cùng connector; xe khác `k` bị coi là xe cắt. Cần nhìn thấy nhau theo nhánh.
- Bản thử: SE và NW thành hàng 2 xe. NE và SW có 3 lần dịch ngang nhưng hàng vẫn rộng 1; chưa rõ vì sao.

### 6. Lách trong nút

Gộp vào việc 1 (04/12/2026). Ghi chép cũ để tham khảo.

`_filter` trong `JN` đã nhận xe máy quay đầu. `filter_min_speed` lúc chạy là 0 (vì `LATERAL_FORWARD_TIE = False` trong
`SIM`), nên tốc độ **không** phải thứ chặn. `p_uturn=0.3`, 1.500 tick:

| | Xe quay đầu trên connector | Bị xung đột giữ | Qua hết điều kiện đầu | Lần lách | Lần né |
| --- | --- | --- | --- | --- | --- |
| Seed 3, trước merge | 169 xe | 6 xe | 93 tick | 0 | 3 |
| Seed 3, sau merge | 178 xe | 9 xe | 121 tick | 0 | 0 |
| Seed 1, trước merge | 163 xe | 16 xe | 157 tick | 1 | 6 |
| Seed 1, sau merge | 171 xe | 8 xe | 129 tick | 3 | 14 |

- Ít xe bị giữ, và gần như mọi sublane ứng viên bị loại ở bước cuối (chỗ trống, hoặc dải mới vẫn cắt xe đang giữ).
  Giả thuyết: dịch ra ngoài trên cùng connector vẫn phải cắt cùng dòng xe đó. Chưa đo bước nào loại.
- Nới điều kiện tốc độ sẽ không có tác dụng. Lách nhiều hơn phải đến từ dàn hàng.
- `test_uturners_filter_and_are_evaded` giờ cộng dồn seed 3, 5, 6 (`6222dc5`).

## Cần chốt trước khi làm việc 3

Xe dàn ra sublane ngoài thứ `j` thì làn ra:

- **dịch theo** (`e = k + j`): các xe chạy song song, không cắt nhau trên cùng connector. Đề xuất chọn cách này;
- **giữ làn đã rút**: phải đổi connector, dễ cắt nhau.

Chỉ cần chốt nếu làm việc 3 trước việc 1. Nếu việc 1 cho xe lách tới làn ra khi đang chạy (câu hỏi 4), câu hỏi này
đổi nghĩa: chỗ đứng ở vạch chỉ quyết định đường đi ở giai đoạn 1 và 2.

## Ràng buộc

- Mỗi việc 1, 3, 4 có công tắc riêng, mặc định bật. Thêm tên công tắc vào `DEFAULT_CONFIG` (`sim_config.py`), vào
  `saved_driving_behavior` (policy đã lưu thì tắt) và vào `NegotiationParams.__setstate__` nếu nằm ở đó.
- Xe ở `j ≥ 1` cắt đường rẽ trái cùng nhánh ở sublane trong hơn, ở cả 4 nhánh. Xe quay đầu nhường xe rẽ trái.
- Hai xe ngang nhau trên cùng connector không cắt nhau. Ở SE và NW chúng có vùng `diverge` chung lúc xuất phát.
- `k = 0` với `k = 1` không cắt nhau ở mọi cặp `j` từ 0 đến 2. Chưa kiểm `k` chênh từ 2; theo `MO_HINH_QUAY_DAU.md` 2.7 thì có cặp cắt.
- Sửa file `.py` hoặc `.pxd` xong phải build lại bản native (`python-simulation/scripts/build_native.py`), nếu dùng bản native.
- Đánh giá mọi thay đổi trên nhiều seed, và trên cả hàng chờ trước vạch, không chỉ trên xe trong nút.
- Chạy test trên máy này: chỉ có `python3`, không có pytest. Từ `python-simulation/`:
  `PYTHONPATH=simulation:tests python3 -m unittest -v test_uturn_20261129.<Lớp>.<test>`. Python thuần chạy 1.500 tick
  kịch bản UI trong khoảng 46 s.

## Số đo mốc

Đo trên `6411f09`; phải đo lại sau việc 0. 3.000 tick, 3.000 xe/h mỗi nhánh, cấu hình mặc định. "Bản thử" = việc 3 và 5
ghép thô, chưa có trong repo.

| | Sau merge, seed 1 / 2 | Bản thử, seed 1 / 2 |
| --- | --- | --- |
| Xe quay đầu đứng ngang hàng ở vạch | 12 % / 6 % | 19 % / 13 % |
| Xe quay đầu đứng ngang hàng trong nút | 9 % / 16 % | 15 % / 21 % |
| Số lần phanh > 8 m/s² khi quay đầu | 7 / 11 | 10 / 17 |
| Xe qua nút | 1799 / 1882 | 1799 / 1879 |
| Xe bị gỡ vì kẹt | 0 / 0 | 0 / 0 |

Ở vạch dừng, 75 % thời gian chờ của xe quay đầu có xe quay đầu khác cách dưới 8 m, nhưng chỉ 31 % là cùng connector.
Bản thử làm tăng phanh gấp và mới đo 2 seed: không bê nguyên vào.

## Việc nhỏ kèm theo

- **Góc thân xe trên cua** (`_update_yaw` trong `scripts/lvl_observer_server.py`, code của Khai Tran). Xe ôm cua không
  lách vẫn bị vẽ lệch. Trung vị ở 1 tick mỗi snapshot: quay đầu SE, NW 6–9° (tối đa 11°) với xe máy; rẽ phải 2,6°; rẽ
  trái 1,6°. Ở 5 tick, xe máy quay đầu ở SE, NW chạm giới hạn 30°. Đã chốt giữ cách vẽ của `main`; nên báo Khai Tran
  trước khi sửa.
  - `interp_yaw` trong `python-simulation/ui/observer.html` chỉ nội suy góc do `_update_yaw` trả về. Giữ `interp_yaw`
    tức là giữ hàm này, nên phải sửa ngay trong hàm.
  - Nguyên nhân có thể (đọc code 04/12, chưa chạy thử): hàm so quãng xe đi giữa hai snapshot với tiếp tuyến tại điểm
    cuối. Trên cua, cách này lệch khoảng nửa góc xe quay được giữa hai snapshot, về phía ngoài cua. Cách giải thích này
    khớp số đo: cua gắt nhất (quay đầu SE, NW) lệch nhiều nhất, và 5 tick mỗi snapshot thì chạm 30°. Hướng sửa: so với
    trung bình của tiếp tuyến đầu và tiếp tuyến cuối.
  - Thêm 03/12/2026, chưa đo: ảnh UI có ô tô vẽ xoay chéo giữa hàng NW, chồng lên xe đứng cạnh, trong khi thân xe trong
    sim không chồng nhau (mục 1a). Cùng hàm: xe đứng yên giữ nguyên góc cũ, nên ô tô dừng giữa lúc dịch ngang vẫn được vẽ
    lệch tới 0,3 rad. Góc thân ô tô 4,5 m khi đó chìa ra khoảng 0,7 m, trong khi khe ngang trong sim chỉ 0,1 m.
- **Xe vẽ chồng nhau ở đầu nhánh** (UI, không riêng quay đầu). `roadPosition` trong `python-simulation/ui/observer.html`
  kẹp `progress` vào `[0, total]`. Khi đầu đường còn xe, `_create_vehicle` trong `SIM` đặt xe mới ở vị trí âm (vòng
  `position = min(...)` rồi `_clear_entry_position`). Mọi xe ở vị trí âm bị vẽ chồng lên nhau ở đầu nhánh, khớp với
  hai ô tô chồng nhau ở đầu NW trong ảnh. Không cần hàng dài mới gặp: seed 2 có 1–2 xe ở vị trí âm ở SW, SE (3/64 lần đo).
  Hướng sửa: không vẽ xe có `progress < 0`, ghi số xe đang chờ vào cạnh tên nhánh. Với luật chờ ở vạch (việc 0), có lúc
  tới 104 xe ở vị trí âm.
- `MO_HINH_QUAY_DAU.md` còn ghi tỷ lệ xe nặng 0,03 (bảng 1.7 và 14.1); mặc định mới là 0,015.
- `MO_HINH_QUAY_DAU.md`, Phụ lục B ghi chỗ chờ của ô tô ở SE, NW "chưa có luật tránh"; giờ đã có luật của `6222dc5`
  (việc 0). Sửa cùng lúc viết mô hình cho việc 1.
- Việc 1 cũ ghi "đầu xe ở 6,5 m"; mục 1a ghi "vào connector được 4,5 m". Cần ghi rõ đo từ đầu xe hay tâm xe.
- Chưa ghi vì sao các lần chạy dừng ở 1.436 s, ít hơn 1.600 s demand của UI.
- `scripts/measure_junction_negotiation.py` và `scripts/trace_gama_2025.py` dựng tên connector bằng `{arm}_{to_arm}`. Script đầu bỏ sót xe quay đầu; script sau chỉ cho GAMA, không có quay đầu.
