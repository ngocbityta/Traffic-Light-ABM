# Kế hoạch: lách, dàn hàng, bám xe và đi theo nhóm cho xe quay đầu

Ghi ngày 01/12/2026, sau khi merge `main` (`b262917`) vào `feat/uturn-model`.
Bổ sung 03/12/2026 từ một ảnh chụp UI: mục 1a và hai ý trong "Việc nhỏ kèm theo".
Chưa làm việc nào dưới đây. Mô hình: `MO_HINH_QUAY_DAU.md`. Lỗi đã biết: `python-simulation/LOI_DA_BIET.md`.

Ký hiệu: `SIM` = `python-simulation/simulation/python_simulation/python_sim.py`,
`JN` = `python-simulation/simulation/python_simulation/junction_negotiation.py`.

## Thứ tự làm

| # | Việc | Độ khó |
| --- | --- | --- |
| 1 | Ô tô quay đầu ở SE chắn xe rẽ trái cùng nhánh 26,4 s; cả xe thứ hai đứng ở vạch (1a) | vừa |
| 2 | Bám xe giữa hai connector khác nhau | vừa |
| 3 | Dàn hàng ở vạch dừng (xe máy) | dễ |
| 4 | Đi theo nhóm theo nhánh | vừa |
| 5 | Dàn hàng trong nút (xe máy) | khó |
| 6 | Lách trong nút (xe máy) | vừa đến khó |

Bám xe trên cùng connector đã tốt (phanh tối đa 2,7 m/s² với xe máy), không cần làm.
Ô tô không dàn hàng và không lách khi quay đầu: bán kính quay phải ≥ 6,4 m.

### 1. Ô tô quay đầu chắn xe rẽ trái cùng nhánh

- `test_uturn_20261129.py::UiScenarioTests::test_no_uturner_stands_in_the_stream`.
- Ô tô 565, `SE_SE_k4` (`j = 2`), đứng từ giây 238, đầu xe ở 6,5 m trên 13,5 m, đèn xanh suốt. Nó chờ dòng đi thẳng
  từ NW chạy kín (`minor_wait`), và thân nó chắn xe rẽ trái SE.
- Đây là giới hạn đã ghi ở `MO_HINH_QUAY_DAU.md`, Phụ lục B (chỗ chờ của ô tô ở SE, NW). Việc 2 đến 6 không sửa được:
  chúng chỉ đổi xe máy hoặc bám xe.
- Không phải do merge làm hỏng code. Cùng kịch bản, seed 1:

| | Chắn lâu nhất | Số xe đứng ≥ 20 s |
| --- | --- | --- |
| Trước merge, 3 % xe nặng | 1,6 s | 13 |
| Sau merge, 3 % xe nặng | 1,6 s | 1 |
| Sau merge, 1,5 % xe nặng (mặc định) | 26,4 s | 8 (7 rẽ trái NW, 1 quay đầu SE) |

- Hướng sửa, chưa thử: ô tô quay đầu chờ **trước** vùng cắt rẽ trái cùng nhánh đầu tiên, kể cả khi vùng đang trống, trừ
  khi đi được hết đường. Rủi ro: giảm số ô tô quay đầu qua được mỗi pha.
- Xong khi: chắn dòng < 5 s ở nhiều seed. Mốc 0 xe đứng ≥ 20 s còn vướng xe rẽ trái NW, phải xét riêng.

#### 1a. Bổ sung 03/12/2026: ảnh UI, hàng sát dải phân cách NW và SE dài hết nhánh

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

Thêm vào việc 1:

- Hướng sửa phải tính cả ô tô quay đầu **thứ hai**. Xe này đứng ở vạch, trên sublane 8–9 của SE, nên chắn xe rẽ trái
  dù chưa vào nút. Chỉ dời điểm chờ của xe đầu thì không đủ. Hai cách, chưa thử:
  - không cho ô tô quay đầu thứ hai lên vạch khi xe trước còn chờ trong nút;
  - cho xe rẽ trái đứng sau ô tô quay đầu vượt lên bằng sublane 10–11.
- Chưa rõ vì sao 565 đứng cách vạch 7,0 m suốt đèn đỏ. Điểm dừng theo `_stop_position` cho ô tô vào khoảng 2,75–3,95 m.
- Thêm vào "Xong khi": hàng sát dải phân cách NW, SE lúc đèn vàng không dài thêm qua 3 chu kỳ liên tiếp, ở seed 1–3,
  trong 1.436 s.

### 2. Bám xe giữa hai connector khác nhau

Hai xe quay đầu cùng nhánh, khác `k`, xe sau nhanh hơn:

| Nhánh | k xe trước, k xe sau | Phanh lớn nhất của xe sau (m/s²) |
| --- | --- | --- |
| NE | 0, 1 | 18,0 |
| NE | 0, 2 | 10,5 |
| NE | 1, 0 và 2, 0 | 7,5 |
| SW | 0, 1 | 18,1 |
| SE | 1, 0 | 13,8 |
| NW | 1, 0 | 13,9 |

Lỗi có từ trước merge (nhánh cũ cho cùng số ở NE và SE).

Hướng sửa, từ đọc code, chưa chứng minh: `SimulatorAdapter.step` trong `JN` thay điểm dừng
cố định bằng đuôi xe dẫn đang chạy, nhưng chỉ với quyết định `seam_follow`. Cặp khác `k` nhận
lý do `diverge` nên vẫn dừng ở điểm cố định.

Xong khi: không cặp nào ở bảng trên phanh quá 7,5 m/s², không thân nào chồng nhau.

### 3. Dàn hàng ở vạch dừng

Hiện mọi xe máy quay đầu bị ghim vào một sublane: `_route_target_lane` trong `SIM` trả về đúng
`option["lane"]`, nên sublane bên cạnh không hợp lệ với mọi luật tìm chỗ trống.

Cần sửa trong `SIM`:

- `_route_target_lane`: xe máy được đứng ở `option["lane"]` hoặc lùi ra ngoài tối đa 2 sublane, không quá `option["conn_lane"]`;
- `_choose_lane`: hai chỗ chỉ xét `maneuver == "left"` (lấp hàng khi đèn đỏ, và `left_queue`) cần nhận thêm xe máy `"uturn"`.

Xong khi: cột 3 xe máy ở đèn đỏ chiếm 2 sublane ở cả 4 nhánh, bằng rẽ trái (bản thử đã đạt).

### 4. Đi theo nhóm

- Đã có: theo xe dẫn (`MO_HINH_QUAY_DAU.md` 8.4).
- Thiếu: `group_size` và `group_moto` gom theo `(arm, corridor)`, nên hai xe khác `k` không cùng nhóm. Cần gom theo nhánh.
- Luật `group_claim` (nhóm giữ khe) của `main` chỉ cho rẽ trái. Không mở cho quay đầu: quay đầu là luồng ưu tiên thấp nhất.

### 5. Dàn hàng trong nút

- `_spread_left_queue` chỉ gọi khi `members[0].turn == "left"`. Gọi `_spread_rows` cho xe máy quay đầu, dải 3 sublane sát dải phân cách, `cars=False`.
- Hàng chỉ gồm xe cùng connector; xe khác `k` bị coi là xe cắt. Cần nhìn thấy nhau theo nhánh.
- Bản thử: SE và NW thành hàng 2 xe. NE và SW có 3 lần dịch ngang nhưng hàng vẫn rộng 1; chưa rõ vì sao.

### 6. Lách trong nút

`_filter` trong `JN` đã nhận xe máy quay đầu. `filter_min_speed` lúc chạy là 0, nên tốc độ **không** phải thứ chặn.
`p_uturn=0.3`, 1.500 tick:

| | Xe quay đầu trên connector | Bị xung đột giữ | Qua hết điều kiện đầu | Lần lách | Lần né |
| --- | --- | --- | --- | --- | --- |
| Seed 3, trước merge | 169 xe | 6 xe | 93 tick | 0 | 3 |
| Seed 3, sau merge | 178 xe | 9 xe | 121 tick | 0 | 0 |
| Seed 1, trước merge | 163 xe | 16 xe | 157 tick | 1 | 6 |
| Seed 1, sau merge | 171 xe | 8 xe | 129 tick | 3 | 14 |

- Ít xe bị giữ, và gần như mọi sublane ứng viên bị loại ở bước cuối (chỗ trống, hoặc dải mới vẫn cắt xe đang giữ).
  Giả thuyết: dịch ra ngoài trên cùng connector vẫn phải cắt cùng dòng xe đó. Chưa đo bước nào loại.
- Nới điều kiện tốc độ sẽ không có tác dụng. Lách nhiều hơn phải đến từ việc 5 (dàn hàng).
- `test_uturners_filter_and_are_evaded` chỉ thử seed 3 với sự kiện hiếm. Nên thử nhiều seed và tính tổng.

## Cần chốt trước khi làm việc 3

Xe dàn ra sublane ngoài thứ `j` thì làn ra:

- **dịch theo** (`e = k + j`): các xe chạy song song, không cắt nhau trên cùng connector. Đề xuất chọn cách này;
- **giữ làn đã rút**: phải đổi connector, dễ cắt nhau.

## Ràng buộc

- Mỗi việc 3, 4, 5, 6 có công tắc riêng, mặc định bật. Thêm tên công tắc vào `DEFAULT_CONFIG`, vào
  `saved_driving_behavior` (policy đã lưu thì tắt) và vào `NegotiationParams.__setstate__` nếu nằm ở đó.
- Xe ở `j ≥ 1` cắt đường rẽ trái cùng nhánh ở sublane trong hơn, ở cả 4 nhánh. Xe quay đầu nhường xe rẽ trái.
- Hai xe ngang nhau trên cùng connector không cắt nhau. Ở SE và NW chúng có vùng `diverge` chung lúc xuất phát.
- `k = 0` với `k = 1` không cắt nhau ở mọi cặp `j` từ 0 đến 2. Chưa kiểm `k` chênh từ 2; theo `MO_HINH_QUAY_DAU.md` 2.7 thì có cặp cắt.
- Sửa file `.py` xong phải build lại bản native (`python-simulation/scripts/build_native.py`).

## Số đo mốc

3.000 tick, 3.000 xe/h mỗi nhánh, cấu hình mặc định. "Bản thử" = việc 3 và 5 ghép thô, chưa có trong repo.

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

- **Góc thân xe trên cua** (`_update_yaw`, code của Khai Tran). Xe ôm cua không lách vẫn bị vẽ lệch. Trung vị ở
  1 tick mỗi snapshot: quay đầu SE, NW 6–9° (tối đa 11°) với xe máy; rẽ phải 2,6°; rẽ trái 1,6°. Ở 5 tick, xe máy quay đầu ở
  SE, NW chạm giới hạn 30°. Đã chốt dùng `interp_yaw` của `main`; nên báo Khai Tran trước khi sửa.
  - Thêm 03/12/2026, chưa đo: ảnh UI có ô tô vẽ xoay chéo giữa hàng NW, chồng lên xe đứng cạnh, trong khi thân xe trong
    sim không chồng nhau (mục 1a). Cùng hàm: xe đứng yên giữ nguyên góc cũ, nên ô tô dừng giữa lúc dịch ngang vẫn được vẽ
    lệch tới 0,3 rad. Góc thân ô tô 4,5 m khi đó chìa ra khoảng 0,7 m, trong khi khe ngang trong sim chỉ 0,1 m.
- **Xe vẽ chồng nhau ở đầu nhánh** (UI, không riêng quay đầu). `roadPosition` trong `python-simulation/ui/observer.html`
  kẹp `progress` vào `[0, total]`. Khi đầu đường còn xe, `_create_vehicle` trong `SIM` đặt xe mới ở vị trí âm (vòng
  `position = min(...)` rồi `_clear_entry_position`). Mọi xe ở vị trí âm bị vẽ chồng lên nhau ở đầu nhánh, khớp với
  hai ô tô chồng nhau ở đầu NW trong ảnh. Không cần hàng dài mới gặp: seed 2 có 1–2 xe ở vị trí âm ở SW, SE (3/64 lần đo).
  Hướng sửa: không vẽ xe có `progress < 0`, ghi số xe đang chờ vào cạnh tên nhánh.
- `MO_HINH_QUAY_DAU.md` còn ghi tỷ lệ xe nặng 0,03; mặc định mới là 0,015.
- `scripts/measure_junction_negotiation.py` và `scripts/trace_gama_2025.py` dựng tên connector bằng `{arm}_{to_arm}`. Script đầu bỏ sót xe quay đầu; script sau chỉ cho GAMA, không có quay đầu.
- `scripts/test_lvl_observer_ui.py::...::test_controls_with_mocked_dom_canvas_and_api` rớt ở cả hai nhánh trước merge và sau merge, cùng một lỗi.
