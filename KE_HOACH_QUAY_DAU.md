# Kế hoạch: lách, dàn hàng, bám xe và đi theo nhóm cho xe quay đầu

Ghi ngày 01/12/2026, sau khi merge `main` (`b262917`) vào `feat/uturn-model`.
Chưa làm việc nào dưới đây. Mô hình: `MO_HINH_QUAY_DAU.md`. Lỗi đã biết: `python-simulation/LOI_DA_BIET.md`.

Ký hiệu: `SIM` = `python-simulation/simulation/python_simulation/python_sim.py`,
`JN` = `python-simulation/simulation/python_simulation/junction_negotiation.py`.

## Thứ tự làm

| # | Việc | Độ khó |
| --- | --- | --- |
| 1 | Xe quay đầu chắn dòng 26,4 s (phát sinh sau merge) | chưa rõ |
| 2 | Bám xe giữa hai connector khác nhau | vừa |
| 3 | Dàn hàng ở vạch dừng (xe máy) | dễ |
| 4 | Đi theo nhóm theo nhánh | vừa |
| 5 | Dàn hàng trong nút (xe máy) | khó |
| 6 | Lách trong nút (xe máy) | vừa đến khó |

Bám xe trên cùng connector đã tốt (phanh tối đa 2,7 m/s² với xe máy), không cần làm.
Ô tô không dàn hàng và không lách khi quay đầu: bán kính quay phải ≥ 6,4 m.

### 1. Xe quay đầu chắn dòng

- `test_uturn_20261129.py::UiScenarioTests::test_no_uturner_stands_in_the_stream`.
- Trước merge: mốc "chắn dòng < 5 s" qua, test chỉ rớt vì 13 xe đứng ≥ 20 s trong nút.
- Sau merge: có xe quay đầu chắn dòng 26,4 s. Chưa biết xe nào, vì sao.
- Xong khi: chắn dòng < 5 s.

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

`_filter` trong `JN` đã nhận xe máy quay đầu, nhưng seed 3, `p_uturn=0.3`, 1.500 tick cho 0 lần lách
(trước và sau merge). Điều kiện chặn: phải đang chạy ≥ `filter_min_speed`, và đang bị xe cắt giữ trong 6 m.
Số lần xe đi thẳng né xe quay đầu ở cùng lần chạy giảm từ 3 xuống 0 sau merge; cần xem lại.
Xong khi: `test_uturners_filter_and_are_evaded` qua.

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
- `MO_HINH_QUAY_DAU.md` còn ghi tỷ lệ xe nặng 0,03; mặc định mới là 0,015.
- `scripts/measure_junction_negotiation.py` và `scripts/trace_gama_2025.py` dựng tên connector bằng `{arm}_{to_arm}`. Script đầu bỏ sót xe quay đầu; script sau chỉ cho GAMA, không có quay đầu.
- `scripts/test_lvl_observer_ui.py::...::test_controls_with_mocked_dom_canvas_and_api` rớt ở cả hai nhánh trước merge và sau merge, cùng một lỗi.
