# Lỗi đã biết của simulator Python

Cập nhật 01/12/2026, sau khi merge `main` (`b262917`) vào `feat/uturn-model`.
Chạy toàn bộ test (`cd python-simulation && python -m pytest -q`): 2 fail (mục 4).
Mục 1 là lý do một luật đang bị tắt. Mục 2 và 3 là trạng thái trước merge này, giữ để
tra cứu: test ở mục 2 và test `EvasionTests` ở mục 3 nay đã qua. Việc sắp làm:
`docs/QUAY_DAU.md` mục 9.

## 1. Luật "dịch ngang gắn với quãng tiến" đang tắt

**Hiện trạng.** Cờ `LATERAL_FORWARD_TIE = False` trong
`simulation/python_simulation/python_sim.py`. Dịch ngang chạy như nhánh `main`:
theo thời gian, kể cả khi xe đứng, chỉ bị chặn nếu sắp đè lên xe khác. Luật được
thêm ngày 29/11 (`MO_HINH_QUAY_DAU.md` bản cũ trong git, mục 3.3) chỉ chạy khi bật cờ.

**Lỗi khi bật.** 6 test của `main` fail:

| Test | Động tác |
| --- | --- |
| `test_queue_spread_20261128.py::GapSeekTests::test_standing_rider_moves_up_beside_its_leader_at_red` | xe máy tìm khe trong hàng chờ |
| `test_queue_spread_20261128.py::LeftTurnRowTests::test_column_spreads_into_a_row_of_five_inside_the_band` | dàn hàng 5 xe rẽ trái |
| `test_left_turn_group.py::LeftTurnGroupTests::test_queue_forms_a_row_then_departs_from_the_exposed_side` | dàn hàng rẽ trái trong nút |
| `test_left_turn_group.py::LeftTurnGroupTests::test_stopped_approach_queue_uses_the_legal_width_at_red` | dàn hàng ở vạch dừng |
| `test_lane_change_followups_20261128.py::CorridorPassTests::test_right_turner_passes_inside_its_corridor` | xe rẽ phải lách qua xe chắn |
| `test_lane_change_followups_20261128.py::TargetLaneLeaderTests::test_change_under_way_stops_behind_the_body_in_the_target_lane` | chuyển làn dở sau xe đứng |

Ngoài ra số xe đứng ≥ 20 s trong nút (`test_no_uturner_stands_in_the_stream`)
là 19 khi bật cờ, 6 khi tắt.

**Nguyên nhân.**

- Các động tác trên bắt đầu khi xe đã đứng sát sau xe trước (xe máy dừng cách
  0,3 m). Luật chỉ cho đi ngang khi xe tiến tới, mà xe trước chắn nên xe không
  tiến được: động tác không bao giờ xong. Không có chuyện xe đè lên nhau.
- Hình học: xe máy đi chéo tối đa 30°, muốn ra ngang 0,8 m để đứng cạnh xe trước
  thì cần ít nhất 1,4 m phía trước. Các test trên đặt xe cách nhau 0,3 m, 1,1 m
  và 1,2 m.
- Chuyển làn dở còn bị khóa chéo với một luật cũ (`python_sim.py`, đoạn tính
  `needed` trong vòng `lateral_blocked`): đang chạy về phía xe đứng trong làn
  đích thì luật cũ cấm dịch (vì giữ khoảng cách khi chạy), đứng lại thì luật mới
  cấm.

**Muốn bật lại thì cần sửa.**

- Các động tác trên chọn chỗ khi xe còn chạy và còn ≥ 1,4 m phía trước, thay vì
  đợi đứng sát rồi mới dịch.
- Luật cũ cho nhập làn sau xe đứng khi xe kịp phanh dừng sau nó.
- Viết lại kịch bản của các test đặt xe đứng sát nhau: cho xe tới khi còn chạy.

## 2. Dải an toàn của xe nặng lấn sang xe đứng cạnh

**Test fail.** `test_python_sim.py::LeVanLuongTests::test_lateral_sweep_does_not_intersect_another_body`
(seed 1, tick 819, nhánh vào SE).

**Lỗi.** Xe nặng 310 nhập làn bắt buộc, đứng vắt hai làn gần vạch dừng rồi nhích
tới. Ô tô 406 dừng ngay cạnh. Dải an toàn của xe nặng (nửa bề rộng cộng phần thân
chìa ra `body_sweep`) lấn 0,12 m vào dải của ô tô. Thân thật không chạm nhau,
luôn cách hơn 0,1 m.

**Nguyên nhân.** Lúc đó xe nặng không dịch ngang. Đi qua chỗ đường gấp ở vạch
dừng, thân xe cứng xoay chéo nên nửa bề rộng tính cả `body_sweep` tăng từ 1,23
lên 1,69 m. Khi xe
tiến tới, code không kiểm tra phần thân chìa ra tăng thêm so với xe bên cạnh.

**Ghi chú.** Test pass trên `main` và khi bật cờ ở mục 1. Lỗi chỉ lộ ra với dòng
xe sau merge (có xe quay đầu), không do tắt luật trực tiếp gây ra.

## 3. Hai test fail sẵn trên `feat/uturn-model` trước khi merge

Chưa tìm nguyên nhân.

| Test | Kết quả | Test đòi |
| --- | --- | --- |
| `test_uturn_20261129.py::UiScenarioTests::test_no_uturner_stands_in_the_stream` | 6 xe đứng ≥ 20 s trong nút (trước merge: 12) | 0 xe |
| `test_logit_evade_20261116.py::EvasionTests::test_both_strategies_occur_and_shares_are_plausible` | tỉ lệ xe máy cắt đuôi 0,065 (trước merge: 0,077) | 0,08 đến 0,35 |

## 4. Hai test fail sau khi merge `main` ngày 01/12/2026

| Test | Kết quả | Test đòi |
| --- | --- | --- |
| `test_uturn_20261129.py::UiScenarioTests::test_no_uturner_stands_in_the_stream` | ô tô 565 quay đầu ở SE chắn xe rẽ trái cùng nhánh 26,4 s; 8 xe đứng ≥ 20 s. Trước merge: 1,6 s; 13 xe | chắn dòng < 5 s, 0 xe đứng ≥ 20 s |
| `test_uturn_20261129.py::SimulatorTests::test_uturners_filter_and_are_evaded` | seed 3: 0 lần lách, 0 lần né. Trước merge: 0 và 3. Seed 1: 3 và 14 (trước merge: 1 và 6) | cả hai > 0 |

Test đầu: code sau merge chạy với dòng xe cũ (3 % xe nặng) chỉ chắn 1,6 s và có 1 xe đứng ≥ 20 s,
nên 26,4 s lộ ra do dòng xe mới (1,5 %), không phải do merge làm hỏng code. Test sau dựa vào vài sự
kiện hiếm ở một seed. `main` không có hai test này. Xem `docs/QUAY_DAU.md` mục 9 (kế hoạch cũ: `git show 4064635:docs/KE_HOACH_QUAY_DAU.md`, việc 1 và 6).
