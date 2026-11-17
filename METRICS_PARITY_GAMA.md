# Bộ Metrics & Quy Trình Kiểm Chứng Mô Phỏng Python Thay Thế GAMA

Tài liệu này tổng hợp toàn bộ hệ thống **metrics**, **ngưỡng đạt chuẩn**, **công cụ kiểm định có sẵn trong repo**, và **kết quả đo thực tế trên commit `3d2e77a`** để xác định chính xác cần đo gì trước khi kết luận mô phỏng Python (`python-simulation/`) thay thế hoàn toàn GAMA.

> **Nguyên tắc cốt lõi:** Trong `LeVanLuongSimulator` (`python-simulation/simulation/python_simulation/python_sim.py`), hiện có **2 chế độ (`mode`)** với mục đích kiểm chứng hoàn toàn khác nhau:
> - `mode="gama_2025_6_4"`: Chế độ tái hiện 1-1 hành vi GAMA 2025.6.4 → **đo cả sai lệch quỹ đạo từng xe**.
> - `mode="safe"` (mặc định): Chế độ thay thế thực tế đã bổ sung an toàn hình học, nhường đường nút giao kiểu SUMO, phản xạ khởi hành, hãm cua và xả kẹt → **không** đòi hỏi khớp tọa độ từng xe 1-1 với GAMA, mà chứng minh thay thế qua **độ khớp vĩ mô + công suất xả hàng chờ + bất biến vật lý/an toàn (SSM)**.

---

## 1. Kiến trúc 2 chế độ mô phỏng & Chiến lược kiểm chứng

Hai mode trong `LeVanLuongSimulator` (`DT = 0.2s`/cycle, tức 5 cycles/giây; `STOP_MARGIN = 0.5m`):

| Thuộc tính | `mode="gama_2025_6_4"` (Bám sát GAMA) | `mode="safe"` (Thay thế chính thức) |
| :--- | :--- | :--- |
| **Mục tiêu** | Chứng minh lõi toán học/IDM/MOBIL/chuyển làn trên Python tái hiện đúng GAMA 2025.6.4 | Làm môi trường mô phỏng chuẩn thực tế, khắc phục các lỗi xuyên xe/kẹt nút của GAMA |
| **Thành phần bật/tắt** | Dùng `gama_2025_idm_mobil.py` và `gama_2025_transition.py`; **bỏ qua** `SafeStartupScheduler` và `curve_lat_accel` | Bật `SafeStartupScheduler`, yellow logit (Chauhan et al. 2022), `permitted_right_on_red_entries`, `JunctionNegotiator` (`box_clear=True`), `curve_lat_accel=3.0`, `curve_decel=2.0`, `max_decel=7.5`, `min_green=10.0`, `jam_timeout=120.0`, chuyển làn Bézier (`_choose_lane`), rẽ lọc làn xe máy |
| **Cách đối chiếu GAMA** | **1-1 từng xe & từng bước** trên cùng file demand 6 cột | **Thống kê vĩ mô nhiều seed + công suất xả + kiểm định an toàn/vật lý** |

```mermaid
flowchart TD
    A["Mục tiêu: Kiểm chứng Python thay thế GAMA"] --> B{"Chọn chế độ kiểm định"}
    B -->|"Chứng minh tái hiện lõi GAMA"| C["mode = gama_2025_6_4 + cùng Demand CSV"]
    B -->|"Chứng minh bản thay thế chạy chuẩn"| D["mode = safe trên nhiều seed"]
    C --> C1["Tầng 1: Vĩ mô & Tích phân thời gian"]
    C --> C2["Tầng 2: Tín hiệu & Xả hàng chờ"]
    C --> C3["Tầng 3: Vi mô từng xe (Position/Speed/Lane MAE)"]
    D --> D1["Tầng 1: Vĩ mô & Tích phân đa seed"]
    D --> D2["Tầng 2: Saturation Flow & Lost Time"]
    D --> D4["Tầng 4: Hình học, Động học, An toàn & SSM"]
    D -.->|"Khi mở lại RL"| D5["Tầng 5: Đồng bộ Observation/Reward"]
```

*(Lưu ý: Bộ `python-simulation/` mô phỏng từng tác tử, đa giác thân xe 2D, đường cong nối và xung đột nút giao liên tục với tốc độ đo được ~`34.1 cyc/s` trên CPU; tách biệt với mô phỏng tensor PyTorch đơn giản hóa cho GPU trong `RunInCloud/`.)*

---

## 2. Tổng hợp 5 Tầng Metrics đánh giá đạt chuẩn

| Tầng | Nhóm Metrics | Áp dụng cho | Script chính trong repo | Mục tiêu cốt lõi |
| :--- | :--- | :--- | :--- | :--- |
| **1** | Vĩ mô & Tích phân thời gian | Cả 2 mode | `scripts/compare_lvl_python_gama.py` | Sai số cuối kỳ `<= 5%`, đỉnh trung gian `<= 20%` |
| **2** | Tín hiệu & Xả hàng chờ | Cả 2 mode | `python-simulation/scripts/calibrate_discharge.py`, `scripts/audit_lvl_discharge.py` | Khớp pha đèn `100%`; `saturation_flow` & `lost_time` hợp lý |
| **3** | Vi mô Quỹ đạo từng xe | `gama_2025_6_4` | `scripts/compare_lvl_python_gama.py`, `scripts/analyze_lvl_vehicle_parity.py` | `first_divergence is None`; MAE vị trí/tốc độ `<= 0.05` |
| **4** | Hợp lệ Vật lý, Hình học & SSM | `safe` (bắt buộc) | `scripts/audit_lvl_geometry.py`, `scripts/audit_lvl_kinematics.py`, `scripts/audit_lvl_safety.py`, `scripts/measure_junction_negotiation.py`, `python-simulation/scripts/ssm_report.py` | `0` xuyên thân xe, `0` xe lùi/NaN, kiểm soát phanh gấp & xung đột PET/TTC |
| **5** | Đồng bộ Giao diện Điều khiển (RL) | Tùy chọn | `scripts/compare_lvl_training_envs.py` | `spatial_mae <= 0.05`, `aux_mae <= 0.02`, reward lệch `<= 10%` |

---

## 3. Chi tiết từng Tầng Metrics & Ngưỡng chấp nhận

### Tầng 1: Metrics Vĩ mô & Tích phân theo thời gian (Macroscopic & Integrals)

Đây là **bằng chứng quan trọng nhất** cho thấy mức độ ùn ứ, năng lực thông qua và thời gian trễ của nút giao trên Python tương đương GAMA. Trong `scripts/compare_lvl_python_gama.py`, bộ `FIELDS` chuẩn cho nút Lê Văn Lương gồm:

| Tên field (`FIELDS`) | Ý nghĩa | Ngưỡng chuẩn trong `compare_lvl_python_gama.py` |
| :--- | :--- | :--- |
| `created` | Tổng số xe được sinh ra trong mạng lưới | Phải khớp theo lịch sinh xe (cùng Demand CSV) |
| `passed` | Tổng số xe đã thoát khỏi nút giao | Sai số tuyệt đối cuối kỳ `<= max(5, int(horizon * 0.01))` |
| `active` | Số xe hiện đang lưu thông trong mạng lưới | Sai số tương đối cuối kỳ `<= 0.05` (`5%`) |
| `front_row_max_NE`, `SE`, `SW`, `NW` | Chỉ số `front_row_max` trên từng nhánh tiếp cận | Đối chiếu phân bố tải theo hướng |
| `queue_time_integral` | Tích phân thời gian xếp hàng tích lũy | Cuối kỳ `<= 5%`; đỉnh sai lệch trung gian `<= 20%` (`0.2`) |
| `system_time_integral` | Tích phân tổng thời gian xe lưu lại trong hệ thống | Cuối kỳ `<= 5%`; đỉnh sai lệch trung gian `<= 20%` (`0.2`) |
| `weighted_delay_integral` | Tích phân độ trễ có trọng số (ưu tiên chống kẹt dài) | Cuối kỳ `<= 5%`; đỉnh sai lệch trung gian `<= 20%` (`0.2`) |

Với các kịch bản benchmark 4 pha cũ hơn (`scripts/compare_python_gama.py`, `scripts/compare_python_to_saved_gama.py`, `scripts/compare_python_baselines_gama.py`), ngưỡng mặc định là `--tolerance 0.1` (`10%`) cho `FIELDS` (`global_phase`, `decision_count`, `green_cycles`, `total_vehicles_created`, `total_vehicles_passed`, `current_queue_length`, `average_waiting_time`, `average_speed`, `average_travel_time`, `queue_time_integral`, `external_wait_integral`) và `SPATIAL_FIELDS` (`system_time_integral`, `stopped_time_integral`, `external_all_time_integral`, `outgoing_block_integral`, `weighted_delay_integral`).

---

### Tầng 2: Metrics Tín hiệu & Công suất xả hàng chờ (Signal & Queue Discharge)

1. **Khớp pha tín hiệu (`phase_match`):** Chuỗi chuyển pha đèn xanh/vàng/đỏ phải khớp `100%` ở mỗi bước khi nhận cùng hành động (`scripts/compare_lvl_python_gama.py`).
2. **Đường cong xả bão hòa (`python-simulation/simulation/python_simulation/calibration.py` & `python-simulation/scripts/calibrate_discharge.py`):**
   - `saturation_flow`: Lưu lượng bão hòa (`slope * 3600.0`, xe/giờ).
   - `saturation_flow_per_m`: Lưu lượng bão hòa chuẩn hóa theo mét bề rộng đường (`slope * 3600.0 / width`).
   - `lost_time`: Thời gian tổn thất khởi động khi mở pha xanh (`fit_start - before / slope`, giây).
   - `first_10s`: Số xe qua vạch dừng trong `10` giây đầu pha xanh.
   - `crossings`: Tập thời điểm cắt vạch dừng.
   - Khi cần hiệu chỉnh theo số liệu GAMA hoặc đếm thực địa, `calibrate()` tối ưu các tham số trong `PARAMETER_SPACE` (mặc định: `moto_headway`, `moto_gap`, `reaction_delay`, `discharge_headway`) trên nhiều seed để tối thiểu hóa sai số tương đối bình phương.
3. **Động lực khởi hành & Tuân thủ vạch dừng (`scripts/audit_lvl_discharge.py`):**
   - `cohort_vehicles`: Số lượng xe nằm trong hàng chờ đổi đèn.
   - `accelerated_same_tick`: Số xe tăng tốc ngay đúng tick đổi đèn (nên bằng `0`).
   - `accelerated_within_0_2s` & `accelerated_within_1s`: Phân bố độ trễ tăng tốc sau `0.2s` và `1.0s`.
   - `red_stop_line_violations`: Lượt vượt vạch trong pha đỏ *(lưu ý trong `mode="safe"` có ngoại lệ chủ đích là rẽ phải đèn đỏ `permitted_right_on_red_entries` và xe cam kết pha vàng)*.

---

### Tầng 3: Metrics Vi mô Quỹ đạo từng xe (`mode="gama_2025_6_4"`)

Nạp cùng file Demand CSV 6 cột `(cycle >= 1, arm, is_car, speed_kmh, turn, lane)` theo `demand.py` vào cả GAMA và Python, sau đó đo bằng `scripts/compare_lvl_python_gama.py` và `scripts/analyze_lvl_vehicle_parity.py`:

| Metric | Nguồn | Ý nghĩa & Ngưỡng mặc định |
| :--- | :--- | :--- |
| `no_vehicle_divergence` | `compare_lvl_python_gama.py` | Kiểm tra `first_divergence is None` |
| `position_mae_m` | `analyze_lvl_vehicle_parity.py` / `compare_lvl_python_gama.py` | Sai số tuyệt đối trung bình vị trí dọc đường (`--position-tolerance 0.05` m) |
| `speed_mae_mps` | `analyze_lvl_vehicle_parity.py` / `compare_lvl_python_gama.py` | Sai số tuyệt đối trung bình vận tốc (`--speed-tolerance 0.05` m/s) |
| `lane_mismatch_rate` | `analyze_lvl_vehicle_parity.py` | Tỷ lệ mẫu (hoặc `vehicles_with_lane_mismatch`) bị lệch `lane` |
| `road_mismatch_rate` | `analyze_lvl_vehicle_parity.py` | Tỷ lệ mẫu lệch đoạn đường (`road`) |
| `first_lane_mismatch` | `analyze_lvl_vehicle_parity.py` | Xe và tick đầu tiên lệch làn MOBIL |

---

### Tầng 4: Metrics Hợp lệ Vật lý, Hình học & An toàn Thay thế SSM (`mode="safe"`)

#### 4.1. Hình học & Va chạm đa giác (`scripts/audit_lvl_geometry.py`)
Kích thước hình học chuẩn trong `vehicle_geometry.py`: ô tô `4.5m x 1.7m` (`CAR_LENGTH=4.5, CAR_WIDTH=1.7`), xe máy `1.9m x 0.7m` (`MOTORBIKE_LENGTH=1.9, MOTORBIKE_WIDTH=0.7`), `SUBLANE_WIDTH = 1.05m`.
- `static_event_count`: Chồng lấn tĩnh cuối tick (`polygons_overlap`). **Chuẩn kỳ vọng: `0`.**
- `swept_event_count`: Chồng lấn quỹ đạo quét giữa 2 tick (`swept_overlap`, tách `connector_connector`, ...). **Chuẩn kỳ vọng: `0`.**
- `seam_transition_count` & `center_jump_m`: Độ giật tâm xe tại mối nối `_in -> connector -> _out`.

#### 4.2. Động học & Liên tục chuyển động (`scripts/audit_lvl_kinematics.py`)
- `observed_vehicle_steps`, `world_displacement_m_per_tick`, `abs_world_speed_minus_reported_end_speed_mps`, `abs_world_speed_minus_mean_endpoint_speed_mps`
- `deceleration_mps2` & `max_deceleration_excess_events`
- `heading_jumps_over_10deg` & `max_heading_jump_deg` (**kỳ vọng: `0`**)
- `vertex_crossings` & `max_vertex_heading_jump_deg`
- `seam_transitions` & `max_seam_center_jump_m`
- `stopped_body_moves_over_5cm` (xe có tốc độ `< 0.05 m/s` ở đầu/cuối tick nhưng thân xe dịch chuyển `> 0.05 m`)

#### 4.3. Bất biến an toàn & Lịch sử nội bộ (`scripts/audit_lvl_safety.py`)
- **Bất biến cứng (phải bằng `0`):** `turn_corridor_violations`, `negative_exit_progress`, `backward_vehicle_ticks` (`max_backward_metres`), `nonfinite_states`.
- **Chỉ số theo dõi vận hành:** `road_clearance_violations`, `red_stop_violations`, `red_clearance_vehicle_ticks`, `stopped_lateral_moves`, `road_safety_corrections`.
- **Biến đếm nội bộ `LeVanLuongSimulator`:** `entries_during_red`, `permitted_right_on_red_entries`, `jam_removed` (thu hồi do kẹt quá `jam_timeout=120s`), `hard_brake`, `road_safety_corrections`.

#### 4.4. Thương lượng nút giao & SSM (`scripts/measure_junction_negotiation.py` & `python-simulation/simulation/python_simulation/ssm.py`)
- `measure_junction_negotiation.py`: `overlap_pairs` (chuẩn `0`), `stop_on_green_s`, `pet_n`, `pet_p05`, `pet_p50`, `pet_lt1`, `pet_lt0` (chuẩn `0`), `hard_brakes`, `neg_hard_caps`, `filter_moves`.
- `ssm.summarize()` (`DEFAULT_TTC_THRESHOLD = 1.5s`, `PET_CRITICAL = 1.0s`, `PET_SERIOUS = 1.5s`, `DRAC_COMFORT = 3.4 m/s²`, `DRAC_HARD = 5.0 m/s²`, `HARD_BRAKE = -4.0 m/s²`):
  - **Rear-end:** `vehicle_hours`, `rear_end_samples`, `ttc_lt_1_5`, `mttc_lt_1_5`, `mttc_lt_1_0`, `time_gap_lt_0_5`, `drac_gt_3_4`, `drac_gt_5_0`, `tet_ttc_s`, `tit_ttc_s2`, `tet_mttc_s`, `tit_mttc_s2`, `tit_mttc_per_veh_h`, `body_overlap_samples`, `hard_brake_samples`, `hard_brake_in_yellow`, `mttc_finite_share`.
  - **Crossing:** `pet_events`, `pet_le_0`, `pet_lt_1_0`, `pet_lt_1_5`, `junction_ttc_lt_1_5`, `junction_ttc_lt_1_0`.

---

### Tầng 5: Đồng bộ Giao diện Điều khiển RL (`scripts/compare_lvl_training_envs.py`)

Ngưỡng mặc định khi đối chiếu `LVLTrainingEnv` Python vs GAMA:
- `--max-created-delta 3`, `--max-passed-delta 5`, `--max-queue-delta 10.0`
- `--max-reward-relative-error 0.10`, `--max-integral-relative-error 0.10`
- `--max-spatial-mae 0.05`, `--max-aux-mae 0.02`
- `--max-phase-mismatches 0`, `--max-action-mismatches 0`

---

## 4. Kết quả đo thực tế hiện tại trên commit `3d2e77a`

### 4.1. Hiệu năng & Thông lượng cơ bản
Chạy `LeVanLuongSimulator(seed=1).step(1500)` (`300s` mô phỏng):
- **Tốc độ:** `43.97s` thực tế → **`34.1 cyc/s`** (`6.8x realtime`).
- **Bộ đếm:** `created=815`, `passed=697`, `red=9`, `yellow=34`, `right_on_red=70`, `jam_removed=0`, `hard_brake=13`, `road_safety=0`.

### 4.2. Tổng hợp kết quả các Script Audit đã chạy

| Script & Tham số chạy | Trạng thái | Kết quả đo thực tế | Nhận xét nhanh |
| :--- | :--- | :--- | :--- |
| `python scripts/measure_junction_negotiation.py --seed 1 --ticks 400` | Exit `0` | `created=204`, `passed=97`, `active=107`, **`overlap_pairs=0`**, `stop_on_green_s=0.0`, `runtime_s=8.9`, `pet_n=2342`, `pet_p05=3.0`, `pet_p50=26.8`, `pet_lt1=30`, **`pet_lt0=0`**, `hard_brakes=37`, `neg_hard_caps=0`, `filter_moves=1` | Không có chồng lấn tĩnh trong nút giao (`0` overlap, `0` PET âm). |
| `python scripts/audit_lvl_geometry.py --seed 1 --cycles 400 --enforce` | **Exit `1`** | **`static_event_count=0`**, **`swept_event_count=25`** (`connector_connector: 25`, vd `SE_NW`, `NW_SE`), `seam_transition_count=267`, max `center_jump_m=0.010394` (`SE_NE->NE_out`), `created=204`, `passed=97`, `active=107` | Đa giác tĩnh cuối tick bằng `0`, nhưng vẫn còn **25 sự kiện cắt quỹ đạo quét** trên `connector_connector`. |
| `python scripts/audit_lvl_kinematics.py --seed 1 --ticks 400` | **Exit `1`** | `observed_vehicle_steps=28371`, **`max_deceleration_excess_events=136`** (vượt `3.0 m/s^2`, tối đa `7.5 m/s^2`), **`heading_jumps_over_10deg=0`**, `seam_transitions=267`, `max_seam_center_jump_m=0.010394`, **`stopped_body_moves_over_5cm=61`** | Hướng xe mượt (`0` lần nhảy `> 10°`), nhưng còn 136 lần hãm vượt ngưỡng và 61 lần xe dừng vẫn dịch thân `> 5 cm`. |
| `python scripts/audit_lvl_safety.py --seeds 1,2 --horizon 1500` | Exit `0` (chưa bật `--enforce`) | **Seed 1:** `road_clearance_violations=33`, `red_stop_violations=124`, `stopped_lateral_moves=280`, `turn_corridor_violations=0`, `negative_exit_progress=0`, `backward_vehicle_ticks=0`, `nonfinite_states=0`, `created=815`, `passed=697`, `active=118`, `road_safety_corrections=0`.<br>**Seed 2:** `road_clearance_violations=15`, `red_stop_violations=154`, `stopped_lateral_moves=169`, `created=839`, `passed=692`, `active=147`, `road_safety_corrections=0` | Bất biến cứng bằng `0`. Các số `red_stop_violations` & `stopped_lateral_moves` cao do audit chưa loại ngoại lệ rẽ phải đèn đỏ / yellow entry / 25% creep chuyển làn của `safe` mode. |
| `python scripts/audit_lvl_discharge.py --seed 1 --horizon 600` | Chạy xong | **Fixed-time:** `cohort_vehicles=91`, **`accelerated_same_tick=0`**, `accelerated_within_0_2s=8`, `accelerated_within_1s=33`, `red_stop_line_violations=40`, `created=333`, `passed=194`, `active_at_end=139`.<br>**`--controller train --actions 2,0`:** `cohort_vehicles=102`, `accelerated_same_tick=0`, `accelerated_within_0_2s=12`, `accelerated_within_1s=39`, `red_stop_line_violations=57`, `created=333`, `passed=194` | Không bị phản xạ tức thời trong cùng tick (`0`). |

### 4.3. Tình trạng Bộ Test tự động (`pytest`)
- `python -m pytest python-simulation/tests/test_training_readiness_regressions.py python-simulation/tests/test_vehicle_geometry.py -q`: **`16 passed, 155 subtests passed`** (`10.81s`).
- `python -m pytest scripts/test_audit_lvl_discharge.py scripts/test_audit_lvl_geometry.py scripts/test_audit_lvl_kinematics.py scripts/test_compare_lvl_python_gama.py -q`: **`16 passed`** (`0.69s`).
- `python -m pytest train/tests -q`: **`4 failed, 57 passed, 1 skipped`** (`19.86s`) — 4 lỗi trong `train/tests/test_train_python_sim_mode.py` vì `train/logic/train.py` (dòng 206, 222) vẫn băm file `gama-simulation/simulation/models/LeVanLuong.gaml` đã bị xóa ở commit `3d2e77a`.
- `python -m pytest python-simulation/tests -q`: đạt `171` test pass trước khi hủy ngang (chưa hoàn tất toàn bộ suite).
- `python -m pytest python-simulation/tests train/tests -q`: lỗi collection do trùng tên module `test_train_readiness_20261115.py` thiếu `__init__.py`.

---

## 5. Các lỗi đang chặn việc chạy đối chiếu & Checklist hành động

### Hai điểm nghẽn hiện tại ở commit `3d2e77a`
1. **Thư mục `gama-simulation/` đã bị xóa ở commit `3d2e77a` (`fix: clean Gama`):** Làm hỏng đường dẫn tới `gama-simulation/simulation/models/LeVanLuong.gaml` ở 10 chỗ:
   - `train/logic/gama_env.py:42`
   - `train/logic/lvl_env.py:18`
   - `train/logic/train.py:206`
   - `scripts/analyze_lvl_vehicle_parity.py:53`
   - `scripts/compare_lvl_python_gama.py:27,128`
   - `scripts/compare_lvl_training_envs.py:45`
   - `scripts/diagnose_lvl_vehicle_parity.py:51,97`
   - `scripts/probe_lvl_mobil_state.py:32`
   - `scripts/trace_gama_2025.py:27`
   - `python-simulation/scripts/build_layout.py:483`
2. **Lỗi `scripts/benchmark_lvl_python_sim.py`:** Lệnh `python scripts/benchmark_lvl_python_sim.py --mode both --cycles 1000` thoát mã `1` với `ValueError: Invalid demand row: ['0', '0', '0', '11.582647713859684', '1', '1']` do hàm sinh cầu test tạo dòng có `cycle = 0` trong khi `python_sim.py:583` yêu cầu `row[0] >= 1`.

### Quy trình kiểm chứng 4 bước đề xuất
1. **Bước 1 — Dọn sạch lỗi vật lý nội tại của `mode="safe"` (chưa cần GAMA):** Xử lý 25 `swept_event_count` trên `connector_connector`, 136 lần hãm vượt ngưỡng và 61 dịch chuyển khi dừng, và chuẩn hóa luật ngoại lệ rẽ phải đèn đỏ / yellow entry trong `audit_lvl_safety.py`.
2. **Bước 2 — Đối chiếu lõi `mode="gama_2025_6_4"` với GAMA:** Khôi phục tạm `gama-simulation/` từ commit `fbd451d` (trước `3d2e77a`) để chạy `compare_lvl_python_gama.py` & `analyze_lvl_vehicle_parity.py` (hoặc chạy benchmark 4 pha còn lại trong `train/benchmarks/gama/models/` với `compare_python_to_saved_gama.py`).
3. **Bước 3 — Đối chiếu thống kê đa seed `mode="safe"` vs GAMA:** Chạy cùng tập Demand CSV 6 cột qua nhiều seed (5–10 seed, `1500–8000` cycles), kiểm tra sai số trung bình `passed`, `active`, `queue_time_integral`, `system_time_integral`, `weighted_delay_integral`, `saturation_flow_per_m`, `lost_time`, và các chỉ số SSM (`body_overlap_samples = 0`, `pet_le_0 = 0`, `jam_removed = 0`).
4. **Bước 4 — Kiểm tra trực quan bằng Observer WebUI:** Chạy `python scripts/lvl_observer_server.py --port 8765 --seed 1` để quan sát trực tiếp tại các nút cắt nhau (`SE_NW` vs `NW_SE`), giải tỏa cuối pha vàng và xe máy lọc làn.
