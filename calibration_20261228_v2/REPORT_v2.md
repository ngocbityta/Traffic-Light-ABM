# Báo cáo hiệu chỉnh v2 — Dữ liệu mới `Output LeVanLuong` (sửa bán tải `HV → CAR`)

Ngày hoàn tất: `2026-12-28`  
Tách tập nghiêm ngặt:
- **Giờ 1 (duy nhất để ước lượng `LGT`, hiệu chỉnh và khóa mô hình):** `12h30_12h50`, `12h50_13h10`, `13h10_13h30`
- **Giờ 2 (hold-out kiểm thử, không chạm trong quá trình hiệu chỉnh/chọn mô hình):** `13h30_13h50`, `13h50_14h00`, `14h00_14h20`, `14h20_14h30`

## 1. Cấu hình đã khóa trên Giờ 1
- **`Z6` = `v2g04_0`** ([locked_Z6_h1.json](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/locked_Z6_h1.json)) — 14 thế hệ tiến hóa trên `luon_v2.c` (`LGT` mới: `L = [-2.40, 3.36, 2.69, -1.96, -1.02, 2.76, 1.58, -0.87]`, `U = [0.28, 2.84, 1.72, -2.30, -1.46, 0.00, 0.28, -0.44]`, `DONV = 0`, giữ nguyên các giới hạn an toàn/solver).
- **`SUMO_fair_v2` = `sv2g10_0`** & **`SUMO_center_v2` = `sv2g07_0`** ([locked_SUMO_v2_h1.json](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/locked_SUMO_v2_h1.json)) — Krauss SL2015, 41 tham số, đúng hình học, `hv_len = 6.5 m`, đồng bộ thời điểm đến.

## 2. Kết quả tổng hợp (31 tiêu chí)

| Mô hình | H1 (`101..104`) | H1 (`201..204` tươi) | H1 (`all8`, 24 clip) | **H2 hold-out (`101..104`)** | Chồng lấn/h (H1/H2) | Teleport/xóa/h (H1/H2) |
|---|---:|---:|---:|---:|---:|---:|
| `Z4_on_v2` | 30/31 (`j31=0.2344`) | — | — | 29/31 (`j31=0.3514`) | 0 / 0 | 0 / 0 |
| `Z5_on_v2` | 31/31 (`j31=0.2469`) | 31/31 (`j31=0.2617`) | 31/31 (`j31=0.2527`) | 29/31 (`j31=0.3354`) | 0 / 0 | 0 / 0 |
| **`Z6` (`v2g04_0`)** | **31/31** (`j31=0.1962`) | **31/31** (`j31=0.2140`) | **31/31** (`j31=0.2035`, `max_r=0.828`) | **29/31** (`j31=0.2682`, `max_r=1.177`) | **0 / 0** | **0.0 / 0.0** |
| `SUMO_center_v2` (`sv2g07_0`) | 24/31 (`j31=1.1405`) | — | — | 16/31 (`j31=1.7334`) | 4,412 / 5,531 | 3.6 / 3.7 |
| **`SUMO_fair_v2` (`sv2g10_0`)** | **26/31** (`j31=1.0498`) | — | — | **16/31** (`j31=1.6811`) | **4,849 / 6,140** | **26.2 / 23.5** |
| `SUMO_fair_v2` (`lat_res=0.4, dt=0.1`, H1 s101) | 24/31 (`j31=1.1209`) | — | — | — | 4,826 / — | 26.2 / — |

## 3. Kiểm chứng an toàn, số học & ablation bắt cặp (`Z6`)
- **`kiem_cham.dylib` (7/7 clip seed 101):** `310,382,530` cặp thân xe → **`0` va chạm** (khe hở nhỏ nhất `0.69 mm`).
- **Thử tải `+25%` (H1, seeds `101..102`, 6 lượt):** `6/6` `rc = 0`, `0` xe bị xóa, đứng lâu nhất `7.9–45.3 s`.
- **Đảo thứ tự cập nhật (H1 s101):** `30/31` (chỉ lệch `dung0: -8.9%`), `0` khóa, `0` xóa, đứng `0.96 s`, `med_L=13.32 s`, `med_T=6.99 s`.
- **Nửa bước thời gian `dt = 0.05 s` (H1 s101):** `31/31`, `0` khóa, `0` xóa, đứng `0.96 s`, `med_L=13.46 s`, `med_T=6.96 s`.
- **Ablation bắt cặp (`101..102`):**
  - `strict_h1`: `31 → 17/31` (`j31: 0.20 → 2.80`), đứng `0.83 → 7.83 s`, `med_L: 13.14 → 20.87 s`, `ton: 14.1 → 28.3`.
  - `strict_h2`: `29 → 13/31` (`j31: 0.30 → 3.81`), **`1/8` khóa nút**, **`16` xe xóa**, đứng `1.18 → 13.53 s`, `med_L: 14.91 → 27.47 s`, `ton: 23.1 → 50.2`, `q_NW → 2,565.5 veh/h` (`-16.6%`).
  - `noweave_h1`: **`3/6` khóa nút**, `13/31`, `j31 = 3.33`.
  - `nogroup_h1`: `31/31` (`0.216`) | `nokeep_h1`: `30/31` (`0.212`) | `noclear_h1`: `31/31` (`0.214`) | `nowave_h1`: `30/31` (`0.229`).
  - `beta0_zero` (`DB0=2.40`): `27/31` H1 (`0.487`), `26/31` H2 (`0.508`).

## 4. Tệp đầu ra chính
- Bảng `% sai số` duy nhất: [single_comparison_table.md](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/exports/single_comparison_table.md)
- Biểu đồ: [fig_check_z6.png](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/exports/fig_check_z6.png), [fig_error_comparison_v2.png](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/exports/fig_error_comparison_v2.png), [fig_model_overview_v2.png](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/exports/fig_model_overview_v2.png)
- Bản thảo compiled: [manuscript.pdf](file:///Users/mac/Documents/GAMA/manuscript/manuscript.pdf) (**20 trang, 0 lỗi LaTeX**)
- Phản biện Sakana AI: [phan_bien_Q1_v2_AI_Scientist.json](file:///Users/mac/Documents/GAMA/calibration_20261228_v2/reports/phan_bien_Q1_v2_AI_Scientist.json)
