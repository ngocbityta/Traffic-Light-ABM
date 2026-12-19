# Hướng dẫn hoàn thiện manuscript_v3 khi có dữ liệu

Mọi con số phụ thuộc dữ liệu trong `manuscript_v3.tex` được viết dưới dạng `\val{Tên}`.
Khi chưa có số, PDF hiện chữ đỏ `[Tên]`. Các số được nạp tự động từ 3 file sinh ra bằng script:

| File | Sinh bởi | Nội dung |
|---|---|---|
| `values_field.tex`, `tab_field_*.tex`, `tab_validation.tex`, `fig_field.pdf` | `field_to_tex.py` | Số liệu video, bảng kiểm định, hình |
| `values_sim.tex`, `claims_check_S.txt` | `sim_to_tex.py --prefix S` | Kết quả thí nghiệm 2×2 trên mô hình đã hiệu chỉnh |
| `values_uncal.tex` | `sim_to_tex.py --prefix U` | Kết quả mô hình chưa hiệu chỉnh (đã có, lấy từ `uncalibrated/`) |

## Bước 0 – Trước khi mở dữ liệu giờ 2 và 4
Chốt các ngưỡng kiểm định (bảng `CRITERIA` trong `field_to_tex.py`). Commit git hoặc ghi ngày.
Bài báo viết rằng tiêu chí được cố định trước khi so sánh, nên phải làm thật như vậy.

## Bước 1 – Dữ liệu video
1. Lưu file mẫu đã điền thành `manuscript/elsevier/field.xlsx`.
2. Chạy:
   ```
   cd manuscript/elsevier
   python3 field_to_tex.py --field field.xlsx
   ```

## Bước 2 – Phía mô phỏng (chưa có code, cần làm)
1. **Bộ đo mới trong mô phỏng**, dùng đúng các vạch ở lối người đi bộ:
   - Thời gian qua nút.
   - Xe-phút trong nút (`left_box_presence_s`, `through_box_presence_s`).
   - Số xe vào nút trong 10 s đầu xanh.
   - Số xe rẽ trái còn trong nút khi pha kia xanh.
   - Khe và số xe qua mỗi khe.
   - Nhường / chắn đường (`yield_encounters`, `yield_events`, `block_events`).
2. **Hiệu chỉnh** trên giờ 1, 3:
   - Lưới δ (dịch khe tới hạn), a và T của xe máy.
   - Ghi kết quả ra `calibration.json` với các khóa: `delta_gap_s`, `mc_accel`, `mc_headway`, `n_candidates`, `loss_before`, `loss_after`, `n_seeds`.
3. **Chạy giờ 2, 4** bằng mô hình đã hiệu chỉnh và mô hình chưa hiệu chỉnh.
   - Điền kết quả vào **chính file mẫu Excel**, lưu thành `sim_calibrated.xlsx` và `sim_uncalibrated.xlsx`.
4. **Chạy lại thí nghiệm 2×2** trên mô hình đã hiệu chỉnh:
   - Hai mức tải: giờ cao điểm quan sát và mức tải cao.
   - Lưu các CSV vào `calibrated/`.
   - Chạy `figures.py` để sinh `calibrated/table_ablation.tex`, `calibrated/table_factorial.tex`, `calibrated/fig4_ablation_efficiency.pdf`.

## Bước 3 – Sinh số và biên dịch
```
python3 sim_to_tex.py --dir calibrated --prefix S --out values_sim.tex
python3 field_to_tex.py --field field.xlsx --sim sim_calibrated.xlsx \
        --sim-uncal sim_uncalibrated.xlsx --calibration calibration.json
latexmk -pdf manuscript_v3.tex
```

## Bước 4 – Rà lại chữ
- `claims_check_S.txt`: mọi dòng phải là `ok`. Dòng `CHECK TEXT` nghĩa là chiều hoặc ý nghĩa thống kê đã khác so với câu viết sẵn; sửa câu tương ứng.
- Tìm `% VERIFY` trong `manuscript_v3.tex`: các câu diễn giải cần đọc lại sau khi có số.
- Tìm `\authortodo`. Đây là những thông tin chỉ tác giả biết:
  - camera;
  - cách kiểm tra độ chính xác đếm xe;
  - chế độ nào khớp với Hà Nội;
  - DOI kho dữ liệu;
  - e-mail (`\ead`).
- Mở PDF, tìm chữ đỏ `[...]` còn sót.
