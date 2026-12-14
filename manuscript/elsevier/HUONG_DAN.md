# Hướng dẫn hoàn thiện bài báo khi có dữ liệu

## Phân công viết (ghi nhớ)

| Phần | Người viết | Vị trí trong `manuscript.tex` |
|---|---|---|
| Mô hình U-turn | **Nguyễn Duy** | Mục 3.3.2 *U-turn maneuvers* (`sec:uturn`) |
| Kết quả U-turn (Full so với Ref-UTurn) | **Nguyễn Duy** | Mục 7.5 *Effects of U-turn creeping* (`sec:res_uturn`) |
| Thảo luận U-turn | **Nguyễn Duy** | Mục 8.4 *U-turns in the shared box* (`sec:disc_uturn`) |
| Xử lý hình ảnh và tổng hợp dữ liệu video | **Nguyễn Thế Phong** | Mục 4.3 *Video processing and data synthesis* (`sec:video`) |
| Tất cả phần còn lại | Trần Mạnh Khải | |

- Chỗ để trống là các khung xanh `\ownerpart{Duy}{...}` / `\ownerpart{Phong}{...}`. Trong khung đã ghi gợi ý nội dung cần viết.
- Viết xong thì xóa lệnh `\ownerpart` và thay bằng nội dung.
- Mục 4.4 *Observed traffic* tự điền số từ file mẫu; Phong có thể bổ sung câu chữ.
- Thứ tự tác giả: Trần Mạnh Khải (tác giả liên hệ), Đặng Hữu Tú, Nguyễn Thế Phong, Đào Tất Thành, Nguyễn Duy. Còn cần kiểm tra đơn vị của từng người và vai trò CRediT (đang để chữ đỏ).
- Không tạo thêm bản manuscript mới: mọi người sửa trực tiếp `manuscript.tex`.

## Cấu trúc thư mục

```
manuscript/
  elsevier/        bài báo duy nhất: manuscript.tex, manuscript.pdf, references.bib
                   field_to_tex.py, sim_to_tex.py, values_uncal.tex
                   fig1_site_geometry.pdf, fig2_kinematics_mechanics.pdf, table_external.tex
                   elsarticle.cls, elsarticle-num.bst
  mo_phong/        code thí nghiệm mô phỏng và kết quả mô hình chưa hiệu chỉnh
                   (run_experiments.py, figures.py, các file CSV/JSON, bảng và hình cũ)
  archive/ban_cu_20261214/   các bản manuscript cũ và file tạm (có thể xóa)
```

## Chỗ cần điền trong PDF
Mọi con số phụ thuộc dữ liệu được viết trong `manuscript.tex` dưới dạng `\val{Tên}`.
Khi chưa có số, PDF hiện chữ đỏ ghi rõ cần điền gì. Phần đầu chữ đỏ cho biết số lấy từ đâu:

| Đầu chữ đỏ | Lấy từ | Lệnh sinh số |
|---|---|---|
| `[video: …]` | File Excel dữ liệu video đã điền | `python3 field_to_tex.py --field field.xlsx` |
| `[valid.: …]` | So sánh mô hình với video trên giờ 2, 4 | thêm `--sim sim_calibrated.xlsx` |
| `[calib.: …]` | Kết quả hiệu chỉnh | thêm `--calibration calibration.json` |
| `[sim: …]` | Thí nghiệm 2×2 trên mô hình đã hiệu chỉnh | `python3 sim_to_tex.py --dir calibrated --prefix S --out values_sim.tex` |
| `[chữ khác]` | Thông tin chỉ tác giả biết (camera, DOI…) | sửa tay trong `manuscript.tex` (`\authortodo`) |

Danh sách đầy đủ từng giá trị và ý nghĩa của nó nằm ở đầu `manuscript.tex` (các dòng `\setlabel`).

## Bước 0 – Trước khi mở dữ liệu giờ 2 và 4
Chốt các ngưỡng kiểm định (bảng `CRITERIA` trong `field_to_tex.py`). Commit git hoặc ghi ngày.

## Bước 1 – Dữ liệu video
Lưu file mẫu đã điền thành `manuscript/elsevier/field.xlsx`, rồi chạy:
```
cd manuscript/elsevier
python3 field_to_tex.py --field field.xlsx
```

## Bước 2 – Phía mô phỏng (chưa có code, cần làm trong `mo_phong/`)

1. **Thêm bộ đo mới, dùng đúng các vạch ở lối người đi bộ:**
   - thời gian qua nút;
   - xe-phút trong nút: `left_box_presence_s`, `through_box_presence_s`;
   - số xe trong 10 s đầu xanh;
   - số xe rẽ trái còn kẹt khi đổi pha;
   - khe rẽ trái theo định nghĩa quan sát được (thời gian giữa hai xe đi thẳng ngược chiều liên tiếp tại điểm cắt), giống người mã hóa video;
   - nhường và chắn đường: `yield_encounters`, `yield_events`, `block_events`.
2. **Hiệu chỉnh trên giờ 1 và 3.** Hàm mục tiêu theo Eq. (objective) trong bài: sai số tương đối bình phương, mẫu số của tỉ lệ chấp nhận khe có sàn 0,1. Ghi kết quả ra `calibration.json` với các khóa:
   - `delta_gap_s`, `mc_accel`, `mc_headway`;
   - `n_candidates`, `loss_before`, `loss_after`, `n_seeds`.
3. **Chạy giờ 2 và 4** bằng mô hình đã hiệu chỉnh và mô hình chưa hiệu chỉnh.
   - Điền kết quả vào chính file mẫu Excel.
   - Lưu thành `sim_calibrated.xlsx` và `sim_uncalibrated.xlsx`.
4. **Chạy lại thí nghiệm 2×2** trên mô hình đã hiệu chỉnh.
   - Lưu các file CSV và bảng, hình do `figures.py` sinh ra vào `manuscript/elsevier/calibrated/`.
   - Cần sửa `figures.py` để đọc và ghi vào thư mục đó.
   - Các mức tải và seed cũ đang cố định cứng trong code (1.800/3.000 xe/h, seed 101–108 và 201–208); phải sửa lại cho mức tải mới.

## Bước 3 – Sinh số và biên dịch
```
python3 sim_to_tex.py --dir calibrated --prefix S --out values_sim.tex
python3 field_to_tex.py --field field.xlsx --sim sim_calibrated.xlsx \
        --sim-uncal sim_uncalibrated.xlsx --calibration calibration.json
latexmk -pdf manuscript.tex
```

## Bước 4 – Rà lại chữ
- **`calibrated/claims_check_S.txt`:**
  - mọi dòng phải là `ok`;
  - dòng `CHECK TEXT` nghĩa là chiều hoặc ý nghĩa thống kê của kết quả đã khác câu viết sẵn, cần sửa câu đó.
- **Tìm `% VERIFY` trong `manuscript.tex`:** các câu diễn giải cần đọc lại sau khi có số.
- **Mở PDF:** không còn chữ đỏ nào là xong.
- **E-mail:** thêm `\ead{...}` ở dòng `% TODO` trong phần tác giả.

## Kết quả mô hình chưa hiệu chỉnh (Phụ lục C)
Đã có sẵn trong `values_uncal.tex`. Nếu cần sinh lại:
```
python3 sim_to_tex.py --dir ../mo_phong --prefix U --out values_uncal.tex
```
