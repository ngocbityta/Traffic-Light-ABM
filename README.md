# Traffic Light ABM & Lane-Free Microsimulation

Nghiên cứu giao thông tại nút giao **Lê Văn Lương – Hoàng Đạo Thúy** (Hà Nội), gồm bản bài báo hoàn chỉnh và gói mô phỏng chuyển động tự do (lane-free) mới nhất (27/12/2026), cùng nền tảng mô phỏng sublane Python và huấn luyện RL (DQN/Rainbow) trước đó.

## Cấu trúc thư mục

| Thư mục | Nội dung |
| --- | --- |
| [`lane-free/`](lane-free/README.md) | **Bản mới nhất (27/12/2026)**: mô phỏng chuyển động tự do bằng C (`simulator/loi/luon.c`), kịch bản chạy thí nghiệm (`run/`), phân tích tái lập bảng/hình (`analysis/`), baseline SUMO (`sumo/`), và kết quả tổng hợp (`results/`) |
| [`manuscript/`](manuscript/HUONG_DAN.md) | **Bản thảo duy nhất (27/12/2026)**: `manuscript.tex` / `manuscript.pdf`, phụ lục trực tuyến `supplement.tex` / `supplement.pdf`, toàn bộ `sections/`, bảng, hình và tài liệu tham khảo (sẵn sàng cho Overleaf) |
| [`python-simulation/`](python-simulation/README.md) | Mô phỏng sublane Python (đã hiệu chỉnh hình học 0,80 m + làn BRT, gỡ sạch conflict) và giao diện web quan sát |
| [`train/`](train/README.md) | Logic huấn luyện, script, benchmark và kết quả RL (DQN / Rainbow / 3DQN / Hybrid) |
| `scripts/` | Công cụ phân tích, đối chiếu, kiểm toán và web observer server dùng chung |
| `validation/` | Các bước kiểm chứng lý thuyết, lưu lượng và đối chiếu chỉ số |
| `docs/` | Tài liệu kỹ thuật (ví dụ `docs/QUAY_DAU.md`) |

## Tái lập kết quả bài báo (lane-free)

Xem hướng dẫn chi tiết tại [`lane-free/README.md`](lane-free/README.md):

```bash
cd lane-free
python3 analysis/reproduce.py
```

Biên dịch và chạy thử một đoạn 20 phút (cần `gcc` hoặc `clang` và `numpy`, `pandas`, `scipy`):

```bash
cd lane-free
gcc -O3 -march=native -ffast-math -shared -fPIC -o luon.so simulator/loi/luon.c -lm
python3 run/chay_lo.py run/batches/example.json
```

## Biên dịch bài báo / tải lên Overleaf

Trên Overleaf, tải các tệp trong `manuscript/` (hoặc file zip xuất sẵn), chọn `manuscript.tex` làm tệp chính với trình biên dịch `pdfLaTeX`. `supplement.tex` được biên dịch riêng thành phụ lục trực tuyến. Xem chi tiết trong [`manuscript/HUONG_DAN.md`](manuscript/HUONG_DAN.md).

## Chạy mô phỏng sublane Python & RL

```bash
python3 python-simulation/simulation/python_simulation/python_sim.py \
  --seed 1 --cycles 4000 --output train/results/lvl_python.csv

python3 scripts/lvl_observer_server.py --port 8765 --seed 1
```

Huấn luyện RL: xem [`train/README.md`](train/README.md).

> **Lưu ý dữ liệu:** Video và quỹ đạo gốc không được đưa lên kho mã nguồn này để bảo vệ quyền riêng tư của người tham gia giao thông.
