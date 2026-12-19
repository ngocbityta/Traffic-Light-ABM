# Python simulation

Mô phỏng độc lập ngã tư Lê Văn Lương – Hoàng Đạo Thúy nằm trong
`simulation/python_simulation/`. Logic Python dùng GeoJSON trong
`simulation/python_simulation/includes/`; model GAML được quản lý riêng ở
`gama-simulation/`.

## Làn BRT trên trục Lê Văn Lương và độ rộng sublane

Bốn đường `NE_in`, `NE_out`, `SW_in`, `SW_out` dành bốn sublane sát dải phân cách cho BRT: 4 × 0,80 m = **3,20 m** mỗi chiều. Dải này nằm trong bề rộng mặt đường đo được (`12,80 m`, 16 sublane). Tính từ bó vỉa (chỉ số bắt đầu từ 0), phần BRT là các sublane 12–15 ở `NE_in`, `NE_out`, `SW_in` và `SW_out` (12 sublane 0–11 còn lại cho dòng hỗn hợp).

Độ rộng một sublane là **0,80 m** (theo Saval và cs., *PLOS ONE* 2023, 18(3):e0281658 cho giao thông Hà Nội trên GAMA: `0,7 + 0,1 m`; Minh, Sano & Matsumoto 2005: `l.w. = 0,07V + 0,80 m`; và cấu hình `SublaneModel` 4 sublane/làn 3,2 m của SUMO). Bề rộng mặt cắt các nhánh đo theo ảnh vệ tinh thực tế: `NE` (12,8 / 12,8 m; 16 / 16 sublane; dải phân cách 7,9 m), `SW` (12,8 / 12,8 m; 16 / 16; dải 8,0 m), `NW` (12,0 / 9,6 m; 15 / 12; dải 2,6 m), `SE` (12,8 / 9,6 m; 16 / 12; dải 2,5 m).

Bản đồ tô dải và vẽ vạch ngăn BRT dựa trên trường `brt_sublanes` của GeoJSON. Xe máy được sử dụng dải này; ô tô con và nhóm xe nặng không được đi vào. Mô hình hiện gộp xe tải và xe buýt thường vào nhóm `heavy`, nên không coi nhóm đó là BRT và không tự thêm tần suất, tuyến hay pha đèn BRT. Mô phỏng hiện tại có thể hiển thị xe máy trong dải này, nhưng chưa mô phỏng xe buýt BRT riêng.

## Chạy mô phỏng

```bash
python3 python-simulation/simulation/python_simulation/python_sim.py \
  --seed 1 --cycles 4000 --output train/results/lvl_python.csv
```

### Tăng tốc trên CPython

Để biên dịch phần di chuyển, nhường đường và hình học từ cùng mã Python, chạy
từ thư mục gốc của repo với trình biên dịch C và môi trường Python dùng cho mô phỏng:

```bash
python3 -m pip install "Cython==3.3.1" setuptools
python3 python-simulation/scripts/build_native.py
```

Lần khởi động kế tiếp tự dùng bản biên dịch phù hợp với mã nguồn, kiến trúc máy
và Python hiện tại. Sau khi sửa các mô-đun này, chạy lại lệnh build. Đặt
`LVL_PURE_PYTHON=1` để chạy đối chiếu bằng Python. Cython chỉ cần lúc build.

Nếu train bằng môi trường của repo, build bằng đúng trình thông dịch đó để cả
sáu worker nạp được extension tương ứng:

```bash
train/venv/bin/python -m pip install "Cython==3.3.1" setuptools
train/venv/bin/python python-simulation/scripts/build_native.py
```

Bản build mặc định không có hook profiling của Cython (nhanh hơn khoảng 9 %).
Để `cProfile` thấy được các hàm đã biên dịch, build biến thể profiling và chạy
với cùng biến môi trường:

```bash
LVL_NATIVE_PROFILE=1 python3 python-simulation/scripts/build_native.py
```

Hai biến thể nằm ở hai thư mục build khác nhau; khi chỉ có một biến thể, mô
phỏng nạp biến thể đó.

Đo riêng 1.000 tick với cấu hình mặc định, seed 1 và `cProfile`
(cần `LVL_NATIVE_PROFILE=1` nếu đang dùng bản biên dịch):

```bash
PYTHONPATH=python-simulation/simulation python3 -c 'import cProfile, pstats; from python_simulation.python_sim import LeVanLuongSimulator; sim = LeVanLuongSimulator(seed=1); p = cProfile.Profile(); p.runcall(sim.step, 1000); pstats.Stats(p).strip_dirs().sort_stats("cumtime").print_stats(10)'
```

Các hàm như `_move`, `_neighbors` và `decide` vẫn xuất hiện trong profile.

## Giao diện quan sát

```bash
python3 scripts/lvl_observer_server.py --port 8765 --seed 1
```

Mở `http://127.0.0.1:8765/`. Trang hỗ trợ chạy, tạm dừng, bước mô phỏng,
đặt lại seed và xem thông tin xe. Giao diện nằm trong `ui/`; script dựng bố cục
và GeoJSON nằm trong `scripts/`.

Các kiểm thử Python được đặt trong `tests/`.

## Cấu hình dùng chung cho UI và train

Mô phỏng Python mặc định dùng `junction_model="negotiation"`. Có thể dùng cùng
một file JSON cho giao diện và huấn luyện:

```json
{
  "junction_model": "negotiation",
  "yellow": 4.0,
  "all_red": 0.0,
  "vehicle_params": {"motorbike": {"headway": 0.75}},
  "heavy_ratio": 0.03,
  "startup_params": {"reaction_delay": 0.7}
}
```

Truyền `--sim-config config.json` cho `scripts/lvl_observer_server.py` và
`python -m train.logic.train`. Cũng có thể truyền trực tiếp JSON kết quả của
`calibrate_discharge.py` (trường `kwargs`). Training lưu cấu hình đã áp dụng
trong `training_config.json` và `training_summary.json`; evaluate đọc lại từ
summary, hoặc nhận `--sim-config` để ghi đè. Evaluate ghi cấu hình thực dùng
ra file `<output>.sim_config.json`; file này có thể nạp lại bằng `--sim-config`.

Trong chế độ `safe`, xe rẽ phải được đi khi đèn đỏ nhưng phải được cấp quyền
vào nút và nhường xe đi thẳng tại vùng nhập làn. Bộ đếm
`permitted_right_on_red_entries` tách các lượt rẽ phải hợp lệ khỏi
`entries_during_red`.

### Hành vi khi đến hàng chờ và lúc bật xanh

Mô phỏng Python `safe` có các tùy chọn độc lập trong `--sim-config`.
Chạy mới bật tất cả theo mặc định. Đặt một tùy chọn thành `false` để đối
chiếu trên cùng seed, tệp lịch xe và lịch đèn.

| Tùy chọn | Tình huống cần quan sát |
| --- | --- |
| `queue_anticipation` | Xe máy trên nhánh vào giảm ga khi xe dẫn đang tiến gần đuôi hàng chậm trên cùng đường. So thời điểm bắt đầu giảm tốc. |
| `dynamic_filtering` | Xe máy đi thẳng đang chạy điều chỉnh vị trí ngang để đi qua khe giữa hai thân xe. So quỹ đạo khi khe mở, khép hoặc bị chắn ở đầu ra. |
| `reactive_startup` | Xe đã đứng chờ ở thời điểm bật xanh bắt đầu phản ứng khi phía trước có đủ chỗ cho bề ngang của nó. Đo riêng lúc bắt đầu lăn bánh và lúc qua vạch. |
| `group_claim` | Nhóm xe rẽ trái đã chiếm khe trong dòng đi thẳng ngược chiều thì cả nhóm đi tiếp; xe đi thẳng ở xa phanh lại chờ nhóm (tối đa 5 s). Xem mục "Nhóm rẽ trái giữ khe". |
| `quick_lateral` | Xe máy chậm hoặc đang đứng lách ngang nhanh hơn và quyết định sớm hơn. Xem mục "Nhóm rẽ trái giữ khe". |
| `left_keep_clear` | Dòng đi thẳng phải dừng khi một nhóm rẽ trái đang cắt qua thì dừng trước đường đi của các xe trong nhóm còn chờ, không đứng chen vào giữa. Xem mục "Giữ đường cho nhóm rẽ trái, bỏ thế giằng co". |
| `through_rows_wide` | Xe máy đi thẳng bị giữ trong nút dàn hàng ra tới mép phải connector, không chỉ trong hành lang đi thẳng. Xem cùng mục. |
| `claim_withdraw` | Xe rẽ trái không đi được thì bỏ quyền đi trước đã giành, để xe đi thẳng không đứng đối mặt với nó. Xem cùng mục. |

Ở pha xanh, xe đang chờ cần đủ chỗ để khởi hành trong một khoảng
`discharge_headway` rồi hãm nếu khe khép lại. Thời gian phản ứng bắt đầu khi
khe mở và được tính lại nếu có xe chen vào. Xe rẽ phải được phép đi khi
đỏ vẫn tham gia tính chiếm chỗ cho xe phía sau.

Chế độ đối chiếu `gama_2025_6_4` tắt cả ba cơ chế. Khi evaluate hoặc mở
observer bằng weights, cấu hình huấn luyện đã lưu quyết định từng tùy chọn.
Với lượt huấn luyện cũ, tùy chọn còn thiếu được xem là `false`. Các ngưỡng
hành vi là giả định mô phỏng đang chờ hiệu chỉnh bằng video tại nút.

## Hàng chờ và chọn làn

Xe đi thẳng có thể xuất hiện ở bất kỳ sublane hợp lệ nào trên đường vào,
bao gồm vùng làn rẽ phải. Khi tiến gần nút, xe phải nhập vào vùng làn đi
thẳng trước khi tới hàng đầu chờ đèn; nếu chưa có khe hở an toàn, xe giữ
khoảng cách ở vùng đệm phía trước vạch dừng. Demand ghép cặp và model GAMA
giữ nguyên làn xuất hiện đã yêu cầu.
Ở chế độ Python `safe`, mỗi xe có một khoảng lùi dừng cố định theo seed
(xe máy 0–1,8 m; ô tô 0–1,2 m). Xe máy tiến vào hàng chờ đỏ có thể lọc sang
sublane kế bên khi có đủ khoảng trống trước, sau và bên hông, đồng thời còn
đủ đường để hoàn tất đổi làn trước vạch dừng. Chế độ `gama_2025_6_4` giữ
quy tắc dừng của GAMA để phục vụ đối chiếu.

Quy tắc lọc làn dựa trên quan sát về xe máy trong hàng chờ tại Hà Nội và
TP.HCM trong [nghiên cứu của Minh và cộng sự](https://onlinelibrary.wiley.com/doi/10.1002/atr.144)
và [nghiên cứu về lọc làn ở nút giao có đèn](https://onlinelibrary.wiley.com/doi/10.1155/2022/5662117).
Cách chia sublane và giữ khoảng hở bên hông tham khảo
[tài liệu SUMO](https://eclipse.dev/sumo/docs/Simulation/SublaneModel.html).
Các khoảng lùi và ngưỡng lọc hiện là giả định mô phỏng, chưa được hiệu chỉnh
bằng quỹ đạo xe đo tại ngã tư này.

## Đèn vàng, quyết định dừng/đi (13/11/2026)

`LeVanLuongSimulator(yellow=4.0)` (mặc định 4 s) lấy 4 s cuối mỗi pha xanh làm
đèn vàng; độ dài chu kỳ và thời điểm bắt đầu xanh không đổi. Có thể truyền
`yellow=0` cho các benchmark cần kế hoạch cũ. Ở chế độ train, mỗi lần đổi pha
mặc định có 4 s vàng rồi mở xanh trục tiếp theo (all_red = 0 s).

Khi vàng bật, mỗi xe chưa qua vạch quyết định dừng/đi một lần theo logit Point
Data Model của Chauhan, Dhamaniya & Arkatkar (2022, TRF 89:222–235):
U = 4,518 + 0,106·v[m/s] − 0,083·x[m] − 1,068·ô tô − 0,923·làn giữa −
1,049·làn sát dải phân cách. Xe không thể dừng với gia tốc ≤ 6 m/s² luôn đi.
Quyết định "đi" còn hiệu lực trong đỏ toàn phần và hết hiệu lực khi pha kế
tiếp xanh. Số liệu Ấn Độ; việc áp dụng cho Hà Nội là giả định.
Xe ở quá xa để tới nút trước pha xanh đối hướng phải chọn dừng.

## Tham số hành vi và hiệu chỉnh

`vehicle_params={"motorbike": {"headway": 0.8}, "car": {"gap": 1.5}}` và
`startup_params={"reaction_delay": 1.0, "discharge_headway": 0.9}` thay giá trị
mặc định (`DEFAULT_VEHICLE_PARAMS`). `scripts/calibrate_discharge.py` đo lưu
lượng bão hòa và thời gian tổn thất khởi động, và tìm tham số khớp với số đo
thực địa bạn cung cấp (`--targets targets.json`).

## Chấp nhận khe và lách ngang trong nút (16/11/2026)

- **Chấp nhận khe theo logit** (`negotiation_params={"gap_model": "logit"}`,
  mặc định; `"sumo"` trả lại luật impatience kiểu SUMO). Xe rẽ trái gặp xe đi
  thẳng đang xanh quyết định một lần cho mỗi khe theo Vu & Shimizu (2010):
  xe máy V = 2,449·TG − 0,045·EWT + 0,198·MC1 − 2,257, ô tô V = 2,887·TG +
  0,127·EWT + 0,165·V1 − 4,225; TG = khe dọc − khe ngang (s), EWT thời gian
  chờ, MC1 số xe máy trong nhóm (xe cách nhau ≤ 4 m là một nhóm). Số ngẫu nhiên
  cố định theo (seed, xe, khe). Xe theo sau trong nhóm đi theo xe dẫn đầu.
  `neg.gap_events` ghi quyết định đầu tiên của mỗi khe để so với bài báo.
- **Lách ngang của xe đi thẳng** (`"evade": true`). Xe đi thẳng trong nút
  đang phải phanh vì một xe rẽ trái có thể dịch 1–3 sublane để **cắt đuôi**
  (đi sau đuôi xe rẽ trái) hoặc **lách lên trước** (đi trước, buộc xe rẽ trái
  chưa cam kết phanh nhẹ, ≤ 0,5·a_max). Chọn dải lệch ít nhất vẫn đi tiếp
  được (Trinh và cs. 2018). Hướng lái giới hạn ±30° với xe máy (Trinh 2018),
  ±0,2 rad với ô tô (Kanagaraj & Treiber 2018). Mỗi dải mới được kiểm tra chỗ
  trống trên connector và thời gian với mọi xe xung đột. Xác suất sẵn lòng
  (`evade_cut_*`, `evade_front_*`) đã hiệu chỉnh để tỷ lệ thực hiện khớp
  Vu & Shimizu. Kết quả đo (seed 1–3, 3000 tick): xe máy dẫn đầu cắt đuôi
  17 % và lách lên trước 5 % (bài báo: 20 % và 5 %), ô tô 3 % và 3 % (bài báo:
  5 % và 2 %; chỉ có 89 sự kiện ô tô). `adapter.evade_events` ghi từng lần lách.
- Kiểm tra va chạm ngang khi đổi làn giờ tính cả xe vừa qua mối nối
  connector → đường ra.

Kiểm thử: `tests/test_logit_evade_20261116.py`.

## Xe nặng (16/11/2026)

Mô phỏng có ba loại xe: xe máy, ô tô và **xe nặng** (gộp xe tải, xe buýt, xe
khách). Mã loại trong file demand (cột thứ ba): 0 xe máy, 1 ô tô, 2 xe nặng.
File demand cũ chỉ có 0/1 vẫn đọc được.

| Tham số | Xe nặng | Ô tô | Nguồn |
|---|---|---|---|
| Dài × rộng (m) | 9,0 × 2,45 | 4,5 × 1,7 | SUMO: truck 7,1 × 2,4, bus 12 × 2,5; trộn 59:41 theo số đếm `small_truck_bus` : `heavy_truck_bus` của nút Nguyễn Trãi – Khuất Duy Tiến |
| Số sublane chiếm | 4 | 3 | ⌈rộng / 0,80 m⌉, tương đương `num_lanes_occupied` của GAMA |
| a (m/s²) | 1,25 | 2,5 | SUMO `getDefaultAccel`: truck 1,3, bus 1,2 |
| b (m/s²) | 2,7 | 3,0 | SUMO `getDefaultDecel`: xe nặng 4,0 so với ô tô 4,5; cùng tỷ lệ áp lên b của ô tô |
| s0 (m) | 1,0 | 1,0 | SUMO dùng cùng `minGap` cho ô tô, truck, bus |
| T (s) | 1,5 | 1,2 | `time_headway` mặc định của driving skill GAMA |
| Tốc độ mong muốn | N(50; 2,5) km/h | N(50; 5) km/h | SUMO `speedFactor`: trung bình 1, độ lệch truck 0,05 so với ô tô 0,1 |
| Tỷ lệ trong dòng xe | 3 % | 12 % | 85 % xe máy giữ nguyên; 15 % còn lại chia theo tỷ lệ ô tô : xe nặng của số đếm trên |

Các tham số nằm ở `DEFAULT_VEHICLE_PARAMS` và `DEFAULT_HEAVY_RATIO` trong
`python_sim.py`. Ghi đè bằng `vehicle_params={"heavy": {...}}` và
`heavy_ratio`, qua `--sim-config` (khóa `heavy_ratio`), `--heavy-ratio` của
`python_sim.py`, `lvl_observer_server.py` và `ssm_report.py`.
`heavy_ratio=0` cho kết quả trùng từng bit với mô hình hai loại xe trước đây.

Hành vi riêng:
- **Đèn vàng:** logit Chauhan và cs. (2022) dùng hệ số "Bus & LCV" −1,471 của
  cùng bảng (bài báo ghi hệ số này không có ý nghĩa thống kê ở mức 5 %).
- **Trong nút:** xe nặng dùng luật chấp nhận khe và nhường của ô tô. Xe nặng
  không lách ngang (`evade_cut_heavy = evade_front_heavy = 0`), vì số liệu
  Vu & Shimizu chỉ có xe máy và ô tô dẫn đầu. Khi đếm chỗ chờ trong nút, một
  xe nặng tính bằng 4 xe máy.
- **Đổi làn:** thời gian dịch ngang dài hơn ô tô (hệ số 1,3, giả định).
- **Thân cứng một khối, hai trục (17/11):** xe nặng là một hình chữ nhật
  liền 9,0 × 2,45 m trên hai trục, theo xe thiết kế SU của AASHTO (xe tải đơn /
  buýt hai trục): trục trước cách đầu xe 1,2 m, trục sau cách đuôi 1,7 m,
  chiều dài cơ sở 6,1 m. Trục trước chạy đúng đường sublane; trục sau kéo theo
  kiểu xe đạp động học (kinematic single-track): trục sau luôn hướng về trục
  trước, khoảng cách hai trục giữ đúng 6,1 m, nên ở khúc rẽ trục sau đi lẹm
  vào phía trong cua (off-tracking R − √(R² − WB²), ~1,6 m ở bán kính rẽ
  phải). Vị trí trục sau được lưu từng tick (`_commit_axles`) và tích phân
  theo đường tractrix (`_axles`, bước 0,25 m). Đầu xe chìa ra phía ngoài cua.
  Thân xe, bộ chống chồng thân, đàm phán nút và giao diện đều dùng chung một
  khối này (`_rigid_pose`, `_body_polygons`, `_body_axis_points`). Bản
  16/11 chia xe thành 2 đoạn khớp nối; đã bỏ vì xe tải đơn và buýt thường
  không gập giữa thân.
- **Bán kính quay vòng:** bán kính đường tâm tối thiểu 11,6 m (SU-30: 38 ft).
  Rẽ phải ở nhánh nào không có sublane nào đủ rộng thì xe nặng được sinh với
  hướng đi thẳng (`heavy_turns_rerouted` trong snapshot; ở layout hiện tại là
  rẽ phải từ SE). Xe nặng rẽ phải chạy trên làn rộng nhất của connector
  (`_mapped_lane`) và lái về tâm làn ngay sau vạch dừng.
- **Tốc độ vào cua:** gia tốc ngang tối đa 1,5 m/s² cho xe nặng (ngưỡng khó
  chịu của hành khách đứng trên buýt, Nguyen và cs.), thay vì giá trị chung
  của ô tô; tốc độ hãm trước cua tính theo làn xe nặng sẽ thực sự chạy.
- **Độ chìa thân (`body_sweep`):** phần thân cứng ra ngoài dải sublane của
  đường đi (đầu xe phía ngoài cua, trục sau phía trong cua), tối đa 2,5 m.
  Độ chìa này cộng vào bề rộng trong các luật giữ khoảng cách ngang. Trong
  đàm phán nút, dải xung đột của xe nặng được dời vào phía trong cua và nới
  rộng đúng bằng phần lẹm trong và chìa ngoài của thân cứng (`_rigid_band`).
  Ô tô và xe máy không có độ chìa, giữ nguyên hành vi cũ.
- **Xe bên cạnh không phải xe trước:** ở mối vạch dừng, một xe có tâm còn nằm
  ngang thân xe nặng không được coi là xe dẫn (trước đây điểm dừng đặt sau
  đuôi xe đó, tức sau cả mũi xe nặng: xe nặng dừng từ 5 m/s trong một tick).
  Xe có hơn nửa thân đã vượt lên trước vẫn là xe dẫn, vì qua đoạn gấp khúc
  hai đường đi hội tụ.
- **Không thể dừng kịp ở vạch:** xe nặng đã được cho vào nút mà bị rút quyền
  (một xe khác vừa vào vùng xung đột phía trước) chỉ phanh gấp tối đa
  ~4,2 m/s². Nếu không dừng kịp trước vạch thì nó giữ quyền vào và phanh tới
  điểm dừng trước vùng xung đột, miễn là dừng kịp ở đó (như MSLink của SUMO).
- **Xe sau xe nặng** (`leading_heavy`): khi dự đoán quãng nhích của xe trước,
  nếu xe trước đang bám một xe nặng thì không tính quá khoảng trống thực của
  nó (xe nặng có thể dừng ngắn vì bị giữ ở nút hay đang đổi làn).
- **Mối vạch dừng:** xe trên nhánh vào bám theo một xe nặng vừa qua mối nối
  giữ thêm khoảng cách bằng độ chìa của xe nặng. `_resolve_seam_overlaps`
  chặn xe sau trước khi chạm đuôi xe nặng, chỉ trong quãng vừa đi của tick.
- **Hai xe cùng chờ nhập làn đứng song song** (`_release_mutual_merge`): hành
  lang đi thẳng chỉ có hai vị trí chồng nhau cho xe 3 sublane, nên hai xe nặng
  đứng cạnh nhau ở vùng đệm nhập làn chặn nhau mãi (nhánh SE không xả được ở
  10 % xe nặng). Sau 8 s, xe nhích trước hơn được đi tiếp qua vùng đệm, vượt
  hẳn thân xe kia rồi nhập làn; xe kia nhập sau.
- **Quãng nhích dự đoán của xe trước** (`_leader_advance`): xe trước chưa được
  phép qua vạch và sắp tới điểm dừng có thể phanh tới `max_decel` (khi đèn đổi
  pha). Xe sau không còn tính một bước nhích đầy đủ của nó, nên không bị đẩy
  lùi vài cm nữa.

Kết quả đo với thân cứng (17/11), kế hoạch cố định, 4 seed × 3000 tick
(600 s). Mốc là cùng seed với 0 % xe nặng (trùng từng bit với mô hình trước
đây):

| Chỉ số mỗi seed | 0 % xe nặng | 3 % xe nặng |
|---|---|---|
| Xe qua | 1454–1549 | 1450–1525 |
| Thời gian trong mạng trung bình (s): xe máy / ô tô / xe nặng | 43–44 / 42–45 / — | 46–50 / 46–54 / 59–61 |
| Gia tốc ngang xe nặng: p95 / lớn nhất (m/s²) | — | 1,46–1,49 / 1,94–2,01 |
| Cặp chồng thân có xe nặng | — | 0, 1, 2, 1 (sâu ≤ 0,16 m, 1–2 tick) |
| Cặp chồng thân mọi loại xe | 1–2 | 5–7 |
| Trong đó sâu > 0,1 m | 0–1 | 0–3 |
| Xe bị gỡ do kẹt / lần đẩy lùi | 0 / 0 | 0 / 0 |
| Lần phanh > 9 m/s² (mọi xe / xe nặng) | 15–24 / — | 35–45 / 5–9 |

Chế độ train, 3000 tick: 3 % ngẫu nhiên (seed 1) và đổi pha liên tục (seed 2)
qua 1498 / 1533 xe, 0 kẹt, 0 đẩy lùi. 10 % cố định (seed 1): 1380 xe, 0 kẹt,
2 lần đẩy lùi (lớn nhất 0,12 m).

Nhận xét:
- Cùng số xe đến, thay ô tô bằng xe nặng làm nút xả chậm hơn: lưu lượng một
  pha xanh giảm khoảng 10 % ở 3 % xe nặng. Ở nhu cầu 2400 xe/h mỗi nhánh nút
  gần bão hòa, nên 10 % xe nặng gây ùn nhẹ.
- Phanh gắt của xe nặng còn lại chủ yếu do xe máy hoặc ô tô cắt ngang ngay
  trước mũi xe nặng (khoảng cách 0,1–1,6 m) và do các chốt chặn vị trí ở mối
  nối, cùng cơ chế đã có với ô tô và xe máy ở 0 %.
- Seed 3 có một cặp **xe máy – xe máy** chồng 0,6 m (rẽ trái SW và đi thẳng
  NE, 5 tick, không có quyết định đàm phán giữa hai xe): không có xe nặng
  trong cặp, chưa rõ nguyên nhân.
- **Giữ ô trống khi có xe 3 sublane (chưa sửa):** vòng chờ "xe nặng sót pha →
  xe pha mới len vào → xe phụ chờ xe nặng" chỉ được phá bằng luật ép sau 8 s;
  thời gian xe đứng ở vạch khi đèn xanh vì luật này là 150–840 xe·s / 600 s
  (seed 1–4), so với 8–62 khi không có xe nặng. Đã có từ bản 16/11. Test
  `test_few_vehicles_stand_at_the_line_on_green` đo ở 0 % xe nặng.

Tạo demand cho model GAMA: `generate_demand(..., heavy_ratio=0)`. Các script
đối chiếu với GAMA đã đặt sẵn như vậy, vì model GAML chưa có xe nặng. Train
với backend GAMA cũng sinh demand không có xe nặng. Đánh giá một lượt train
cũ (cấu hình chưa có `heavy_ratio`) dùng 0 % xe nặng như lúc train.

Kiểm thử: `tests/test_heavy_vehicles_20261116.py`.

## Quay đầu (29/11/2026)

Hướng đi thứ tư: quay đầu trong nút. Mã hướng trong file demand (cột thứ năm):
0 trái, 1 phải, 2 thẳng, 3 quay đầu. Công thức, nguồn và giả định xem
`docs/QUAY_DAU.md` (bản chi tiết cũ: `git show 4064635:docs/MO_HINH_QUAY_DAU.md`). Vị trí từng công thức trong code và phần
chưa làm ghi ở phụ lục B.

- **Tỷ lệ:** `p_uturn=0.2/3` ≈ 0,067, bằng 1/3 tỷ lệ rẽ trái (`DEFAULT_UTURN_RATIO`, khóa `p_uturn` của
  `--sim-config`, `--p-uturn` của `python_sim.py`), lấy từ dải đi thẳng của
  cùng lần rút: trái 0,20 / phải 0,20 / quay đầu 0,067 / thẳng 0,533. Chưa có số
  đếm ở nút này: giá trị giữ chỗ. `p_uturn=0` cho dòng demand trùng từng dòng
  với mô hình ba hướng.
- **Hình học** (`scripts/build_layout.py`): mỗi nhánh một connector
  `{nhánh}_{nhánh}_k{k}` cho mỗi độ lệch đầu ra `k` được dùng (24 connector),
  dùng chung cho mọi loại xe. Mép trái đi thẳng từ vạch dừng tới trước mũi dải
  phân cách, quay nửa vòng tròn đường kính `med + k·0,80`, rồi đi thẳng ra, kết
  thúc lệch `k` sublane vào trong đường ra. Mọi sublane là cung đồng tâm;
  connector có `n_out − k` sublane nên trùng lưới sublane của đường ra. Xe xuất
  phát ở sublane `j` (tính từ dải phân cách) trên connector `k` ra ở sublane
  `e = j + k`.
- **Làn ra ngẫu nhiên:** mỗi xe quay đầu rút làn ra `e` lúc sinh ra bằng bộ
  sinh số riêng nên dòng xe (thời điểm đến, hướng, loại, tốc độ) không đổi theo
  làn ra. Số xe vào từng làn ra: `uturn_exit_counts` trong snapshot.
  - Xe máy (30/11/2026): `j = 0`, `e = 0..3`, `P(e) ∝ q^(e − e_min)` với
    `uturn_exit_q_moto` (mặc định 0,5; `q = 0` luôn vào làn gần nhất, `q = 1`
    đều; khóa của `--sim-config`, cờ `--uturn-exit-q-moto`).
  - Ô tô (06/12/2026): `j = 2` trên cả 4 nhánh (`UTURN_CAR_MIN_START`), làn ra
    rút **đều** từ pool 3 dải quanh giữa đường ra hỗn hợp. Không dùng
    `min_turn_radius` cho ô tô: 6,4 m là xe thiết kế P của AASHTO (5,79 × 2,13 m,
    wheelbase 3,35 m), lớn hơn xe 4,5 × 1,7 m của mô hình. `uturn_exit_q_car`
    vẫn đọc được từ config cũ nhưng không còn tác dụng. Chi tiết pool và bảng
    bốn nhánh xem `docs/QUAY_DAU.md`, mục 2.

  Pool ô tô: `e_c = (n_out − 3) // 2`, lấy `e_c − 1`, `e_c`, `e_c + 1`; bỏ dải
  chạm 2 sublane trong cùng hoặc 2 sublane ngoài cùng (để cho xe máy). Với 4
  nhánh hiện tại (`n_out = 12` sublane hỗn hợp ở cả 4 nhánh; ô tô chiếm 3 sublane):

  | Nhánh | Xe máy `e` | Ô tô `e` (pool) | `k = e − 2` |
  | --- | --- | --- | --- |
  | NE | 0–3 | 3, 4, 5 | 1, 2, 3 |
  | SW | 0–3 | 3, 4, 5 | 1, 2, 3 |
  | SE | 0–3 | 3, 4, 5 | 1, 2, 3 |
  | NW | 0–3 | 3, 4, 5 | 1, 2, 3 |

  Hai xe quay đầu cùng nhánh trên hai connector khác nhau có thể cắt nhau hoặc
  nhập cùng một sublane; bộ đàm phán xét cả vùng cắt ngang lẫn vùng nhập dòng của
  cặp này. Ô tô (xuất phát ở `j = 2`) cắt đường rẽ trái và đi thẳng ở các sublane
  sát dải phân cách hơn nó.
- **Loại xe:** xe nặng không quay đầu, rút trúng thì rẽ trái thay
  (`uturns_rerouted` trong snapshot). Xe máy chưa có bán kính tối thiểu (giả định).
- **Tốc độ:** giới hạn cua có sẵn √(3·R): khoảng 8–15 km/h với xe máy, 13–19 km/h
  với ô tô trên cung quay, tăng theo làn ra (bán kính lớn hơn).
- **Quyền ưu tiên:** xe quay đầu là luồng phụ thấp nhất (SUMO
  `NBRequest::setBlocking`). Chưa cam kết thì nó nhường mọi luồng phụ khác và mọi
  xe đã cam kết (`uturn_yield`), trừ khi đi sau được hoặc qua trước với đủ khe
  thời gian (0,5 s xe máy, 1,0 s ô tô). Trong lượt xét luồng phụ, xe quay đầu
  được xét sau cùng nên không xe nào phải chờ một xe quay đầu chưa cam kết. Cặp
  xe cùng nhánh được xét khi đường quay đầu cắt ngang đường kia.
- **Chờ đủ khe cả đường** (`uturn_whole_path`, 29/11 tối): xe quay đầu chỉ đi khi
  mọi vùng xung đột còn ở phía trước đều được phép; nếu không, nó dừng trước vùng
  đầu tiên và không nhận vùng nào. Nó **cam kết** (30/11) khi cả đường được phép và
  không còn dừng êm được trước vùng đầu tiên, hoặc khi thân đã nằm trong một vùng có
  đối thủ **khác nhánh**; trừ khi đang bám sau xe rẽ trái cùng nhánh. Lý do: nhích từng vùng làm xe
  đứng giữa dòng đi thẳng (nút SE khoá 30–50 s ở 3000 xe/h).
- **Chấp nhận khe** (30/11, `uturn_gap_v2`, `QUAY_DAU.md` mục 3; chi tiết ở bản cũ `MO_HINH_QUAY_DAU.md` mục 7–11): với xe
  đi thẳng, xe quay đầu đi khi **dám đi** và **đi được**, xét lại mỗi tick.
  - Dám đi: logit Vu & Shimizu (2010) của xe rẽ trái (giả định) trên khe dư nhỏ nhất
    của cả đường, so với một số ngẫu nhiên riêng của mỗi người lái.
  - Đi được: xe đi thẳng chỉ phải phanh ≤ 3 m/s² (`uturn_safe_decel`).
  - Khe tính theo quan hệ với từng sublane (cắt, cùng làn, quét qua, kề bên), tới điểm
    nhập dòng, bằng quãng đường thật và nửa gia tốc.
  - Sự kiện ghi riêng ở `uturn_gap_events`; `gap_events` vẫn chỉ có xe rẽ trái.
- **Lách và né:**
  - Xe máy quay đầu bị giữ trong nút được lách ngang 1–2 sublane như xe máy rẽ
    trái (`_filter`), khi còn chạy ≥ 1 m/s. Nó xuất phát ở sublane trong cùng
    nên chỉ lách ra ngoài, sang cung có bán kính lớn hơn.
  - Xe đi thẳng phải phanh vì xe quay đầu có thể cắt đuôi hoặc lách lên trước
    nó (`_evade`), với cùng xác suất đã hiệu chỉnh cho xe rẽ trái (giả định).
  - Các sự kiện liên quan xe quay đầu ghi riêng ở `evade_gap_events_uturn`,
    `evade_events_uturn`, `filter_moves_uturn`.
- **Dịch ngang gắn với quãng đi tới** (mọi xe, chỉ chế độ `safe`, 29/11 tối):
  trong mỗi tick, xe dịch ngang tối đa `tan(δ_max)` lần quãng nó đi tới
  (`δ_max` = 30° xe máy, 0,2 rad ô tô; `_lateral_step`), nên xe đứng yên không
  trượt ngang. Dịch ngang tự nguyện chỉ bắt đầu khi xe chạy ≥ 1 m/s (xe máy) /
  2 m/s (ô tô) và còn đủ quãng để dịch xong. Xe đứng vắt hai làn quá 10 s thì
  dịch nốt chậm nếu dải đích trống (`lateral_fallback_moves`). Cú đẩy ngang của
  bộ chống chồng thân không được đưa xe vào cùng dải với xe bên cạnh. Giao diện
  vẽ góc lái bằng `atan2(Δy, Δx)`.
- **Dịch ngang gắn với quãng tiến: tạm tắt (30/11/2026).** Cờ
  `LATERAL_FORWARD_TIE = False` trong `python_sim.py`: dịch ngang chạy như nhánh
  `main` (theo thời gian, cả khi xe đứng; chỉ bị chặn nếu sắp đè lên xe khác).
  `_lateral_step`, các ngưỡng 1 m/s / 2 m/s và lối thoát 10 s ở mục trên chỉ có
  tác dụng khi bật cờ. Kiểm tra dải của cú đẩy ngang (`road_band_ok`) vẫn giữ.
  Lý do tắt và các test còn fail: `LOI_DA_BIET.md`.
- **GAMA:** model GAML không có quay đầu. Chế độ `gama_2025_6_4` bỏ qua
  `p_uturn` và từ chối dòng demand mã 3; script đối chiếu, train và đánh giá với
  GAMA sinh demand `p_uturn=0`; run cũ được đánh giá với 0. `build_layout.py`
  không ghi connector quay đầu vào bản GeoJSON của GAMA.

- **Quỹ đạo ghi lại** (`trajectory.py`): mã `maneuver` 3 = quay đầu (thêm vào
  cuối bảng nên file cũ giữ nguyên nghĩa); `validation/sim_to_amit.py` xuất xe
  quay đầu với nhánh ra trùng nhánh vào (quy ước "U" của AMIT).

Kết quả đo **trước** đợt sửa 29/11 tối (một connector mỗi nhánh, nhích từng
vùng, dịch ngang cũ; 4 seed × 3000 tick, 2400 xe/h, so theo cặp với
`p_uturn=0`): 0 xe kẹt, 0 chồng thân chưa gỡ, xe qua −0,5 %. Các số này không
còn đại diện cho bản hiện tại; bản hiện tại chưa đo lại. Kết quả chế độ `safe`
với `p_uturn=0` cũng không còn trùng mốc trước đó, vì động học dịch ngang đổi
cho mọi xe.

Sau khi sửa mã, chạy lại `scripts/build_native.py` trong môi trường train.

Kiểm thử: `tests/test_uturn_20261129.py`.

## Xe đứng yên lâu khi không xóa xe (28/11/2026)

Đo bằng `reports/standstill_probe/probe.py --no-delete` (tắt `jam_timeout` và
`guard_teleport`, có pha xả sau giờ cuối), lần theo chuỗi "xe này chờ xe kia"
tới xe đầu chuỗi. Các nguyên nhân đã sửa:

- **Đồng hồ kẹt theo dịch chuyển.** Đồng hồ cũ dựa trên tốc độ nên xe bị các bộ
  giải chồng thân đẩy lại mỗi bước (vẫn báo tốc độ > 0) không bao giờ bị tính
  là đứng. Nay `_update_standstill` đo dịch chuyển thật của thân sau mọi bộ
  giải (`Vehicle.junction_standstill`); `jam_timeout` đọc đồng hồ này.
- **Thoát nút thắt trong nút (knot escape).** Xe máy/ô tô đứng `knot_after` s
  (mặc định 5 s; 0 = tắt) trên connector mà thân xe khác hướng chắn ngay trước
  thì tìm độ lệch ngang nhỏ nhất (xe máy ≤ 1 sublane, ô tô ≤ ½) để vừa dịch
  sang không chạm ai vừa đi qua được; xe nặng giữ quỹ đạo. `sim.knot_escapes`
  đếm số lần. Tham số có trong `sim_config` (`knot_after`).
- **Xe sót bị pha mới chen mãi (starvation).** `NegotiationParams.starve_window`
  (mặc định 20 s): xe sót đã bị giữ cứng từ 2·`squeeze_after` (16 s) có một cửa
  sổ 20 s trong đó xe pha mới không được len lên trước nó; sau cửa sổ, luật cũ
  áp dụng lại. 0 = tắt.
- **Nhập làn bắt buộc bị khóa cạnh hàng đứng.** `_release_mutual_merge`: xe
  đứng cạnh mà không nhập làn cũng cho xe nhập làn đi tiếp (trước đây chỉ khi
  cả hai cùng nhập làn).
- **Đổi làn dở dang đứng giữa hai làn.** Khi đang đổi làn, xe theo cả xe phía
  trước ở làn đích (chọn xe ràng buộc chặt hơn theo IDM). Trước đây xe chạy
  tiếp trên làn cũ tới cạnh xe đứng ở làn đích rồi kẹt nửa chừng, chắn hành lang
  rẽ phải suốt một pha đỏ.
- **Xe rẽ phải vòng qua xe khác hướng đang chờ đỏ.** Xe rẽ phải (được đi khi đỏ)
  đứng ngay sau xe khác hướng đang dừng đèn đỏ được đổi sang sublane khác trong
  chính hành lang rẽ phải của nó (kể cả khi đang đứng, xe sau cũng đứng).
- **Xe nặng nhập làn đứng yên.** Xe nặng quay quanh trục sau: đứng yên mà đánh
  lái thì đuôi văng vào xe đứng cạnh đuôi, bộ giải chồng thân đẩy lại mỗi bước,
  còn điểm giữ nhập làn không cho lăn bánh → khóa cả nhánh (1,3 · 42000401 · cố
  định). Xe nặng đã chờ ≥ `MERGE_PATIENCE` được lăn tiếp về phía vạch dừng để
  đánh lái khi đang chạy. Nếu tới vạch mà sau 3·`MERGE_PATIENCE` (24 s) vẫn chưa
  vào được hành lang, xe đi tiếp từ sublane đang đứng như xe tải ở làn sát lề
  dùng chung (`sim._merge_given_up`, đếm ở `sim.merges_given_up`; 1–2 lần mỗi
  lượt ở tải 1,1). Trước đó một xe tải đứng ở vạch 664 s và khóa cả nhánh SE
  (1,3 · 42000403 · MP).

Còn lại (chưa sửa): xe nặng rẽ phải rộng hơn hành lang rẽ phải (2 sublane khi
nhánh 11 sublane) phải xếp sau hàng đi thẳng chờ đỏ, kéo theo các xe rẽ phải
phía sau; nút thắt nhường trong nút giữa xe rẽ trái và xe đi thẳng ngược chiều
vẫn có lúc kéo 20–40 s ở tải 1,1–1,3 (không còn kẹt vĩnh viễn) và khi đó luật
giữ ô trống giữ pha mới ở vạch tới 60–70 s. Số liệu trước/sau:
`reports/fix_20261128/bao_cao.md`.

Kiểm thử: `tests/test_knot_escape_20261128.py`,
`tests/test_lane_change_followups_20261128.py`,
`tests/test_deadlock_regressions_20261127.py`.

Sau khi kéo mã này về phải build lại bản native
(`python3 python-simulation/scripts/build_native.py`), nếu không mô phỏng tự
chạy bằng Python thuần và chậm hơn nhiều.

## Dàn hàng thay vì nối đuôi (28/11/2026)

Xe máy không đứng thành một hàng dọc dài khi bên cạnh còn chỗ lách. Ba luật,
mỗi luật một công tắc trong `sim_config` và tham số dựng sim: `gap_seek`,
`left_rows`, `through_rows`. Mặc định cả ba bật. Cấu hình lưu kèm policy cũ mà
không có các khóa này được đọc là tắt (`saved_driving_behavior`), như ba công
tắc hành vi lái xe khác.

- **Rẽ trái chờ trong nút dàn hàng** (`left_rows`; độ rộng
  `NegotiationParams.left_row_width`, mặc định 5; 0 hoặc `left_rows=False` =
  luật cũ ±2 sublane, không giới hạn dải). Xe máy hoặc ô tô rẽ trái
  đứng sát sau một thân xe đang đứng trong hàng của mình nhìn tối đa 3 sublane
  mỗi bên, trong 5 sublane sát mép trong của connector. Xe chọn chỗ có thêm
  ≥ 1,5 m đường trống phía trước (tính tới đầu hàng) rồi lách sang. Các điều kiện:
  - không lách xuyên qua thân xe đang đứng cạnh;
  - không bắt đầu lách nếu có xe cắt ngang tới trong lúc lách;
  - đường trống chỉ tính tới vùng xung đột đầu tiên mà một xe hướng khác,
    đang thấy được, còn phải đi qua, nên xe không đứng chắn đường xe đó.

  Xe không tìm được chỗ đứng thành hàng 2 và lên khi hàng trước có chỗ. Nhích
  dần và vượt theo nhóm dùng cơ chế sẵn có: giành từng vùng xung đột, sốt ruột
  tăng theo cỡ nhóm, hàng xuất phát từ phía hở. Với 5 sublane, hàng rẽ trái
  của hai hướng đối diện không chạm nhau trên hình học LVL–HĐT. Với 6 thì
  NE_SE và SW_NW chạm nhau ở 16–24 m (có test kiểm tra).
- **Xe máy đi thẳng bị giữ trong nút** (`through_rows`). Cùng luật, trong các
  sublane connector mà hành lang đi thẳng của nhánh vào dẫn tới, nên không lấn
  sang đường xe rẽ cùng nhánh. `adapter.row_moves` đếm số lần lách của cả hai
  luật trong nút.
- **Lách lên chỗ trống trong hàng chờ ở nhánh vào** (`gap_seek`). Khác với
  `dynamic_filtering` (xe đang chạy ≥ 3 m/s, xa vạch, lệch một phần sublane):
  luật này cho xe chậm hoặc đang đứng trong hàng chờ đổi hẳn sublane. Áp dụng
  cho xe máy đi thẳng hoặc rẽ trái thỏa:
  - chậm ≤ 5 m/s hoặc đang đứng;
  - cách xe trước chậm (< 2 m/s) ≤ 8 m;
  - cách vạch ≤ 60 m.

  Xe dịch 1–2 sublane trong hành lang tuyến khi bên đó có thêm ≥ 1,5 m đường
  trống, cả khi đỏ lẫn khi xanh (khi xanh chỉ lúc còn > 8 m tới vạch). Với xe
  máy xung quanh chỉ cần khoảng hở tối thiểu, như xe nhập làn sốt ruột; với ô
  tô và xe nặng giữ biên 1,5 m. `sim.gap_seek_moves` đếm số lần.

Ngưỡng là giả định hành vi, chưa hiệu chỉnh. Luật lách theo khe ngang:
Lee, Polak & Bell (2009). Số đo thông lượng, kẹt và test nằm trong báo cáo
bên dưới.

Chi tiết: `reports/queue_spread_20261128/bao_cao.md`. Test:
`tests/test_queue_spread_20261128.py`.

## Nhóm rẽ trái giữ khe, lách ngang nhanh hơn (29/11/2026)

Hai lỗi:
- Nhóm xe rẽ trái đã dàn ra chiếm khe nhưng rồi cả nhóm dừng 6–7 s để nhường
  một xe đi thẳng chạy nhanh từ xa.
- Xe máy quyết định lách ngang quá chậm.

**`group_claim`** (`NegotiationParams.group_claim_window`, mặc định 5 s; 0 = tắt):
- Nhóm là chuỗi xe rẽ trái cùng connector, mỗi xe cách xe kế tiếp
  ≤ `group_gap` (4 m) cả dọc lẫn ngang. Không tính xe nặng.
- Nhóm giữ khe khi một thành viên đang đứng trong vùng xung đột của một xe đi
  thẳng đang xanh chạy ≥ 2 m/s, hoặc vừa giành một vùng trước xe như vậy.
- Từ đó mọi thành viên, kể cả xe nối vào chuỗi sau, đi tiếp trước mọi xe đi
  thẳng còn phanh kịp ở 0,6 × mức phanh khẩn cấp. Xe đi thẳng nhận điểm dừng
  trước vùng và phanh lại. Luật "giành lại lượt" của xe đi thẳng đang đứng
  không áp dụng trong lúc này.
- Hết 5 s kể từ lúc bắt đầu, nhóm quay về chấp nhận khe riêng từng xe (logit).
  Một xe vừa hết lượt giữ khe không mở lượt mới trong 5 s tiếp theo, để dòng
  đi thẳng có lượt.
- Ngoài đường, nhóm thoát trong 3–4 s. Trong mô hình cần lâu hơn vì xe khởi
  hành lần lượt và đoạn băng qua dài 15–25 m.
- Đã thử cho xe đang lăn qua dòng giữ khe quá 5 s. Số lần cả nhóm phải chờ xe
  nhanh giảm thêm một nửa, nhưng thời gian xe đi thẳng đứng khi xanh tăng
  30–60 %. Đã bỏ.

**`quick_lateral`** (xe máy):
- Dưới 2 m/s, chuyển động ngang chạy ở max(0,6; v/2) tốc độ đầy đủ (hằng số
  `MOTO_LATERAL_SPEED`, `MOTO_LATERAL_FLOOR`). Trước đây là max(0,25; v/3) với
  lách: một sublane mất 4,2 s khi đứng, nay 1,8 s.
- Trong nút, xe máy đi thẳng bị giữ lách được khi còn lăn 0,5–1,5 m/s, hoặc khi
  đã đứng ≥ 0,2 s (trước: phải đứng hẳn và chờ 0,6 s). Thời gian chờ giữa hai
  lần lách là 0,6 s (trước 1 s).
- Trong nút, hai xe máy chậm (< 3 m/s) lách ngang qua nhau chỉ cần khoảng hở
  dọc tối thiểu (0,3 m). Trước đây là 1,2 m, làm phần lớn lần lách bị đứng
  giữa chừng. Trên nhánh vào và nhánh ra vẫn giữ 1,0 m khi xe đang lăn, cho
  khớp với bộ chặn trên đường.
- Bộ chặn trên đường không đẩy lùi một xe đang đứng cạnh xe khác chỉ vì khoảng
  hở ngang 10 cm, nếu hai thân không chồng nhau và không xe nào đang đổi làn.
  Trước đây hai bộ giải giành nhau mỗi tick (seed 8, 2.600 xe/h).
- Ô tô đứng nửa chừng khi nhập làn ≥ 16 s được lăn tới một thân xe để làm nốt.
  Trước đây một xe tải chạm góc đuôi làm khóa nhánh vĩnh viễn (seed 5).

Các ngưỡng là giả định hành vi, chưa hiệu chỉnh. Chi tiết và số đo:
`reports/group_claim_20261129/bao_cao.md`. Test:
`tests/test_group_claim_20261129.py`.

## Giữ đường cho nhóm rẽ trái, bỏ thế giằng co (30/11/2026)

Ba lỗi quan sát trên observer:
- Cụm rẽ trái dàn 5 làn nhưng chỉ 3 làn trong đi được. Hai làn ngoài (gần
  dòng đi thẳng cùng nhánh nhất, đi vòng rộng nhất) bị chặn vì dòng đi thẳng
  ngược chiều dồn lên đứng vào khe giữa các đường đi của nhóm.
- Xe đi thẳng bị giữ trong nút đứng thành cột dọc dài dù bên cạnh còn chỗ.
- Xe đầu của cả hai phía (rẽ trái và đi thẳng) cùng đứng 2–3 s rồi mới đi.

Ba công tắc trong `sim_config`, mặc định bật. Cấu hình lưu kèm policy cũ đọc
là tắt (`saved_driving_behavior`). Tham số nhặt cũ (`NegotiationParams`
không có các trường mới) giữ luật cũ.

**`left_keep_clear`** (`NegotiationParams.left_keep_clear`):
- Một nhóm rẽ trái *đang cắt qua* một dòng khi có thành viên đang giữ một
  xe đi thẳng hoặc rẽ phải của hướng khác: đứng trong vùng xung đột của xe
  đó, hoặc vừa giành vùng trước nó.
- Xe của dòng đó đang phải dừng (điểm dừng do xung đột, không phải chỉ bám
  theo xe trước đang chạy) không dừng với thân nằm trong đường đi của một
  thành viên khác của nhóm còn chờ trong nút. Điểm dừng lùi về trước vùng đó
  nếu còn phanh kịp, như luật giữ hộp với xe sót pha.
- Thành viên được giữ đường phải đi được ngay khi dòng dừng: không đứng sau
  một thân xe đang đứng, và không chờ xe của dòng khác. Nếu không, dòng
  không phải đứng chờ vô ích.
- Thành viên thấy xe đi thẳng đứng trước đường mình (đang bị nhóm giữ) thì
  đi tiếp. Cả nhóm thoát, kể cả xe vòng ngoài.

**`through_rows_wide`** (`NegotiationParams.through_rows_wide`): dải mà xe máy
đi thẳng bị giữ trong nút được dàn hàng mở ra tới mép phải connector. Không
mở về phía dải phân cách: xe rẽ trái ngược chiều chờ và cắt qua ở đó. Bản
thử mở hết bề rộng làm một khối xe đi thẳng đứng vào chỗ chờ của xe rẽ trái
ngược chiều, khóa nút 25 s (seed 1, 2.600 xe/h), nên đã bỏ. Đường trống vẫn
chỉ tính tới vùng xung đột đầu tiên mà một xe hướng khác còn phải đi qua,
kể cả xe rẽ phải cùng nhánh.

**`claim_withdraw`** (`NegotiationParams.claim_withdraw_after`, mặc định
0,5 s; `claim_clear_check`):
- Xe rẽ trái đứng sát điểm chờ của nó (chờ một xe khác ngay phía sau vùng
  đã giành) hoặc đứng sau một thân xe đang đứng thì bỏ các vùng đã giành
  trước xe đi thẳng sau 0,5 s. Trước đây phải chờ `squeeze_after` (8 s), và
  xe đứng sau thân xe khác thì không bỏ.
- Xe rẽ trái không buộc một xe đi thẳng phải phanh (`forced`) để giành một
  vùng mà nó không ra khỏi được trước điểm chờ tiếp theo, trừ khi đã không
  còn phanh kịp. Nếu giành, nó sẽ đứng ngay trong làn của xe đã bị buộc
  phanh, và cả hai cùng đứng.
- Vẫn giữ kiểu nhích dần vào dòng: xe vẫn lấn vào làn còn trống phía trước một
  xe ở xa (`ahead`) hoặc đi cùng nhóm đang giữ khe (`group`). Bản thử chặn cả
  các trường hợp đó làm xe rẽ trái đứng thêm 0,9 s trung bình, và số lần cả
  nhóm chờ một xe nhanh tăng gấp đôi.
- Xe đã đứng trong làn của dòng đi thẳng thì vẫn ở đó.

Kết quả 8 seed × 900 s, 2.600 xe/h, so với bản 29/11 (`group_claim`,
`quick_lateral`): xem `reports/keep_clear_20261130/bao_cao.md`. Các ngưỡng là
giả định hành vi, chưa hiệu chỉnh. Test: `tests/test_keep_clear_20261130.py`.

## Kế hoạch đèn cố định 45/45 (30/11/2026)

Mặc định mới: `green_lvl` = `green_hdt` = 45 s (vàng 4 s trừ vào cuối mỗi
pha, chu kỳ 90 s). Trước đây là 50/40.

Với 50/40 ở 3.000 xe/h mỗi nhánh (mặc định của observer), trục Hoàng Đạo Thúy
(NW, SE) kẹt cứng, còn Lê Văn Lương thông thoáng. Bốn nhánh có cùng lưu
lượng, nhưng HĐT hẹp hơn nên mỗi giây xanh xả được ít xe hơn.

Thời gian chờ trên nhánh vào, trung bình cả nút:
- 50/40: 53 s. NW và SE mất khoảng 70 s, NE và SW khoảng 37 s.
- 45/45: 36 s. Bốn nhánh 34–39 s.
- Cho HĐT thêm xanh (ví dụ 40/50) thì kẹt chuyển sang LVL.

Đặt lại kế hoạch khác trong `--sim-config`: `{"green_lvl": 50, "green_hdt": 40}`.
Pha do RL chọn không dùng kế hoạch này. Mốc so sánh "đèn cố định" của sim
Python tốt hơn trước. Chi tiết: `reports/fixed_split_20261130/bao_cao.md`.

## Chỉ số an toàn thay thế (SSM)

`scripts/ssm_report.py --seed 1 --ticks 3000 --save run.npz` ghi quỹ đạo
(`python_simulation/trajectory.py`) và tính offline
(`python_simulation/ssm.py`): TTC, MTTC (có gia tốc), time gap, DRAC,
TET/TIT, PET tại các điểm xung đột cấp sublane, TTC 2D trong nút và phanh gấp.

## Điều kiện để train (15/11/2026)

Các thay đổi sau áp dụng cho chế độ `safe`; chế độ `gama_2025_6_4` giữ nguyên
để đối chiếu với GAMA.

- **Xanh tối thiểu.** `min_green=10.0` (s). `sim.action_mask()` chỉ cho đổi pha
  khi pha đang chạy đã xanh đủ lâu; `set_action` với action bị che được coi là
  giữ pha (đếm trong `masked_actions`). Với quyết định mỗi 10 s và 4 s vàng, agent đổi pha nhanh nhất mỗi 20 s.
- **Giữ trống lòng nút.** `negotiation_params={"box_clear": true}` (mặc định):
  xe của pha mới chỉ chờ ở vạch dừng khi nó thật sự phải nhường một xe sót
  của pha cũ, tức xe sót chưa kịp rời vùng xung đột trước lúc xe này tới nơi.
  Xe sót sắp ra khỏi vùng xung đột không giữ ai lại. Khi một xe đã vào nút và
  đang chờ xe sót, chỉ dải ngang của xe đó bị đóng, các sublane khác vẫn mở.
  Đặt `false` để trả lại hành vi lách qua xe sót.
- **Xe trước qua mối vạch dừng.** Một xe chỉ là "xe trước" khi thân nó nằm
  cùng dải ngang (tính theo bề rộng thân xe, kể cả dải nó đang dịch sang). Xe
  ở sublane bên cạnh, hoặc xe đi song song trên connector tách hướng, không
  giữ xe ở vạch.
- **Lưới an toàn chống kẹt.** `jam_timeout=120.0` (s): xe đứng yên trên
  connector lâu hơn ngưỡng bị gỡ khỏi mô phỏng và đếm trong `jam_removed`
  (tương tự time-to-teleport của SUMO). Một lần chạy lành mạnh có
  `jam_removed == 0`; khác 0 nghĩa là có kẹt cần điều tra.
- **Giới hạn động học.** `curve_lat_accel=3.0` m/s² giới hạn tốc độ trên cung
  rẽ (v ≤ √(a·R) theo đường đi thực của sublane), có giảm tốc trước cua với
  `curve_decel=2.0` m/s²; đặt 0 để tắt. `max_decel=7.5` m/s² là giới hạn phanh
  của luật bám xe; các lần bảo vệ vị trí đòi phanh gấp hơn được đếm trong
  `hard_brake_events`. Tốc độ là tốc độ thực trên đường đi của xe: tiến độ
  trên đường tham chiếu được quy đổi theo độ dài cung của sublane.
- **Sinh xe.** Xe vào mô hình với tốc độ mong muốn, giảm theo khoảng cách tới
  xe phía trước cùng dải ngang.
- **Tất định.** Cùng seed cho cùng kết quả ở mọi tiến trình, không phụ thuộc
  `PYTHONHASHSEED`.

Các tham số trên nhận qua `--sim-config` (xem `sim_config.py`). Bộ kiểm thử
`tests/test_train_readiness_20261115.py` và `tests/test_green_yield_20261116.py`
giữ các điều kiện này.
