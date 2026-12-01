# Lách cho ô tô và xe nặng

Nhánh triển khai độc lập từ `069160e`: `codex/car-heavy-gap-seek`.
Worktree: `.worktrees/car-heavy-gap-seek`. Không sửa nhánh `main`, signal timing,
reward, demand mặc định hoặc môi trường Python dùng chung của Claude.

## Bật thử nghiệm

```python
sim = LeVanLuongSimulator(
    gap_seek_car=True,
    gap_seek_heavy=True,
    gap_seek_junction=True,  # dàn hàng trong nút, có kiểm tra xe cắt ngang
)
```

Ba cờ mặc định `False`; cấu hình policy cũ thiếu cờ vẫn tắt. Chế độ
`gama_2025_6_4` không dùng hành vi mới. `gap_seek` cũ vẫn chỉ điều khiển xe máy.
Có thể dùng các khóa trên trong JSON được đọc bởi `load_sim_config`.
`lateral_params` là dictionary theo `car`/`heavy`, với các trường của `Profile`
trong `four_wheel_gap.py`. Giá trị phải hữu hạn và dương; các tham số là giả
thuyết kỹ thuật, chưa hiệu chỉnh bằng quỹ đạo thực địa.

## Phạm vi đã thực hiện

- Ô tô/xe nặng tìm khoảng trống trong hành lang nhánh vào, kể cả lúc chậm.
  Nếu không chấp nhận được quỹ đạo mới, thực hiện đúng quyết định cũ; có test
  replay kiểm tra điều này khi tất cả ứng viên bị từ chối.
- Quỹ đạo quintic theo quãng đường: đứng yên thì không tiến độ ngang. Giới hạn
  hướng, vận tốc ngang, gia tốc ngang, bán kính quay và khoảng trống trước vạch.
  Tốc độ thao tác được chọn theo tốc độ hiện tại, tối thiểu 1 m/s và không vượt
  giới hạn profile; nếu phải chờ, vận tốc thực có thể xuống 0.
- Ô tô quay thân theo quỹ đạo; xe nặng dùng thân cứng hai trục sẵn có. Quỹ đạo
  trục trước được neo để không làm thân xe nhảy vị trí lúc bắt đầu.
- Dự báo toàn thân bằng mẫu cách tối đa 0,2 m với biên hình học; giữ cả vị trí
  hiện tại và khoảng dự báo của xe khác. Kiểm tra phanh follower ở nhánh vào.
  Các guard chuyển động, phanh và va chạm sẵn có vẫn hoạt động mỗi tick.
- Dàn hàng trong giao lộ được mở riêng; giữ kiểm tra đường thoát, hành lang và
  xe cắt ngang của bộ thương lượng. Thân dài không đủ đường đánh lái sẽ chờ.
- Log gọn trong `sim.four_wheel_gap.counts`: opportunities, feasible, started,
  junction_started, completed, stop_room, swept_body, road_edge, curvature,
  follower_braking, execution_blocked. Các số là số lần đánh giá/sự kiện,
  không phải số tài xế độc lập. Không đưa vào observation/reward.
- Recorder và observer xuất hướng thân xe thực trong thao tác mới.
- Field `gap_path` đồng bộ Python/Cython và pickle. Hash cache native bao gồm
  module mới. Build nằm trong worktree, không dùng cache của nhánh chính.

## Giới hạn cần giữ khi đánh giá

Đây là cơ chế lách tự chọn bổ sung, không thay toàn bộ chuyển làn bắt buộc,
`evade`, `knot_escape` hoặc cơ chế giải kẹt cũ. Vì vậy không tuyên bố mọi chuyển
động ngang của ô tô/xe nặng trong simulator đã chuyển sang động học mới.
Không mở ép cắt đầu dòng khác cho xe tải, không có rơ-moóc/khớp nối.

Bộ chọn khe dùng lưới sublane hiện tại và dự báo bảo thủ; một khe nhìn có vẻ
trống vẫn có thể bị loại vì thiếu đường tiến hoặc thời gian phanh. Mẫu vùng
quét không phải chứng minh va chạm liên tục chính xác. Chưa có hiệu chỉnh
xác suất tài xế, góc lái/cơ cấu lái theo mẫu xe hay xác nhận bằng video tại nút.
Không coi tăng số lần lách hoặc giảm delay ở một seed là tiêu chí chấp nhận.

## Kiểm tra và benchmark

```sh
python3 -m pytest -q python-simulation/tests/test_four_wheel_gap.py
python3 -m pytest -q python-simulation/tests
python3 scripts/benchmark_four_wheel_gap.py --seeds 10 --seconds 300 \
  --output reports/four_wheel_gap/pilot.json
```

Script benchmark chạy tuần tự và replay cùng CSV demand giữa baseline, car,
heavy, both và junction. File kết quả có checksum demand, thời gian chạy,
queue-time integral, số xe qua nút, xe còn lại, phanh gấp, jam removal và
các bộ đếm lách. Queue-time integral là tổng xe·giây đứng trong thời gian
quan sát, không phải thời gian chờ trung bình của riêng xe đã qua nút.

## Ghép với công việc tối ưu thời gian chờ của Claude

Chỉ tích hợp sau khi Claude hoàn tất và workspace của nhánh nhận sạch.
Không chạy `reset`, `clean`, stash tự động hoặc checkout trên workspace đang
làm. Tạo worktree tích hợp mới từ commit cuối cùng của Claude, rồi merge nhánh
này tại đó. Ví dụ từ repository gốc:

```sh
git worktree add -b integration/car-heavy-gap .worktrees/gap-integration main
git -C .worktrees/gap-integration merge --no-commit --no-ff codex/car-heavy-gap-seek
```

Trước merge phải thay `main` bằng nhánh/commit đích thực tế nếu Claude dùng
nhánh khác. Lệnh ví dụ không được chạy tự động trong lần bàn giao này.

Các điểm có thể xung đột: `_choose_lane`, đoạn cập nhật chuyển động ngang trong
`_move`, `_route_pose`, `_body_polygons`, `_curve_speed_cap`, constructor,
`_spread_rows`, nhóm xe đi thẳng trong negotiation, `sim_config.py`,
`trajectory.py` và phần xuất body trong `lvl_observer_server.py`.
Giữ tối ưu của Claude; tích hợp các hook mới và module `four_wheel_gap.py`.
Không dùng lựa chọn toàn file ours/theirs. `.pxd` phải có `gap_path` và hash
native phải bao gồm module mới.

Sau merge: build native mới; chạy suite; xác nhận cờ tắt cho đúng replay của
commit Claude; chạy bốn cấu hình ghép cặp với cùng demand và signal controller
Claude đã tối ưu, rồi thêm junction. So sánh delay cùng số xe chưa qua nút,
phanh, va chạm/guard và deadlock. Chỉ bật mặc định hoặc huấn luyện lại sau khi
kết quả tích hợp đạt yêu cầu. Checkpoint/policy cũ giữ cờ tắt.

Có thể kiểm tra và tổng hợp riêng:

```sh
python3 scripts/audit_four_wheel_gap.py > reports/four_wheel_gap/audit.json
python3 scripts/summarize_four_wheel_gap.py python-simulation/docs/four_wheel_gap_pilot.json
```

Benchmark tự hạ ưu tiên CPU khi hệ điều hành hỗ trợ, chạy từng lượt một và
lưu checksum source tại thời điểm khởi động. Không dùng thời gian chạy trên
máy đang có tác vụ khác để kết luận chắc chắn về mức overhead. Khoảng bootstrap
trong bản tổng hợp ghép cặp theo seed; với 10 seed vẫn chỉ là pilot, chưa thay
thế kiểm định trên ma trận nhu cầu và dữ liệu thực địa.

Có sẵn cấu hình thử nghiệm `python-simulation/docs/gap_seek_experimental.json`.
Sau tích hợp có thể mở observer bằng cổng riêng:

```sh
python3 scripts/lvl_observer_server.py --port 8767 \
  --sim-config python-simulation/docs/gap_seek_experimental.json
```

Không có server hoặc tiến trình huấn luyện nào được tự khởi chạy khi merge.
