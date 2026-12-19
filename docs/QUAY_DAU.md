# Xe quay đầu trong mô phỏng (bản gọn)

*Gộp ngày 05/12/2026 từ 4 tài liệu cũ: `MO_HINH_QUAY_DAU.md`, `KE_HOACH_QUAY_DAU.md`,
`GIOI_HAN_QUAY_DAU.md`, `MO_HINH_QUAY_DAU_DONG_HOC.md`. Bản cũ có đủ công thức, chứng minh và số đo,
vẫn xem được trong git, ví dụ:* `git show 4064635:docs/MO_HINH_QUAY_DAU.md`.
*Chú thích trong code kiểu "MO_HINH mục 11.3" là chỉ tới bản cũ đó.*

---

## 1. Phạm vi

- Nút Lê Văn Lương × Hoàng Đạo Thúy, 4 nhánh: NE, SE, SW, NW. Code ở `python-simulation/`.
  GAMA chưa có quay đầu.
- Mỗi xe rút hướng một lần lúc sinh ra: rẽ trái 20 %, rẽ phải 20 %, quay đầu ≈ 6,7 % (bằng 1/3 rẽ trái),
  còn lại đi thẳng. Xe máy 85 %, xe nặng 1,5 %. **Mọi tỷ lệ này là giả định**, chưa đếm ở nút.
- Xe nặng không quay đầu: rút trúng "quay đầu" thì thành rẽ trái.
- Chỉ có ở chế độ `safe`.

## 2. Đường đi và tốc độ

![Hình học và pool làn ra quay đầu](hinh_quay_dau/hinh01b_hinh_hoc.png)

- Xe quay đầu chạy trên một cung tròn quanh mũi dải phân cách. Cung có nhiều "làn" đồng tâm
  (connector `{nhánh}_{nhánh}_k{k}`), ví dụ `SE_SE_k2`.
- Xe máy xuất phát ở sublane sát dải phân cách. Ô tô xuất phát cách dải phân cách 2 sublane
  trên cả 4 nhánh (từ 06/12/2026, `UTURN_CAR_MIN_START`).
- **Ô tô không còn giới hạn bán kính quay.** 6,4 m là xe thiết kế P của AASHTO (5,79 × 2,13 m),
  lớn hơn xe 4,5 × 1,7 m của mô hình; không đặt wheelbase hay góc lái chưa có nguồn. Chi tiết
  cách chọn làn ra ở mục [Làn vào và pool làn ra](#làn-vào-và-pool-làn-ra).
- Làn ra rút ngẫu nhiên lúc sinh xe: xe máy theo luật hình học `P(e) ∝ q^(e − e_min)` (4 lựa chọn:
  53 / 27 / 13 / 7 % khi `q = 0,5`); ô tô đều 1/3 trong pool. Xe máy không có giới hạn bán kính.
- Tốc độ trên cung không quá √(3 · R) m/s (gia tốc ngang 3 m/s², xe nặng 1,5) và không quá 40 km/h.
  Xe giảm tốc trước cua với 2 m/s².

### Làn vào và pool làn ra

Xe con chiếm dải `occupied = 3` sublane `(e, e + 1, e + 2)` ở đường ra hỗn hợp (độ rộng sublane `0,80 m`). Dải giữa được xác định từ số sublane đầu ra hỗn hợp
`n_out` bằng `e_c = (n_out − 3) // 2`; pool gồm ba giá trị `e_c − 1`, `e_c`, `e_c + 1`,
loại dải chạm hai sublane trong cùng `(0, 1)` hoặc hai sublane ngoài cùng
`(n_out − 2, n_out − 1)` để dành các dải này cho xe máy. Nếu đường quá hẹp khiến pool rỗng,
ô tô không quay đầu và chuyển thành rẽ trái như cơ chế cũ.

| Nhánh | `n_out` (hỗn hợp) | `e_c` | Pool `e` | Dải 0-based | Dải 1-based | `k = e − 2` |
| --- | --- | --- | --- | --- | --- | --- |
| NE | 12 | 4 | 3, 4, 5 | (3..5), (4..6), (5..7) | (4..6), (5..7), (6..8) | 1, 2, 3 |
| SE | 12 | 4 | 3, 4, 5 | (3..5), (4..6), (5..7) | (4..6), (5..7), (6..8) | 1, 2, 3 |
| SW | 12 | 4 | 3, 4, 5 | (3..5), (4..6), (5..7) | (4..6), (5..7), (6..8) | 1, 2, 3 |
| NW | 12 | 4 | 3, 4, 5 | (3..5), (4..6), (5..7) | (4..6), (5..7), (6..8) | 1, 2, 3 |

Ô tô xuất phát `j = 2` trên cả bốn nhánh (`UTURN_CAR_MIN_START`), với `k = e − j` và `e = j + k`.
Làn vào trên nhánh tới (tính trong dải hỗn hợp `n_in`) là `lane = n_in − 3 − j`: lane 7 khi `n_in = 12` (NE, SW), lane 10 khi `n_in = 15` (NW), lane 11 khi `n_in = 16` (SE). Bán kính không quyết định `j`, `k` hay `e`; nó chỉ còn dùng để giới hạn tốc
độ trên cung `v ≤ sqrt(a_lat · R)`.

Ô tô rút đều một cặp trong pool (xác suất 1/3 mỗi cặp), mỗi xe một lần bằng bộ sinh số riêng
`_uturn_exit_rng`. Xe máy vẫn chọn `e` theo luật hình học `P(e) ∝ q^(e − e_min)`. Khóa
`uturn_exit_q_car` vẫn được đọc để tương thích cấu hình cũ nhưng không còn tác dụng với ô tô.
Xe không tự đổi sang cặp kề nếu cặp đã chọn bị chặn; nó chờ/đàm phán như trước.

Các bán kính từng được cân nhắc cho ô tô đều không dùng: 6,40 m là bán kính xe thiết kế P AASHTO
(xe 5,79 × 2,13 m, wheelbase 3,35 m), còn 7,26 m và 4,39 m là quỹ đạo mép bánh ngoài/trong của
xe đó; 4,45–4,5 m được suy từ wheelbase 2,55 m và góc lái 35° giả định. Không có số liệu tin cậy
để gán wheelbase hay góc lái cho xe con trong mô hình. Xe nặng vẫn giữ `min_turn_radius = 11,6 m`;
xe máy không có giới hạn bán kính. Các connector swing cũ vẫn có trong layout nhưng không thuộc
pool ô tô hiện tại.

## 3. Đi hay chờ

Xe quay đầu là luồng **ưu tiên thấp nhất**. Nó phải nhường xe đi thẳng ngược chiều, xe rẽ trái cùng
nhánh và xe rẽ phải đang nhập vào đường ra. Mỗi tick xe hỏi hai câu:

1. **Dám đi không?** Mỗi người lái có một số cố định $U_i$ từ 0 (liều nhất) đến 1 (thận trọng nhất).
   Từ số này và mô hình logit của Vu & Shimizu (2010, đo ở Hà Nội), mỗi người có một khe thời gian tối
   thiểu tới xe đối diện:

   | | Người liều | Trung bình | Người thận trọng |
   | --- | --- | --- | --- |
   | Xe máy | 0,04 s | 0,93 s | 1,83 s |
   | Ô tô | 0,48 s | 1,24 s | 2,00 s |

   Thời gian đã chờ cũng có trong mô hình (ô tô chờ càng lâu càng dễ nhận khe nhỏ). Xe phía trước vừa
   đi và cách ≤ 4 m thì xe sau bám theo luôn (đi theo nhóm).
2. **Đi được không?** Xe đối diện không phải phanh quá 3 m/s² để tránh mình.

Đi khi cả hai đúng. Đã đi thì **cam kết**, không quay lại.

## 4. Cách nhích vào nút (mặc định từ 05/12/2026)

Trước đây xe quay đầu chờ ở vạch tới khi gần như cả đường trống. Ví dụ: ô tô #215 ở SE đứng ở vạch
276 s, 35 xe kẹt sau. Bản mặc định bây giờ (`uturn_creep_claim`) làm như sau:

1. **Nhích từng đoạn.** Xe nhận từng vùng xung đột một, tiến tới sát vùng đang bị chặn. Khi phía trước
   còn vùng bị chặn, xe chỉ chạy ≤ 1 m/s.
2. **Xin làn.** Khi còn cách vùng bị chặn ≤ 2 m, xe "xin". Xe đi thẳng ngược chiều phải dừng nhường nếu
   nó chưa vào vùng và còn phanh được với 60 % mức phanh tối đa.
3. **Xe rẽ phải nhường sớm.** Khi xe quay đầu đứng đầu hàng lúc đèn xanh, xe rẽ phải chưa cam kết phải
   nhường nếu nó còn dừng được bằng phanh êm (3 m/s², xe nặng 2,7).
4. **Giữ lời xin.** Đã xin được thì giữ, xe không dừng rồi đi rồi dừng liên tục.
5. **Không nhích muộn.** Gần hết xanh, không đủ thời gian qua thì không nhích vào nữa.
6. **Không xin xe rẽ trái.** Xe quay đầu chỉ vào vùng của xe rẽ trái khi vùng đó trống. Nhưng nếu xe
   quay đầu đã đứng trong đó thì xe rẽ trái tới sau phải chờ.

Xe quay đầu **không bao giờ xin**: xe rẽ trái, xe sót từ pha trước, xe đã cam kết, xe không phanh kịp.

**Về "độ liều":** các số 1 m/s, 2 m, 60 % là số tự chọn, như nhau cho mọi người lái. Chỉ câu "dám đi"
(mục 3) mới có độ liều riêng từng người.

## 5. Các xe khác phản ứng thế nào

- **Xe đi thẳng ngược chiều**: dừng trước vùng, hoặc né sang bên (cắt sau đuôi hoặc lách lên trước).
  Xác suất muốn né: xe máy 100 % / 18 %, ô tô 65 % / 12 %, xe nặng không né.
- **Xe máy quay đầu bị kẹt trong nút**: lách ra sublane phía ngoài.
- **Xe phía sau xe quay đầu**: bám như bám xe thường; xe máy có thể dịch ngang 1 đến 2 sublane.
- **Các xe giữ nhau thành vòng**: đổi lượt cho xe chờ lâu nhất; sau 8 s cho ép qua; xe đứng trong nút
  quá 120 s bị gỡ (lưới an toàn cuối cùng). Không cho thân xe chồng lên nhau.

## 6. Đèn vàng

- Lúc vàng, mỗi xe quyết **một lần** dừng hay đi (Chauhan và cs. 2022). Phản ứng 1 s, phanh gấp tối đa
  6 m/s².
- `yellow_go_lapse` (bật): khi nhánh kia sang xanh, xe vẫn giữ quyết định "đi" từ lúc vàng nhưng mũi xe
  chưa qua vạch và còn dừng kịp thì mất quyền đi và dừng lại (xe rẽ phải không tính). Sửa lỗi #215 vượt
  vạch lúc đỏ: số lần xe không rẽ phải vượt vạch lúc đỏ ở seed 1 / 3 giảm từ 6 / 8 xuống 0 / 0.

## 7. Công tắc

| Công tắc | Mặc định | Ý nghĩa |
| --- | --- | --- |
| `uturn_creep` | bật | Nhích từng đoạn thay vì chờ cả đường trống |
| `uturn_creep_claim` | **bật** | Bản gộp ở mục 4 (nhích chậm, xin làn, rẽ phải nhường sớm) |
| `uturn_creep_into_left` | bật | Được vào vùng của xe rẽ trái khi vùng đó trống |
| `yellow_go_lapse` | bật | Mục 6 |
| `apart_symmetric` | bật | Hai xe đứng cạnh nhau (hướng lệch nhau) không còn bị coi là "xe sau giữ xe trước" tùy thứ tự xét (seed 6, xe 1526 và 1646) |
| `diverge_ring_release` | bật | Vòng chờ đi qua luật `diverge` bị gỡ sau 8 s (seed 6, tick 2626 đến 3208) |
| `blocked_holder` | bật | "Chỉ nhường xe đi được": khi luật ưu tiên (`committed`, `stalled_foe`, `mutual`, `aged_priority`) cho quyền đi trước một xe đang bị chặn (thân xe bị xe đứng chặn, hoặc xe đứng trong vùng xung đột phía trước) còn xe kia đi được, thứ tự bị đảo. Giữ cho từng cặp tới khi vật lý quyết định ngược lại, quá 8 s, xe được ưu tiên bị chặn, hoặc xe bị nhường đã rảnh 2 s liền (seed 6 ca 2: xe quay đầu SE 2447 đứng ≈ 75 s vì nhường xe sót NW đang bị xe rẽ phải SW chặn) |
| `inside_commit` | bật | Xe rẽ (trái, phải, quay đầu) đang đứng mà thân xe đã nằm trong vùng xung đột của xe đi thẳng (xe đó chưa vào vùng) thì được tính là đã cam kết |
| `curve_kinematics_fix` | bật | Sửa tốc độ trên cung (trước đây xe quay đầu chạy nhanh tới ×1,9) |
| `yellow_standing_stop` | tắt | Xe đang đứng lúc vàng thì không đi. Tắt vì làm mất cả lần quay đầu hợp lệ |
| `uturn_left_shift` | tắt | Xe máy rẽ trái lách vòng xe quay đầu đang đứng. Tắt vì đo ra kém hơn |
| `uturn_retarget` | tắt | Đổi làn ra khi bị chặn. Tắt vì kém hơn |
| `uturn_force_right` | tắt | Bản cũ: ép xe rẽ phải, không nhích |
| `moto_shuffle_standing_only` | tắt | Chỉ cho xe máy đứng yên dịch ngang |

Chính sách đã lưu (`saved_driving_behavior`) vẫn chạy chế độ cũ (`uturn_creep_claim` và các công tắc vòng 8, 9 tắt).

## 8. Kết quả

7.180 tick (≈ 24 phút), 4 seed 1 / 3 / 5 / 6, 3.000 xe/giờ mỗi nhánh. Cộng 4 seed, hoặc ghi từng seed.

| Chỉ số | Trước | Bây giờ |
| --- | --- | --- |
| Xe qua nút | 17.759 | 18.355 |
| Lượt quay đầu xong | 1.091 | 1.192 |
| Xe quay đầu đứng ở vạch lúc xanh, lâu nhất (s) | 121 / 89 / 130 / 105 | 22 / 21 / 19 / 27 |
| Hàng xe SE dài nhất (m) | 255 / 84 / 185 / 219 | 48 / 50 / 34 / 50 |
| Xe đứng ≥ 20 s trong nút | 109 | 89 |
| Phanh gấp | 638 | 564 |
| Xe rẽ trái bị chặn ≥ 5 s | 17 | **38** (tệ hơn) |
| Kẹt bị gỡ, thân xe chồng nhau | 0 | 0 |

Chủ dự án chấp nhận đổi: xe rẽ trái bị chặn nhiều hơn, để xe quay đầu chờ ngắn hơn và không còn kẹt
cứng. Mô phỏng chạy chậm hơn: ≈ 89 tick/s so với ≈ 123 tick/s.

## 9. Còn thiếu và giả định

- **Cần video tại nút**: tỷ lệ hướng, tỷ lệ quay đầu, cách chọn làn ra, có biển cho phép quay đầu không.
- **Rẽ phải lúc đỏ** (mọi nhánh) là giả định chưa có nguồn. Chờ khảo sát thực địa.
- Mô hình "dám đi" đo cho xe rẽ trái, đang dùng cho xe quay đầu.
- Các số của bước nhích và xin làn (mục 4) là tự chọn, chưa đo.
- **Lỗi đã biết:** xe rẽ trái và xe đi thẳng giữ nhau trong nút (không có xe quay đầu). Test
  `test_no_uturner_stands_in_the_stream` vẫn hỏng: 6 lần đứng 26 đến 33 s trong 1.500 tick.
- Xe máy rẽ trái lách vòng xe quay đầu (`uturn_left_shift`) cần làm lại: phải xét đường xe quay đầu
  sắp đi, không chỉ chỗ nó đang đứng.
- **Quay đầu theo động học** (xe tự đánh lái từng tick, công tắc `uturn_kinematic`): mới có thiết kế,
  chưa có code. Thiết kế ở bản cũ `MO_HINH_QUAY_DAU_DONG_HOC.md` (xem git).
- Số đo xe quay đầu thật từ AMIT (Đài Loan) còn ít (37 xe máy, 4 ô tô): bán kính ô tô ≈ 3,7 m; gia tốc
  ngang ô tô 2,4, xe máy 3,0 m/s². Chưa đưa vào mô hình; mô hình không đặt bán kính tối thiểu cho
  ô tô nữa và vẫn dùng gia tốc ngang 3 m/s².

## 10. Test

Chạy: `cd python-simulation && PYTHONPATH=simulation:tests python3 -m unittest <tên_module>`.

- `test_uturn_20261129`, `test_uturn_decision_20261130`: quay đầu cơ bản, quyết định đi/chờ.
- `test_curve_kinematics_20261204`, `test_uturn_creep_20261204`, `test_uturn_retarget_20261204`.
- `test_uturn_creep_claim_20261205`, `test_uturn_round3_20261205`, `test_uturn_left_shift_20261205`:
  bản gộp, đèn vàng, xe máy rẽ trái lách.
- `test_deadlock_fixes_20261207`: hai công tắc vòng 8 (`apart_symmetric`, `diverge_ring_release`).
- `test_blocked_holder_20261207`: hai công tắc vòng 9 (`blocked_holder`, `inside_commit`).

## 11. Nguồn

- Vu A. T., Shimizu T. (2010). Tương tác giữa nhóm xe tại nút giao thông hỗn hợp. J. EASTS 8. (Logit
  chấp nhận khe, đi theo nhóm, né của xe đi thẳng.)
- Hidas P. (2005). Nhập làn hợp tác (ý "xin làn").
- Sil G. và cs. (2018). Quay đầu nhập dòng ở dải phân cách. Transport 33(2).
- AASHTO (2011), Green Book, Bảng 2-2b: bán kính quay tối thiểu.
- Chauhan, Dhamaniya, Arkatkar (2022). Transportation Research Part F 89: dừng hay đi khi đèn vàng.
- McGee H. và cs. (2012): thời gian phản ứng khi đèn vàng.
- Treiber M. và cs. (2000): mô hình bám xe IDM.
- AMIT-SI, NYCU Dataverse, doi:10.57770/2SFJ2G: số đo xe quay đầu thật.
- Luật Trật tự, an toàn giao thông đường bộ số 36/2024/QH15, Điều 11 và 15.
