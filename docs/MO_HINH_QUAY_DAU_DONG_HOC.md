# Mô hình quay đầu động học: xe tự đánh lái từng tick

Thiết kế ghi ngày 04/12/2026, chưa có code. Thay giai đoạn 2 của `MO_HINH_QUAY_DAU.md` (cung đồng tâm cố định, luật đoạn, cung mở rộng) bằng một xe tự đánh lái trong giới hạn động học. Giai đoạn 1 và 3 giữ nguyên. Công tắc `uturn_kinematic`; tắt thì kết quả giống hệt bản hiện tại từng bit.

Công thức đánh số $(1), (2), \dots$ trong tài liệu này. Số của `MO_HINH_QUAY_DAU.md` viết là "MO_HINH (n)". Cột "loại": **đo** (có số đo, ghi nguồn), **chọn** (kỹ thuật, chưa hiệu chỉnh), **giả định** (chưa có số liệu), **chờ số đo** (giá trị tạm, sẽ thay bằng số AMIT đang đo).

**Lưu ý về code.** `python_sim.py` đang được sửa (trần tốc độ cua, hệ số quãng, lách xe máy, `uturn_retarget` tắt mặc định). Tài liệu chỉ nêu tên hàm, không nêu số dòng. Đọc lại hàm trước khi cài.

**Mục lục:** 0 Quyết định đã chốt · 1 Vì sao · 2 Trạng thái và chuyển động · 3 Chọn độ cong mỗi tick · 4 Làn đích · 5 Tương tác với xe khác · 6 Khoá nút · 7 Tham số · 8 Kiểm chứng · 9 Cài đặt theo bước · 10 Câu hỏi mở · Tham khảo.

---

## 0. Quyết định đã chốt và quy ước

Chủ dự án đã chốt:

- Giai đoạn 1 (đi thẳng qua mũi dải phân cách) và giai đoạn 3 (đi theo làn trên đường ra) giữ nguyên.
- Giai đoạn 2 không phải cung khoá cứng. Xe đánh lái từng tick; nhích dần và lấn dòng kiểu Vu & Shimizu (2010); làn đích dịch về phía dải phân cách khi bị chặn; làn muốn $e^*$ đạt bằng đổi làn thường sau khi quay xong.
- Giới hạn: $|\kappa| \le \kappa_{max}(v)$ và $|d\kappa/dt| \le \dot\kappa_{max}$. Ô tô có $R_{min}$ theo hình học lái, xe máy có $R_{min}$ phụ thuộc tốc độ.
- Quay đầu là luồng có ưu tiên thấp nhất.

Quy ước thêm của tài liệu này (**chọn**):

- Hệ toạ độ cục bộ của một nhánh: $x$ dọc hướng xe đi vào, $y$ sang trái (phía dải phân cách), $y = 0$ ở mép dải phía chiều vào, dải chiếm $[0, m]$. Góc lái $\psi$ đo từ hướng vào, quay trái là dương; hướng ra là $\psi_e = \pi$.
- Xe chiếm $N_s$ sublane. Tâm xe xuất phát ở $y_0 = -(j + N_s/2)W$. Tâm làn ra $e$ ở $y_e = m + (e + N_s/2)W$. Hai số này cho $2R = y_e - y_0$ đúng như MO_HINH (3).
- Điểm động học là **tâm thân xe**, thân là hình chữ nhật tiếp tuyến với đường đi ở tâm, như code hiện nay (`GIOI_HAN` 2.1). Vì vậy $R_{min}$ là bán kính tâm thân, không phải bán kính trục trước.
- Chỉ chế độ `safe`. Xe nặng vẫn chuyển sang rẽ trái (MO_HINH 2.6). Khi `uturn_kinematic` bật, `uturn_creep` và `uturn_retarget` bị bỏ qua.

---

## 1. Vì sao cần

Ba lần thử trên kịch bản UI (3.000 xe/h mỗi nhánh, cấu hình mặc định, 7.180 tick; **đo**, `KE_HOACH_QUAY_DAU.md` và báo cáo bước 2):

| Cách | Kết quả (seed 1 nếu không ghi khác) | Vì sao không đủ |
| --- | --- | --- |
| Cung cố định, luật cả đường (`6222dc5`) | hàng sát dải NW/SE dài 234/254 m (mốc `6411f09`: 26/35 m); 104 xe chờ ngoài đầu nhánh; ô tô đứng ở vạch tới 306 s; qua nút tới giây 1.346: 4.017 (mốc 4.321) | xe chỉ có hai chỗ đứng: ở vạch (chắn cả hàng) hoặc trong hành lang rẽ trái |
| Bước 1: luật đoạn + lấn dòng (`uturn_creep`) | hàng 144/195 m; 49 xe chờ ngoài; đứng ở vạch lúc xanh 59,2 s; xe qua 4.528 (mốc 4.587). Seed 3: xe rẽ trái bị chắn 23,4 s, 4 lần $\ge 5$ s. Ô tô chờ ở vạch: 2/3 số tick do xe rẽ phải nhập làn ra, 1/4 do xe rẽ trái, khoảng 10 % do khe dòng đi thẳng | đường vẫn là một cung chọn lúc sinh xe: không né được xe rẽ phải, không đổi làn ra giữa chừng |
| Bước 2: làn đích động + cung mở rộng (`uturn_retarget`) | xe qua 3.972 (bước 1: 4.528); hàng 261/250 m; đứng 322,8 s; xe rẽ trái bị chắn 33,4 s ($\ge 5$ s: 5 lần). Seed 6: 30,8 s, 12 lần. Seed 5: đứng ở vạch 63,8 → 43,2 s, hàng SE 54 → 36 m, nhưng xe qua 4.539 → 4.494. Test `test_no_uturner_stands_in_the_stream`: xe quay đầu đứng tối đa 10,0 s (bước 1: 0,2 s) | cung mở rộng dùng chung hành lang rẽ trái trên 18,5–23,7 m (connector thường 6,8–10,9 m), nên $H_1$ = 23–28 m và luật đoạn thành luật cả đường; xe dừng ở đầu connector chờ xe rẽ trái, xe rẽ trái chờ dòng đi thẳng |

Ba giới hạn có tính cấu trúc, không vá được bằng cách thêm connector:

1. **Đường là biến quyết định nhưng bị chốt trước.** Mỗi connector là một cặp vùng xung đột tĩnh với mọi đường khác. Thêm connector (23 + 8) chỉ thêm vùng chung, không thêm khả năng nhường hay lách.
2. **Hình học.** Một vòng 180° với $R \ge R_P$ chiếm bề ngang $\ge 2R_P = 12{,}8$ m. Chiều sâu và bề ngang vùng quét phụ thuộc **lúc nào xe bắt đầu quay** và **bán kính**, mà cung cố định chốt cả hai ở mũi dải phân cách.
3. **Luật đàm phán đòi "đoạn" tĩnh.** MO_HINH 11.3 định nghĩa hành lang và $H_1$ theo đường; đổi đường là đổi $H_1$ (bước 2 chứng minh).

Thiết kế này đổi vai trò: **đường là kết quả của bộ điều khiển mỗi tick**, và các xe khác thấy **ống quét dự kiến** của nó thay vì một đường cố định. Đây là một cược thiết kế, chưa phải bằng chứng. Hành lang rẽ trái vẫn chung với cung quay trên một đoạn hình học; bước K1 (mục 9) đo đoạn này trước khi làm tiếp.

---

## 2. Trạng thái và chuyển động

### 2.1. Ba giai đoạn

| Giai đoạn | Điều kiện | Ai điều khiển | Kết thúc khi |
| --- | --- | --- | --- |
| P1 | từ đường vào tới đầu cung của connector $k = 0$ (đoạn thẳng vào, dài $L_{vào}$ = 2,9 (NE), 3,6 (SW), 2,5 (SE), 2,5 (NW) m; MO_HINH 2.1) | máy trạng thái S1–S6 hiện có (IDM, điểm chờ, hàng chờ); xe đi thẳng trên làn $j_0$ | tâm xe tới $s_1 = L_{vào}$ trên $\{arm\}\_\{arm\}\_k0$ |
| P2 | sau $s_1$ | bộ điều khiển mục 3: $(\kappa, a)$ mỗi tick | thẳng hướng: $\lvert\psi - \psi_e\rvert \le \theta_M$ và $\lvert\kappa\rvert \le \kappa_a$ |
| P3 | sau P2 | đường ra, làn gần nhất, đổi làn thường tới $e^*$ | rời mạng |

P2 được phép kéo qua mối nối sang đường ra tối đa $\ell_h = 3$ m (**chọn**): ở SE và NW đoạn thẳng ra của connector chỉ 0,5 m nên đoạn chuyển tiếp độ cong có thể vượt mối nối.

### 2.2. Phương trình chuyển động

Trạng thái P2: $\mathbf q = (x, y, \psi, \kappa, v)$. Mỗi tick $\Delta t = 0{,}2$ s, quãng đi $\Delta s = v\Delta t + \tfrac12 a\Delta t^2$ (như `_move`), $a$ từ IDM với điểm dừng của đàm phán và trần tốc độ ở dưới:

$$\psi' = \psi + \kappa\,\Delta s,\qquad (x', y') = (x, y) + \Delta s\,\big(\cos\bar\psi,\ \sin\bar\psi\big),\quad \bar\psi = \psi + \tfrac12\kappa\Delta s \tag{1}$$

$$\kappa' = \mathrm{clip}\big(\kappa^{lệnh},\ \kappa - \dot\kappa_{max}\Delta t,\ \kappa + \dot\kappa_{max}\Delta t\big),\qquad \lvert\kappa'\rvert \le \kappa_{max}(v) \tag{2}$$

$$\kappa_{max}(v) = \min\Big\{\frac{1}{R_{min}(v)},\ \frac{\omega_{max}}{\max(v, v_0)},\ \frac{a_{lat}}{\max(v, v_0)^2}\Big\},\qquad v_0 = 0{,}1\ \text{m/s} \tag{3}$$

- Ô tô: $R_{min} = R_P$ (hằng số, hình học lái).
- Xe máy: $R_{min,xm}(v) = R_{0,xm} + c_R\,v$ (**chờ số đo**; AMIT cho đường bao dưới của $R$ theo $v$, thay công thức này bằng đường bao đó).
- Chậm ($v < 3$ m/s) thường $R_{min}$ quyết định; nhanh thì $a_{lat}$ hoặc $\omega_{max}$.

Tốc độ trần theo độ cong, và lan ngược về trước đoạn cong như MO_HINH (13):

$$v \le v_\kappa(s) = \min\Big\{\frac{40}{3{,}6},\ \frac{\omega_{max}}{\lvert\kappa\rvert},\ \sqrt{\frac{a_{lat}}{\lvert\kappa\rvert}}\Big\},\qquad v_\kappa(s) \le \sqrt{v_\kappa(s + \Delta s)^2 + 2b_{cua}\Delta s} \tag{4}$$

Công thức (4) giống `_curve_profile` nhưng tính theo $\kappa(s)$ của đường dự kiến, không theo hình học connector.

Tiền lệ trong code: `four_wheel_gap.GapSeeking.candidate` đã kiểm đường có điểm mẫu với độ cong $\le \min(1/R, a_{lat}/v^2)$ và đã dự đoán thân quét của xe khác. Thiết kế này tổng quát hoá nó: mỗi tick, nhiều ứng viên, có cả $\omega_{max}$ và $\dot\kappa_{max}$.

**Công thức đóng cho làn ra.** Nếu từ trạng thái $(y, \psi)$ xe giữ độ cong $\kappa_c > 0$ tới khi thẳng hướng ra thì ($dy = \sin\psi\,d\psi/\kappa_c$):

$$y_{ra} = y + \frac{1 + \cos\psi}{\kappa_c} \tag{5}$$

Làn ra gần nhất với trạng thái hiện tại là làn nhỏ nhất có $y_e \ge y + (1 + \cos\psi)/\kappa_{max}(v)$. Tại cuối P1 ($\psi = 0$) công thức này cho $y_{ra} = y_0 + 2R_{min}$, trùng MO_HINH (5). Công thức (5) bỏ qua đoạn chuyển tiếp độ cong; với $\kappa_{max} = 1/6{,}4$, $\dot\kappa_{max} = 0{,}1$, $v = 2{,}5$ m/s, đoạn tăng độ cong dài 3,9 m và làm $y_{ra}$ lệch khoảng 0,1 đến 0,3 m (tính tay). Bộ điều khiển dùng (5) làm giá trị đầu rồi hiệu chỉnh hai vòng theo đường tích phân thật.

### 2.3. Mô phỏng lưu thế nào

Mọi xe khác chuyển động bằng toạ độ tiến $\mathtt{position}$ cộng độ lệch ngang $\mathtt{current\_lateral\_shift}$ trên một đường tham chiếu (`_road_state`, bản đồ làn, `_footprint`, chỉ mục đường). Xe có tư thế tự do không khớp mô hình này. **Chọn:** lưu tư thế tự do làm nguồn chính, và chiếu ra hai trường cũ để mã khác vẫn đọc được. Tiền lệ: `Vehicle.gap_path` và nhánh `gap_path` trong `_route_pose`, `_body_polygons`.

- **Trường mới.** `Vehicle.kin` (đối tượng nhỏ hoặc `None`): $(x, y, \psi, \kappa)$ trong mặt phẳng, cộng một **vết** (bộ đệm vòng $\ge 10$ tư thế gần nhất) để các bộ bảo vệ thân (`_resolve_body_overlaps`, `_final_body_check`) lấy lại bước đi của tick này được. Tên trường phải thêm vào `python_sim.pxd`; mặc định `None`; `__setstate__` đặt `None` cho worker đã pickle.
- **Đường tham chiếu $\Gamma_{ref}$.** Connector $\{arm\}\_\{arm\}\_k0$ của nhánh, cho cả ô tô và xe máy. Mọi xe quay đầu có `conn_road` $= \Gamma_{ref}$, nên không cần connector $k \ge 1$ và connector mở cua.
- **Chiếu.** Mỗi tick: $\mathtt{position} = \mathtt{approach\_end} + s_{ref}$ ($s_{ref}$ là hình chiếu tâm xe lên $\Gamma_{ref}$, tìm quanh giá trị tick trước); $\mathtt{current\_lateral\_shift} = n_0 W - W/2 - \mathrm{dist}$, với dist là khoảng cách có dấu theo pháp tuyến phải (nghịch đảo của `Road.pose`; kiểm dấu khi cài). Sau mối nối ra thì chiếu lên đường ra.
- **Thân xe.** `_body_polygons` và `_route_pose` trả đa giác và tư thế từ $(x, y, \psi)$ khi `kin` khác `None`. Khoá nhớ đệm của `_body_entry` thêm tư thế `kin`. Lý do: xe đi theo cung dịch muộn so với $\Gamma_{ref}$ có góc lệch tới khoảng 27° so với tiếp tuyến tại điểm chiếu; thân vẽ theo tiếp tuyến sẽ sai tới khoảng 1 m ở góc xe.
- **Dấu chân làn.** `_footprint` của xe `kin` lấy theo đa giác thân: các sublane của $\Gamma_{ref}$ mà dải ngang của 4 đỉnh phủ tới, cắt vào $[0, n_0 - 1]$. Chiều dài hiệu dụng cho khoảng hở bám xe là $L_{hd} = L\lvert\cos\Delta\psi\rvert + 2h\lvert\sin\Delta\psi\rvert$ ($\Delta\psi$ so với tiếp tuyến $\Gamma_{ref}$ tại hình chiếu).
- **Dịch ngang cũ tắt.** Với xe `kin`, nhánh `lane_change_progress < 1` trong `_move` (Bezier, nón hướng) và `gap_path` bị bỏ qua: độ lệch ngang là hệ quả của $\kappa$.
- **Lệch chiếu.** Bám xe bằng bản đồ làn là xấp xỉ khi thân xoay so với $\Gamma_{ref}$. Đa giác thân là lưới chặn cuối.

Phương án khác: dùng toạ độ Frenet $(s, d, \Delta\psi)$ làm trạng thái chính. Gọn hơn, nhưng thân xe và các bộ bảo vệ vẫn cần tư thế phẳng, nên chỉ đổi chỗ phải chuyển đổi.

### 2.4. Vào từ đường vào, bàn giao sang đường ra

**Vào.** P1 chạy bằng mã hiện có: qua vạch dừng (cấp phép, `junction_entry_token`), mối nối sang $\Gamma_{ref}$ bằng `_mapped_lane` và `_continuous_seam_pose`, đi thẳng ở làn $j_0$ trên đoạn $L_{vào}$. Khi tâm xe tới $s_1$, tạo `kin` từ tư thế thật: $\psi = 0$, $\kappa = 0$, $y = y_0$. Xe có thể đứng ở P1 (điểm chờ 1, mục 5.3); khi đứng ở đó thân xe đã qua vạch nên $\mathtt{on\_junction}$ đúng, và hết xanh nó là xe sót pha.

**Bàn giao.** Khi điều kiện kết thúc P2 đúng:

1. `kin` đặt về `None`; `position` và `current_lateral_shift` là giá trị chiếu liên tục.
2. Làn gần nhất: $\ell = \mathrm{round}(\mathtt{shift}/W - (N_s - 1)/2)$ kẹp vào $[0, n - N_s]$.
3. Phần dư $\lvert\text{shift} - \text{tâm làn}\rvert \le W/2$ được xoá bằng **một lần dịch ngang thường**: `lane_change_progress = 0`, `start` = hiện tại, `target` = tâm làn, thời lượng theo MO_HINH (19), trong nón hướng. Đây là bước "khớp sublane".
4. Từ đó là P3: đổi làn thường tới $e^*$ (mục 4.3).

Dung sai $\theta_M = 5°$ là số của MO_HINH 2.8. Nhảy góc thân khi bàn giao tối đa $5°$, khoảng 0,2 m ở góc xe 4,5 m.

### 2.5. Ví dụ tính tay: làn ra gần nhất

Dùng (5) tại cuối P1, $\psi = 0$: $y_e \ge y_0 + 2R_{min} - 0{,}1$ (0,1 m là dung sai 0,05 m của code nhân đôi). $\Delta$ là số sublane xe mở cua sang phải trước khi quay (mục 3.2): $y_0 = -(j_0 + \Delta + N_s/2)W$. Bảng sau (**tính tay**, $R_P = 6{,}4$ m, cột "$\Delta$" là $0 / 1 / 2$; "–" là không có làn ra hợp lệ):

| Ô tô, $j_0$ | NE, SW: $e_{min}$ | SE: $e_{min}$ | NW: $e_{min}$ |
| --- | --- | --- | --- |
| 0 | 3 / 2 / 1 | – / – / 6 | – / 7 / 6 |
| 1 | 2 / 1 / 0 | – / 6 / 5 | 7 / 6 / 5 |
| 2 | 1 / 0 / 0 | 6 / 5 / 4 | 6 / 5 / 4 |

- Khớp MO_HINH (5) và bước 2: SE $j_0 = 2$ cho 6 / 5 / 4, NW $j_0 = 1$ cho 7 / 6 / 5, NE $j_0 = 0$ với $\Delta = 1$ cho 2. Các cung mở rộng của bước 2 là các điểm đặc biệt của họ đường này.
- Đoạn chữ S tối thiểu (hai cung đối nhau, độ cong $1/R$, không kể đoạn chuyển tiếp): $2\sqrt{\Delta W R}$ = 5,2 m ($\Delta = 1$), 7,3 m ($\Delta = 2$) với $R = 6{,}4$; MO_HINH (22a) cho 6,4 và 9,0 m.
- Xe máy: $R_{min} = 1{,}78$ m cho $e_{min} = 0$ ở cả bốn nhánh. $R_{0,xm} = 2{,}0$ m đẩy $e_{min}$ ở SE, NW lên 1 với $j_0 = 0$, $\Delta = 0$. Đây là hệ quả của việc chọn $R_{0,xm}$; `GIOI_HAN` 2.8 đã nhận xét 1,78 m hơi gắt.
- Nếu $R_P$ giảm còn 4,3 m (`GIOI_HAN` 4), SE và NW cho $e_{min} = 4 / 3 / 2$ ở $j_0 = 0$, và mở cua hầu như không cần. Số AMIT quyết định điều này.

---

## 3. Chọn độ cong mỗi tick

### 3.1. Vòng điều khiển

Mỗi xe `kin`, mỗi tick (hoạch định lại mỗi $N_p = 3$ tick hoặc khi có sự kiện: xe khác vào ống, cờ cam kết đổi, làn đích đổi; giữa hai lần hoạch định đi theo ứng viên đang chọn):

1. Dựng tập ứng viên $\mathcal C$ (mục 3.2).
2. Tích phân từng ứng viên bằng (1)–(2) với tốc độ dự kiến $\hat v(s)$ (không vượt (4)) tới khi thẳng hướng cộng $\ell_h$; dài tối đa 30 m.
3. Bỏ ứng viên vi phạm ràng buộc cứng (mục 3.3). Nếu rỗng: phương án lùi (mục 3.5).
4. Tính $J$ (mục 3.4); chọn nhỏ nhất, có trễ.
5. Gửi ống quét của ứng viên thắng cho bộ đàm phán (mục 5.1); đàm phán trả điểm dừng; IDM cho $a$; áp dụng (1)–(2).

Cách này là rollout kiểu cửa sổ động (Fox, Burgard, Thrun 1997), với tập ứng viên theo hình học thay vì lưới $(v, \omega)$.

### 3.2. Tập ứng viên

Mỗi ứng viên là một cặp $(e', \sigma)$:

- **Làn ra thử** $e' \in \{\hat e, \hat e - 1, \dots, \hat e_{min}\}$, tối đa 4 giá trị. $\kappa_c(e')$ giải từ (5): $\kappa_c = (1 + \cos\psi)/(y_{e'} - y)$, loại nếu $> \kappa_{max}$; sau đó hiệu chỉnh 2 vòng secant theo rollout (có đoạn chuyển tiếp).
- **Mở cua trước** $\sigma$ (sublane; chỉ khi $\psi \approx 0$, tức còn ở đầu P2): $\sigma \in \{0, -1, -2\}$ cho ô tô (lệch phải, chữ S, độ cong tới $\kappa_{max}$); $\sigma \in \{0, \pm 1, \pm 2\}$ cho xe máy. Đây là "ôm cua rộng" của MO_HINH 4.5, nay sinh ra từ cùng một họ.
- Mỗi ứng viên: (đoạn S nếu $\sigma \ne 0$) → tăng độ cong theo $\dot\kappa_{max}/\hat v$ tới $\kappa_c$ → giữ → giảm độ cong về 0 sao cho thẳng hướng ra vừa lúc. Tối đa $4 \times 3 = 12$ ứng viên (ô tô), $4 \times 5 = 20$ (xe máy).

Tất cả đều xuất phát từ trạng thái hiện tại, nên xe đã quay dở vẫn có ứng viên: nó có thể **siết** (tăng $\kappa$ tới $\kappa_{max}$, $y_{ra}$ giảm về phía dải phân cách) hoặc **nới** (giảm $\kappa$, $y_{ra}$ tăng). Cung đồng tâm cũ là trường hợp riêng: bắt đầu quay đúng ở $s_1$, giữ $\kappa$ hằng.

### 3.3. Ràng buộc cứng

- H1: $\lvert\kappa\rvert \le \kappa_{max}$ và $\lvert\dot\kappa\rvert \le \dot\kappa_{max}$ dọc đường (có sẵn do dựng, kiểm lại sau hiệu chỉnh).
- H2: thân nằm trong đa giác nhựa đường và cách đa giác dải phân cách $\ge c_m = 0{,}2$ m (`areas.geojson`: `asphalt`, `median`). Đây là chỗ MO_HINH 2.2 từng chứng minh bằng $R - h > r$.
- H3: thẳng hướng trước điểm cách mối nối ra $\ell_h$.
- H4: không chồng thân lên xe khác ở tick hiện tại, và không chồng lên xe **đang đứng** nằm trong ống.

Kiểm bằng đĩa tròn (3 đĩa cho ô tô, 1 đĩa cho xe máy) trước; đa giác chính xác chỉ cho hai ứng viên đầu bảng.

### 3.4. Hàm chi phí

$$J(c) = T_c + w_y\,\frac{\lvert y_{ra}(c) - y_{e^*}\rvert}{W} + w_\kappa\Big(\max_s \frac{\lvert\kappa\rvert\hat v^2}{a_{lat}} + w_\sigma\lvert\sigma\rvert\Big) + w_x\,T_K(c) + w_c \int_0^{T_h} \max\!\big(0,\ d_c - d(t)\big)^2 dt \tag{6}$$

| Số hạng | Ý nghĩa | Hướng |
| --- | --- | --- |
| $T_c$ | thời gian tới thẳng hướng dọc ứng viên (s), theo (4) | tiến độ |
| $\lvert y_{ra} - y_{e^*}\rvert / W$ | lệch giữa làn ra dự kiến và **làn muốn** $e^*$ (sublane) | kéo về $e^*$ trong phạm vi cho phép |
| $\max_s\lvert\kappa\rvert\hat v^2/a_{lat}$, $w_\sigma\lvert\sigma\rvert$ | gia tốc ngang đỉnh so với trần, và chi phí mở cua | thoải mái |
| $T_K(c)$ | thời gian thân nằm trong hành lang cần giữ trống $K$ (mục 5.3) | không chắn rẽ trái |
| $\int \max(0, d_c - d)^2$ | khoảng cách thân–thân dự kiến tới mỗi xe, so với $d_c$; hệ số 3 cho xe có ưu tiên cao hơn | khoảng hở |

**Làn đích $\hat e$ là ràng buộc cứng, $e^*$ là đích mềm:** ứng viên có $y_{ra} > y_{\hat e} + W/2$ bị loại (H5). Dịch $\hat e$ về dải phân cách (mục 4) chỉ là siết H5.

**Trọng số khởi đầu** (**chọn**, không phải số đo; chỉnh ở K4): $w_y = 1$ s/sublane, $w_\sigma = 1$, $w_\kappa = 1$, $w_x = 2$, $w_c = 2$, $d_c = 1{,}0$ m, $T_h = 4$ s. **Trễ:** giữ ứng viên cũ trừ khi $J$ mới thấp hơn $\delta_J = 0{,}5$ (**chọn**). Từ khi cam kết, tập ứng viên chỉ còn ứng viên đang đi và các ứng viên siết.

Dự đoán xe khác trong $T_h$: xe đi thẳng và xe rẽ giữ đường connector của chúng ở tốc độ hiện tại (không tính phản ứng của chúng; bảo thủ); dải ngang giữa dịch hiện tại và đích như `GapSeeking.candidate`. Quá $T_h$ chỉ xét vật đứng.

### 3.5. Khi không ứng viên nào an toàn

"An toàn" ở đây là khả thi hình học (H1–H5) và có điểm đứng hoặc lối đi theo mục 5. Xét lần lượt:

1. **Đứng được:** nếu tư thế hiện tại hoặc một điểm phía trước trong phanh êm thuộc tập đứng được $\mathcal H$ (mục 5.3): đi tới đó và đứng. Đây là trường hợp thường gặp.
2. **Không đứng được ở đâu** ($\mathrm{KDK}$ theo MO_HINH 10.4): chọn ứng viên làm nhỏ nhất mức phanh $\max b_{req}$ đòi ở các xe khác; xe cam kết ($\kappa = 1$); xe khác nhường nếu phanh được.
3. **Đứng sai chỗ** ($v \approx 0$ ngoài $\mathcal H$, vì xe khác vừa tới): nhích theo ứng viên tốt nhất tới điểm đứng được kế tiếp, ở $v_{cr}$.
4. **Hết kiên nhẫn:** các hẹn giờ mục 6 (dịch $\hat e$, lấn dòng, ép qua, gỡ khỏi mô phỏng).

Xe không lùi. Việc đổi sang rẽ trái khi chờ quá lâu bị loại (câu hỏi 6, mục 10).

---

## 4. Làn đích

Mỗi xe có ba đại lượng làn ra:

- **Làn muốn** $e^*$: rút lúc sinh xe như MO_HINH (22), cùng bộ sinh số riêng; không đổi dòng xe và không đổi số lần rút (bật hay tắt công tắc, dòng demand và $U_i$ y hệt).
- **Làn đích** $\hat e \in [\hat e_{min}, e^*]$: làn ngoài cùng xe được phép ra. $\hat e = e^*$ lúc đầu.
- **Làn ra gần nhất** $\hat e_{min}$: tính từ trạng thái hiện tại bằng (5) với $\kappa_{max}$.

### 4.1. Khi nào $\hat e$ dịch về dải phân cách

Điều kiện "bị chặn": xe đứng ($v < 0{,}5$) ở tập $\mathcal H$ lúc đèn xanh, và ứng viên tốt nhất có $y_{ra} \le y_{\hat e} + W/2$ vẫn nhận phán quyết "chờ", liên tục $t_d = 2$ s (**chọn** ở bước 2 của chủ dự án). Khi đó $\hat e \leftarrow \max(\hat e - 1, \hat e_{min})$ và bộ đếm bắt đầu lại.

Đặc điểm:

- **Một chiều.** $\hat e$ chỉ giảm; số lần dịch $\le e^* - \hat e_{min}$. Cần cho chứng minh không khoá (mục 6).
- **Đang quay vẫn dịch được.** $\hat e_{min}$ giảm nhanh theo $\psi$ (bảng ví dụ mục 2.5 là giá trị ở $\psi = 0$). Siết thêm là cách xe tránh vùng làn ngoài (xe rẽ phải nhập vào làn sát lề, khoảng 2/3 số tick chờ ở SE, NW theo bước 1).
- **Lợi ích**: đường ngắn hơn, cắt ít làn đi thẳng hơn, tránh chỗ xe rẽ phải nhập làn.
- **Giá**: vào làn gần dải phân cách buộc phải đổi làn nhiều hơn ở P3 để tới $e^*$.

### 4.2. Khi $\hat e$ không đổi

Làn muốn $e^*$ chỉ có tác dụng qua số hạng thứ hai của (6), kéo $y_{ra}$ về $e^*$ trong phạm vi H5 cho phép. Vì vậy xe tự chọn đường rộng hơn (nới $\kappa$, hoặc mở cua) khi khoảng trống ở làn ngoài cho phép.

### 4.3. Giai đoạn 3: không bao giờ ép

Sau bàn giao, xe ở làn gần nhất so với tâm. Nếu $\ell \ne \ell^* = \max(0, n_{out} - N_s - e^*)$ (đếm từ bên phải), xe đổi làn về $e^*$ bằng luật đổi làn thường (`_choose_lane`: tự nguyện, nón hướng, nhường xe khác). **Không** dùng đường hợp nhất bắt buộc, không ép, không tạo `_merge_given_up`. Bị chặn thì ở nguyên làn. Lý do (**chọn**): làn ra là lựa chọn của người lái, và ép ở đây từng là một nguồn kẹt (MO_HINH 4.5, câu hỏi 4). Phương án khác: bắt buộc tới $e^*$ trong $d_{ra}$ mét, bị loại vì sẽ thêm một luồng ép vào dòng đi thẳng.

---

## 5. Tương tác với xe khác

### 5.1. Lai: vùng động từ đường dự kiến

Bộ đàm phán hiện dùng vùng xung đột tĩnh giữa hai đường (`ZoneMap`, khoá theo mã chuyển động). Xe `kin` không có đường tĩnh, nhưng ống quét dự kiến của nó là một đường. **Chọn:** giữ nguyên cơ chế vùng; chỉ tạo **vùng động** cho cặp có xe `kin`.

| Thành phần | Cách làm |
| --- | --- |
| Đường mẫu của xe `kin` | vết đã đi (dài $L_u + 1$ m phía sau) nối với đường dự kiến của ứng viên thắng (mục 3), bước 0,5 m; toạ độ $s = 0$ ở đầu xe hiện tại, nên đầu xe ở $\text{front} = 0$ và đuôi ở $-L_u$ |
| Bề rộng dải | nửa thân quét theo MO_HINH (10), với $\gamma = \lvert\kappa(s)\rvert$ của đường dự kiến |
| Vùng với xe $f$ | `ZoneMap._compute` giữa mẫu của $u$ và dải của $f$ (không nhớ đệm; mã chuyển động tạm, xoá cuối tick; kiểm hộp bao trước) |
| Nhãn vùng | `diverge`/`merge`/`cross` theo MO_HINH 2.9, với cuối đường mẫu là điểm thẳng hướng cộng $\ell_h$ |
| Quan hệ (cùng làn, kề bên, quét qua) | MO_HINH 2.10 với $d_{end}$ lấy giữa cuối ống và cuối đường của $f$ |
| Tốc độ | $\mathtt{desired}$ của $u$ là $\min$ của trần tốc độ (4) dọc đường dự kiến |

Mọi thứ phía dưới giữ nguyên: thời gian (MO_HINH 7), khe dư, logit "dám đi" (8), sàn "đi được" (9), luồng phụ và cam kết (10), điểm dừng của xe đi thẳng (12.1), né (12.2). Chỉ thay: luật đoạn (11.3) bằng tập đứng được (5.3), `_left_span` tĩnh bằng $K$ (5.3), và bước retarget (4.5 cũ) bằng $\hat e$ động (mục 4).

Đàm phán chạy trên đường dự kiến của **tick này**. Đường đổi giữa hai tick thì vùng đổi theo; trễ $\delta_J$ và cờ cam kết giữ nó ổn định.

Phương án khác: đặt chỗ không–thời gian (mỗi xe giữ ô và khoảng thời gian trên lưới). Tổng quát hơn nhưng thay cả bộ đàm phán; bị loại vì quá lớn và vì mọi công thức khe, logit, sàn phanh đã hiệu chỉnh trên vùng đường.

### 5.2. Ưu tiên và nhường

- Xe `kin` chưa cam kết là luồng thấp nhất: không xe nào của luồng khác đợi nó bằng đàm phán (như MO_HINH 12.7); chỉ có cạnh vật lý khi thân nó đã nằm trong đường của xe kia.
- Cam kết như MO_HINH (51): $C_A$ (đi được hết ống và không còn dừng êm) hoặc $C_B$ (thân đã vào vùng có đối thủ khác nhánh). Sau cam kết: xe đi thẳng nhường nếu phanh được với $1{,}5b$ (MO_HINH 11.6).
- Hai xe quay đầu cùng nhánh có ống giao nhau: xe có $s_{ref}$ lớn hơn đi trước, hoà thì mã xe nhỏ hơn. Là thứ tự toàn phần, nên không có vòng chờ giữa chúng.
- Nhóm theo Vu & Shimizu (2010): $MC1$ và nhóm gom theo **nhánh** và hướng quay đầu, không theo connector (làm việc 4 của kế hoạch).

### 5.3. Nhích, lấn dòng và chỗ đứng

Thay luật đoạn (MO_HINH 11.3).

**Hành lang cần giữ trống $K$.** Hợp các dải quét của đường rẽ trái cùng nhánh ở các sublane nằm **trong** sublane xuất phát hiện tại của xe (đường quay đầu cắt đúng các đường này, MO_HINH 2.7), chỉ lấy vùng `cross`, không lấy `diverge` (xe cạnh làn rẽ trái không chắn nó; `diverge` là bám xe). Cố định theo hình học, không phụ thuộc ai đang chờ. Khác `_left_span` hiện nay ở hai điểm: chỉ các sublane bên trong, và chỉ `cross`. Phương án khác: giữ nguyên hợp mọi sublane và mọi loại vùng như bước 1; đo ở K1 để chọn.

**Tập đứng được $\mathcal H$.** Điểm $\sigma$ trên đường dự kiến thuộc $\mathcal H$ khi cả ba điều kiện sau đúng:

1. thân tại $\sigma$ không giao $K$;
2. mọi xe đi thẳng luồng chính mà thân lấn vào làn của nó đều còn phanh được trước thân: $CS(f;\ 0{,}6\,b_{max,f},\ \cdot)$ (cùng thử nghiệm với luật lấn dòng của MO_HINH 11.3);
3. thân không nằm trên đường của xe đã cam kết hay xe sót pha.

**Nhích.** Khi phán quyết cho vùng phía trước là "chờ", xe không đứng ở chỗ cũ mà tiến ở $v \le v_{cr}$ tới điểm đứng được xa nhất **trước** vùng bị chặn đầu tiên: $x_w = \max\{\sigma \in \mathcal H : \sigma \le a_{in,1} - s_g\}$. Nếu không điểm nào của $\mathcal H$ trước vùng đó (cả đoạn đầu nằm trong $K$) thì đứng ở điểm đứng được cuối cùng phía sau. Trường hợp suy biến này xảy ra khi $K$ phủ gần hết đoạn trước vùng bị chặn.

**Lấn dòng (encroachment).** Xe được đứng với thân phủ $\delta \ge 1$ sublane của dòng ngược chiều, miễn điều kiện 2 của $\mathcal H$ đúng khi vào. Không đặt $\delta_{max}$ riêng: điều kiện phanh đã giới hạn. Khi đã lấn, xe đi thẳng nhận điểm dừng trước vùng (MO_HINH 12.1) hoặc né (12.2).

**Ép sau $t_{nh}$.** Giữ luật cũ (`uturn_force_after` = 3 s): đứng ở điểm chờ lúc xanh $\ge t_{nh}$ thì ép các xe đi thẳng chặn vì khe (`gap`, `unsafe`) còn phanh được với $0{,}6\,b_{max,f}$. Không ép xe rẽ trái, xe đã cam kết, xe sót pha. `uturn_force_right` (ép xe rẽ phải) vẫn tắt (câu hỏi 5).

### 5.4. Xe đi thẳng phản ứng với xe quay đầu đang lấn

Theo cỡ khe $G = t^{vào}_f - t^{ra}_u$ và trạng thái của $u$ (Vu & Shimizu 2010). Hầu hết đã có trong code; bảng ghi rõ cái nào mới.

| Hoàn cảnh của $f$ | Phản ứng | Cơ chế |
| --- | --- | --- |
| $G \ge TG_{far} = 3$ s (mọi người lái chấp nhận khe) | đi tiếp, không điểm dừng | MO_HINH (52); có sẵn |
| khe nhỏ hơn, bên cạnh trống (khoảng ngang $\ge h_f + h_u + 0{,}1$ m), kịp theo `_evade_clear` | né: cắt đuôi hoặc lách lên trước, với $p_{cut}$, $p_{front}$ của bảng 12.1 | `_evade`; **mới:** vị trí và độ lệch ngang của $u$ lấy từ ống động; $u$ đứng thì biết chính xác dải bị chiếm, nên dễ né hơn |
| không né được | nhường: điểm dừng trước vùng, $b_{in} - s_{g,f}$ | MO_HINH 12.1 |
| $f$ không còn dừng kịp ($\neg CS(f;\ 0{,}6 b_{max})$) | đi tiếp; $u$ chưa cam kết phải nhường, $u$ đã cam kết thì $f$ nhường nếu phanh được | MO_HINH 10.2, 10.4 |

Hiệu chỉnh $p_{cut}$, $p_{front}$ theo cỡ khe ($G$) làm sau, khi có số AMIT; giữ bảng 12.1 (**giả định**).

### 5.5. Xe máy: hàng, lách

Họ ứng viên của xe máy có $\sigma \in \{0, \pm 1, \pm 2\}$ và $R_{min,xm}$ nhỏ, nên "lách" (MO_HINH 12.3), "nhích" và "dàn hàng" là một cơ chế: chữ S ngang trước khi quay, chọn theo (6) khi bị giữ. Điều kiện chạy: chỉ khi $v \ge v_{sh}$ (xe đứng chỉ được lách ngang bằng tốc độ dắt xe, `MOTO_SHUFFLE_SPEED` = 0,5 m/s; hằng số này đang được sửa, nên dùng tên, không dùng số) và trong nón $\pm 30°$ (tự có từ $\kappa_{max}$ và $\omega_{max}$). Nhiều xe máy quay đầu cạnh nhau, mỗi xe một ống hẹp, giao nhau thì áp thứ tự mục 5.2.

Dàn hàng ở **vạch dừng** (việc 3 của kế hoạch, ở P1 trước $s_1$) vẫn làm bằng `_spread_rows` hiện có, ngoài bộ điều khiển. Xe đi thẳng lách qua xe quay đầu đang đứng bằng `_filter` và `_evade` như xe rẽ trái.

---

## 6. Khoá nút

Đây là câu hỏi 6 của việc 1: MO_HINH 11.3 cấm nhích từng vùng vì xe đứng giữa dòng giữ chính các xe nó chờ. Thiết kế mới cho xe lấn dòng, nên phải nêu luật phá vòng chờ.

### 6.1. Năm luật

- **L1 – Thấp nhất.** Xe `kin` chưa cam kết không bao giờ là cạnh chờ của luồng khác bằng đàm phán (mục 5.2). Cạnh đi vào nó chỉ là cạnh vật lý (thân đã trong đường của xe kia).
- **L2 – Chỉ đứng ở chỗ đứng được.** Xe đứng ($v < 0{,}5$) chỉ ở $\mathcal H$ (mục 5.3): không trong $K$, không trên đường của xe cam kết, và mọi xe bị thân nó chắn đều còn phanh được. Vậy mọi cạnh vật lý $f \to u$ là của xe $f$ phanh được, và $f$ ở luồng chính (không bị xe dẫn của nó giữ vì chính $u$).
- **L3 – Kiên nhẫn có hạn.** Sau $t_{nh}$ lúc xanh, xe ép $f$; cạnh $f \to u$ đổi chiều thành $u$ đi và $f$ đứng chờ $u$ đi qua. $u$ đi thì cạnh biến mất.
- **L4 – Làn đích một chiều.** $\hat e$ chỉ giảm, tối đa $e^* - \hat e_{min}$ lần, mỗi lần cách $t_d$ (mục 4.1).
- **L5 – Pha đèn.** Xe có thân qua vạch (kể cả đứng ở P1) khi hết xanh là xe sót pha (S8, $\kappa = 1$): dòng ngược chiều của nó cũng đã sang đỏ nên nó quay xong; xe pha mới chờ ở vạch (MO_HINH 10.3, 12.6). Vì vậy một xe đã vào P1 hoàn tất tối đa sau một pha xanh cộng thời gian dọn nút. Việc cần đảm bảo là **vào được P1**, nên điểm chờ 1 phải nằm trong nút (ở $\mathcal H$ phía sau vạch) chứ không phải trước vạch (tránh lỗi việc 0).

### 6.2. Lập luận

- Hai cạnh ngược nhau trên một vùng không cùng tồn tại: phán quyết của một vùng cho đúng một chiều. Vòng dài hơn đã có `_break_cycles` (đổi cạnh), ép qua ($t_{sq}$ = 8 s) và gỡ xe sau $t_{jam}$ = 120 s; chúng nay chạy trên vùng động.
- Vòng có $u$ cần một cạnh $u \to g$ ($u$ chờ $g$) và một đường từ $g$ về $u$. $g$ chỉ chờ $u$ khi đường của $g$ cắt thân hoặc ống đã chiếm của $u$: là cạnh $g \to u$ ở trên, bị L3 phá. $g$ chờ xe khác $h$ thì $h$ không phải $u$ (L1); vòng khép lại chỉ khi $h \to \dots \to u$, tức qua một cạnh vật lý, lại là L3.
- Tiến độ có hạn: mỗi xe `kin` hoặc đi tới (khe đủ, ép sau $t_{nh}$, sót pha ở L5) hoặc dịch $\hat e$ (hữu hạn lần); không có cạnh nào chờ vô hạn. Chỗ yếu duy nhất là **đường ra đầy** (kẹt thật phía hạ lưu): ngoài phạm vi, đã có `_destination_has_room`.
- Hệ số $EWT$ của logit xe máy là âm (MO_HINH 15, ý 4): xe máy chờ lâu càng ít dám đi. Vì thế L3 và L5 là hai cái chặn thật, không dựa vào logit.

Đây là lập luận, chưa phải chứng minh. Mục 6.3 đo.

### 6.3. Đo

| # | Chỉ số | Đạt khi |
| --- | --- | --- |
| M1 | số vòng chờ có xe `kin` trong mỗi tick, đọc từ đầu vào của `_break_cycles` | không vòng nào tồn tại quá 1 tick mà không bị phá |
| M2 | thời gian đứng tối đa của xe `kin` lúc nhánh xanh và ngoài $K$ | $\le$ một pha xanh (47 s); không xe nào $>$ một chu kỳ (90 s) |
| M3 | số lần ép qua, `deadlock_break`, `jam_removed` có xe `kin` | $\le$ mốc bước 1; `jam_removed` = 0 |
| M4 | căng: $p_U = 0{,}3$, 3.000 xe/h, seed 1–6, 7.180 tick; và thử xác định: mỗi nhánh một ô tô và một xe máy quay đầu cùng đặt ở $s_1$ đầu pha, mọi tổ hợp làn muốn | tất cả quay xong trong 2 pha |
| M5 | bất biến khẳng định trong test: không xe `kin` đứng trong $K$; không đứng khi một xe bị chặn không phanh được; $\hat e$ không tăng | không vi phạm |

---

## 7. Tham số

Giá trị "chờ số đo" là giá trị tạm. Số AMIT (6 nút Đài Loan, 10 Hz; đang đo theo `spec_amit_uturn`) thay chúng ở K7, theo phân vị ghi ở báo cáo AMIT.

| Ký hiệu | Ý nghĩa | Giá trị | Loại | Nguồn |
| --- | --- | --- | --- | --- |
| $R_P$ | $R_{min}$ ô tô, tâm thân | 6,4 m | chờ số đo | hiện là AASHTO xe P (trục trước, bảo thủ); `GIOI_HAN` 2.6 tính tâm thân khoảng 4,3 m |
| $R_{0,xm}$, $c_R$ | $R_{min,xm}(v) = R_{0,xm} + c_R v$ | 2,0 m; 0,25 s | chờ số đo (giả định, chưa có nguồn) | `GIOI_HAN` 2.8 |
| $\omega_{max}$ | tốc độ quay hướng tối đa | ô tô 0,7; xe máy 1,0 rad/s | chờ số đo | giả định |
| $a_{lat}$ | gia tốc ngang | 3,0 m/s² | chờ số đo | hiện giả định; AMIT rẽ phải P85: ô tô 2,67, xe máy 3,33 (chưa có quay đầu) |
| $\dot\kappa_{max}$ | tốc độ đổi độ cong | ô tô 0,10; xe máy 0,30 1/(m·s) | chờ số đo | giả định (đầy lái trong khoảng 1,5 s) |
| $b_{cua}$ | giảm tốc lan trần tốc độ | 2,0 m/s² | chọn | MO_HINH 3.1 |
| $\theta_M$, $\kappa_a$ | điều kiện thẳng hướng | 5°; 0,02 1/m | chọn | MO_HINH 2.8; $\kappa_a$ chọn |
| $\ell_h$ | P2 được kéo qua mối nối | 3 m | chọn | |
| $c_m$ | khoảng hở tới dải phân cách | 0,2 m | chọn | $\varepsilon_y$ của MO_HINH |
| $T_h$ | tầm dự đoán va chạm | 4 s | chọn | |
| $N_p$ | số tick giữa hai lần hoạch định | 3 | chọn | cho ngân sách tính (mục 9) |
| $\delta_J$ | trễ khi đổi ứng viên | 0,5 (s tương đương) | chọn | |
| $w_y, w_\sigma, w_\kappa, w_x, w_c$; $d_c$ | trọng số của (6); khoảng hở ưa thích | 1; 1; 1; 2; 2; 1,0 m | chọn | khởi đầu, chỉnh ở K4 |
| $\sigma$ | mở cua trước | ô tô $\{0, -1, -2\}$; xe máy $\{0, \pm 1, \pm 2\}$ sublane | chọn | MO_HINH 4.5 ($\Delta \le 2$) |
| $v_{cr}$ | tốc độ nhích | 1,5 m/s | giả định | AMIT: tốc độ nhỏ nhất ở cua |
| $t_d$ | chờ trước khi dịch $\hat e$ | 2 s | chọn | bước 2 của chủ dự án |
| $t_{nh}$ | chờ trước khi lấn dòng | 3 s | chọn | `uturn_force_after` |
| $0{,}6\,b_{max}$ | phanh tối thiểu để bị ép | 0,6 | chọn | `logit_force_decel_share` |
| $e^*$, $q$ | làn muốn và tỷ số suy giảm | như MO_HINH (22), $q = 0{,}5$ | giả định | cần video |
| $b_{safe}$, $TG_{far}$, $\tau_u$, $g_u$, logit | sàn phanh, khe đủ lớn, khe, hệ số | như MO_HINH 7–11 | như cũ | không đổi |
| $p_{cut}$, $p_{front}$ | né ngẫu nhiên | bảng 12.1 | giả định | không đổi |

---

## 8. Kiểm chứng

### 8.1. So với số đo AMIT

Với mỗi loại (xe máy, ô tô), phân vị p15, p50, p85, p95; mô phỏng chạy cùng định nghĩa tính (`validation/amit_events.py`). Tiêu chí tạm (**chọn**): p50 lệch $\le$ 15 %, p85 lệch $\le$ 25 %. AMIT là Đài Loan, nên đây là kiểm tính hợp lý chứ không phải hiệu chỉnh cho Hà Nội.

| Nhóm | Đại lượng | Ghi chú |
| --- | --- | --- |
| Hình đường | bán kính nhỏ nhất (cửa sổ 1 m, 2 m); độ lệch khỏi dải phân cách lúc bắt đầu quay và lúc thẳng hướng; có mở cua trước không và bao nhiêu | $y_{ra}$ cho phân bố làn ra, so với $q$ của MO_HINH (22) |
| Tốc độ | tại vạch dừng, nhỏ nhất, tại đỉnh cong, tại lối ra | tỷ lệ $v_{đỉnh}/\sqrt{a_{lat}R}$ |
| Thời gian | quay 180°; từ vạch tới thẳng hướng, tách riêng thời gian chờ khe | khe nhận (TG) so với logit (đã có `uturn_gap_events`) |
| Động học | $\lvert\omega\rvert$, $\lvert v\omega\rvert$, $\lvert\dot\kappa\rvert$ | giới hạn là theo dựng; kiểm **tỷ lệ tick chạm giới hạn**: nếu $> 30\%$ số tick quay thì giới hạn quá thấp |

### 8.2. So với tiêu chí của kế hoạch

Theo "Xong khi" của bước 2 (`KE_HOACH_QUAY_DAU.md`), seed 1–3, 5, 6; kịch bản UI; 1.436 s:

- không xe quay đầu nào đứng ở vạch hoặc ở mũi dải phân cách quá một chu kỳ đèn;
- hàng sát dải NW, SE lúc vàng không dài thêm qua 3 chu kỳ liên tiếp; không xe nào chờ ngoài đầu nhánh;
- xe rẽ trái cùng nhánh bị xe quay đầu chắn $< 5$ s;
- số xe qua nút không thấp hơn mốc (seed 1: 4.321 xe tới giây 1.346, đo trên `6411f09`);
- phanh $> 8$ m/s² không tăng, thân không chồng nhau, `jam_removed` = 0.

Chỉ số probe chuẩn (bộ `eval_uturn*`): xe qua nút, hàng NW/SE, `behind_max`, đứng ở vạch lúc xanh, xe rẽ trái bị chắn (lớn nhất; số lần $\ge 5$ s), phanh gấp, `long_box_stand`, `jam_removed`, `guard_unresolved`, chồng thân. Cộng thêm của thiết kế này: số lần dịch $\hat e$, làn ra thực tế theo nhánh, số tick chạm giới hạn, thời gian một lần hoạch định, M1–M5 của mục 6.3. Tests đang có phải qua: `test_no_uturner_stands_in_the_stream` (cả ba khẳng định), các test `uturn_creep` và `uturn_retarget` chuyển thành so sánh với bước 1 khi công tắc tắt.

---

## 9. Cài đặt theo bước

Mỗi bước đứng sau công tắc `uturn_kinematic` (kwarg của `LeVanLuongSimulator`, `DEFAULT_CONFIG` trong `sim_config.py`, tên trong `saved_driving_behavior`, `NegotiationParams.__setstate__`). Tắt thì **giống hệt** bản hiện tại: không thêm lần rút ngẫu nhiên, `Vehicle.kin = None`, kiểm bằng so sánh từng bit trên seed 1 và 3 như bước 1, 2. Mọi bước: `python3 -m unittest`, probe 7.180 tick trên seed 1, 3, 5, 6, so với bước 1 (không so với bước 2, đã hỏng). Sửa `.py` hoặc `.pxd` thì build lại bản native nếu dùng.

| Bước | Việc | Kiểm |
| --- | --- | --- |
| K0 | công tắc, trường `Vehicle.kin` (cả `.pxd`), `__setstate__`, bỏ qua `uturn_creep` và `uturn_retarget` khi bật | tắt = giống bước 1 từng bit; pickle cũ nạp được |
| K1 | **bộ hoạch định độc lập**, không nối mô phỏng: hàm thuần (3), (1)–(2), (5), ứng viên, rollout, kiểm H1–H5 trên `areas.geojson`. Probe riêng: từ cuối P1 mỗi nhánh, loại xe, $j_0$: $\hat e_{min}$, độ sâu vào nút, hợp vùng `cross` với hành lang rẽ trái | khớp bảng mục 2.5; rollout $R_{min}$ trùng cung đồng tâm cũ (độ lệch tối đa $\le$ 0,1 m); **cửa dừng**: nếu hợp `cross` của đường gọn nhất phủ $> 60\%$ quãng đường, dừng và xét lại thiết kế (đúng chỗ bước 2 hỏng) |
| K2 | lưu và chiếu: `kin`, vết, đa giác thân, dấu chân làn, bàn giao P3, quan sát (observer nhận $\psi$ thật, sửa luôn cách vẽ góc thân trên cua). Chưa đổi đàm phán: xe đi theo $\Gamma_{ref}$ dưới luật đàm phán cũ | chiếu qua lại sai $<$ 1 cm; không chồng thân; bộ bảo vệ lấy lại bước đi bằng vết; xe quay xong ở mọi nhánh, loại, $j_0$ trên đường trống |
| K3 | vùng động: mã chuyển động tạm trong `ZoneMap`, `Agent` cho xe `kin`, tập đứng được $\mathcal H$ và $K$ thay luật đoạn trong `decide` | các test mô hình đồ chơi của `test_uturn_creep` làm lại cho ống; không điểm đứng nào trong $K$ |
| K4 | nhích, lấn dòng, ép sau $t_{nh}$, $\hat e$ động, phản ứng của xe đi thẳng (5.4); chỉnh trọng số (6) | tiêu chí 8.2; M1–M3 |
| K5 | ứng viên xe máy (chữ S), nhóm theo nhánh, dàn hàng ở vạch (việc 3 và 4) | số liệu việc 3 (cột 3 xe máy chiếm 2 sublane ở đèn đỏ), nhóm |
| K6 | căng và bất biến M4, M5 | không khoá |
| K7 | thay giá trị tạm bằng số AMIT, đo mục 8.1, đổi mặc định | báo cáo; quyết định của chủ dự án |

### 9.1. Cái gì bị thay hoặc không còn cần

| Bỏ hoặc thay | Bởi |
| --- | --- |
| 23 connector đồng tâm cho quay đầu ($k \ge 1$) | $\Gamma_{ref}$ = $k = 0$; giữ trong `roads.geojson` tới K7 cho đường tắt |
| 8 connector cung mở rộng, `uturn_retarget`, `_retarget_uturn`, bậc thang `_uturn_ladders`, bước retarget của bộ đàm phán | họ ứng viên $\sigma$ và $\hat e$ động; xoá ở K7 |
| luật đoạn: `uturn_creep`, `_left_span` tĩnh, $H_1$, `uturn_hold_margin`, `uturn_whole_path`, `uturn_wait_line` | tập đứng được $\mathcal H$ và $K$ (mục 5.3) |
| việc 2 (bám xe giữa hai connector khác nhau) | hết nghĩa: mọi xe quay đầu cùng một connector |
| việc 5, 6 (dàn hàng và lách trong nút của xe máy) | K5 |
| việc 4 (nhóm theo nhánh) | K5 |
| bảng làn ra tĩnh `_uturn_options` | giữ nguyên cho phép rút $e^*$ (bit-identical); khi $R_P$ đổi thì tính lại $e_{min}$ bằng (5) ở một chỗ |

Việc 0, việc 3 (ở vạch) và `uturn_force_right` không bị thay.

### 9.2. Rủi ro

| Rủi ro | Cách cắt |
| --- | --- |
| **Tốc độ chạy.** Ước tính, chưa đo: 12–20 ứng viên $\times$ 30–60 điểm $\times$ 10–20 xe. Hiện khoảng 31 ms/tick | đĩa tròn trước, đa giác sau; hoạch định mỗi $N_p$ tick; vectơ hoá bằng numpy; tắt khi $p_U = 0$. Mục tiêu (**chọn**): tăng $\le$ 20 % thời gian chạy 1.500 tick; đo ở K1 và K3 |
| **Đàm phán nhấp nháy.** Vùng động đổi mỗi tick, xe chờ rồi đi liên tục | trễ $\delta_J$, hoạch định mỗi $N_p$ tick, cờ cam kết đóng băng ống |
| **Bộ bảo vệ thân đánh nhau với bộ hoạch định** (`_resolve_body_overlaps` đẩy xe lùi) | vết để lấy lại tư thế; H4 đã loại ứng viên chồng thân; đếm lần đẩy |
| **Lệch giữa dấu chân làn (xấp xỉ) và đa giác (đúng)** | $L_{hd}$, dấu chân từ đa giác, đa giác là chốt cuối |
| **Hành lang rẽ trái vẫn chung với cung quay** (bài học bước 2) | cửa dừng ở K1; $K$ chỉ gồm `cross` và sublane trong |
| **SE, NW: đoạn thẳng ra chỉ 0,5 m** nên P2 qua mối nối | cho phép $\ell_h = 3$ m; kiểm test ở mối nối với thân xoay |
| **Giới hạn tạm** (6,4 m; 3 m/s²; $\dot\kappa_{max}$) sai nhiều | kiểm độ nhạy ở K7; đo tỷ lệ tick chạm giới hạn (mục 8.1) |
| **Mã đang đổi** (`_curve_profile`, hệ số quãng, lách xe máy) | tham chiếu theo tên hàm; K1 là hàm thuần nên ít chịu ảnh hưởng |

---

## 10. Câu hỏi mở

Mỗi câu kèm đề xuất.

1. **$R_P$ của ô tô.** Giữ 6,4 m (tâm thân bảo thủ) hay lấy từ AMIT? **Đề xuất:** K1–K6 chạy với 6,4 m để so được với bước 1; K7 thay bằng phân vị 5 của bán kính ô tô đo được (nếu AMIT cho khoảng 4–5 m thì SE, NW không cần mở cua).
2. **Ô tô có mở cua sang phải trước khi quay không?** Tập $\sigma < 0$ có trong thiết kế (đã chốt ở bước 2). **Đề xuất:** để, nhưng đo "mở cua trước" ở AMIT; nếu ô tô thật không làm vậy thì đặt $w_\sigma$ lớn.
3. **$\hat e$ chỉ giảm hay hai chiều?** **Đề xuất:** một chiều (cần cho L4) và để P3 đưa xe về $e^*$.
4. **Hành lang $K$.** Chỉ `cross` và sublane trong (đề xuất), hay như bước 1 (mọi sublane, mọi loại vùng)? **Đề xuất:** `cross` và trong; đo ở K1, chọn theo hợp vùng đo được.
5. **Xe quay đầu có được ép xe rẽ phải** (`uturn_force_right`)? **Đề xuất:** chưa. Đo lại sau K4: chuyển $\hat e$ về phía dải phân cách đã né một phần chỗ xe rẽ phải nhập.
6. **Xe chờ quá lâu có được bỏ cuộc** (đổi sang rẽ trái, hoặc đi tiếp thẳng)? **Đề xuất:** không; chưa có số liệu video về hành vi này, và nó thêm một luồng vào hành lang rẽ trái.
7. **Xe nặng.** Giữ chuyển sang rẽ trái (MO_HINH 2.6)? Với bán kính tự do, $R_H = 11{,}6$ m có thể vẫn không đạt, và xe nặng cần mô hình hai trục ($\mathtt{\_axles}$). **Đề xuất:** giữ, ngoài phạm vi.
8. **Phân bố làn ra** $e^*$ ($q = 0{,}5$, giả định). **Đề xuất:** giữ lần rút để tắt công tắc vẫn giống hệt; K7 đối chiếu $y_{ra}$ mô phỏng với làn ra AMIT, rồi hiệu chỉnh $q$.
9. **Ngân sách thời gian chạy.** Chấp nhận tăng tới 20 %? **Đề xuất:** có, vì các seed căng chạy 46 s mỗi 1.500 tick; nếu vượt thì tăng $N_p$ lên 5 trước khi bỏ ứng viên.
10. **Khi nào đổi mặc định và xoá connector cũ.** **Đề xuất:** đổi ở K7 khi qua tiêu chí 8.2 trên 5 seed; xoá connector mở cua ngay (đã loại), giữ 23 connector đồng tâm thêm một đợt để có đường tắt so sánh.

---

## Tham khảo

- Vu A. T., Shimizu T. (2010). *An analysis of the interactions between vehicle groups at intersections under mixed traffic flow conditions*. J. EASTS 8: logit chấp nhận khe, nhóm xe, phản ứng của xe đi thẳng (đã dùng ở MO_HINH).
- Sil G. và cs. (2018). *Merging process of U-turns at uncontrolled median openings under mixed traffic conditions*. Transport 33(2): các kiểu nhập dòng khi quay đầu (đã dùng ở MO_HINH).
- Naseri và cs. (2017); Trinh và cs. (2018); Kanagaraj và Treiber (2018): dịch ngang và nón hướng (đã dùng ở MO_HINH).
- Fox D., Burgard W., Thrun S. (1997). Cách tiếp cận cửa sổ động (dynamic window approach) cho tránh vật cản: rollout nhiều ứng viên trong giới hạn động học. Chỉ dùng làm ý tưởng; nơi đăng cần kiểm tra.
- Dubins L. E. (1957): đường ngắn nhất với độ cong bị chặn; dùng ở ý rằng cung bắt đầu quay sớm nhất với độ cong tối đa là đường bao ngoài cùng của họ đường khả thi. Cần kiểm tra trước khi trích dẫn chính thức.
- AASHTO (2011), *Green Book*, bảng 2-2b; AMIT-SI, NYCU Dataverse, doi:10.57770/2SFJ2G (CC BY-NC 4.0): như `GIOI_HAN_QUAY_DAU.md`.
