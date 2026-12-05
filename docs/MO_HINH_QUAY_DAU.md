# Mô hình quay đầu tại nút Lê Văn Lương – Hoàng Đạo Thúy

Tài liệu mô tả hình học, chuyển động và logic quyết định của xe quay đầu trong mô phỏng giao thông của nút. Đủ để một người chưa đọc tài liệu nào khác hiểu và cài đặt lại mô hình. Công thức được đánh số $(1), (2), \dots$ và tham chiếu theo số. Mọi ký hiệu nằm trong bảng ở mục 1.

**Mục lục:** 0 Phạm vi · 1 Bảng ký hiệu · 2 Hình học · 3 Động học · 4 Chọn hướng và làn ra · 5 Luồng hành trình · 6 Đối thủ · 7 Thời gian và khe · 8 Dám đi · 9 Đi được · 10 Nhường các luồng khác · 11 Quyết định và cam kết · 12 Hành vi của các xe khác · 13 Ví dụ tính tay · 14 Tham số · 15 Giả định và giới hạn · Phụ lục A Công thức gộp · Phụ lục B Mô hình nằm ở đâu trong code, phần chưa làm · Tài liệu tham khảo.

Ảnh trong tài liệu lấy từ `docs/hinh_quay_dau/`. Tiêu đề in trong ảnh đánh số theo bản vẽ gốc nên có thể khác số hình ở đây.

---

## 0. Phạm vi và trạng thái

- **Nút:** ngã tư Lê Văn Lương – Hoàng Đạo Thúy (Hà Nội), bốn nhánh NE, SE, SW, NW. Mỗi nhánh có đường vào, đường ra và dải phân cách giữa.
- **Xe:** xe máy, ô tô, xe nặng (xe tải, xe buýt). Xe nặng không quay đầu được (mục 2.6) và được chuyển sang rẽ trái.
- **Chế độ:** chỉ chế độ `safe` của mô phỏng Python. Ở chế độ GAMA, mô hình GAML không có quay đầu: $p_U = 0$ và dòng demand có mã quay đầu bị từ chối.
- **Trạng thái (30/11/2026):** toàn bộ mô hình đã có trong code (`junction_negotiation.py`, tham số `uturn_gap_v2 = True`). Phần chưa làm nằm ở Phụ lục B. Đặt `uturn_gap_v2 = False` thì xe quay đầu dùng lại luật chấp nhận khe cũ.
- **Cập nhật 04/12/2026:** luật cả đường được thay bằng luật đoạn và lấn dòng (mục 11.3, công tắc `uturn_creep`, mặc định bật). Đây là phần đàm phán của giai đoạn 2. Xe vẫn đi trên cung đồng tâm cố định; việc lách dần sang làn muốn khi đang quay chưa làm.
- **Đổi hướng 04/12/2026:** làn đích động và ôm cua rộng (mục 4.5, công tắc `uturn_retarget`) đã cài nhưng đặt mặc định **tắt**, vì bật lên thì kết quả kém hơn. Chủ dự án chốt bỏ cung tròn cố định ở giai đoạn 2, chuyển sang **quay đầu theo động học**: mỗi tick xe tự chọn độ cong trong giới hạn $|\kappa| \le \min(1/R_{min},\ \omega_{max}/v,\ a_{lat}/v^2)$ và tốc độ bẻ lái giới hạn (cách tính ở `GIOI_HAN_QUAY_DAU.md`). Mô hình mới viết ở `MO_HINH_QUAY_DAU_DONG_HOC.md` (đang viết, chưa có trong code). Cho tới khi mô hình mới được cài, mục 2, 4.5 và 11 vẫn mô tả đúng code hiện tại. Thứ tự làm ở `KE_HOACH_QUAY_DAU.md`, mục "Thứ tự mới".

---

## 1. Bảng ký hiệu

Quy ước chung:

- Chỉ số dưới $u$ là xe quay đầu (xe đang quyết định). Chỉ số dưới $f$ là đối thủ (xe kia, thường là xe đi thẳng).
- "xm" là xe máy, "ôtô" là ô tô, "nặng" là xe nặng.
- Số thập phân dùng dấu phẩy. Vận tốc chia 3,6 khi đổi từ km/h sang m/s.
- Chữ $b$ có chỉ số $in$, $out$, $M$, $obs$, $ref$ là toạ độ trên đường của đối thủ ($b_{in}$, $b_{out}$, $b_M$, $b_{obs}$, $b_{ref}$). Mọi chữ $b$ còn lại ($b$, $b'$, $b_e$, $b_{max}$, $b_{req}$, $b_{safe}$, $b_{cua}$, $b_{dừng}$, $b^{[1]}$ đến $b^{[3]}$) là giảm tốc, đơn vị m/s².
- Hiệu tốc độ $\Delta v$ luôn là tốc độ của xe đi sau trừ tốc độ của xe đi trước (xe phía sau là xe đang tiến tới xe kia). Cách hiểu này dùng cho cả IDM (công thức 15) và sàn an toàn (mục 9).

### 1.1. Hình học

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $O$ | tâm nút | | trung bình toạ độ 4 điểm giao của ngã tư trên OpenStreetMap (21,005326° B; 105,804685° Đ) | `LAT0`, `LON0` |
| $s$ | khoảng cách dọc trục nhánh, tính từ $O$; xe vào thì $s$ giảm, xe ra thì $s$ tăng | m | | |
| $y$ | độ lệch ngang so với trục nhánh, dương về bên trái hướng ra ngoài | m | | `t` |
| $y_i$, $y_o$ | $y$ của mép dải phân cách phía chiều vào, phía chiều ra | m | $y_i - y_o = m$ | `edges()` |
| $m$ | bề rộng dải phân cách | m | NE 7,8; SW 7,9; SE 2,5; NW 2,6 | `med` |
| $W$ | bề rộng một sublane | m | 1,05 | `SUBLANE_W`, `SUBLANE_WIDTH` |
| $n_{in}$, $n_{out}$ | số sublane đường vào, đường ra | | $\lfloor w/W \rfloor$; NE 12/12, SW 12/11, SE 12/8, NW 11/9 | `n_sub()` |
| $n_k$ | số sublane của connector có độ lệch $k$ | | $\min(n_{in},\ n_{out} - k)$ | `num_lanes` |
| $s_{stop}$, $s_{nose}$, $s_{exit}$ | $s$ của vạch dừng, mũi dải phân cách, đầu đường ra | m | bảng 2.1 | `stop`, `nose`, `exit_s` |
| $s_c$ | $s$ của tâm vòng quay | m | công thức (2) | |
| $\Gamma$ | đường tham chiếu: mép trái của connector (phía tâm quay) | | công thức (1) | |
| $\varphi$ | góc trên cung, từ 0 đến $\pi$ | rad | | |
| $r$ | bán kính cung của $\Gamma$ | m | $(m + kW)/2$ | |
| $y_c$ | $y$ của tâm vòng quay | m | $y_i - r$ | |
| $L_{vào}$, $L_{ra}$ | độ dài đoạn thẳng vào và đoạn thẳng ra của connector | m | $s_{stop} - s_c$; $s_{exit} - s_c$ | |
| $j$ | sublane xuất phát, đếm từ dải phân cách, từ 0 | | xe máy 0; ô tô 0 đến 2 | `j` |
| $e$ | sublane ra, đếm từ dải phân cách, từ 0 | | $e = j + k$ | `e` |
| $k$ | độ lệch đầu ra của connector | sublane | $k = e - j \ge 0$ | `k` |
| $j_1, e_1, j_2, e_2$ | sublane vào và ra của hai xe quay đầu cùng nhánh (chỉ số 1 và 2 phân biệt hai xe) | | | |
| $o_{vào}$, $o_{ra}$ | khoảng cách từ mép dải phân cách tới đường tâm xe, lúc vào và lúc ra | m | $(j + N_s/2)\,W$; $(e + N_s/2)\,W$ | |
| $e_{min}$ | làn ra gần nhất mà loại xe đó quay được | | công thức (5) | |
| $E_{max}$ | số sublane ra thêm tối đa so với $e_{min}$ | sublane | 3 | `UTURN_DELTA_MAX` |
| $E_{a,c}$ | tập làn ra được phép của loại xe $c$ ở nhánh $a$ | | công thức (6) | |
| $\ell$ | chỉ số sublane đếm từ bên phải (bó vỉa) | | | |
| $\ell_{vào}$, $\ell_{conn}$, $\ell_{ra}$ | $\ell$ trên đường vào, trên connector, trên đường ra | | công thức (7) | `lane`, `conn_lane` |
| $N_s$ | số sublane một xe chiếm | | xe máy 1; ô tô 2; xe nặng 3 | `occupied` |
| $o$ | khoảng cách từ mép trái connector tới đường tâm xe | m | $(j + N_s/2)\,W$ | |
| $R$ | bán kính đường tâm xe trên cung | m | công thức (3) | |
| $R_{xm}$, $R_{ôtô}$ | $R$ của xe máy, của ô tô (công thức 3 với $N_s = 1$, $2$) | m | | |
| $R_{max}$ | bán kính lớn nhất xe nặng đạt được trên mọi $(j, k)$ | m | bảng ở mục 2.6 | |
| $R_P$ | bán kính quay tối thiểu của ô tô | m | 6,4 | `UTURN_CAR_RADIUS`, `min_turn_radius` |
| $R_H$ | bán kính quay tối thiểu của xe nặng | m | 11,6 | `min_turn_radius` |
| $q$ | tỷ số suy giảm xác suất làn ra | | 0,5; $q \in [0, 1]$ | `uturn_exit_q_moto`, `uturn_exit_q_car` |
| $\beta_e$ | hệ số của logit đa thức làn ra | | $-\ln q$ | |
| $\mu_e$ | tiện ích của làn ra $e$ | | $-\beta_e (e - e_{min}) + \varepsilon$ | |
| $\varepsilon$ | nhiễu Gumbel độc lập | | | |
| $\varphi_M$ | góc trên cung tại $M$ | độ | $180 - \theta_M = 175$ | |
| $M$ | điểm nhập: xe quay đầu đã thẳng hướng với đường ra | | mục 2.8 | |
| $s_M$ | toạ độ của $M$ trên đường của xe quay đầu | m | $L_{vào} + r\pi\varphi_M/180$ (bảng ở mục 2.8) | |
| $b_M$ | ảnh của $M$ trên đường của đối thủ | m | $b_{out} - (a_{out} - s_M)$ | |
| $Z$, $Z_1$ | vùng xung đột; vùng đầu tiên phía trước trong số các vùng có đối thủ | | mục 2.9 | `Zone` |
| $a_{in}$, $a_{out}$ | đầu và cuối vùng, trên đường của xe quay đầu | m | | `a_in`, `a_out` |
| $a_{in,1}$ | $a_{in}$ của $Z_1$ | m | | |
| $b_{in}$, $b_{out}$ | đầu và cuối vùng, trên đường của đối thủ | m | | `b_in`, `b_out` |
| $L_a$, $L_b$ | độ dài đường tâm của hai xe trong một cặp | m | | `length` của `PathSample` |
| $p_a$, $p_b$ | một điểm trên đường tâm của xe $a$, của xe $b$ | | | |
| $h$ | nửa bề rộng thân xe (chỉ số $a$, $b$, $u$, $f$, $o$: xe của đường $a$, $b$, xe quay đầu, đối thủ, xe khác) | m | xe máy 0,35; ô tô 0,85; xe nặng 1,225 | `half_width` |
| $\tilde h$ | nửa bề rộng dải thân quét, gồm góc xe lấn ra trên cung | m | công thức (10) | `_body_half` |
| $\gamma$ | độ cong lớn nhất của đường (đo trên cửa sổ 2 m) | 1/m | $\approx 1/R$ trên cung | |
| $\varepsilon_y$ | biên ngang khi dựng vùng xung đột | m | 0,2 | `lateral_margin` |
| $\varepsilon_s$ | dung sai để nhận một vùng là bắt đầu hoặc kết thúc ở đầu hoặc cuối đường | m | $1{,}5 \times 0{,}5 = 0{,}75$ | `eps_a`, `eps_b` |
| $d_{end}$ | khoảng cách giữa hai đường tâm tại cuối connector | m | mục 2.10 | |

### 1.2. Xe

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $L$ | chiều dài xe (chỉ số $u$, $f$: của xe quay đầu, của đối thủ) | m | xe máy 1,9; ô tô 4,5; xe nặng 9,0 | `length` |
| $\alpha$ | gia tốc tối đa (IDM) | m/s² | xe máy 2,0; ô tô 2,5; xe nặng 1,25 | `accel` |
| $b$ | giảm tốc êm | m/s² | 3,0; 3,0; 2,7 | `decel` |
| $b_{max}$ | giảm tốc tối đa của mô phỏng | m/s² | 7,5 | `max_decel` |
| $b_e$ | giảm tốc gấp dùng để kiểm tra "dừng kịp" | m/s² | $\min(b_{max},\ 2b)$: 6,0; 6,0; 5,4 | `Agent.max_decel` |
| $s_0$ | khoảng hở tối thiểu của IDM | m | 0,3; 1,0; 1,0 | `gap` |
| $s_g$ | khoảng hở tối thiểu dùng khi đàm phán ở nút | m | $\max(0{,}5;\ s_0)$: 0,5; 1,0; 1,0 | `Agent.min_gap` |
| $T_h$ | khoảng thời gian bám xe của IDM | s | 0,6; 1,2; 1,5 | `headway` |
| $v_{mm}$ | tốc độ mong muốn của xe | m/s | $\mathcal N(40, 5)$; $\mathcal N(50, 5)$; $\mathcal N(50, 2{,}5)$ km/h, tối thiểu 1 km/h | `desired` |
| $v_{đ}$ | giới hạn tốc độ của đường | m/s | 40 km/h trong nút; 60 km/h ngoài nút | |
| $v_{cua}$ | trần tốc độ theo hình học tại một điểm trên đường | m/s | công thức (12), (13) | `_curve_profile` |
| $v_m$ | trần tốc độ của xe quay đầu trên quãng đang xét | m/s | $\min\{v_{mm},\ 40/3{,}6,\ \min v_{cua}\}$ | `Agent.desired` |
| $a_{lat}$ | gia tốc ngang cho phép | m/s² | 3,0; xe nặng 1,5 | `curve_lat_accel`, `lat_accel` |
| $b_{cua}$ | giảm tốc dùng để lan trần tốc độ về trước cua | m/s² | 2,0 | `curve_decel` |
| $d_{xe}$ | khoảng cách tới xe dẫn hoặc điểm dừng (trong IDM) | m | | |
| $s^*$ | khoảng cách mong muốn của IDM | m | công thức (16) | |
| $v_0'$ | tốc độ tự do hiệu dụng của IDM | m/s | $\min(v_{mm}, v_{đ}, v_{cua})$ | |
| $\Delta s$ | khoảng cách giữa hai điểm mẫu liền nhau dọc đường | m | 0,5 | `CURVE_STEP` |
| $v$ | tốc độ hiện tại của xe | m/s | | `speed` |
| $x$ | toạ độ đầu xe dọc đường của xe (từ vạch dừng, trên connector) | m | đuôi xe ở $x - L$ | `front`, `back` |
| $\sigma$ | tiến độ của một lần dịch ngang | | $[0, 1]$ | `lane_change_progress` |
| $y_0$, $\Delta y$ | độ lệch ngang xuất phát và độ dịch ngang | m | | `start_lateral_shift` |
| $B(\sigma)$ | hàm Bezier bậc ba của dịch ngang | | $3\sigma^2 - 2\sigma^3$ | |
| $T_{lat}$ | thời lượng một lần dịch ngang | s | công thức (19) | `lane_change_duration` |
| $c_T$ | hệ số thời lượng dịch ngang | | 0,6; 1,0; 1,3 | `LATERAL_DURATION_FACTOR` |
| $\rho(v)$ | hệ số giảm tốc độ dịch ngang theo tốc độ | | công thức (20) | |
| $v_{min,l}$ | tốc độ để dịch ngang đủ nhanh | m/s | 3 khi đổi làn; 1,5 trường hợp khác | `min_lc_speed` |
| $v_{ng}$ | tốc độ ngang khi né | m/s | $\min(v_{ng,max},\ v\tan\delta_{max})$ | |
| $\delta_{max}$ | góc lái tối đa khi né | rad | xe máy 0,5236 (30°); ô tô và xe nặng 0,2 | `lateral_cone_*` |

### 1.3. Thời gian và khe

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $\Delta t$ | một tick | s | 0,2 | `DT` |
| $\mathcal T(d;\ v_b, \alpha', v_m)$ | thời gian đi quãng $d$, xuất phát với tốc độ $v_b$, gia tốc $\alpha'$ tới trần $v_m$ | s | công thức (25) | `travel_time` |
| $d$, $d_u$, $d_f$, $d_{acc}$ | quãng đường cần đi (nói chung; của xe quay đầu; của đối thủ) và quãng tăng tốc tới trần | m | công thức (25) tới (27) | |
| $\Delta v$ | hiệu tốc độ: xe đi sau trừ xe đi trước | m/s | công thức (40) | |
| $v_b$ | tốc độ xuất phát khi tính thời gian | m/s | $\min(v,\ v_m)$ | |
| $\chi(x)$ | số mét thật cho mỗi mét toạ độ tại $x$ | | $\approx R/r$ trên cung, 1 nơi khác; chặn $[0{,}5;\ 16]$ (trước 04/12/2026: $[0{,}5;\ 1{,}6]$) | `_path_scale` |
| $\mathcal D(x_1, x_2)$ | quãng đường thật giữa hai toạ độ | m | $\int \chi\,dx$, mục 7.2 | |
| $v_u$ | tốc độ của xe quay đầu khi tới $M$ | m/s | công thức (26) | |
| $t_u$ | lúc của tôi: thời điểm xe quay đầu tới một mốc (mục 7.2) | s | công thức (26) | |
| $t_f$ | lúc của đối thủ tới mốc (mục 7.3) | s | công thức (27) | |
| $TG$ | khe dư | s | $t_f - t_u$, công thức (28) | |
| $TG_{min}$ | khe dư nhỏ nhất trên mọi sublane và mọi đối thủ còn lại | s | | |
| $t_u^{vào}$, $t_u^{ra}$ | thời điểm xe quay đầu tới đầu vùng, rời cuối vùng | s | công thức (29) | `arrival`, `leave` |
| $t_f^{vào}$, $t_f^{ra}$ | như trên cho đối thủ | s | công thức (29) | |
| $\tau_u$ | khe thời gian tôi cần để đi trước một xe | s | xe máy 0,5; ô tô 1,0 | `timegap_moto`, `timegap_car` |
| $g_u$ | khe bám khi tôi đi sau một xe | s | xe máy 0,3; ô tô 0,5 | `follow_gap_moto`, `follow_gap_car` |
| $\tau_f$ | thời gian phản ứng của đối thủ | s | 0,5 nếu đối thủ là xe máy; 1,0 nếu là ô tô | dùng lại `timegap` |
| $TG_{far}$ | khe đủ lớn để chưa cần quyết trước điểm quyết định | s | 3 | `logit_far_gap` |
| $t_{rc}$ | thời gian một xe luồng chính đã đứng nhường thì được đòi lại lượt | s | xe máy 2; ô tô 3 | `reclaim_after_*` |
| $t_{sq}$ | thời gian đứng giữ nhau trong nút thì ép qua | s | 8 | `squeeze_after` |
| $t_{jam}$ | thời gian đứng yên trên connector thì gỡ xe khỏi mô phỏng | s | 120 | `jam_timeout` |

### 1.4. Quyết định

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $V_c$ | tiện ích logit chấp nhận khe của loại xe $c \in \{xm,\ ôtô\}$ | | công thức (32), (33) | |
| $V_{xm}$, $V_{ôtô}$ | $V_c$ của xe máy, của ô tô | | công thức (32), (33) | |
| $P_c$ | xác suất người lái loại $c$ chấp nhận khe | | công thức (34) | `accept_probability` |
| $\beta_{TG}, \beta_{EWT}, \beta_{MC}, \beta_V, \beta_0$ | hệ số của logit | | bảng 14.2 | `logit_moto`, `logit_car` |
| $EWT$ | thời gian chờ hiệu dụng | s | công thức (35) | |
| $w$ | thời gian xe đã chờ | s | tăng $\Delta t$ khi $v < 1$ m/s, ngược lại giảm $2\Delta t$, không âm | `wait_time` |
| $L_2$ | chiều dài đoàn xe đi thẳng ($L_2$ là chiều dài đoàn, các xe cách nhau $\le g_{gr}$) | m | | |
| $V_2$ | tốc độ của đoàn đó | m/s | tối thiểu 2 | |
| $MC1$ | số xe máy trong nhóm quay đầu của xe, tính cả xe đó | | | `group_moto` |
| $V_1$ | tốc độ của xe quay đầu, biến trong logit ô tô | m/s | $V_1 = v$ | |
| $g_{gr}$ | khoảng cách tối đa giữa hai xe liên tiếp trong một nhóm | m | 4 | `group_gap` |
| $U_i$ | số ngẫu nhiên cá nhân của xe $i$, cố định suốt đời xe | | $U_i \in [0, 1)$, công thức (24) | |
| $TG^*_c(U_i)$ | ngưỡng $TG$ tối thiểu để người có $U_i$ dám đi | s | công thức (37) | |
| $b_{req}$ | mức phanh nhỏ nhất để đối thủ không chạm xe quay đầu | m/s² | mục 9 | |
| $b_{safe}$ | mức phanh tối đa được phép đòi ở đối thủ | m/s² | 3 | |
| $b^{[1]}$, $b^{[2]}$, $b^{[3]}$ | ba cách tính $b_{req}$ | m/s² | công thức (41) tới (43) | |
| $v'$ | tốc độ của đối thủ lúc $t_u$ nếu phanh đều $b^{[2]}$ | m/s | mục 9.2 | |
| $b_{ref}$ | mốc thời gian trên đường của đối thủ | m | $b_M$ (cùng làn) hoặc $b_{in}$ (cắt, quét qua) | |
| $b_{obs}$ | điểm vật cản trên đường của đối thủ | m | mục 9.1 | |
| $D_f$ | khoảng cách tự do của đối thủ tới vật cản | m | công thức (39) | |
| $d_q$ | khoảng cách quyết định: cách $Z_1$ tới đâu thì phải quyết | m | công thức (45) | |
| $d_m$ | biên cộng thêm vào $d_q$ | m | 2 | `decision_margin` |
| $x_w$ | điểm chờ trước $Z_1$ | m | công thức (46) | |
| $\kappa$ | cờ cam kết của xe quay đầu | | 0 hoặc 1 | `commit_time` |
| $CS(v;\ b', \text{room})$ | xe còn dừng kịp với giảm tốc $b'$ | | công thức (44) | `can_stop` |

### 1.5. Ký hiệu logic và chỉ số

| Ký hiệu | Ý nghĩa |
| --- | --- |
| chỉ số dưới $f$ | cùng đại lượng của đối thủ: $x_f$, $L_f$, $v_f$, $\alpha_f$, $b_f$, $s_{g,f}$, $v_{mm,f}$, $v_{m,f} = \min(v_{mm,f}, 40/3{,}6)$, $g_f$ (khe bám của đối thủ, 0,3 s xe máy, 0,5 s ô tô) |
| $\mathrm{in}(u, z)$, $\mathrm{in}(f, z)$ | xe nằm trong vùng $z$: $x > a_{in}$ và $x - L < a_{out}$ (với $f$: dùng $b_{in}$, $b_{out}$) |
| $\mathrm{RC}(f)$ | $f$ đòi lại lượt (mục 8.5) |
| $\mathrm{NHOM}$ | xe đi theo xe dẫn của nhóm (mục 8.4) |
| $\mathrm{DAM}$ | câu trả lời "dám đi" (công thức 48) |
| $\mathrm{OK}_{ch}(z, f)$, $\mathrm{OK}_{ph}(z, f)$ | vùng $z$ được nhận với đối thủ luồng chính, với luồng phụ (mục 11.4) |
| $\mathcal F_{ch}$, $\mathcal F_{ph}$ | tập cặp (vùng, đối thủ) luồng chính; luồng phụ, cam kết, sót pha |
| $\mathrm{GO}$, $\mathrm{KDK}$, ĐI | được đi; không dừng kịp; quyết định đi (công thức 49, 50) |
| $\mathrm{BAM}$, $C_A$, $C_B$ | điều kiện của cam kết (công thức 51) |

### 1.6. Trạng thái

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $w_h$ | thời gian xe bị một xung đột giữ ở tốc độ thấp | s | tăng $\Delta t$ khi $v < 1$ m/s và đang bị giữ; ngược lại về 0 | `hold_time` |
| S0 đến S10 | các trạng thái trong luồng hành trình | | bảng 5.1 | |
| $w$, $\kappa$, $U_i$, $x$, $v$ | các biến trạng thái của mỗi xe | | xem các mục 1.2 và 1.4 | |

### 1.7. Tham số của mô hình

| Ký hiệu | Ý nghĩa | Đơn vị | Giá trị hoặc cách tính | Tên trong code |
| --- | --- | --- | --- | --- |
| $p_L$, $p_R$, $p_U$ | tỷ lệ rẽ trái, rẽ phải, quay đầu | | 0,20; 0,20; 0,2/3 ≈ 0,067 | `p_left`, `p_right`, `p_uturn` |
| $P(e)$ | xác suất chọn làn ra $e$ | | công thức (22) | |
| $\xi_d$ | số ngẫu nhiên chọn hướng, $\xi_d \sim \mathcal U[0,1)$ | | | `draw` |
| $p_H$ | tỷ lệ xe nặng | | 0,03 | `heavy_ratio` |
| $p_{xm}$ | tỷ lệ xe máy | | 0,85 | `motorbike_ratio` |
| $\theta_M$ | độ lệch hướng cho phép tại $M$ | độ | 5 | |
| $p_{cut}$, $p_{front}$ | xác suất đối thủ định cắt đuôi, định lách lên trước | | bảng 12.1 | `evade_cut_*`, `evade_front_*` |
| $\lambda$ | lưu lượng xe sinh ra ở một nhánh | xe/giờ | 2400 | `flow_per_approach` |
| $v_{ng,max}$ | tốc độ ngang tối đa khi né | m/s | 1,75 (xe máy); 0,9 (xe khác) | |
| $t_{pu}$ | thời gian phản ứng phanh khi đèn vàng | s | 1,0 | `YELLOW_BRAKE_RESPONSE` |
| $b_{dừng}$ | giảm tốc tối đa dùng để xét "dừng nổi" khi đèn vàng | m/s² | 6 (xe nặng nhân thêm $\min(1, b/3)$) | `STOP_GO_MAX_DECEL` |
| $d_v$ | khoảng cách từ đầu xe tới điểm dừng ở vạch | m | | |

---

## 2. Hình học

### 2.1. Toạ độ và đường tham chiếu $\Gamma$

Mỗi nhánh có hệ toạ độ riêng $(s, y)$ (mục 1.1). Dải phân cách nằm giữa $y_o$ (phía chiều ra) và $y_i$ (phía chiều vào). Với mỗi giá trị $k$ được dùng có một connector quay đầu. Mép trái của connector, gọi là $\Gamma$, đi qua ba đoạn theo thứ tự xe chạy:

1. đoạn thẳng vào dọc $y = y_i$, từ $s_{stop}$ xuống $s_c$, dài $L_{vào}$;
2. nửa vòng tròn tâm $(s_c, y_c)$, bán kính $r$;
3. đoạn thẳng ra dọc $y = y_o - kW$, từ $s_c$ lên $s_{exit}$, dài $L_{ra}$.

$$\Gamma(\varphi) = \big(s_c - r\sin\varphi,\ y_c + r\cos\varphi\big),\qquad \varphi \in [0, \pi] \tag{1}$$

$$r = \frac{m + kW}{2},\qquad y_c = y_i - r,\qquad s_c = \min(s_{stop},\ s_{nose},\ s_{exit}) - 0{,}5 \tag{2}$$

trong đó $m$, $W$, $k$, $s_{stop}$, $s_{nose}$, $s_{exit}$, $y_i$ như mục 1.1; 0,5 m là khoảng hở chọn để tâm vòng quay lùi vào trong cả ba mốc.

Vì sao có ba mốc: $s_c$ phải sâu hơn vạch dừng (xe đã qua vạch trước khi quay), sâu hơn mũi dải phân cách (nếu không cung đâm vào dải) và chưa vượt đầu đường ra (nếu không đoạn đi ra phải đi ngược). Hai đầu cung cách nhau $m + kW = 2r$, đúng một đường kính, nên đoạn thẳng vào và đoạn thẳng ra tiếp tuyến với cung.

**Bảng 2.1.** Số liệu hình học của bốn nhánh. Các giá trị $m$, $s_{stop}$, $s_{nose}$, $s_{exit}$ **đo** từ bản đồ nút (dựng trong `scripts/build_layout.py`); $s_c$ tính theo (2).

| | $m$ (m) | $n_{in} / n_{out}$ | $s_{stop}$ | $s_{nose}$ | $s_{exit}$ | mốc quyết định $s_c$ | $s_c$ (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| NE | 7,8 | 12 / 12 | 19,8 | **17,4** | 26,5 | mũi dải phân cách | 16,9 |
| SW | 7,9 | 12 / 11 | 24,9 | **21,8** | 27,6 | mũi dải phân cách | 21,3 |
| SE | 2,5 | 12 / 8 | 28,5 | 28,3 | **26,5** | đầu đường ra | 26,0 |
| NW | 2,6 | 11 / 9 | 25,4 | 23,7 | **23,4** | đầu đường ra | 22,9 |

Ví dụ NE: $L_{vào} = 19{,}8 - 16{,}9 = 2{,}9$ m, $L_{ra} = 26{,}5 - 16{,}9 = 9{,}6$ m. Connector xe máy ($k = 0$, $r = 3{,}9$ m) dài $2{,}9 + 3{,}9\pi + 9{,}6 \approx 24{,}8$ m. Connector $k = 1$ ($r = 4{,}425$ m) dài $\approx 26{,}4$ m.

![Hình 1a](hinh_quay_dau/hinh01a_he_toa_do.png)

*Hình 1a. (a) Toàn cảnh ngã tư, xoay để nhánh NE nằm ngang, với tâm nút $O$ và hai trục $s$, $y$. (b) Nhánh NE: các mốc trên hai trục và ba đoạn của $\Gamma$.*

### 2.2. Sublane là các cung đồng tâm

Pháp tuyến của $\Gamma$ hướng ra xa tâm, nên điểm cách $\Gamma$ một khoảng $o$ về phía ngoài cách tâm đúng $r + o$ tại mọi $\varphi$. Vì vậy sublane cách mép trái connector một khoảng $o$ là cung tròn đồng tâm bán kính $r + o$. Đường tâm của xe chiếm $N_s$ sublane, xuất phát ở vị trí $j$ (đếm từ dải phân cách), cách mép trái $o = (j + N_s/2)\,W$:

$$R(j, k) = \frac{m + kW}{2} + \Big(j + \frac{N_s}{2}\Big)W \tag{3}$$

trong đó $N_s = 1$ cho xe máy ($R_{xm} = \frac{m+kW}{2} + (j + \frac12)W$), $N_s = 2$ cho ô tô ($R_{ôtô} = \frac{m+kW}{2} + (j+1)W$), $N_s = 3$ cho xe nặng.

Đường tâm không cắt dải phân cách: mọi điểm của cung có $s \le s_c < s_{nose}$; đoạn thẳng vào ở $y = y_i$, đoạn thẳng ra ở $y \le y_o$; mép trong của thân cách tâm cung $R - h > r$.

![Hình 1b](hinh_quay_dau/hinh01b_hinh_hoc.png)

*Hình 1b. Làn ra gần nhất ở NE (dải phân cách rộng) và SE (hẹp). Đường xanh là xe máy trên connector $k = 0$, đường cam là ô tô, dải mờ là bề rộng thân. Mọi đường là cung đồng tâm.*

### 2.3. Chọn $(j, k)$ cho mỗi làn ra $e$

**Xe máy:** $j = 0$ và $k = e$. Xe máy không có bán kính quay tối thiểu (giả định), nên quay sát dải phân cách và ra ở sublane $e$ của đường ra.

**Ô tô:** cần $R \ge R_P = 6{,}4$ m (xe thiết kế P của AASHTO, 21 ft). Với mỗi làn ra $e$, lấy $j$ nhỏ nhất trong $\{0, 1, 2\}$ sao cho, với $k = e - j \ge 0$:

$$R_{ôtô}(j, k) \ge R_P,\qquad j + 2 \le n_k \tag{4}$$

Ràng buộc $j \le 2$: xuất phát trong ba vị trí sát dải phân cách (hành lang rẽ trái), theo luật quay đầu từ làn trái. Ràng buộc $j + 2 \le n_k$: ô tô (2 sublane) nằm trọn trong connector. Trong code, bán kính của đường đã dựng được đo lại và chấp nhận khi $\ge R_P - 0{,}05$ m.

Thay $k = e - j$ vào (3) với $N_s = 2$: $R = \frac m2 + \frac{(e + j + 2)W}{2}$. Với cùng $e$, $j$ lớn hơn cho $R$ lớn hơn. Làn ra gần nhất của ô tô là:

$$e_{min} = \min_{0 \le j \le 2}\ \max\!\Big(j,\ \Big\lceil \frac{2(R_P - m/2)}{W} - j - 2 \Big\rceil\Big) \tag{5}$$

(với điều kiện $j + 2 \le n_k$ thoả; hoà thì lấy $j$ nhỏ hơn). Kết quả:

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| $2(R_P - m/2)/W$ | 4,76 | 4,67 | 9,81 | 9,71 |
| ô tô: $(j, k)$, $e_{min}$ | (1, 1), 2 | (1, 1), 2 | (2, 4), 6 | (2, 4), 6 |
| ô tô: $R$ (m) / $\sqrt{a_{lat}R}$ (m/s) | 6,53 / 4,42 | 6,58 / 4,44 | 6,50 / 4,42 | 6,55 / 4,43 |
| xe máy $k = 0$: $R$ (m) / $\sqrt{a_{lat}R}$ (m/s) | 4,43 / 3,64 | 4,48 / 3,66 | 1,78 / 2,31 | 1,83 / 2,34 |

Ví dụ NE, $e = 2$: $(0, 2)$ cho $R = 6{,}0$ m $< 6{,}4$ m nên không đạt; $(1, 1)$ cho $6{,}53$ m, đạt; $e = 1$ không có cặp nào đạt.

**Vì sao ô tô ở SE và NW phải ra làn xa.** Đường kính vòng quay bằng tổng khoảng ngang ở hai đầu: $2R = m + o_{vào} + o_{ra} \ge 2R_P$. Xuất phát trong ba vị trí sát dải phân cách nên $o_{vào} \le 3W = 3{,}15$ m. Suy ra $o_{ra} \ge 2R_P - m - 3{,}15$: SE 7,15 m, NW 7,05 m. Dải phân cách hẹp nên phải ra xa. Đây là ràng buộc hình học, không phải lựa chọn của mô hình.

**Tập làn ra được phép** của loại xe $c$ ở nhánh $a$:

$$E_{a,c} = \{\,e :\ e_{min} \le e \le e_{min} + E_{max},\ \exists\, j \le 2\ \text{thoả (4) với}\ k = e - j\,\} \tag{6}$$

Xe máy còn bị chặn bởi $e \le n_{out} - 1$.

| Nhánh | Xe máy: $e$ | Ô tô: $e$ $(j, k)$ |
| --- | --- | --- |
| NE, SW | 0, 1, 2, 3 | 2 (1, 1); 3 (0, 3); 4 (0, 4); 5 (0, 5) |
| SE | 0, 1, 2, 3 | 6 (2, 4) |
| NW | 0, 1, 2, 3 | 6 (2, 4); 7 (1, 6) |

![Hình 2](hinh_quay_dau/hinh02_chon_k_j.png)

*Hình 2. Bán kính tâm ô tô theo $k$, với ba vị trí xuất phát $j$. Điểm đặc là ô tô vừa connector, điểm rỗng là không vừa. Ngôi sao là cặp có $e = j + k$ nhỏ nhất trong các cặp đạt $R \ge 6{,}4$ m.*

### 2.4. Connector theo $k$

Mỗi giá trị $k$ được dùng ở mỗi nhánh là một connector tên `{nhánh}_{nhánh}_k{k}`, chung cho mọi loại xe: xe máy dùng $k = e$, ô tô dùng $k = e - j$. Tổng 23 connector: NE và SW dùng $k = 0$ đến $5$; SE dùng $k = 0$ đến $4$; NW dùng $k = 0$ đến $4$ và $6$. Mọi connector tính theo cùng công thức (1), (2).

![Hình 12](hinh_quay_dau/hinh12_lan_ra_ngau_nhien.png)

*Hình 12. Các lựa chọn làn ra ở NE và NW với $q = 0{,}5$ (mục 4.3). $e$ là sublane ra tính từ dải phân cách, $j$ là vị trí xuất phát.*

### 2.5. Mối nối với đường vào và đường ra

Ở cả bốn nhánh $n_{in} \ge n_{out}$, nên $n_k = n_{out} - k$ trên mọi connector. Hai mối nối là ánh xạ đồng nhất:

$$\ell_{ra} = \ell_{conn},\qquad \ell_{vào} = \ell_{conn} + n_{in} - n_k \tag{7}$$

- **Connector sang đường ra.** Cuối connector, mép trái ở $y_o - kW$ và có $n_k$ sublane về phía phải. Biên phải của nó là $y_o - (k + n_k)W = y_o - n_{out}W$, đúng biên phải đường ra, nên tâm từng sublane trùng nhau.
- **Đường vào sang connector.** Mép trái của hai đường cùng ở $y_i$ tại vạch dừng.
- Cách ánh xạ "căn theo dải phân cách" sẽ cho $\ell + k$ và sai, nên xe quay đầu dùng ánh xạ theo hình học của mối nối.

Ví dụ NE: ô tô ở $\ell_{conn} = 8$ thì ở $\ell_{vào} = 8 + 12 - 11 = 9$, chiếm sublane 9 và 10 của 12, cách dải phân cách $j = 1$. Tổng quát, sublane xuất phát $j$ tương ứng $\ell_{vào} = n_{in} - N_s - j$.

![Hình 3](hinh_quay_dau/hinh03_moi_noi.png)

*Hình 3. Mối nối connector sang đường ra ở connector ô tô SE ($n_k = 4 = 8 - 4$): làn $\ell$ của connector nối thẳng sang làn $\ell$ của đường ra (mũi tên xanh). Ánh xạ căn theo dải phân cách đẩy sai sang làn $\ell + k$ (mũi tên cam đứt).*

### 2.6. Xe nặng không quay đầu được

Xe nặng chiếm 3 sublane và cần $R_H = 11{,}6$ m (xe thiết kế SU của AASHTO, tâm trục trước 38 ft). Xe nặng quay đầu được khi tồn tại $(j, k)$ với:

$$j \le 2,\qquad j + 3 \le n_k,\qquad \frac{m + kW}{2} + (j + 1{,}5)W \ge R_H \tag{8}$$

Với mỗi $k$, bán kính tăng theo $j$, nên lấy $j = \min(2,\ n_k - 3)$; tăng $k$ làm giảm $n_k$ và buộc giảm $j$. Bán kính lớn nhất trên mọi $(j, k)$:

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| $(k, j)$ tốt nhất | (7, 2) | (6, 2) | (3, 2) | (4, 2) |
| $R_{max}$ (m) | 11,25 | 10,78 | 6,50 | 7,08 |

Không nhánh nào đạt 11,6 m. Vì vậy xe nặng được chuyển sang **rẽ trái** (cùng hành lang và cùng pha đèn). Việc này bắt buộc về hình học chừng nào còn luật quay đầu từ làn trái. Với tỷ lệ xe nặng $p_H = 0{,}03$, tỷ lệ xe thực sự quay đầu là $p_U(1 - p_H) = 0{,}0667 \times 0{,}97 = 6{,}47$ %.

![Hình 11](hinh_quay_dau/hinh11_xe_nang.png)

*Hình 11. Bán kính lớn nhất xe nặng đạt được khi xuất phát trong hành lang rẽ trái, xét mọi $k$. Không cột nào chạm đường 11,6 m.*

### 2.7. Quan hệ giữa các đường cùng nhánh

**Xe máy và ô tô, làn ra gần nhất.** Hai nửa vòng tròn có tâm lệch nhau $kW/2$ ($k$ của ô tô). Đường ô tô bao trọn đường xe máy, kể cả bề rộng thân, nếu:

$$\frac{kW}{2} + R_{xm} + h_{xm} \le R_{ôtô} - h_{ôtô} \tag{9}$$

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| vế trái (m) | 5,30 | 5,35 | 4,22 | 4,28 |
| vế phải (m) | 5,68 | 5,73 | 5,65 | 5,70 |

Cả bốn nhánh đều thoả. Hai đoạn thẳng ở hai đầu cách nhau ít nhất $(j_{ôtô}+1)W - W/2 \ge 1{,}575$ m, lớn hơn tổng nửa bề rộng hai thân (1,2 m).

**Quay đầu với đường cùng nhánh đi hướng khác.** Đường quay đầu xuất phát ở vị trí $j$ cắt mọi đường cùng nhánh xuất phát ở các sublane $0, \dots, j-1$. Lý do: đường quay đầu cùng với mép dải phân cách tạo thành một đường cong kín; một đường xuất phát bên trong nó và kết thúc ở nhánh khác phải ra ngoài, mà không qua được dải phân cách nên phải cắt đường quay đầu. Với $j = 0$ (xe máy) không có điểm xuất phát nào bên trong, nên chỉ có vùng tách làn. Ô tô có $j \ge 1$ ở cả bốn nhánh nên cắt đường rẽ trái và đường đi thẳng ở các sublane trong cùng của nhánh mình.

**Hai đường quay đầu cùng nhánh** $(j_1, e_1)$ và $(j_2, e_2)$: nếu $(j_1 - j_2)(e_1 - e_2) < 0$ thì chắc chắn cắt nhau (cùng lý do đường cong kín); nếu $e_1 = e_2$ thì nhập vào cùng một sublane ra; còn lại kiểm bằng vùng xung đột (mục 2.9). Hai đường quay đầu của hai nhánh khác nhau không có vùng chung.

![Hình 10](hinh_quay_dau/hinh10_cung_nhanh_SE.png)

*Hình 10. Ở SE, ô tô quay đầu (cam) xuất phát ở sublane 2 và 3 tính từ dải phân cách, nên cắt đường xe máy rẽ trái và đi thẳng ở các sublane trong cùng (dấu ×). Xe máy quay đầu (xanh ngọc) đi cung bên trong, không cắt ai cùng nhánh.*

### 2.8. Điểm nhập $M$

$M$ là điểm đầu tiên trên đường của xe quay đầu mà từ đó tiếp tuyến lệch khỏi hướng đường ra không quá $\theta_M = 5°$. Trên cung tròn, đó là điểm có $\varphi_M = 175°$. Từ $M$ xe đã thẳng hướng với đường ra, nên sau $M$ nó chạy song song với dòng đi thẳng ra cùng đường. Toạ độ dọc connector đo theo mép trái $\Gamma$, nên mọi sublane của một connector có cùng $s_M$:

$$s_M = L_{vào} + \frac{\varphi_M}{180}\,\pi r = L_{vào} + \frac{175}{180}\,\pi\,\frac{m + kW}{2}$$

| $s_M$ (m) | $k = 0$ | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| NE | 14,9 | 16,5 | 18,05 | 19,65 | 21,25 | 22,85 | |
| SW | 15,75 | 17,3 | 18,9 | 20,5 | 22,1 | 23,7 | |
| SE | 6,5 | 8,05 | 9,65 | 11,2 | 12,8 | | |
| NW | 6,6 | 8,2 | 9,8 | 11,35 | 12,95 | | 16,15 |

(**đo** trên connector đã dựng, bước 0,05 m; khớp công thức trên tới 0,1 m.) $b_M$ là ảnh của $M$ trên đường của một đối thủ ở vùng `merge`: hai đường kết thúc cùng chỗ và đoạn sau $M$ chạy song song, nên $b_M = b_{out} - (a_{out} - s_M)$.

### 2.9. Vùng xung đột và nhãn của `ZoneMap`

Hai đường (hai chuỗi điểm cách nhau 0,5 m dọc đường tâm của hai xe) có vùng xung đột ở đoạn mà khoảng cách giữa hai điểm tâm nhỏ hơn tổng nửa bề rộng dải thân của hai xe cộng biên ngang $\varepsilon_y$.

Nửa bề rộng dải thân $\tilde h$ gồm nửa bề rộng xe cộng phần góc xe lấn ra khi quay. Xe máy không cộng thêm. Ô tô cộng độ võng của hình chữ nhật dài $L$ trên cung bán kính $1/\gamma$, chặn trên 0,75 m:

$$\tilde h_{xm} = h_{xm},\qquad \tilde h_{ôtô} = h_{ôtô} + \min\!\Big\{0{,}75;\ \frac{L^2\gamma}{8} + 0{,}1\Big\} \tag{10}$$

Hai điểm $p_a$ trên đường $a$ và $p_b$ trên đường $b$ là "gần nhau" khi:

$$\lVert p_a - p_b \rVert < \tilde h_a + \tilde h_b + \varepsilon_y \tag{11}$$

trong đó $\tilde h$ theo (10), $\varepsilon_y = 0{,}2$ m.

Các điểm $a$ gần nhau liên tiếp (đứt quãng không quá 1,5 m) tạo thành một **vùng**. $a_{in}$, $a_{out}$ là toạ độ điểm đầu và điểm cuối của chuỗi trên đường $a$; $b_{in}$, $b_{out}$ là toạ độ nhỏ nhất và lớn nhất của các điểm của $b$ gần chuỗi đó. Nhãn của vùng, với $\varepsilon_s = 0{,}75$ m, $L_a$, $L_b$ là độ dài hai đường:

- `diverge` (tách làn): $a_{in} \le \varepsilon_s$ và $b_{in} \le \varepsilon_s$, tức hai đường chung điểm xuất phát rồi tách ra;
- `merge` (nhập): $a_{out} \ge L_a - \varepsilon_s$ và $b_{out} \ge L_b - \varepsilon_s$, tức hai đường kết thúc cùng chỗ (cùng sublane ra hoặc sublane kề nhau);
- `cross` (cắt ngang): các trường hợp còn lại.

Điều kiện (11) là ngưỡng khoảng cách ("threshold") của `ZoneMap`. Một xe nằm **trong vùng** khi $x > a_{in}$ và $x - L < a_{out}$ (đầu đã qua đầu vùng, đuôi chưa qua cuối vùng).

### 2.10. Bốn quan hệ giữa xe quay đầu và một sublane

Với mỗi vùng chung giữa xe quay đầu $u$ và đối thủ $f$, quan hệ quyết định cách tính thời gian (mục 7) và vật cản (mục 9). Gọi $d_{end}$ là khoảng cách giữa hai đường tâm tại cuối connector (trên đường ra), $h$ là nửa bề rộng **thân** (xe máy 0,35 m; ô tô 0,85 m; không phải $\tilde h$).

| Quan hệ | Điều kiện phân loại | Ý nghĩa | Điều cần hỏi |
| --- | --- | --- | --- |
| **Cắt** | vùng kiểu `cross` | đường tôi đi ngang qua sublane của đối thủ rồi rời đi | xe kia có tới sau khi tôi ra khỏi vùng? |
| **Cùng làn** | vùng kiểu `merge` và $d_{end} < h_u + h_f$ | thân tôi chồng lên sublane đó ở đường ra | tôi vào làn trước nó bao lâu, nó phải phanh bao nhiêu? |
| **Kề bên** | vùng kiểu `merge`, $d_{end} \ge h_u + h_f$, cả hai là xe máy và hai thân không lúc nào chạm | chạy song song, không chung chỗ | không cần chờ, bỏ qua vùng |
| **Quét qua** | các vùng `merge` còn lại | thân tôi quét qua trong lúc quay, sau đó chạy kề bên | như cắt |

"Quét qua" gồm cả ô tô chạy kề bên: khi quay với $R = 6{,}4$ m, góc trước ô tô lấn ra ngoài 0,34 m, trong khi khoảng hở chỉ 0,375 m (xe máy) đến 0,40 m (ô tô), nên không thể coi là không liên quan.

**Cặp có một xe đang dịch ngang.** Xe đang dịch ngang (lách, né, đổi làn) không nằm trên một sublane mà quét một dải ngang từ $y_0$ tới $y_0 + \Delta y$ (hoặc ngược lại) trên đường. Vì vậy mọi cặp có ít nhất một xe đang dịch ngang đều xếp vào **quét qua**, bất kể điều kiện ở bảng trên.

---

## 3. Động học

### 3.1. Tốc độ trần trên cung

Chuyển động tròn có gia tốc hướng tâm $v^2/R$. Giữ nó không quá $a_{lat}$ cho:

$$v \le v_{cua} = \min\Big\{\frac{40}{3{,}6},\ \sqrt{a_{lat}R}\Big\} \tag{12}$$

trong đó $a_{lat} = 3$ m/s² (xe nặng 1,5 m/s²) và $R$ là bán kính đường tâm xe (công thức 3). Trong code, $R$ được ước lượng tại mỗi điểm bằng $\mathrm{span}/\mathrm{turn}$ trên cửa sổ $\pm 4$ m dọc đường (độ dài cung chia góc quay).

*Sai lệch đo lại 04/12/2026, đã sửa sau công tắc `curve_kinematics_fix` (mặc định bật).* Câu cũ "lệch dưới 4 %" chỉ đúng với cung dài hơn cửa sổ. Ba lỗi:

1. Cung ngắn hơn 8 m (xe máy $k = 0$ ở SE, NW, dài khoảng 5,8 m): cửa sổ ôm cả đoạn thẳng, ra $R \approx 2{,}55$ m thay vì 1,86 m, trần 2,77 m/s thay vì 2,36 m/s. Đoạn chữ S của connector ôm cua: quẹo trái và quẹo phải triệt tiêu, trần cao gấp 1,3–1,5 lần.
2. Hệ số quãng $\chi$ (mục 7.2) bị chặn trong $[0{,}5;\ 1{,}6]$. Trên cung quay đầu, $\chi$ thật bằng $R/r_{ref}$ lớn hơn 1,6: ô tô SE 1,93, NW 2,23, xe máy lách ra sublane 2 ở SE 3,02. Xe vì thế đi nhanh hơn chính tốc độ của nó ×1,21, ×1,39, ×1,89.
3. Xe máy đang chạy vẫn được trượt ngang thêm 0,5 m/s (dành cho xe đứng yên), nên vượt nón hướng 30°.

Đo trên seed 1, 1.500 tick: xe máy quay đầu có gia tốc ngang p95 5,6 m/s², tốc độ quay p95 101°/s; ô tô quay đầu gia tốc ngang lớn nhất 4,7 m/s².

**Đã sửa thế nào.**

- Lỗi 1: connector quay đầu và rẽ phải lấy trần theo độ cong tại chỗ (góc đổi trên một dây cung), cộng lề 3 % cho gợn của đường gấp khúc. Rẽ trái và đi thẳng giữ cửa sổ $\pm 4$ m.
- Lỗi 2: $\chi$ là tỉ số thật của từng đoạn 0,5 m, chặn trong $[0{,}5;\ 16]$ (sàn 0,5 giữ lại cho đường lệch vượt tâm cung). Mỗi tick tích phân $\chi$ trên các đoạn xe đi qua.
- Lỗi 3: **không bật mặc định** (công tắc riêng `moto_shuffle_standing_only`, mặc định tắt). Luật cũ (nón 30° cộng 0,5 m/s) thực ra là nón phụ thuộc tốc độ, $\arctan(\tan 30° + 0{,}5/v)$: 47° ở 1 m/s, 34° ở 5 m/s. Điều này khớp số đo AMIT (xe máy chậm quay với $R \approx 1{,}3$ m, tới 66°/s; `GIOI_HAN_QUAY_DAU.md` 3.5). Bỏ luật cũ thì vỡ một test an toàn (thân quét vào xe khác) mà không cải thiện số liệu.

**Kết quả** (kịch bản UI, 7.180 tick, seed 1, 3, 5, 6):

- Gia tốc ngang p95 của xe quay đầu: 5,9 → 2,95 m/s².
- Rẽ phải: gia tốc ngang p95 3,4 → 2,6 m/s², tốc độ trung bình giảm 17–19 %.
- Xe qua nút, trung bình 4 seed: 4.525 → 4.440 (−1,9 %); phanh gấp 124 → 160.

Lý do chính: xe quay đầu nay chạy đúng tốc độ thật nên nằm trong nút lâu hơn; trước đây chúng chạy nhanh hơn tới 1,9 lần. Tắt công tắc thì kết quả giống bản trước từng bit.

**Còn lại.** Đường gấp khúc của connector trong `roads.geojson` có góc gãy khoảng 10°. Đo độ cong theo vị trí thì thấy các góc gãy này như bán kính khoảng 1 m, nên trần rẽ phải hơi chặt. Rẽ trái chưa sửa vì lý do này: áp trần mới thì tốc độ giảm 33 %. Cách sửa gốc là làm mịn hình học connector (sinh thêm điểm trên cung ở `build_layout.py`).

Để xe phanh kịp trước cua, trần được lan ngược về phía trước: tại điểm $x$ trên đường, cách điểm kế tiếp $x + \Delta s$ một đoạn $\Delta s$ (khoảng cách giữa hai điểm mẫu liền nhau, 0,5 m):

$$v_{cua}(x) \le \sqrt{v_{cua}(x + \Delta s)^2 + 2\,b_{cua}\,\Delta s} \tag{13}$$

trong đó $b_{cua} = 2{,}0$ m/s². Trên đường vào, trong 60 m cuối trước vạch dừng, trần là $\sqrt{v_{cua}(0)^2 + 2b_{cua}d}$ với $d$ là khoảng cách tới vạch và $v_{cua}(0)$ là trần ở đầu connector. Khi $v > v_{cua}$ thì gia tốc bị chặn: $\dot v \le \max\big(-b,\ (v_{cua} - v)/\Delta t\big)$.

$\sqrt{3R}$ (m/s) trên cung:

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| xe máy ($k = 0$) | 3,64 | 3,66 | 2,31 | 2,34 |
| ô tô (làn ra gần nhất) | 4,42 | 4,44 | 4,42 | 4,43 |

Số liệu hình học (bán kính) thuộc loại **đo/dựng** từ bản đồ nút; $a_{lat} = 3$ m/s² là **giả định** (chưa có số đo cho xe máy và ô tô ở nút này; xe nặng dùng 1,5 m/s², ngưỡng "khó chịu" của hành khách xe buýt); $b_{cua} = 2$ m/s² là **chọn**.

Tốc độ trần của xe quay đầu trên quãng còn lại, dùng khi tính thời gian ở mục 7:

$$v_m = \min\Big\{v_{mm},\ \frac{40}{3{,}6},\ \min_{x'} v_{cua}(x')\Big\} \tag{14}$$

với $x'$ chạy trên phần đường từ vị trí hiện tại tới cuối connector.

![Hình 4](hinh_quay_dau/hinh04_toc_do.png)

*Hình 4. Connector xe máy NE, $k = 0$: giới hạn tốc độ (xanh) giảm dần trước cua, nằm phẳng ở $\sqrt{3R}$ trên nửa vòng tròn, rồi tăng lại trên đoạn ra. Đường cam là tốc độ thực của một xe máy quay đầu trong mô phỏng.*

### 3.2. Bám xe: IDM

$$\dot v = \alpha\left[1 - \Big(\frac{v}{v_0'}\Big)^4 - \Big(\frac{s^*}{d_{xe}}\Big)^2\right] \tag{15}$$

$$s^* = s_0 + \max\!\Big(0,\ vT_h + \frac{v\,\Delta v}{2\sqrt{\alpha b}}\Big),\qquad v_0' = \min\big(v_{mm},\ v_{đ},\ v_{cua}\big) \tag{16}$$

trong đó $d_{xe}$ là khoảng cách tới xe dẫn (hoặc tới điểm dừng coi như vật cản đứng yên), $s^*$ là khoảng cách mong muốn, $v_0'$ là tốc độ tự do hiệu dụng, $\Delta v$ là tốc độ của xe này trừ tốc độ xe dẫn, $v_{đ}$ là 40 km/h trong nút và 60 km/h ngoài nút; các hằng số $\alpha$, $b$, $s_0$, $T_h$ theo mục 1.2. Gia tốc không nhỏ hơn $-b_{max} = -7{,}5$ m/s² (mô phỏng không cho phanh gấp hơn). Khi có nhiều ràng buộc (xe dẫn, điểm dừng của đàm phán, điểm dừng ở vạch khi đèn không xanh) thì lấy gia tốc nhỏ nhất.

Các tham số IDM là giá trị kỹ thuật ban đầu của mô hình (**chọn**, chưa hiệu chỉnh); kích thước xe và tốc độ mong muốn ở bảng 14.1.

### 3.3. Dịch ngang

Mọi xe (không riêng xe quay đầu) dịch ngang khi đổi làn, lách (mục 12.3) và né (mục 12.2). Độ lệch ngang theo tiến độ $\sigma \in [0, 1]$ là đường Bezier bậc ba:

$$y = y_0 + \Delta y\,B(\sigma),\qquad B(\sigma) = 3\sigma^2 - 2\sigma^3 \tag{17}$$

trong đó $y_0$ là độ lệch lúc bắt đầu, $\Delta y$ là độ dịch tổng. Tiến độ tăng theo **thời gian**, không gắn với quãng đi tới (xe đang đứng vẫn dịch tiếp):

$$\sigma(t + \Delta t) = \min\!\Big(1,\ \sigma(t) + \rho(v)\,\frac{\Delta t}{T_{lat}}\Big) \tag{18}$$

$$T_{lat} = \max\!\Big(0{,}4,\ c_T\sqrt{3\max(0{,}4,\ |\Delta y|)}\Big) \tag{19}$$

$$\rho(v) = \max\!\Big(0{,}25,\ \min\big(1,\ v/v_{min,l}\big)\Big) \tag{20}$$

trong đó $c_T = 0{,}6$ (xe máy), $1{,}0$ (ô tô), $1{,}3$ (xe nặng); $v_{min,l} = 3$ m/s khi đổi làn và $1{,}5$ m/s ở các trường hợp khác. Nhập hành lang bắt buộc thì $\rho = 1$. Tick nào dịch ngang sẽ làm thân đè lên xe khác thì không dịch.

Các hằng số $c_T$, $v_{min,l}$ và mức tối thiểu 25 % là **giả định** (đường Bezier theo Naseri và cs. 2017; $c_T$ ứng với gia tốc ngang khoảng 2 m/s²); chưa hiệu chỉnh. Mô hình có sẵn cơ chế gắn dịch ngang với quãng đi tới (xe đứng yên không trượt ngang) nhưng cơ chế này đang tắt (`LATERAL_FORWARD_TIE = False`), nên (18) là luật đang dùng.

---

## 4. Chọn hướng và làn ra

### 4.1. Chia hướng

Mỗi xe sinh ra rút một số $\xi_d \sim \mathcal U[0, 1)$:

$$\text{hướng}(\xi_d) = \begin{cases} \text{trái} & \xi_d < p_L \\ \text{phải} & \xi_d < p_L + p_R \\ \text{quay đầu} & \xi_d < p_L + p_R + p_U \\ \text{thẳng} & \text{còn lại}\end{cases} \tag{21}$$

với $p_L = 0{,}20$, $p_R = 0{,}20$, $p_U = 0{,}2/3 \approx 0{,}067$ (một phần ba tỷ lệ rẽ trái), nên đi thẳng 0,533. Dải quay đầu được cắt từ phần đi thẳng của cùng lần rút, nên với $p_U = 0$ dòng xe sinh ra trùng từng dòng với mô hình ba hướng. Cả $p_U$ lẫn các tỷ lệ khác là **giả định**, chưa có số đếm tại nút này (cần video).

Xe nặng rút trúng "quay đầu" được chuyển sang **rẽ trái** (mục 2.6). Tỷ lệ xe thực sự quay đầu là $p_U(1 - p_H) = 6{,}47$ %. Dải quay đầu là $[0{,}40;\ 0{,}467)$, nằm ngay sau rẽ phải; khi $p_U = 0$ dải này rỗng.

### 4.2. Phân phối làn ra

Tiện ích của làn ra $e \in E_{a,c}$ (công thức 6) là $\mu_e = -\beta_e\,(e - e_{min}) + \varepsilon$, với $\varepsilon$ là nhiễu Gumbel độc lập. Đó là logit đa thức, cũng là phân phối hình học cụt với $q = \exp(-\beta_e)$:

$$P(e) = \frac{q^{\,e - e_{min}}}{\sum_{e' \in E_{a,c}} q^{\,e' - e_{min}}},\qquad \beta_e = -\ln q,\ \ q \in [0, 1] \tag{22}$$

trong đó $q = 0$: luôn làn gần nhất; $q = 1$: phân phối đều; mặc định $q = 0{,}5$ cho cả xe máy và ô tô. Với 4 lựa chọn, $P = 53 / 27 / 13 / 7$ %; với 2 lựa chọn (ô tô ở NW), $P = 67 / 33$ %.

Làn ra được rút **một lần** lúc sinh xe, bằng bộ sinh số riêng (mỗi xe quay đầu một lần rút, kể cả khi chỉ có một lựa chọn). Vì vậy đổi $q$ không làm đổi dòng xe (thời điểm đến, hướng, loại, tốc độ). $q$ là **giả định** (cần video); xác suất không phụ thuộc tình trạng các làn ra lúc xe tới nút.

### 4.3. Sublane vào

Sau khi có $e$, sublane xuất phát $j$ là nhỏ nhất thoả (4) (xe máy $j = 0$), và $k = e - j$. Xe được đặt ngay ở sublane vào:

$$\ell_{vào} = n_{in} - N_s - j \tag{23}$$

(đếm từ bên phải) và giữ sublane đó trên đường vào, không đổi sang làn khác để vào hành lang quay đầu.

### 4.4. Số ngẫu nhiên cá nhân $U_i$

Mỗi xe $i$ có một số cố định, dùng cho câu "dám đi" ở mục 8:

$$U_i = \frac{\mathrm{splitmix64}(\text{hạt giống},\ \text{mã xe})}{2^{64}} \in [0, 1) \tag{24}$$

trong đó splitmix64 là hàm băm 64 bit: $z \leftarrow x + \mathtt{0x9E3779B97F4A7C15}$; $z \leftarrow (z \oplus (z \gg 30)) \cdot \mathtt{0xBF58476D1CE4E5B9}$; $z \leftarrow (z \oplus (z \gg 27)) \cdot \mathtt{0x94D049BB133111EB}$; kết quả $z \oplus (z \gg 31)$ (mọi phép nhân modulo $2^{64}$), $x = (\text{hạt giống} \times \mathtt{0x9E3779B97F4A7C15} + \text{mã xe}) \bmod 2^{64}$. Yêu cầu duy nhất với hàm băm: hai mã xe liên tiếp cho $U_i$ không tương quan (đo với splitmix64: $|r| < 0{,}02$; với crc32, hai mã liên tiếp cho tương quan 0,3 đến 0,9 nên không dùng). $U_i$ cố định suốt đời xe vì người lái có sẵn ngưỡng của riêng mình (mục 8.3).

---

### 4.5. Làn đích động và ôm cua rộng (cài 04/12/2026, công tắc `uturn_retarget`, mặc định tắt)

*Trạng thái.* Đã cài đủ: 8 connector ôm cua hẹp 2 sublane (`{arm}_{arm}_k{k}_s{Δ}`, thuộc tính `swing`, `j0`), bậc thang lựa chọn theo làn xuất phát, đổi làn đích ở chỗ chờ 1, lách về làn muốn ở giai đoạn 3. Bật lên thì kết quả kém hơn bước 1 ở mọi seed đã đo (seed 1: số xe qua nút 4.528 còn 3.972, đứng ở vạch lâu nhất 59 s thành 323 s). Lý do: đường ôm cua đi chung hành lang rẽ trái 18–24 m nên luật đoạn (11.3) thành luật cả đường; xe đổi đường xong đứng ở đầu connector nhường xe rẽ trái. Phần này sẽ được thay bằng mô hình động học (mục 0).

Mỗi xe quay đầu có hai làn:

- **Làn muốn** $e^*$: rút lúc sinh xe như ở mục 4.2. Đây là làn xe muốn đi sau khi quay xong.
- **Làn đích** $\hat e$: làn xe nhắm tới trong lúc quay. Ban đầu $\hat e = e^*$.

**Dịch làn đích khi bị tắc.** Khi cả hai điều kiện sau đúng, $\hat e$ lùi một bậc về phía dải phân cách, sang làn ra khả thi gần nhất kế tiếp, rồi bộ đếm bắt đầu lại:

- xe đứng ở chỗ chờ 1 (mục 11.3) lúc đèn xanh;
- xe bị chặn quá $t_d = 2$ s.

$\hat e$ không lùi quá làn ra gần nhất. Xe chỉ đổi làn đích khi chưa vào connector; đã vào cung thì làn đích chốt lại.

Ra gần dải phân cách giúp ba việc:

- đường ngắn hơn;
- cắt qua ít làn đi thẳng hơn;
- tránh chỗ xe rẽ phải nhập vào các làn sát lề.

**Ôm cua rộng (ô tô).** Một vòng quay 180° chỉ đánh lái một phía, với bán kính $\ge R_P$, chiếm bề ngang ít nhất $2R_P$, dù đường có tròn đều hay không:

$$\Delta = \int_0^{\pi} R(\theta)\sin\theta\, d\theta \ \ge\ R_P \int_0^{\pi} \sin\theta\, d\theta = 2R_P$$

Vì vậy, muốn ra gần dải phân cách hơn thì vòng quay phải **bắt đầu xa dải phân cách hơn**.

Ô tô vẫn đứng ở **làn cũ** $j_0$ (đúng luật quay đầu từ làn trái) và **mở cua sang phải trong nút**. Qua vạch, xe đi thẳng một đoạn $d$, vừa đi vừa lệch sang phải $\Delta$ sublane theo đường cong chữ S, rồi quay trái theo cung của connector $k$ ở sublane $j' = j_0 + \Delta$. Xe ra ở làn $e = j' + k$.

Đoạn S lệch $\Delta W$ theo $B(\sigma)$ của (17) có độ cong lớn nhất $6\Delta W/d^2$. Để độ cong này không vượt $1/R_P$:

$$d \ \ge\ \sqrt{6\,\Delta W R_P} \tag{22a}$$

Như vậy $d \ge 6{,}4$ m khi $\Delta = 1$ và $d \ge 9{,}0$ m khi $\Delta = 2$. Vì đoạn S chiếm chỗ đó, cung quay nằm sâu hơn vào nút một đoạn $d$ so với connector thường.

Ô tô mở cua tối đa $\Delta \le 2$. Từ làn cũ $j_0 = 2$:

| Nhánh | Làn ra hiện có, $e$ $(j, k)$ | Thêm khi mở cua | $R$ |
| --- | --- | --- | --- |
| SE | 6 (2, 4) | 5 ($\Delta = 1$, $k = 2$); 4 ($\Delta = 2$, $k = 0$) | 6,5 m |
| NW | 6 (2, 4); 7 (1, 6) | 5 ($\Delta = 1$, $k = 2$); 4 ($\Delta = 2$, $k = 0$) | 6,55 m |
| NE, SW | 2 đến 5 | xe ở $j_0 = 0$ ra được làn 2 ($\Delta = 1$, $k = 1$); không có làn nào dưới 2 | |

Mỗi cặp $(k, \Delta)$ là một connector riêng, `{nhánh}_{nhánh}_k{k}_s{Δ}`. Đổi làn đích **không bao giờ đổi làn xuất phát**: xe vẫn đứng nguyên ở vạch, chỉ đổi connector sẽ đi.

Lúc lệch phải, thân xe cắt ngang trước xe cùng nhánh ở làn kế bên. Các cặp này là vùng xung đột bình thường, và xe quay đầu nhường như một luồng phụ.

Xe máy không có bán kính tối thiểu, nên chỉ cần đổi sang connector có $k$ nhỏ hơn, vẫn $j = 0$, không mở cua.

**Giai đoạn 3.** Quay xong, xe đi theo làn bình thường trên đường ra và lách dần về làn muốn $e^*$ bằng luật đổi làn chung, không ép.

**Chưa thiết kế:**

- lách dần ra ngoài ngay trên cung;
- mở cua quá 2 sublane.

## 5. Luồng hành trình

### 5.1. Bảng trạng thái

Một xe quay đầu đi qua các trạng thái sau. Xe máy, ô tô cùng máy trạng thái; khác nhau ở các thông số (bảng 14.1) và ở lách ngang (xe máy lách ra ngoài khi chờ, S6). Xe nặng không vào máy trạng thái này: ở S0 nó được chuyển sang rẽ trái.

**Bảng 5.1.**

| Trạng thái | Điều kiện vào | Xe làm gì | Chuyển sang khi nào |
| --- | --- | --- | --- |
| **S0 Sinh xe** | mỗi tick, mỗi nhánh, xác suất $\lambda\Delta t$ ($\lambda$ lưu lượng một nhánh) | rút hướng (21), loại xe, tốc độ mong muốn $v_{mm}$; nếu quay đầu và là xe nặng thì thành rẽ trái; nếu không thì rút làn ra $e$ (22), tính $j$, $k$, rút $U_i$ (24); đặt ở đầu đường vào, sublane $\ell_{vào}$ (23), tốc độ vào $\min(v_{mm}, 60/3{,}6)$ hạ theo xe phía trước | S1 |
| **S1 Đường vào** | sau S0 | chạy theo IDM (15), bám xe dẫn cùng sublane; trần tốc độ có lan ngược từ cua (13) trong 60 m cuối | S2 khi đèn buộc dừng hoặc chưa được vào nút; S3 khi đèn xanh (hoặc vàng mà không dừng nổi) và được cấp phép vào |
| **S2 Chờ ở vạch** | đèn đỏ; đèn vàng và xe dừng kịp; hết xanh đếm ngược và xe không kịp qua vạch; hoặc chưa được cấp phép (mục 5.2) | dừng trước vạch, xếp hàng sau xe dẫn (xe máy có thể dịch ngang trong hàng chờ để lấp chỗ trống) | S3 khi đèn xanh và được cấp phép vào nút |
| **S3 Trước điểm quyết định** | được vào nút; còn cách $Z_1$ hơn $d_q$ (công thức 45), hoặc danh sách đối thủ rỗng | chạy tiếp theo IDM; với đối thủ luồng chính áp **luật tiếp cận** (mục 11.2): chưa quyết, trừ khi buộc phải dừng sớm | S4 khi $a_{in,1} - x \le d_q$; S5 nếu danh sách đối thủ rỗng; S8 nếu đèn hết xanh khi đã ở trong nút |
| **S4 Quyết định** | $a_{in,1} - x \le d_q$, $\kappa = 0$, đèn xanh | mỗi tick hỏi ba câu: dám đi (mục 8), đi được (mục 9), có vướng luồng khác không (mục 10); lập lại từ đầu mỗi tick | S5 nếu được đi (biểu thức 49) hoặc không còn dừng kịp; S6 nếu chưa được đi và còn dừng kịp |
| **S5 Đi** | S4 trả lời "đi" | nhận mọi vùng phía trước; IDM; vẫn hỏi lại mỗi tick | S6 nếu mất quyền đi và còn dừng kịp; S7 khi thoả điều kiện cam kết (51); S8 nếu đèn hết xanh khi xe đã ở trong nút |
| **S6 Chờ** | S4 hoặc S5 trả lời "chờ" | dừng trước $Z_1$ tại điểm chờ $x_w$ (46); thời gian chờ $w$ tích luỹ; xe máy có thể lách ngang ra ngoài (mục 12.3); hỏi lại mỗi tick | S5 khi được đi; S8 nếu đèn hết xanh (xe đang đứng trong nút); S10 nếu đứng yên quá $t_{jam}$ |
| **S7 Cam kết** | $\kappa = 1$ do (51) | không hỏi lại câu nào, không quay lại nhường luồng phụ; chỉ nhường theo mục 10.2 | S9 khi đầu xe qua cuối connector; S10 nếu đứng yên quá $t_{jam}$ |
| **S8 Sót pha** | nhánh hết xanh (đỏ hẳn) mà xe còn trong nút | coi như đã cam kết ($\kappa = 1$); đi tiếp với quyền ưu tiên của xe sót pha trước (mục 10.3, 12.6) | S9 |
| **S9 Đường ra** | đầu xe qua cuối connector | chạy theo IDM trên đường ra, ở sublane $\ell_{ra}$ (7) | rời mạng khi tới cuối đường ra |
| **S10 Gỡ khẩn cấp** | đứng yên trên connector quá $t_{jam} = 120$ s | bị gỡ khỏi mô phỏng (lưới an toàn, đếm vào `jam_removed`) | kết thúc |

### 5.2. Cấp phép vào nút

Xe ở S1 hoặc S2 chỉ qua vạch khi cả bốn điều kiện sau đúng:

1. Đèn cho phép: xanh; hoặc vàng mà xe "không dừng nổi"; hoặc xe đã qua vạch.
   - **Vàng:** xe phải dừng trước vạch trừ khi không dừng nổi. Xe không dừng nổi khi $v\,t_{pu} + v^2/(2b_{dừng}) > d_v$, với $t_{pu} = 1{,}0$ s thời gian phản ứng phanh, $b_{dừng} = 6$ m/s² cho xe máy và ô tô (xe nặng nhân thêm $\min(1, b/3)$) và $d_v$ là khoảng cách tới điểm dừng ở vạch.
   - **Đếm ngược xanh:** trong 7 giây cuối của pha xanh, xe không kịp qua vạch có thể tự dừng, theo logit của Chiou và Chang (2010).
2. Đường ra còn chỗ cho cả thân xe cộng khoảng đệm.
3. Xe không phải nhường một xe sót pha trước (mục 10.3): nếu phải nhường thì xe chờ ở vạch, không chờ giữa nút.
4. Điểm dừng do đàm phán đặt (nếu có) cách vạch hơn 0,2 m, để xe còn nhích vào nút chờ.

Xe đã được phép thì có thể qua vạch rồi đứng chờ trong nút (S6) hoặc đi tiếp.

### 5.3. Sơ đồ

```text
S0 SINH XE
   rút hướng, loại, v_mm; quay đầu: rút làn ra e, tính j, k, U_i, đặt ở sublane l_vào
   (xe nặng: đổi thành rẽ trái, ra khỏi sơ đồ này)
   |
   v
S1 ĐƯỜNG VÀO (IDM, bám xe)
   |   đèn đỏ / vàng dừng / đếm ngược dừng / chưa cấp phép
   +-------------------------------------> S2 CHỜ Ở VẠCH (hàng chờ)
   |                                            |
   |   xanh + cấp phép  <-----------------------+  khi xanh + cấp phép
   v
S3 TRƯỚC ĐIỂM QUYẾT ĐỊNH (chạy tiếp, luật tiếp cận)
   |  danh sách đối thủ rỗng ---------------------------------> S5
   |  a_in,1 - x <= d_q
   v
S4 QUYẾT ĐỊNH (mỗi tick: dám đi? đi được? vướng luồng khác?)
   |  GO hoặc KDK ------------------> S5 ĐI (nhận mọi vùng, hỏi lại mỗi tick)
   |  chưa được, còn dừng kịp ----+      |  mất quyền đi và còn dừng kịp
   v                              |      v
S6 CHỜ trước Z_1 (tại x_w) <------+------+
   hỏi lại mỗi tick; GO hoặc KDK -> S5

S5 --- điều kiện cam kết (51) ---> S7 CAM KẾT (kappa = 1, không hỏi lại)

S3, S4, S5, S6: hết xanh khi xe đã ở trong nút ---> S8 SÓT PHA (kappa = 1, quyền xe sót)

S7 hoặc S8: đầu xe qua cuối connector ---> S9 ĐƯỜNG RA (IDM, sublane l_ra) ---> rời mạng

S6 hoặc S7: đứng yên quá 120 s trên connector ---> S10 GỠ KHẨN CẤP
```

Ghi chú về ba loại xe:

- **Xe máy:** $j = 0$, ra làn $e = 0$ đến 3, không có bán kính quay tối thiểu. Khi chờ trong nút (S6) và bị một xung đột giữ ở cự ly ≤ 6 m thì được lách ra ngoài 1 hoặc 2 sublane (mục 12.3).
- **Ô tô:** $j \in \{0, 1, 2\}$ tuỳ làn ra, $R \ge 6{,}4$ m, không lách ngang trong nút. Cắt các đường cùng nhánh xuất phát ở sublane nhỏ hơn $j$ (mục 2.7).
- **Xe nặng:** không quay đầu; thành xe rẽ trái ở S0 và theo luật của xe rẽ trái.

---

## 6. Đối thủ

Đối thủ của xe quay đầu $u$ là xe $f$ có đường chung vùng với $u$ (mục 2.9). Mỗi $f$ thuộc một nhóm; nhóm quyết định luật áp dụng.

**Bảng 6.1.**

| Nhóm | Nhận biết | Luật áp dụng | Mục |
| --- | --- | --- | --- |
| **A. Cùng connector** | cùng connector với $u$ | bám xe (IDM). Qua mối nối ở vạch dừng, xe phía sau dừng sau đuôi xe dẫn cách $s_g$ | 3.2 |
| **B. Cùng nhánh, hai đường tách nhau** | vùng kiểu `diverge` | bám xe: dừng sau đuôi xe dẫn cách $s_g$ cho tới khi hai đường tách xong; xe nằm cạnh nhau ở khoảng ngang đủ lớn thì không phải bám | 12.4 |
| **C. Luồng chính** | nhánh của $f$ đang xanh, $f$ không phải luồng phụ, chưa cam kết. Chủ yếu là **xe đi thẳng đối diện**; còn xe đi thẳng cùng nhánh khi $u$ là ô tô cắt chúng (mục 2.7) | câu "dám đi" và "đi được" | 7, 8, 9 |
| **D. Luồng chính không tới** | $f$ bị kẹt sau xe dẫn của nó, hoặc đang đứng ($v < 0{,}5$ m/s) vì xe thứ ba giữ | không tính vào khe | 7.4 |
| **E. Luồng chính bị giữ lâu** | $f$ đã đứng nhường $\ge t_{rc}$ (xe máy 2 s, ô tô 3 s) | $u$ phải nhường lại lượt cho $f$ | 8.5 |
| **F. Luồng phụ, xe đã cam kết** | $f$ rẽ trái, rẽ phải, hoặc xe quay đầu khác đã vào; hoặc $f$ đã cam kết | nhường, trừ khi đi sau được hoặc đi trước đủ khe | 10 |
| **G. Xe sót pha trước** | $f$ còn trong nút, nhánh của $f$ đã đỏ | luồn qua khi đủ khe, không thì chờ | 10.3 |

**Cùng nhánh.** Với $f$ cùng nhánh, chỉ xét vùng **cắt ngang** (`cross`), và vùng **nhập** (`merge`) giữa hai xe quay đầu khác connector (hai xe cùng ra một sublane vì bám xe không với tới qua hai connector). Vùng tách làn chỉ dựa vào bám xe. Hai xe cùng nhánh mà không có xe nào quay đầu thì chỉ bám xe.

**Hai xe quay đầu ở hai nhánh khác nhau** không có vùng chung, nên không xét nhau.

---

## 7. Thời gian và khe

Các mốc thời gian là ước lượng "nếu cả hai xe giữ cách chạy hiện tại". Mọi vị trí đo dọc đường tâm của từng xe ($x$ là toạ độ đầu xe, đuôi ở $x - L$).

### 7.1. Hàm thời gian đi một quãng

Thời gian đi quãng $d$, xuất phát với tốc độ $v_b$, tăng tốc đều với gia tốc $\alpha'$ cho tới trần $v_m$ rồi giữ nguyên:

$$\mathcal T(d;\ v_b, \alpha', v_m) = \begin{cases} 0 & d \le 0 \\[0.5ex] \dfrac{d}{\max(v_b,\,0{,}1)} & \alpha' \approx 0\ \text{hoặc}\ v_b \ge v_m \\[1.5ex] \dfrac{-v_b + \sqrt{v_b^2 + 2\alpha' d}}{\alpha'} & d \le d_{acc} \\[1.5ex] \dfrac{v_m - v_b}{\alpha'} + \dfrac{d - d_{acc}}{v_m} & d > d_{acc}\end{cases},\qquad d_{acc} = \frac{v_m^2 - v_b^2}{2\alpha'} \tag{25}$$

trong đó $v_b \ge 0$, $v_m$ lấy không nhỏ hơn $\max(v_b, 0{,}1)$ m/s; $\alpha'$ là gia tốc dùng trong lần tính này.

### 7.2. Lúc của tôi, $t_u$

**Quãng đường thật.** Toạ độ $x$ đo theo mép trái $\Gamma$, còn xe chạy trên cung bán kính lớn hơn. Gọi $\chi(x)$ là số mét xe thật sự đi cho mỗi mét toạ độ (trên cung xấp xỉ $R/r$; trên đường thẳng và trước vạch dừng bằng 1; code chặn trong $[0{,}5;\ 16]$, trước 04/12/2026 là $[0{,}5;\ 1{,}6]$). Quãng thật giữa hai toạ độ $x_1 < x_2$ là

$$\mathcal D(x_1, x_2) = \int_{x_1}^{x_2} \chi(x)\,dx$$

Phần thân nằm sau đầu xe đã là mét thật, nên cộng thẳng $L_u$. Ví dụ $\chi$ trên cung: xe máy NE 1,10 đến 1,13; xe máy SE, NW khoảng 1,4; ô tô NE 1,19 đến 1,47; ô tô SE bị chặn ở 1,6.

Xe quay đầu phải chạy chậm xuống tốc độ cua trước khi tới $M$, nên tốc độ xuất phát là $v_b = \min(v, v_m)$ với $v_m$ theo (14). Thời gian tính với **nửa** gia tốc, vì xe thật khởi hành chậm hơn tăng tốc đều (IDM giảm dần gia tốc, có trễ khởi hành):

$$t_u = \mathcal T\big(d_u;\ v_b,\ \tfrac{\alpha_u}{2},\ v_m\big),\qquad v_u = \min\!\Big\{v_m,\ \sqrt{v_b^2 + \alpha_u\,\mathcal D(x_u, s_M)}\Big\} \tag{26}$$

trong đó $d_u$ phụ thuộc quan hệ (mục 2.10) và $v_u$ là tốc độ của xe quay đầu khi tới $M$ (nếu $s_M \le x_u$ thì $v_u = v_b$):

| Quan hệ | Mốc của tôi | $d_u$ |
| --- | --- | --- |
| Cùng làn | đầu tôi tới $M$ | $\mathcal D(x_u, s_M)$ |
| Cắt | đuôi tôi ra khỏi vùng | $\mathcal D(x_u, a_{out}) + L_u$ |
| Quét qua | đuôi tôi qua $M$ | $\mathcal D(x_u, s_M) + L_u$ |
| Kề bên | bỏ qua | |

Kiểm bằng số: **đo** 69 lượt xe quay đầu xuất phát đứng yên trong mô phỏng (6 seed × 200 s), so thời gian thật tới $M$ với (26): lệch trung vị $-0{,}25$ s (công thức dài hơn thật một chút), 10 % lượt thật lâu hơn công thức quá 0,5 s (do bị xe khác cản).

### 7.3. Lúc của đối thủ, $t_f$

Gọi $b_{ref}$ là mốc trên đường của đối thủ: $b_M$ với **cùng làn**, $b_{in}$ với **cắt** và **quét qua**. Khoảng cách $d_f = \max(0,\ b_{ref} - x_f)$.

$$t_f = \begin{cases} d_f / v_f & v_f \ge 2\ \text{m/s} \\ \mathcal T(d_f;\ v_f,\ \alpha_f,\ v_{m,f}) & v_f < 2\ \text{m/s}\end{cases},\qquad v_{m,f} = \min\!\Big(v_{mm,f},\ \frac{40}{3{,}6}\Big) \tag{27}$$

trong đó nếu xe chạy từ 2 m/s trở lên thì lấy quãng đường chia tốc độ (giữ tốc độ); chậm hơn thì tính theo tăng tốc từ tốc độ hiện tại.

### 7.4. Khe dư

$$TG = t_f - t_u,\qquad TG_{min} = \min_{(z, f)}\ TG_{(z,f)} \tag{28}$$

Cực tiểu lấy trên mọi vùng và mọi đối thủ còn lại sau khi bỏ:

- vùng "kề bên";
- xe luồng chính "không tới" (nhóm D, mục 6);
- xe mà tôi **đi sau** được: nó rời vùng trước khi tôi tới, cộng khe bám $g_u$ (điều kiện (30) ở mục 7.5).

Mỗi sublane thực ra chỉ xe đầu tiên quyết định: trong một sublane không có vượt, xe đứng sau tới muộn hơn xe đầu. Với cắt và quét qua, xe đầu an toàn thì xe sau an toàn; với cùng làn, xe đầu nằm giữa tôi và xe sau, nên xe sau chỉ phải bám xe đầu.

**Đối thủ chạy chậm hoặc đứng yên:**

- Chạy dưới 2 m/s: $t_f$ tính theo tăng tốc từ tốc độ hiện tại (công thức 27).
- Đứng yên vì bị xe dẫn của nó giữ, hoặc vì một xe thứ ba giữ: nó không tới, bỏ khỏi khe (nhóm D).
- Đứng yên đã nhường lâu (đứng $\ge t_{rc}$): $u$ nhường lại lượt (mục 8.5).
- Đang nằm trong vùng và còn chạy: $u$ chỉ được đi sau nó, khi nó kịp rời vùng (điều kiện (30)); ngược lại chờ.

### 7.5. Mốc vào vùng và ra khỏi vùng, điều kiện đi sau và đi trước

Với mỗi vùng $Z$ ($a_{in}$, $a_{out}$ trên đường của tôi; $b_{in}$, $b_{out}$ trên đường của đối thủ) có bốn mốc. Thời gian tới đầu vùng dùng gia tốc đủ; thời gian rời cuối vùng dùng **nửa** gia tốc (ước lượng dè dặt về lúc thân đã ra hết):

$$\begin{aligned} t^{vào}_u &= \mathcal T(a_{in} - x_u;\ v_b, \alpha_u, v_m), & t^{ra}_u &= \mathcal T\big(a_{out} - (x_u - L_u);\ v_b, \tfrac{\alpha_u}{2}, v_m\big) \\ t^{vào}_f &= \mathcal T(b_{in} - x_f;\ v_f, \alpha_f, v_{m,f}), & t^{ra}_f &= \mathcal T\big(b_{out} - (x_f - L_f);\ v_f, \tfrac{\alpha_f}{2}, v_{m,f}\big) \end{aligned} \tag{29}$$

trong đó $v_b$ là tốc độ xuất phát: ở các luồng khác (mục 10) lấy $v_b = v$ (tốc độ hiện tại) với trần $\max(v_m, v)$, không ép xuống tốc độ cua, và quãng tính bằng toạ độ, chưa nhân $\chi$; ở công thức (26) lấy $v_b = \min(v, v_m)$ và quãng thật.

**Đi sau** $f$ (tôi tới vùng sau khi $f$ đã rời):

$$t^{ra}_f + g_u \le t^{vào}_u \tag{30}$$

**Đi trước** $f$ (tôi ra khỏi vùng trước khi $f$ tới):

$$t^{vào}_f \ge t^{ra}_u + \tau_u \tag{31}$$

trong đó $g_u = 0{,}3$ s (xe máy) hoặc $0{,}5$ s (ô tô), $\tau_u = 0{,}5$ s (xe máy) hoặc $1{,}0$ s (ô tô). Các giá trị này là **chọn** theo `jmTimegapMinor` của SUMO (1 s, hạ xuống cho xe hai bánh) và **giả định** cho khe bám; chưa hiệu chỉnh cho nút này.

---

## 8. Dám đi

"Dám đi" trả lời câu: với khe $TG_{min}$ này, người lái có chấp nhận đi không. Chỉ áp dụng cho đối thủ luồng chính (nhóm C).

### 8.1. Logit chấp nhận khe

$$V_{xm} = 2{,}449\,TG - 0{,}045\,EWT + 0{,}198\,MC1 - 2{,}257 \tag{32}$$

$$V_{ôtô} = 2{,}887\,TG + 0{,}127\,EWT + 0{,}165\,V_1 - 4{,}225 \tag{33}$$

$$P_c = \frac{1}{1 + \exp(-V_c)} \tag{34}$$

trong đó $TG = TG_{min}$ (s, công thức 28); $EWT$ là thời gian chờ hiệu dụng (s, công thức 35); $MC1$ là số xe máy trong nhóm quay đầu của xe (tính cả xe đó; nhóm là các xe cùng nhánh, cùng connector, xe liền nhau cách nhau không quá $g_{gr} = 4$ m); $V_1$ là tốc độ của xe (m/s); $c$ là loại xe. $V_c$ bị chặn trong $[-60, 60]$ khi tính.

Hệ số lấy từ Vu và Shimizu (2010), Bảng 1: **đo** tại Hà Nội cho xe **rẽ trái cắt ngang** dòng đi thẳng; ở đây áp cho xe quay đầu nhập dòng (**giả định**). Ngưỡng 50 % của $TG$ (khi $MC1 = 1$, $EWT = V_1 = 0$) là 0,84 s với xe máy và 1,46 s với ô tô.

### 8.2. Thời gian chờ hiệu dụng

$$EWT = \min\!\Big(40,\ w + t_f + \frac{L_2}{V_2}\Big) \tag{35}$$

trong đó $w$ là thời gian xe đã chờ (s; tăng $\Delta t$ mỗi tick khi $v < 1$ m/s, ngược lại giảm $2\Delta t$, không âm); $t_f$ là lúc tới của đối thủ cho $TG_{min}$ (công thức 27); $L_2$ là chiều dài đoàn xe đi thẳng chạy qua (các xe liên tiếp cách nhau không quá $g_{gr}$); $V_2$ là tốc độ đoàn, lấy tối thiểu 2 m/s; 40 s là chặn trên (phạm vi của bài gốc).

**$EWT$ được chốt** ở tick đầu tiên câu trả lời trở thành "đi" ($\mathrm{GO}$ đúng; $\mathrm{KDK}$ không tính) và giữ nguyên cho tới khi xe cam kết, hoặc xe đứng ($v < 0{,}1$ m/s), hoặc câu trả lời trở thành "chờ". $L_2$ đếm mọi xe đi thẳng cùng nhánh phía sau đối thủ, không phân biệt sublane. Lý do: nếu hai xe đi đúng dự đoán thì $t_f$ và $t_u$ cùng giảm 1 s mỗi giây nên $TG$ không đổi; chốt $EWT$ để $P_c$ không tự đổi theo $t_f$ giảm dần.

### 8.3. Số cá nhân $U_i$ và ngưỡng riêng

Xe $i$ đi khi:

$$U_i < P_c \iff V_c > \ln\frac{U_i}{1 - U_i} \tag{36}$$

$P_c$ là tỷ lệ người lái chấp nhận khe đó. Vì $U_i$ cố định (mục 4.4), mỗi người có sẵn một ngưỡng $TG$ của riêng mình. Giải (32) và (33) theo $TG$:

$$TG^*_c(U_i) = \frac{\ln\dfrac{U_i}{1 - U_i} - \beta_{EWT}\,EWT - \beta_{MC}\,MC1 - \beta_V\,V_1 - \beta_0}{\beta_{TG}} \tag{37}$$

trong đó các hệ số $\beta$ của loại xe $c$ theo bảng 14.2 (hệ số không dùng của mỗi loại bằng 0).

**Bảng 8.1.** Khe $TG$ tối thiểu theo người lái ($EWT = 5$ s, một xe, xuất phát đứng yên: $MC1 = 1$, $V_1 = 0$).

| | Người liều ($U_i = 0{,}1$) | Trung bình ($U_i = 0{,}5$) | Người thận trọng ($U_i = 0{,}9$) |
| --- | --- | --- | --- |
| Xe máy | 0,04 s | 0,93 s | 1,83 s |
| Ô tô | 0,48 s | 1,24 s | 2,00 s |

**Vì sao một số cho mỗi người:** nếu rút lại mỗi tick, khe có $P = 10$ % kéo dài 2 s (10 tick) sẽ được nhận với xác suất $1 - 0{,}9^{10} = 65$ %, trong khi người thật quyết một lần.

### 8.4. Đi theo xe dẫn của nhóm

Nếu xe quay đầu ngay phía trước, cùng nhánh, cùng kiểu quay đầu, mà khoảng cách từ đuôi nó tới đầu xe này không quá $g_{gr} = 4$ m, đang đi trước đối thủ $f$, thì xe sau được đi theo mà không cần tự qua câu "dám đi" với $f$. Nó **vẫn phải qua câu "đi được"** (mục 9).

### 8.5. Đòi lại lượt

Nếu một xe luồng chính $f$ đã đứng nhường ($v < 0{,}5$ m/s, bị giữ $w_h \ge t_{rc}$) thì xe quay đầu phải nhường lại lượt cho nó (chờ), không tính khe. $t_{rc} = 2$ s (xe máy), 3 s (ô tô): **chọn**.

---

## 9. Đi được

"Đi được" là sàn an toàn: dù người lái liều đến đâu, hoặc đã chờ lâu đến đâu, nếu xe đi thẳng phải phanh gấp quá mức thì xe quay đầu không được đi. Giả sử tôi đi ngay. Xe đi thẳng $f$ giữ tốc độ trong thời gian phản ứng $\tau_f$, rồi phanh đều. $b_{req}$ là mức phanh **nhỏ nhất** để $f$ không chạm tôi (còn lại khoảng hở $s_g$ của $f$). Điều kiện, với **mọi** đối thủ luồng chính còn phải xét:

$$b_{req} \le b_{safe} = 3\ \text{m/s}^2 \tag{38}$$

### 9.1. Các đại lượng

**Vật cản.** $b_{obs}$ là điểm trên đường của $f$ mà $f$ không được vượt qua:

- **cùng làn:** điểm gần $f$ hơn trong hai điểm: đầu vùng $b_{in}$ và vị trí đuôi tôi lúc đầu tôi ở $M$, tức $b_M - L_u$;
- **cắt** và **quét qua:** đầu vùng $b_{in}$.

**Khoảng cách tự do** của $f$ tới vật cản, đã trừ khoảng hở tối thiểu của nó:

$$D_f = b_{obs} - x_f - s_{g,f} \tag{39}$$

**Hiệu tốc độ** giữa $f$ (xe đi sau) và tôi (xe đi trước) khi tôi tới $M$:

$$\Delta v = v_f - v_u \tag{40}$$

trong đó $v_u$ theo (26). Với **cắt** và **quét qua**, sau $t_u$ tôi đã rời đi nên không còn ràng buộc: lấy $v_u = v_f$ (nên $\Delta v = 0$). $\tau_f = 0{,}5$ s nếu $f$ là xe máy, $1{,}0$ s nếu là ô tô: **giả định** (dùng lại `timegap`).

### 9.2. Các trường hợp của $b_{req}$

| Trường hợp | $b_{req}$ |
| --- | --- |
| Giữ nguyên tốc độ vẫn không chạm: $\Delta v \le 0$ và $v_f t_u \le D_f$ | 0 |
| $f$ chạm tốc độ của tôi **sau** lúc $t_u$ (tức $\tau_f + \Delta v/b^{[1]} \ge t_u$) | $b^{[1]} = \dfrac{\Delta v^2}{2\,(D_f - v_u t_u - \Delta v\,\tau_f)}$ (41) |
| $f$ phải giảm đủ **trước** lúc $t_u$ (đòi hỏi $t_u > \tau_f$) | $b^{[2]} = \dfrac{2\,(v_f t_u - D_f)}{(t_u - \tau_f)^2}$, và ít nhất $\dfrac{\Delta v}{t_u - \tau_f}$ nếu lúc đó $f$ còn nhanh hơn tôi (42) |
| $f$ phải **dừng hẳn** trước vật cản vì tới $t_u$ nó vẫn không được vượt qua (với $b^{[2]}$, tốc độ của nó lúc $t_u$ đã âm) | $b^{[3]} = \dfrac{v_f^2}{2\,(D_f - v_f\tau_f)}$ (43) |
| Không kịp phản ứng, hoặc không còn chỗ: mẫu số của $b^{[1]}$ hoặc $b^{[3]}$ không dương; hoặc $t_u \le \tau_f$ mà $v_f t_u > D_f$ | $\infty$ (không được đi) |

**Cách chọn**, xét lần lượt, dừng ở dòng đầu tiên cho kết quả:

1. $D_f < 0$: $b_{req} = \infty$.
2. $\Delta v > 0$: nếu $D_f - v_u t_u - \Delta v\,\tau_f > 0$ và $\tau_f + \Delta v / b^{[1]} \ge t_u$ thì $b_{req} = b^{[1]}$; nếu không, và $t_u \le \tau_f$, thì $b_{req} = \infty$.
3. $v_f t_u \le D_f$: $b_{req} = 0$ nếu $\Delta v \le 0$; ngược lại $b_{req} = \Delta v/(t_u - \tau_f)$.
4. $t_u \le \tau_f$: $b_{req} = \infty$.
5. $v' = v_f - b^{[2]}(t_u - \tau_f)$ là tốc độ của $f$ lúc $t_u$. Nếu $v' \ge 0$: $b_{req} = b^{[2]}$, hoặc $\max\{b^{[2]},\ \Delta v/(t_u - \tau_f)\}$ khi $v' > v_u$.
6. $v' < 0$ ($f$ phải dừng hẳn trước $t_u$): $b_{req} = b^{[3]}$ nếu $D_f > v_f\tau_f$, ngược lại $\infty$.

Nguồn gốc của $b^{[1]}$: sau $t_u$ vật cản (đuôi tôi) chạy với $v_u$; $f$ phanh đều $b$ sau $\tau_f$ sẽ đạt tốc độ $v_u$ lúc $\tau_f + \Delta v/b$; hai xe không chạm khi quãng $f$ đi được tới lúc đó không vượt $D_f + v_u(\tau_f + \Delta v/b - t_u)$, tức $\Delta v\tau_f + \Delta v^2/(2b) \le D_f - v_u t_u$. $b^{[2]}$ là điều kiện $v_f t_u - b(t_u - \tau_f)^2/2 \le D_f$. $b^{[3]}$ là $b$ nhỏ nhất để $f$ dừng trong $D_f - v_f\tau_f$.

Với **cắt** và **quét qua** ($\Delta v = 0$): $b_{req} = 0$ khi $v_f t_u \le D_f$, ngược lại dùng bước 4 đến 6.

### 9.3. Dừng kịp

Một xe còn dừng kịp trước một điểm khi quãng phanh không vượt chỗ còn trống:

$$CS(v;\ b', \text{room}) \iff \frac{v^2}{2\max(b', 0{,}1)} \le \max(0,\ \text{room}) + 0{,}05 \tag{44}$$

trong đó $b'$ là mức giảm tốc dùng, $\text{room}$ là khoảng từ đầu xe tới điểm dừng, đã trừ khoảng hở: $\text{room} = a_{in} - s_g - x$ (xe quay đầu) hoặc $b_{in} - s_{g,f} - x_f$ (đối thủ); 0,05 m là dung sai số. Mặc định $b' = b_e$ (phanh gấp); "dừng êm" dùng $b' = b$; "nhường xe đã cam kết" dùng $b' = 1{,}5\,b$.

$b_{safe} = 3$ m/s² là **chọn** (bằng mức phanh êm trong cấu hình).

---

## 10. Nhường các luồng khác

Với luồng phụ (nhóm F), xe đã cam kết và xe sót pha (nhóm G), xe quay đầu luôn là luồng phụ thấp nhất: nó không bao giờ có quyền ưu tiên (SUMO `NBRequest::setBlocking`; Luật 36/2024/QH15, Điều 15). Các luồng này **không** dùng logit và sàn $b_{req}$; chúng dùng mốc thời gian (29).

### 10.1. Luồng phụ và xe đã cam kết

Xe quay đầu $u$ chỉ vào vùng $Z$ chung với $f$ (luồng phụ hoặc xe đã cam kết) khi một trong ba điều kiện đúng:

1. $u$ đã ở trong vùng; hoặc
2. $u$ đi **sau** $f$: điều kiện (30); hoặc
3. $u$ đi **trước** $f$ đủ khe: điều kiện (31).

Ngoài ba trường hợp đó, $u$ chờ (nhãn `uturn_yield`). Nếu $f$ đang trong vùng và còn chạy thì $u$ chỉ được đi sau $f$; nếu $f$ đứng trong vùng thì $u$ chờ.

Xe quay đầu thứ hai cùng nhánh (khác connector, vùng cắt ngang hoặc nhập): ai tới vùng trước thì đi trước, tức $u$ đi khi $(t^{vào}_u, \text{mã}_u) < (t^{vào}_f, \text{mã}_f)$ và $f$ chưa ở trong vùng; ngược lại chờ.

### 10.2. Sau khi cam kết

Một xe đã cam kết không xét lại câu nào, không quay lại nhường luồng phụ. Khi một xe đã cam kết (gọi là xe C) và một xe chưa cam kết (xe N) gặp nhau ở vùng chung:

- nếu xe N tới vùng sau khi xe C đã rời (điều kiện (30), với khe bám $g_u$ theo loại của xe N): xe N đi sau, không cần làm gì;
- nếu không: xe C đi trước; xe N nhường nếu phanh được ($CS$ với $b' = 1{,}5\,b$ của xe N); nếu xe N không phanh được thì xe C nhường khi còn dừng được ($CS$ với $b' = 1{,}5\,b$ của xe C);
- hai xe cùng cam kết: xe cam kết trước đi trước.

### 10.3. Xe sót pha trước

Một xe của pha mới (xe P) gặp một xe sót (xe S: xe còn trong nút, nhánh của nó đã đỏ):

- nếu xe S đã ở trong một vùng chung: xe P chỉ được đi sau xe S, khi xe S còn chạy ($v \ge 0{,}5$ m/s) và rời mọi vùng chung trước khi xe P tới (điều kiện (30) trên mọi vùng); không thì chờ;
- nếu không: xe P luồn qua khi **đi sau** xe S trên mọi vùng (30), hoặc **đi trước** xe S trên mọi vùng (31; xe S bị kẹt không tới thì coi như đã thoả) và xe S còn dừng được trước mọi vùng ($CS$ với $b' = b_e$ của xe S); không thì chờ ở vạch (nhãn `clearing`).

Một xe pha mới không bao giờ đứng với thân nằm trong vùng mà xe sót còn phải đi qua; nó chờ ở vạch hoặc ở trước vùng đó. Luật này đúng cho cả xe quay đầu.

### 10.4. Xe không dừng kịp

Nếu $u$ phải chờ nhưng đã không còn dừng kịp trước vùng ($\neg CS(v_u;\ b_e,\ a_{in} - s_g - x_u)$) và ($f$ còn dừng kịp, hoặc $u$ tới vùng trước $f$: $t^{vào}_u < t^{vào}_f$), thì $u$ **đi**; $f$ phải nhường nếu còn phanh được. Nếu cả hai không dừng kịp thì xe nào tới vùng trước được đi trước (cạnh `cannot_stop`).

---

## 11. Quyết định và cam kết

### 11.1. Các điểm mốc

- **$Z_1$:** vùng đầu tiên phía trước trên đường đi (thân chưa vào), trong số mọi vùng có đối thủ, kể cả luồng phụ, xe không tới và xe mà tôi đi sau được; chỉ bỏ vùng kề bên. Điểm quyết định (45), điểm chờ (46), KDK (50) và $C_A$ (51) dùng cùng một $Z_1$: nếu bỏ bớt vùng đầu, xe sẽ chạy vào vùng đó rồi dừng giữa dòng, trái với luật đoạn (11.3). Khi xe còn dừng được trước hành lang rẽ trái, $Z_1$ không xa hơn đầu hành lang $h_0$.
- **Điểm quyết định:** xe phải quyết khi đầu xe cách $a_{in,1}$ không quá $d_q$, quãng phanh êm cộng khoảng hở tối thiểu cộng một biên:

$$d_q = \frac{v^2}{2\max(b,\,0{,}1)} + s_g + d_m \tag{45}$$

trong đó $v$ là tốc độ hiện tại, $b$ giảm tốc êm, $s_g$ khoảng hở tối thiểu khi đàm phán, $d_m = 2$ m (**chọn**).

- **Điểm chờ:** đầu xe dừng ở

$$x_w = a_{in,1} - s_g \tag{46}$$

### 11.2. Trước điểm quyết định: luật tiếp cận

Khi còn cách $Z_1$ hơn $d_q$ xe chưa quyết, cứ chạy tiếp. Riêng với đối thủ luồng chính $f$, xe chỉ được chạy tiếp nếu một trong hai điều kiện đúng; nếu không thì xe dừng ở điểm chờ $x_w$:

1. $TG \ge TG_{far} = 3$ s và $t^{vào}_f \ge t^{ra}_u + \tau_u$ (khe lớn, mọi người lái đều chấp nhận); hoặc
2. xe còn trên đường vào (chưa qua vạch dừng) và $f$ dừng kịp trước vùng với giảm tốc êm: $CS(v_f;\ b_f,\ b_{in} - s_{g,f} - x_f)$.

Điều kiện 2 nghĩa là: chưa quyết gì, không bắt $f$ phanh, xe tiếp tục hỏi lại ở tick sau. $TG_{far}$ là **chọn**.

### 11.3. Luật đoạn và lấn dòng

Từ 04/12/2026 (công tắc `uturn_creep`, mặc định bật). Ý chính: xe quay đầu **không được đứng chắn lối rẽ trái cùng nhánh**, nhưng **được đứng lấn vào dòng đi thẳng ngược chiều**.

**Hành lang rẽ trái.** Đó là mọi vùng giữa đường quay đầu và connector rẽ trái cùng nhánh, lấy trên mọi sublane, cả thân xe máy lẫn ô tô, dù lúc đó có xe rẽ trái hay không (cố định theo hình học). Trên đường quay đầu, hành lang chiếm đoạn $[h_0,\ \ell]$:

- $h_0$ là đầu vùng đầu tiên; ở nút này $h_0 = 0$, tức vạch dừng.
- $\ell$ (`left_end`) là cuối vùng cuối cùng.

**Chỗ được đứng chờ.** Chỉ có hai chỗ:

- **Chỗ chờ 1:** trước hành lang, đầu xe ở $h_0 - s_g$.
- **Chỗ chờ 2:** đuôi xe đã ra khỏi hành lang, tức đầu xe ở xa hơn

$$H_1 = \ell + L_u + m_h \tag{46a}$$

  với $L_u$ là chiều dài xe và $m_h = 0{,}3$ m (`uturn_hold_margin`).

Xe không bao giờ dừng với đầu xe nằm giữa $h_0$ và $H_1$, vì ở đó thân xe chắn xe rẽ trái.

**Đoạn.** Đó là mọi vùng phía trước có $a_{in} - s_g < H_1$, tức những vùng xe phải đi qua để tới chỗ chờ 2.

| Ô tô, connector | $\ell$ (m) | $H_1$ (m) |
| --- | --- | --- |
| SE k4, NW k4 | 6,8 | 11,6 |
| NW k6 | 8,0 | 12,8 |
| NE k1 / k3 / k4 / k5 | 8,5 / 8,9 / 9,5 / 9,9 | 13,3 / 13,7 / 14,3 / 14,7 |
| SW k1 / k3 / k4 / k5 | 9,5 / 9,9 / 10,5 / 10,9 | 14,3 / 14,7 / 15,3 / 15,7 |

Ở SE và NW, đường ô tô dài khoảng 13,5 m, nên đoạn gần như là cả đường.

Xe máy cũng có đoạn, vì đường của nó chung một vùng tách (`diverge`) với hành lang: 3,8–4,8 m ở SE và NW, 6,4–8,4 m ở NE và SW. Nếu một đường không có hành lang ($\ell$ không xác định), xe nhích từng vùng ngay từ đầu.

**Luật.** Mỗi tick, xe quay đầu chưa cam kết làm như sau:

1. **Trước hành lang, còn dừng được ở chỗ chờ 1:** xe chỉ đi khi nhận được **mọi vùng của đoạn**. Đây là all-or-nothing tới $H_1$, không phải tới cuối đường. Nếu không nhận được, xe chờ ở chỗ chờ 1.
2. **Đã quá chỗ chờ 1 (không dừng kịp trước hành lang):** xe không được đứng trong đoạn. Vì vậy, nếu một vùng của đoạn bị một xe đi thẳng luồng chính chặn, xe quay đầu vẫn đi khi xe đó phanh được với $0{,}6\,b_{max,f}$, hoặc khi xe quay đầu tới vùng trước. Với các đối thủ khác, xe xét như cũ.
3. **Vùng sau $H_1$:** xe nhận từng vùng một, như xe rẽ trái, và dừng trước vùng đầu tiên bị chặn. Khi đó đuôi xe đã ra khỏi hành lang và đầu xe lấn vào dòng ngược chiều ("lấn dòng"). Xe đi thẳng bị chặn thì dừng hoặc né (mục 12.1, 12.2).
4. **Giữ quyền:** vùng của đoạn mà xe cố ý đứng trong thì không bị rút lại (bỏ qua `claim_clear_check` và việc rút khi kẹt), vì đứng ở đó là mục đích.

**Lấn dòng khi chờ lâu.** Khi cả năm điều kiện sau cùng đúng, xe quay đầu được ép xe đi thẳng:

- xe quay đầu đứng ở chỗ chờ 1;
- đèn nhánh đang xanh;
- xe đã bị giữ ít nhất $t_{nh} = 3$ s (`uturn_force_after`, đếm bằng `hold_time`);
- xe đi thẳng luồng chính chặn một vùng của đoạn chỉ vì khe (mode `gap` hoặc `unsafe`);
- xe đi thẳng đó chưa ở trong vùng và còn phanh được với $0{,}6\,b_{max,f}$.

Khi đó cặp này được tính là "ép" (`forced`): xe quay đầu đi, xe đi thẳng nhận điểm dừng. Luật này giống luật ép của xe rẽ trái (`logit_force_decel_share`).

Xe quay đầu không bao giờ ép xe rẽ trái cùng nhánh, luồng phụ khác, xe đã cam kết hay xe sót pha.

**Luật cũ** (`uturn_creep = False`, kết quả giống hệt trước 04/12/2026): xe chỉ đi khi nhận được **mọi** vùng tới cuối đường (luật cả đường). Từ 02/12/2026, ô tô quay ra làn ngoài còn phải chờ trước vạch dừng (`uturn_wait_line`). Trong kịch bản UI, luật này làm ô tô đứng ở vạch tới 306 s và hàng chờ phía dải phân cách dài tới 250 m. Lý do ban đầu của luật cả đường là để xe không đứng giữa dòng và khoá nút. Luật đoạn giữ lý do đó cho hành lang rẽ trái, nhưng cho xe đứng lấn vào dòng đi thẳng.

Xe được xét lại **từ đầu ở mỗi tick**: không nhớ khe đã nhận ở tick trước (chỉ $EWT$ được chốt, mục 8.2, và $U_i$ cố định). Xe quay đầu được xét **sau mọi luồng phụ khác** trong lượt xét luồng phụ; không có luồng phụ nào phải chờ một xe quay đầu chưa cam kết.

**Nhích và xin làn** (05/12/2026, công tắc `uturn_creep_claim`, chỉ có tác dụng khi `uturn_creep` bật). Bản đầu ở ngay dưới đây; bản sửa (vòng 3–4) ở đoạn "Bản gộp" cuối mục này. Bản sửa là **mặc định từ 05/12/2026**.

Vì sao cần: trên observer (seed 1), ô tô #215 quay đầu ở SE (`SE_SE_k4`) đứng trước vạch 276 s, 35 xe kẹt sau nó. Nó chờ chủ yếu xe rẽ phải từ SW (đa số rẽ phải lúc đỏ) nhập vào làn sát lề của SE_out. Đó đúng là chỗ ô tô phải ra ($e = 6$ vì $R_P = 6{,}4$ m). Đường quay đầu ở SE chỉ dài khoảng 13,5 m: vùng rẽ trái của NE bắt đầu ở 5,8 m, vùng đi thẳng của NW ở 7,7 m, vùng nhập của xe rẽ phải từ SW ở 9,2 m, trong khi $H_1 = 11{,}6$ m. Vì vậy cả đường là một đoạn, và luật đoạn giữ xe ở vạch.

Luật, áp dụng khi đèn nhánh đang xanh thật (không vàng, không đỏ toàn phần) hoặc khi xe đã qua vạch:

1. **Bỏ đoạn all-or-nothing.** Xe nhận từng vùng một trên cả đường. Gặp vùng bị chặn, xe tiến tới $a_{in} - s_g$ của vùng đó, không đứng ở vạch. Hành lang rẽ trái là **động**: xe chỉ vào vùng rẽ trái khi vùng đó đang trống. Xe không bao giờ xin xe rẽ trái, nhưng đã đứng trong vùng thì xe rẽ trái tới sau phải chờ nó.
2. **Xin làn** (theo kiểu nhập làn hợp tác của Hidas 2005). Khi đầu xe cách vùng bị chặn không quá $d_{xin} = 2$ m (`uturn_claim_distance`), vùng đó thành "ép" (`forced`) nếu cả ba điều sau đúng:
   - xe kia là xe đi thẳng luồng chính bị chặn chỉ vì khe (`gap`, `unsafe`), hoặc xe rẽ phải chưa cam kết;
   - xe kia chưa ở trong vùng;
   - xe kia còn phanh được với $0{,}6\,b_{max,f}$.

   Khoảng cách tính tới đầu chuỗi vùng chồng nhau (`_claim_origin`), không tính tới $a_{in}$ của từng vùng: đo tới $a_{in}$ thì `claim_clear_check` giữ #215 cách vùng nhập 2,9 m và nó đứng 32 s. Không chờ 3 s như luật ép cũ: chính việc nhích là lời xin. Xe không bao giờ xin: xe rẽ trái, xe sót pha, xe đã cam kết, luồng phụ khác, xe không phanh kịp.
3. **Tốc độ nhích.** Khi còn vùng phía trước bị chặn, hoặc chỉ đi được nhờ xin trong tick này, tốc độ xe bị chặn ở $v_{cr} = 1$ m/s (`uturn_creep_speed`, đặt qua `creep_caps` và `_creep_caps` của bộ mô phỏng). Đường trống thì xe chạy bình thường.
4. **Giữ nút trống.** `clearing_holds` của xe quay đầu chỉ đóng xe trên cùng connector, nên không chặn xe đi thẳng phía sau nó. Không cần sửa.

Hai số $v_{cr} = 1$ m/s và $d_{xin} = 2$ m là **chọn**, chưa có số đo. Test: `tests/test_uturn_creep_claim_20261205.py` (33 test). Tắt công tắc thì seed 1 giống hệt bản trước.

Kết quả (7.180 tick, seed 1 / 3 / 5 / 6). "Hiện tại" là mặc định sau `curve_kinematics_fix`; "ép rẽ phải" là `uturn_force_right` bật, không có nhích:

| Chỉ số | Hiện tại | Ép rẽ phải | Nhích + xin |
| --- | --- | --- | --- |
| Xe qua nút | 4.458 / 4.599 / 4.417 / 4.285 | 4.571 / 4.653 / 4.559 / 4.549 | 4.573 / 4.646 / 4.605 / 4.575 |
| Hàng SE lớn nhất (m) | 255 / 84 / 185 / 219 | 50 / 50 / 47 / 70 | 47 / 50 / 43 / 67 |
| Xe chờ ngoài nhánh | 145 / 29 / 38 / 85 | 2 / 1 / 4 / 1 | 2 / 1 / 4 / 1 |
| Xe quay đầu đứng ở vạch lúc xanh, lâu nhất (s) | 121 / 89 / 130 / 105 | 22 / 36 / 22 / 51 | 27 / 31 / 26 / 42 |
| Xe rẽ trái bị chặn ≥ 5 s (số lần) | 7 / 2 / 6 / 2 | 1 / 6 / 1 / 12 | 13 / 15 / 9 / 16 |
| Xe đứng ≥ 20 s trong nút | 48 / 9 / 28 / 24 | 3 / 27 / 19 / 26 | 60 / 44 / 48 / 52 |
| Phanh gấp | 292 / 143 / 106 / 97 | 110 / 103 / 130 / 126 | 135 / 194 / 157 / 192 |

Kẹt xe, chồng thân, guard không gỡ được: 0 ở mọi lần chạy. Xe #215 (seed 1) với công tắc bật: đứng tổng 64 s thay vì 277 s; lúc xanh 17 s thay vì 132 s; xe kẹt sau nó nhiều nhất 9 thay vì 36.

Nhận xét: gần hết lợi ích đến từ việc xe rẽ phải lúc đỏ phải nhường. Nhích thêm cho số xe qua gần bằng "ép rẽ phải" (trung bình +17 xe) nhưng xe rẽ trái bị chặn ≥ 5 s nhiều gấp 2,7 lần và xe đứng lâu trong nút gấp 2,7 lần. Lý do: xe quay đầu đứng trong vùng rẽ trái cùng nhánh, và nhiều khi bị kẹt lại trong nút lúc hết pha (seed 3, xe 1767 đứng trong nút 19 s, pha xanh hết sau 4 s; chưa chẩn đoán xong). Cách sửa đã nghĩ, chưa làm: không đứng trong vùng cắt của xe rẽ trái cùng nhánh (hành lang tĩnh $K$ của `MO_HINH_QUAY_DAU_DONG_HOC.md` 5.3), và không nhích khi pha xanh còn quá ít để đi hết.

**Bản gộp** (vòng 3–4, 05/12/2026; chủ dự án chọn làm mặc định). Vẫn dưới `uturn_creep_claim`, bản đầu được sửa như sau:

1. **Xe rẽ phải nhường sớm và êm.** Khi xe quay đầu ở đầu hàng lúc đèn xanh thật (mũi cách vạch không quá $d_{xin}$ hoặc đã qua vạch), nó xin xe rẽ phải chưa cam kết, ở bất kỳ khoảng cách nào, miễn xe đó dừng kịp trước vùng với **phanh thoải mái của chính nó** ($b_f$ = 3,0 m/s² ô tô và xe máy, 2,7 xe lớn). Xe cần phanh mạnh hơn thì được đi trước. Luật cũ $0{,}6\,b_{max,f}$ chỉ còn dùng khi xe quay đầu đi nhờ quyết định "đi" lúc vàng. Xe đi thẳng vẫn theo luật xin cũ. Đo trên seed 1 và 3 (533 tick bị xin): 95 % số tick phanh không quá 2,9 / 2,6 m/s²; 11 tick trên 4,5 m/s², do IDM phanh sát điểm dừng. Xe rẽ phải không bị xin cũng có những tick như vậy, nên chưa sửa.
2. **Đã xin thì giữ** (`_holds_claim`). Lời xin còn hiệu lực ở các tick sau cho tới khi đuôi xe quay đầu ra khỏi vùng, xe kia vào vùng, xe kia không còn dừng kịp kể cả với phanh khẩn cấp, hoặc xe quay đầu mất đèn xanh trước vạch. Vùng chỉ đi được nhờ lời xin đang giữ thì không giới hạn tốc độ $v_{cr}$. Hết nhích giật cục: #215 từ khoảng 5 s giật cục còn 3 lần.
3. **Không nhích muộn.** Xe không qua vạch nếu thời gian xanh còn lại (`Agent.green_left`, từ bộ đếm ngược) ngắn hơn thời gian ước lượng để đi hết đường quay đầu cộng chiều dài xe (`_uturn_clear_time`, không tính đèn vàng).
4. **Hành lang rẽ trái vẫn động** (`uturn_creep_into_left`, mặc định bật). Bản "dừng trước hành lang rẽ trái" (tắt công tắc này) tệ nhất: 4 seed có 3 lần gỡ kẹt, xe đứng ≥ 20 s trong nút 265 lần, rẽ trái bị chặn lâu nhất 108,6 s.

Kết quả (7.180 tick, tổng 4 seed 1 / 3 / 5 / 6, cùng code có `yellow_go_lapse`; "ép rẽ phải" là `uturn_force_right` không nhích):

| Chỉ số | Ép rẽ phải | Bản gộp (mặc định) |
| --- | --- | --- |
| Xe qua nút | 18.334 | 18.355 |
| Xe quay đầu đứng ở vạch lúc xanh, lâu nhất từng seed (s) | 29 / 36 / 25 / 67 | 22 / 21 / 19 / 27 |
| Hàng SE lớn nhất từng seed (m) | 56 / 50 / 48 / 75 | 48 / 50 / 34 / 50 |
| Xe đứng ≥ 20 s trong nút | 121 | 89 |
| Xe rẽ trái bị chặn ≥ 5 s (số lần) | 18 | 38 |
| Phanh gấp | 488 | 564 |

Kẹt xe, chồng thân, guard không gỡ được: 0. Chủ dự án chấp nhận đổi rẽ trái bị chặn nhiều hơn để xe quay đầu chờ ngắn hơn và ít xe đứng lâu trong nút hơn.

**Xe máy rẽ trái lách** (`uturn_left_shift`, có sẵn, **mặc định tắt**). Đo trên seed 1 và 5: 49/50 và 44/46 lần xe rẽ trái bị chặn ≥ 2 s xảy ra khi xe còn trước vạch, đang đứng, ở vùng `diverge` (đoạn đầu chung của đường quay đầu và đường rẽ trái); khoảng 70 % là xe máy. Luật lách của xe đi thẳng (`_evade`) cần xe đã vào nút và chạy ≥ 1 m/s, nên không bao giờ áp dụng được cho các xe này (0 lần trên 4 seed). Luật mới cho xe máy đang đứng dịch 1–2 làn con sang làn trống mà đường rẽ trái từ đó không vướng thân xe quay đầu. Nó chạy 50 lần trên 4 seed nhưng làm kết quả xấu đi: xe qua 18.201, xe đứng ≥ 20 s trong nút 146, phanh gấp 654, rẽ trái bị chặn ≥ 5 s chỉ giảm từ 38 xuống 34. Lý do (seed 5): xe quay đầu còn nhích tiếp nên làn mới cũng gặp nó ở vùng sau, và bộ đàm phán còn giữ xe máy cho các vùng mà xe quay đầu đã xin. Hành lang rẽ trái chỉ rộng 3 làn con và rất đông. Muốn dùng phải xét cả đường xe quay đầu sẽ đi, không chỉ chỗ thân nó đang đứng.

**Lỗi đèn vàng** (`yellow_go_lapse`, mặc định bật). #215 nhích qua điểm dừng 0,84 m, mũi vẫn trước vạch. Xe qua điểm dừng được coi là đã cam kết nên giữ quyết định "đi" lúc vàng và token, rồi qua vạch khi nhánh kia đã xanh (tick 1804). Sửa: ở tick đầu của pha xanh bên kia, xe còn giữ "đi", đã qua điểm dừng nhưng mũi chưa qua vạch và còn dừng kịp, thì mất token và dừng tại chỗ. Xe vượt vạch lúc đỏ (không tính rẽ phải): seed 1 từ 6 còn 0, seed 3 từ 8 còn 0. Luật thô hơn `yellow_standing_stop` (xe đứng yên lúc vàng thì phải dừng) để tắt, vì nó bỏ cả hành vi có thật là xe quay đầu chờ ở vạch rồi đi khi luồng ngược dừng lúc vàng: trên seed 1, lượt quay đầu ở SE giảm từ 59 còn 34.

Test: `tests/test_uturn_round3_20261205.py`, `tests/test_uturn_left_shift_20261205.py`. Các test tình huống UI của chế độ cũ giờ ghi rõ `uturn_creep_claim=False`, và có thêm bản cho chế độ mặc định. Test `test_no_uturner_stands_in_the_stream` vẫn hỏng như trước (xe 199, 333, 346: xe rẽ trái và xe đi thẳng giữ nhau, không có xe quay đầu). Với bản gộp có 6 cặp như vậy trong 1.500 tick, cũng không có xe quay đầu; đây là lỗi riêng cần xem sau.

### 11.4. Quyết định đi hay chờ

Gọi $\mathcal F_{ch}$ là tập các cặp (vùng, đối thủ) luồng chính còn lại sau khi lọc; $\mathcal F_{ph}$ là tập các cặp với luồng phụ, xe đã cam kết, xe sót pha và xe quay đầu khác cùng nhánh. Với cặp luồng chính $(z, f)$:

$$\mathrm{OK}_{ch}(z, f) \iff \mathrm{in}(u, z)\ \vee\ \Big[\neg\mathrm{in}(f, z)\ \wedge\ \neg\mathrm{RC}(f)\ \wedge\ b_{req}(z, f) \le b_{safe}\Big] \tag{47}$$

trong đó $\mathrm{in}(u, z)$: xe quay đầu đang nằm trong vùng ($x_u > a_{in}$ và $x_u - L_u < a_{out}$); $\mathrm{in}(f, z)$: tương tự cho $f$ (nếu $f$ đang trong vùng mà rời kịp thì nó đã được lọc ở mục 7.4 theo điều kiện "đi sau"); $\mathrm{RC}(f)$: $f$ đòi lại lượt (mục 8.5); $b_{req}$ theo mục 9. Với cặp luồng phụ $(z, f)$, $\mathrm{OK}_{ph}(z, f)$ là mục 10.1 đến 10.3 (đã ở trong vùng, hoặc đi sau (30), hoặc đi trước (31); với xe sót pha, luật luồn qua).

Câu "dám đi" (mục 8) cho cả cụm luồng chính một lần:

$$\mathrm{DAM} = \mathrm{NHOM}\ \vee\ \big(U_i < P_c(TG_{min})\big) \tag{48}$$

trong đó $TG_{min}$ lấy trên các cặp đã qua sàn (38) và không thuộc $\mathrm{NHOM}$ (cặp không qua sàn đã đủ làm $\mathrm{GO}$ sai); $\mathrm{NHOM}$ là "đi theo xe dẫn của nhóm" (mục 8.4) và $\mathrm{DAM}$ đúng sẵn khi $\mathcal F_{ch} = \emptyset$. Quyết định đi là một biểu thức logic:

$$\mathrm{GO} = \bigwedge_{(z,f) \in \mathcal F_{ph}} \mathrm{OK}_{ph}(z, f)\ \wedge\ \bigwedge_{(z,f) \in \mathcal F_{ch}} \mathrm{OK}_{ch}(z, f)\ \wedge\ \mathrm{DAM} \tag{49}$$

$$\text{ĐI} = \mathrm{GO}\ \vee\ \mathrm{KDK},\qquad \mathrm{KDK} = \neg\,CS\big(v_u;\ b_e,\ a_{in,1} - s_g - x_u\big) \tag{50}$$

trong đó $\mathrm{KDK}$ là "không dừng kịp" trước $Z_1$ (mục 10.4): xe đã quá gần để dừng thì đi, các đối thủ phải nhường nếu còn phanh được. Hợp các tập $\mathcal F_{ch}$ và $\mathcal F_{ph}$ chạy trên **mọi vùng của đoạn**; vùng sau $H_1$ xét từng vùng (11.3). Nếu $\neg\,\text{ĐI}$ thì xe chờ ở chỗ chờ 1, hoặc trước vùng bị chặn đầu tiên sau $H_1$.

### 11.5. Cam kết

Xe đặt cờ cam kết khi:

$$\kappa \leftarrow \kappa\ \vee\ \Big[\neg\,\mathrm{BAM}\ \wedge\ (C_A \vee C_B)\Big] \tag{51}$$

- $C_A$: $\mathrm{GO}$ đúng trên cả đường và xe không còn dừng êm được trước $Z_1$: $\neg\,CS(v_u;\ b,\ a_{in,1} - s_g - x_u)$;
- $C_B$: thân xe đã vào một vùng có đối thủ **khác nhánh**;
- $\mathrm{BAM}$ ("bám"): xe đang theo sau một xe rẽ trái cùng nhánh mà hai đường tách nhau (vùng `diverge`). Xe không cam kết khi đang bám, vì nếu cam kết thì xe đi thẳng chờ xe này, xe này chờ xe dẫn, xe dẫn chờ xe đi thẳng, và bám xe không phải cạnh mà cơ chế phá vòng chờ nhìn thấy.

Xe không cam kết sớm khi không thấy đối thủ nào, và không cam kết chỉ vì vừa lăn bánh qua vạch.

Xe còn trong nút khi nhánh của nó hết xanh được đặt $\kappa = 1$ (trạng thái S8).

### 11.6. Sau khi cam kết

- Không xét lại câu nào, không quay lại nhường luồng phụ.
- Xe đi thẳng nhường nếu phanh được với $1{,}5\,b$; nếu không được thì xe quay đầu nhường khi còn dừng được (mục 10.2).
- Hai xe cùng cam kết: ai cam kết trước đi trước.

### 11.7. Một tick

```text
mỗi tick Δt = 0,2 s, với xe quay đầu u đang trong nút hoặc sắp vào:

1.  nếu đầu u đã qua cuối connector: chỉ chạy IDM trên đường ra; xong.
2.  nếu nhánh của u hết xanh và u đã ở trong nút: kappa <- 1 (xe sót pha); đi tiếp theo 10.2 và 10.3.
3.  nếu kappa = 1: không hỏi lại; chỉ nhường theo mục 10.2; chạy IDM; xong.
4.  nếu u chưa được cấp phép vào nút (đèn, đường ra, xe sót): dừng ở vạch; xong.      (5.2)
5.  lập danh sách (vùng, đối thủ), bỏ vùng "kề bên" (2.10); Z_1 lấy trên danh sách này (11.1).
    nếu danh sách rỗng: chạy IDM; xong.
    khi tính khe, bỏ tiếp xe luồng chính "không tới" (nhóm D) và xe mà u đi sau được (30).
6.  nếu a_in,1 - x_u > d_q:  (chưa tới điểm quyết định)
        áp luật tiếp cận (11.2); nếu bị chặn thì x_w là điểm dừng; chạy IDM; xong.
7.  tính cho từng đối thủ luồng chính: t_u, t_f, TG, b_req;      (mục 7, 9)
    TG_min; EWT (nếu vừa chuyển sang "đi" thì chốt EWT);        (8.2)
    DAM = NHOM  hoặc  U_i < P_c(TG_min).                         (8.3, 8.4)
8.  tính OK_ph cho từng đối thủ luồng phụ / cam kết / sót pha.   (mục 10)
9.  GO <- mọi OK_ph và OK_ch đúng và DAM;                        (49)
    KDK <- không dừng kịp trước Z_1.                             (50)
10. nếu GO hoặc KDK:  nhận mọi vùng của đoạn, rồi từng vùng sau H_1 tới vùng bị chặn đầu tiên;  (11.3)
        nếu không bám và (C_A hoặc C_B): kappa <- 1.                 (51)
        xe đi thẳng nhận điểm dừng trước đầu vùng (12.1).
    ngược lại: dừng u ở chỗ chờ 1 (trước hành lang rẽ trái); thả EWT đã chốt (nếu có); w tăng.
    chờ ở chỗ chờ 1 lúc xanh >= t_nh: ép xe đi thẳng còn phanh được (lấn dòng, 11.3).
11. chạy IDM với điểm dừng (nếu có); dịch ngang nếu cần.         (mục 3)
```

---

## 12. Hành vi của các xe khác

### 12.1. Xe đi thẳng đối diện

Khi xe quay đầu $u$ đã nhận một vùng (đi, hoặc đã nằm trong vùng), xe đi thẳng $f$ qua vùng đó nhận một điểm dừng **trước đầu vùng**: đầu xe $f$ không được vượt $b_{in} - s_{g,f}$. Điểm dừng được bỏ nếu $f$ tới nơi sau khi $u$ đã ra khỏi vùng:

$$t^{vào}_f \ge t^{ra}_u + g_f \tag{52}$$

trong đó $g_f$ là khe bám của $f$ ($0{,}3$ s xe máy, $0{,}5$ s ô tô; cùng bảng giá trị theo loại xe như $g_u$). $f$ chạy tới điểm dừng theo IDM (mục 3.2, điểm dừng coi như vật cản đứng yên), gia tốc không quá $-b_{max}$.

Xe $f$ cũng có thể dịch ngang (né, mục 12.2). Xe $f$ đứng yên bị xe thứ ba giữ không giữ vùng (nhóm D); $f$ đã đứng nhường đủ lâu thì đòi lại lượt (nhóm E).

### 12.2. Né của xe đi thẳng

Xe đi thẳng đang chạy trong nút, phải phanh vì một xe rẽ trái hoặc quay đầu đang chặn nó, có thể dịch sang bên để tránh: **cắt đuôi** (đi qua sau đuôi xe kia) hoặc **lách lên trước** (đi qua trước đầu xe kia).

Điều kiện: $v \ge 1$ m/s; khoảng cách tới xe dẫn của nó $\ge 4$ m; điểm dừng cách $\le v^2/(2b) + 2v + 3$ m; làn đã dịch xong lần trước.

Với mỗi cặp (xe đi thẳng, xe chặn) lần đầu gặp, xe đi thẳng rút hai số ngẫu nhiên độc lập: muốn cắt đuôi với xác suất $p_{cut}$, muốn lách lên trước với xác suất $p_{front}$ (bảng 12.1). Nếu không muốn cái nào thì không né. Nếu muốn, nó chọn sublane đầu tiên trong thứ tự $\pm 1, \pm 2, \pm 3$ sublane mà việc dịch làm được:

- bên cạnh trống (khoảng ngang tới các thân khác $\ge h_f + h_o + 0{,}1$ m, $h_o$ là nửa bề rộng thân xe kia);
- kịp đi qua sau đuôi xe chặn: $t^{vào}_f \ge t^{ra}_u + g_f$, hoặc kịp đi trước nó: $t^{ra}_f + \max(0{,}5;\ \tau_f) \le t^{vào}_u$ (mốc theo (29), tính cho vùng của sublane mới; $u$ là xe chặn, $\tau_f$ lấy theo loại xe đang né);
- không có xe nào đứng yên trong vùng mới, và các luồng phụ chưa cam kết khác còn dừng được để nhường.

Tốc độ ngang $\le \min(v_{ng,max},\ v\tan\delta_{max})$, $v_{ng,max} = 1{,}75$ m/s (xe máy), $0{,}9$ m/s (xe khác); thời lượng $\max(0{,}4;\ 1{,}5|\Delta y|/v_{ng})$ với $v_{ng}$ là tốc độ ngang đó. Nếu $f$ lách lên trước và $u$ chưa cam kết, $u$ có thể phải nhường (khi còn dừng được với giảm tốc $0{,}5\,b_e$).

**Bảng 12.1.** Xác suất muốn né của xe đi thẳng (theo Vu và Shimizu 2010, hiệu chỉnh cho xe rẽ trái; dùng cho xe quay đầu là **giả định**).

| | Xe máy | Ô tô | Xe nặng |
| --- | --- | --- | --- |
| $p_{cut}$ | 1,0 | 0,65 | 0 |
| $p_{front}$ | 0,18 | 0,12 | 0 |

### 12.3. Lách của xe máy quay đầu

Xe máy bị giữ trong nút dịch sang bên để thoát xe đang giữ nó. Điều kiện: xe máy quay đầu (hoặc rẽ trái, hoặc đi thẳng đang đứng, $v < 0{,}5$ m/s và bị giữ $\ge 0{,}6$ s) đang ở trên connector, đã dịch xong lần trước và lần dịch trước đã qua 1 s; điểm dừng của nó cách đầu xe $\le 6$ m. Chọn sublane đầu tiên trong thứ tự $+1, -1, +2, -2$ mà:

- bên cạnh và phía trước trống (khoảng ngang $\ge h_u + h_o + 0{,}1$ m với mọi thân $o$ trong vòng 1 m dọc);
- dải mới thoát mọi xe đang giữ nó (không còn vùng chung với chúng ở phía trước);
- không xe nào khác sắp cắt qua dải mới trong khoảng từ 0,5 m sau tới 4 m trước đầu xe.

Xe máy quay đầu xuất phát ở sublane trong cùng ($j = 0$), nên chỉ lách ra ngoài, sang cung có bán kính lớn hơn. Ô tô không lách ngang trong nút.

### 12.4. Xe phía sau xe quay đầu trong cùng đường vào

Xe phía sau bám xe quay đầu như bám mọi xe dẫn: IDM, và khi qua vạch dừng thì điểm dừng là đuôi xe dẫn trừ $s_g$ (bám qua mối nối). Hai xe cùng nhánh có đường tách nhau (vùng `diverge`) bám nhau tới khi hai đường tách xong; hai xe nằm cạnh nhau với khoảng ngang đủ lớn thì không bám. Xe máy phía sau, bị xe dẫn chậm giữ, có thể dịch ngang một đến hai sublane sang chỗ trống (xếp hàng theo bề ngang). Xe quay đầu đang chờ trong nút (S6) có chỗ chứa không giới hạn trong nút; xe phía sau chỉ bị chặn bởi đàm phán và thân xe.

### 12.5. Xe rẽ trái và rẽ phải

- **Rẽ trái** là luồng phụ: nó nhận từng vùng một khi vùng đó nhận được (khe, ép xe đi thẳng còn phanh được, hoặc theo nhóm), dùng cùng logit (mục 8) với xe quay đầu, và chờ trước vùng đầu tiên không nhận được. Nó **không** chờ một xe quay đầu chưa cam kết. Sau khi xe quay đầu cam kết, hai xe xử như hai xe phụ: xe nào tới vùng trước thì giữ vùng.
- **Rẽ phải** được phép khi đèn đỏ (luồng phụ cho phép). Nó phải nhường dòng đi thẳng ở điểm nhập (không dùng logit); xe quay đầu chưa cam kết nhường nó nếu không đi sau được hoặc đi trước đủ khe (mục 10.1).

### 12.6. Xe sót pha

Xe sót pha (nhóm G) có quyền ưu tiên cao nhất: xe pha mới không bao giờ đứng với thân trong vùng mà nó còn phải qua, và luồn qua (mục 10.3) chỉ khi đủ khe. Xe sót bị giữ đủ lâu (đứng $\ge 2 t_{sq}$) thì xe pha mới không được luồn lên trước nó, để nó thoát; qua khoảng thêm 20 s mà vẫn không thoát thì luật luồn qua áp dụng lại.

### 12.7. Phá vòng chờ

Khi các xe giữ nhau thành vòng:

1. **Đổi cạnh.** Trong đồ thị chờ (mỗi cạnh nối xe giữ tới xe bị giữ), mỗi vòng có ít nhất một cạnh không "vật lý" (không phải thân trong vùng, không phải vùng tách làn, không phải xe không dừng kịp, không phải xe sót) thì đổi chiều cạnh ứng với xe bị giữ lâu nhất (nhãn `deadlock_break`).
2. **Ép qua.** Vòng chỉ gồm thân đứng trong vùng của nhau ($v < 0{,}5$ m/s cả hai): sau $t_{sq} = 8$ s xe bị giữ lâu nhất được bỏ cạnh giữ nó, nhích qua với lưới an toàn chồng thân.
3. **Gỡ xe đứng quá lâu.** Xe đứng yên trên connector quá $t_{jam} = 120$ s bị gỡ khỏi mô phỏng (lưới an toàn cuối cùng).
4. **Chặn chồng thân.** Mọi xe bị chặn không cho đè lên thân xe khác trong mỗi tick.

Trong lượt xét luồng phụ, mọi cạnh do `uturn_yield` chỉ đi **vào** xe quay đầu chưa cam kết (xe quay đầu được xét sau cùng, hai xe quay đầu ở hai nhánh khác nhau không xét nhau), nên xe quay đầu chưa cam kết không nằm trên chu trình nào của luật này. Xe quay đầu đã cam kết thì như mọi xe đã cam kết: vòng nào qua nó (nếu có) là cạnh vật lý và được phá bằng các cơ chế 2 và 3.

---

## 13. Ví dụ tính tay

Ô tô quay đầu ở nhánh NE, ra sublane $e = 3$ (chiếm sublane 3 và 4; $j = 0$, $k = 3$, mục 2.3), đang **đứng chờ** trước vùng đầu tiên: đầu xe ở $x_u = 13{,}87$ m, điểm nhập $s_M = 19{,}65$ m. Ba xe máy đi thẳng ngược chiều, mỗi xe một sublane (3, 4, 5), cùng chạy $v_f = 11{,}1$ m/s (40 km/h). Các số khác: $L_u = 4{,}5$ m, $\alpha_u = 2{,}5$ m/s², $\tau_f = 0{,}5$ s và $s_{g,f} = 0{,}5$ m (đối thủ là xe máy), $L_f = 1{,}9$ m. Vị trí và $v_m$ **đo** trên connector đã dựng.

**Bước 1. Tốc độ trần và quãng thật.** $R = (7{,}8 + 3 \times 1{,}05)/2 + 1{,}05 = 6{,}525$ m (công thức 3), $\sqrt{3R} = 4{,}42$ m/s; code ước lượng bán kính trên đường đã dựng và cho $v_m = 4{,}48$ m/s (lệch 1,3 %), dùng giá trị này. Xe đứng nên $v_b = 0$. Quãng toạ độ tới $M$ là $19{,}65 - 13{,}87 = 5{,}78$ m; với $\chi \approx 1{,}19$ trên cung, quãng thật $\mathcal D(x_u, s_M) = 6{,}92$ m.

**Bước 2. Quan hệ.** Đường tâm ô tô ở cuối connector cách mép trái $(j+1)W$, nên cách đường tâm sublane đối thủ thứ $n$ (đếm từ dải phân cách) một khoảng $|n + \tfrac12 - 4|\,W$. Sublane 3 và 4: $0{,}525$ m $< h_u + h_f = 1{,}2$ m nên **cùng làn**. Sublane 5: $1{,}575$ m $\ge 1{,}2$ m nhưng có ô tô nên không thể là kề bên: **quét qua**.

**Bước 3. $t_u$ (công thức 25, 26).** Với nửa gia tốc $\alpha_u/2 = 1{,}25$: $d_{acc} = 4{,}48^2/(2 \times 1{,}25) = 8{,}03$ m.

- Cùng làn: $d_u = 6{,}92$ m $\le d_{acc}$, nên $t_u = \sqrt{2 \times 6{,}92/1{,}25} = 3{,}33$ s; $v_u = \min\{4{,}48;\ \sqrt{2{,}5 \times 6{,}92}\} = 4{,}16$ m/s.
- Quét qua: $d_u = 6{,}92 + 4{,}5 = 11{,}42$ m $> d_{acc}$, nên $t_u = 4{,}48/1{,}25 + (11{,}42 - 8{,}03)/4{,}48 = 3{,}58 + 0{,}76 = 4{,}34$ s.

**Bước 4. $t_f$ (công thức 27).** $v_f \ge 2$ nên $t_f = d_f/v_f$. Với cùng làn mốc là $b_M$ (**đo**: sau đầu vùng 5,88 m ở sublane 3, 4,89 m ở sublane 4); với quét qua mốc là $b_{in}$.

| Xe đi thẳng | Quan hệ | Cách đầu vùng (m) | $d_f$ (m) | $t_f$ (s) | $t_u$ (s) | $TG$ (s) |
| --- | --- | --- | --- | --- | --- | --- |
| sublane 3 | cùng làn | 45 | 50,88 | 4,58 | 3,33 | 1,26 |
| sublane 4 | cùng làn | 38 | 42,89 | 3,86 | 3,33 | 0,54 |
| sublane 5 | quét qua | 45 | 45 | 4,05 | 4,34 | **−0,29** |

$TG_{min} = -0{,}29$ s, do xe ở sublane 5.

**Bước 5. Đi được (mục 9).** Với cùng làn, $b_M - L_u$ nằm sau đầu vùng $5{,}88 - 4{,}5 = 1{,}38$ m (sublane 3) và $0{,}39$ m (sublane 4), nên vật cản là đầu vùng: $D_f = 45 - 0{,}5 = 44{,}5$ m và $37{,}5$ m. $\Delta v = 11{,}1 - 4{,}16 = 6{,}94$ m/s, $v_u t_u = 13{,}84$ m, $\Delta v\,\tau_f = 3{,}47$ m.

- Sublane 3: $b^{[1]} = \dfrac{6{,}94^2}{2\,(44{,}5 - 13{,}84 - 3{,}47)} = 0{,}89$ m/s² (kiểm: $0{,}5 + 6{,}94/0{,}89 = 8{,}3 \ge 3{,}33$).
- Sublane 4: $b^{[1]} = \dfrac{6{,}94^2}{2\,(37{,}5 - 13{,}84 - 3{,}47)} = 1{,}19$ m/s².
- Sublane 5: $\Delta v = 0$; $v_f t_u = 48{,}2$ m $> D_f = 44{,}5$ m nên dùng $b^{[2]} = \dfrac{2\,(48{,}2 - 44{,}5)}{(4{,}34 - 0{,}5)^2} = 0{,}50$ m/s².

Lớn nhất 1,19 m/s² $\le b_{safe} = 3$: **đi được**.

**Bước 6. Dám đi (mục 8).** Xe cho $TG_{min}$ là xe ở sublane 5: $t_f = 4{,}05$ s, $L_2 = 1{,}9$ m, $V_2 = 11{,}1$ m/s nên $L_2/V_2 = 0{,}17$ s; $V_1 = 0$.

- Vừa tới ($w = 0$): $EWT = 4{,}23$ s; $V_{ôtô} = 2{,}887 \times (-0{,}288) + 0{,}127 \times 4{,}23 - 4{,}225 = -4{,}52$; $P = 0{,}01$.
- Đã chờ 20 s: $EWT = 24{,}23$ s; $V_{ôtô} = -0{,}831 + 3{,}077 - 4{,}225 = -1{,}98$; $P = 0{,}12$.

**Bước 7. Quyết định.** Người có $U_i = 0{,}30$ **chờ** trong cả hai trường hợp. Nếu không có xe ở sublane 5 thì $TG_{min} = 0{,}54$ s (sublane 4): vừa tới $P = 0{,}10$ (chờ), đã chờ 20 s $P = 0{,}59$ (đi). Nếu chỉ có xe ở sublane 3 thì $TG_{min} = 1{,}26$ s: $P = 0{,}50$ khi vừa tới, $0{,}93$ khi đã chờ 20 s, nên người này **đi** ngay.

**Sàn chặn:** chỉ có xe ở sublane 3, cách đầu vùng 24 m. $t_f = 29{,}88/11{,}1 = 2{,}69$ s, $TG = -0{,}64$ s, $D_f = 23{,}5$ m, $b^{[1]} = 6{,}94^2/(2\,(23{,}5 - 13{,}84 - 3{,}47)) \approx 3{,}9$ m/s² nhưng $0{,}5 + 6{,}94/3{,}9 = 2{,}3 < t_u = 3{,}33$, tức $f$ đạt tốc độ của tôi trước khi tôi tới $M$; $v_f t_u = 36{,}9 > 23{,}5$ nên dùng $b^{[2]} = \dfrac{2\,(36{,}9 - 23{,}5)}{(3{,}33 - 0{,}5)^2} = 3{,}36$ m/s² $> 3$: **không được đi**, dù người lái liều đến đâu.

---

## 14. Tham số

Cột "loại": **đo** là lấy từ số đo (nguồn ghi ở cột cuối); **chọn** là giá trị kỹ thuật do người xây mô hình chọn, chưa hiệu chỉnh cho nút này; **giả định** là chưa có số liệu, cần video tại nút.

### 14.1. Bảng tham số

| Tên | Ký hiệu | Giá trị | Tên trong code | Loại | Nguồn |
| --- | --- | --- | --- | --- | --- |
| Bề rộng sublane | $W$ | 1,05 m | `SUBLANE_W` | chọn | 3 sublane bằng một làn rộng 3,15 m |
| Bán kính quay tối thiểu của ô tô | $R_P$ | 6,4 m | `UTURN_CAR_RADIUS`, `min_turn_radius` | đo | AASHTO (2011), Bảng 2-2b, xe thiết kế P (21 ft) |
| Bán kính quay tối thiểu của xe nặng | $R_H$ | 11,6 m | `min_turn_radius` (xe nặng) | đo | AASHTO, xe thiết kế SU-30 (38 ft) |
| Bán kính quay tối thiểu của xe máy | | không có | | giả định | chưa có nguồn |
| Khoảng lùi tâm vòng quay | | 0,5 m | `UTURN_NOSE_CLEARANCE` | chọn | |
| Biên sau hành lang rẽ trái | $m_h$ | 0,3 m | `uturn_hold_margin` | chọn | mục 11.3 |
| Thời gian chờ trước khi lấn dòng | $t_{nh}$ | 3 s | `uturn_force_after` | chọn | mục 11.3 |
| Số vị trí xuất phát của ô tô | $j \le 2$ | 3 vị trí | `UTURN_LEFT_POSITIONS` | chọn | luật quay đầu từ làn trái |
| Số sublane làn ra thêm tối đa | $E_{max}$ | 3 | `UTURN_DELTA_MAX` | giả định | khoảng một làn kẻ vạch |
| Tỷ số suy giảm xác suất làn ra | $q$ | 0,5 (xe máy và ô tô) | `uturn_exit_q_moto`, `uturn_exit_q_car` | giả định | |
| Tỷ lệ rẽ trái / rẽ phải | $p_L$, $p_R$ | 0,20 / 0,20 | `p_left`, `p_right` | giả định | |
| Tỷ lệ quay đầu | $p_U$ | 0,2/3 ≈ 0,067 | `DEFAULT_UTURN_RATIO`, `p_uturn` | giả định | một phần ba tỷ lệ rẽ trái; chưa có số đếm |
| Tỷ lệ xe nặng | $p_H$ | 0,03 | `DEFAULT_HEAVY_RATIO` | giả định | số đếm của nút khác |
| Tỷ lệ xe máy | $p_{xm}$ | 0,85 | `motorbike_ratio` | giả định | |
| Lưu lượng một nhánh | $\lambda$ | 2400 xe/giờ | `flow_per_approach` | chọn | |
| Kích thước xe $L \times$ rộng | | xe máy 1,9 × 0,7; ô tô 4,5 × 1,7; xe nặng 9,0 × 2,45 m | `DEFAULT_VEHICLE_PARAMS` | chọn | xe nặng theo SUMO và AASHTO SU |
| Nửa bề rộng thân | $h$ | 0,35; 0,85; 1,225 m | `half_width` | chọn | |
| Gia tốc IDM | $\alpha$ | 2,0; 2,5; 1,25 m/s² | `accel` | chọn | |
| Giảm tốc êm | $b$ | 3,0; 3,0; 2,7 m/s² | `decel` | chọn | |
| Khoảng hở tối thiểu | $s_0$ | 0,3; 1,0; 1,0 m | `gap` | chọn | |
| Khoảng thời gian bám xe | $T_h$ | 0,6; 1,2; 1,5 s | `headway` | chọn | |
| Tốc độ mong muốn $v_{mm}$ | | $\mathcal N(40,5)$; $\mathcal N(50,5)$; $\mathcal N(50,2{,}5)$ km/h | `speed_mean`, `speed_sd` | chọn | |
| Giảm tốc tối đa | $b_{max}$ | 7,5 m/s² | `max_decel` | chọn | |
| Giới hạn tốc độ đường | $v_{đ}$ | 40 km/h trong nút; 60 km/h ngoài | | chọn | |
| Gia tốc ngang cho phép | $a_{lat}$ | 3,0 m/s²; xe nặng 1,5 | `curve_lat_accel`, `lat_accel` | giả định | xe nặng: ngưỡng "khó chịu" của hành khách xe buýt (Nguyen và cs., Singapore) |
| Giảm tốc lan trần về trước cua | $b_{cua}$ | 2,0 m/s² | `curve_decel` | chọn | |
| Một tick | $\Delta t$ | 0,2 s | `DT` | chọn | |
| Hệ số thời lượng dịch ngang | $c_T$ | 0,6; 1,0; 1,3 | `LATERAL_DURATION_FACTOR` | giả định | Naseri và cs. (2017) |
| Tốc độ để dịch ngang đủ nhanh | $v_{min,l}$ | 3 m/s đổi làn; 1,5 m/s trường hợp khác; mức tối thiểu 25 % | `min_lc_speed` | giả định | |
| Góc lái tối đa khi né | $\delta_{max}$ | 0,5236 rad (xe máy); 0,2 rad (ô tô, xe nặng) | `lateral_cone_moto`, `lateral_cone_car` | đo | Trinh và cs. (2018); Kanagaraj và Treiber (2018) |
| Biên ngang dựng vùng xung đột | $\varepsilon_y$ | 0,2 m | `lateral_margin` | chọn | |
| Bước lấy mẫu đường; đứt quãng tách vùng | | 0,5 m; 1,5 m | `sample_step`, `split_gap` | chọn | |
| Chặn trên độ võng góc ô tô | | 0,75 m | `sweep_car` | chọn | |
| Độ lệch hướng cho phép tại $M$ | $\theta_M$ | 5° | | chọn | |
| Khe thời gian đi trước | $\tau_u$ | 0,5 s (xe máy); 1,0 s (ô tô) | `timegap_moto`, `timegap_car` | chọn | SUMO `jmTimegapMinor` (1 s); xe hai bánh nhận khe chặt hơn |
| Khe bám khi đi sau | $g_u$ | 0,3 s; 0,5 s | `follow_gap_moto`, `follow_gap_car` | giả định | |
| Thời gian phản ứng của đối thủ | $\tau_f$ | 0,5 s (xe máy); 1,0 s (ô tô) | dùng lại `timegap` | giả định | |
| Khe đủ lớn trước điểm quyết định | $TG_{far}$ | 3 s | `logit_far_gap` | chọn | |
| Biên của điểm quyết định | $d_m$ | 2 m | `decision_margin` | chọn | |
| Khoảng cách trong nhóm | $g_{gr}$ | 4 m | `group_gap` | đo | Vu và Shimizu (2010) |
| Chặn trên $EWT$ | | 40 s | | chọn | phạm vi vẽ trong bài gốc |
| Hệ số logit | $\beta$ | bảng 14.2 | `logit_moto`, `logit_car` | đo | Vu và Shimizu (2010), Bảng 1 (Hà Nội, xe rẽ trái cắt ngang) |
| Mức phanh cho phép của sàn | $b_{safe}$ | 3 m/s² | | chọn | bằng mức phanh êm trong cấu hình |
| Đòi lại lượt | $t_{rc}$ | 2 s (xe máy); 3 s (ô tô) | `reclaim_after_moto`, `reclaim_after_car` | chọn | |
| Ép qua | $t_{sq}$ | 8 s | `squeeze_after` | giả định | |
| Gỡ xe đứng quá lâu | $t_{jam}$ | 120 s | `jam_timeout` | chọn | |
| Xác suất muốn né | $p_{cut}$, $p_{front}$ | bảng 12.1 | `evade_cut_*`, `evade_front_*` | giả định | hiệu chỉnh để phần thực hiện khớp Vu và Shimizu (2010), cho xe rẽ trái |
| Thời gian phản ứng phanh khi đèn vàng | $t_{pu}$ | 1,0 s | `YELLOW_BRAKE_RESPONSE` | đo | McGee và cs. (2012) |
| Phanh gấp tối đa khi đèn vàng | $b_{dừng}$ | 6 m/s² | `STOP_GO_MAX_DECEL` | chọn | Chauhan và cs. (2022) ghi nhận tới khoảng 6 m/s² |

### 14.2. Hệ số logit chấp nhận khe

| | $\beta_{TG}$ | $\beta_{EWT}$ | $\beta_{MC}$ | $\beta_V$ | $\beta_0$ |
| --- | --- | --- | --- | --- | --- |
| Xe máy | 2,449 | $-0{,}045$ | 0,198 | 0 | $-2{,}257$ |
| Ô tô | 2,887 | 0,127 | 0 | 0,165 | $-4{,}225$ |

---

## 15. Giả định và giới hạn

**Giả định, cần số liệu video tại nút:**

1. $p_U$, $q$, $E_{max}$, tỷ lệ xe nặng và các tỷ lệ hướng là giả định. Chưa kiểm biển cho phép quay đầu (P.124a) tại nút.
2. Hệ số logit đo cho xe rẽ trái cắt ngang, dùng cho xe quay đầu nhập dòng. $p_{cut}$, $p_{front}$ cũng đo với xe rẽ trái.
3. Mọi ô tô có $R_P = 6{,}4$ m; xe máy không có bán kính tối thiểu; $a_{lat} = 3$ m/s².
4. Hệ số $EWT$ của xe máy là âm (chờ lâu thì ngại đi hơn) và không có ý nghĩa thống kê ($p = 0{,}132$); số đo ở Ethiopia cho thấy điều ngược lại. Giữ vì các hệ số được ước lượng cùng nhau.
5. Trong $t_f$, xe đi thẳng giữ tốc độ; $EWT$ chỉ thấy đoàn xe trong tầm quan sát của đàm phán nút (khoảng 30 đến 50 m trước vạch dừng), nên đoàn dài bị tính ngắn lại.
6. **Dòng đi thẳng không chạy vào ba sublane sát dải phân cách** (đo: 0 đến 4 % trên connector). Nếu ngoài thực tế có, nhận xét rằng xe máy ra sublane 0, 1, 2 (khoảng 93 % xe máy với $q = 0{,}5$) không phải chờ dòng đi thẳng không còn đúng. Cần video.
7. Các ngưỡng: ép qua, $c_T$, $v_{min,l}$ của dịch ngang, điều kiện lách và né, $t_{rc}$, $TG_{far}$, $d_m$.
8. Thời gian phản ứng $\tau_f$ của đối thủ và các khe $\tau_u$, $g_u$ là giả định.

**Giới hạn của mô hình:**

- Xe quay đầu chỉ có kiểu nhập dòng "nhanh" (chờ đủ khe rồi đi một mạch), chưa có kiểu "từ từ" nhích dần vào dòng mà Sil và cs. (2018) quan sát.
- Hệ số logit đo cho một quyết định trên một khe; ở đây áp lên khe nhỏ nhất của cả đường, và mỗi sublane chỉ xét xe đầu tiên.
- Làn ra được rút lúc sinh xe, không phụ thuộc tình trạng các làn ra lúc tới nút.
- Hệ số quãng $\chi$ bị chặn ở 1,6. Ô tô SE có $R/r = 1{,}94$, nên trên cung nó chạy nhanh hơn trần tốc độ thật khoảng 21 %.
- Mốc thời gian (29) của mọi luồng khác dùng toạ độ chưa nhân $\chi$, nên ngắn hơn thật trên cung; nửa gia tốc bù một phần.
- Đi sau một xe đi thẳng ở vùng nhập chưa được hỗ trợ: xe quay đầu phải chờ xe đó ra hết connector.
- Luồng phụ, xe đã cam kết, xe sót dùng mốc thời gian (29) với nửa gia tốc khi ra khỏi vùng; sau khi cam kết, cặp kề bên vẫn bị coi là xung đột.
- Xe đi thẳng chưa phản ứng theo cỡ khe (đi tiếp, né, nhường); mới có điểm dừng trước vùng và né ngẫu nhiên.
- Bán kính xe nặng, xe máy và các giá trị hình học là của một nút (Lê Văn Lương – Hoàng Đạo Thúy); nơi khác phải tính lại.

---

## Phụ lục A. Công thức gộp

**Hình học.**

$$\Gamma(\varphi) = (s_c - r\sin\varphi,\ y_c + r\cos\varphi),\quad r = \tfrac{m + kW}{2},\quad y_c = y_i - r,\quad s_c = \min(s_{stop}, s_{nose}, s_{exit}) - 0{,}5 \quad (1), (2)$$

$$R(j, k) = \tfrac{m + kW}{2} + (j + \tfrac{N_s}{2})W,\qquad e = j + k,\qquad \ell_{vào} = n_{in} - N_s - j \quad (3), (23)$$

$$R_{ôtô}(j, k) \ge R_P = 6{,}4,\ j \le 2,\ j + 2 \le n_k;\qquad E_{a,c} = \{e : e_{min} \le e \le e_{min} + E_{max}\} \quad (4), (6)$$

**Tốc độ và chuyển động.**

$$v \le \min\{40/3{,}6,\ \sqrt{a_{lat}R}\},\quad v_{cua}(x) \le \sqrt{v_{cua}(x + \Delta s)^2 + 2b_{cua}\Delta s},\quad \dot v = \alpha\Big[1 - (v/v_0')^4 - (s^*/d_{xe})^2\Big] \quad (12), (13), (15)$$

**Hướng và làn ra.**

$$P(e) = \frac{q^{e - e_{min}}}{\sum_{e'} q^{e' - e_{min}}},\qquad U_i = \mathrm{splitmix64}(\text{hạt giống}, \text{mã xe})/2^{64} \quad (22), (24)$$

**Thời gian và khe.**

$$t_u = \mathcal T\big(d_u;\ \min(v, v_m),\ \tfrac{\alpha_u}{2},\ v_m\big),\quad d_u \in \{\mathcal D(x_u, s_M),\ \mathcal D(x_u, a_{out}) + L_u,\ \mathcal D(x_u, s_M) + L_u\},\qquad t_f = d_f/v_f\ (v_f \ge 2)\ \text{hoặc}\ \mathcal T(\cdot),\qquad TG = t_f - t_u \quad (26), (27), (28)$$

$$\text{đi sau: } t^{ra}_f + g_u \le t^{vào}_u\ (30);\qquad \text{đi trước: } t^{vào}_f \ge t^{ra}_u + \tau_u\ (31)$$

**Dám đi.**

$$V_{xm} = 2{,}449\,TG - 0{,}045\,EWT + 0{,}198\,MC1 - 2{,}257,\quad V_{ôtô} = 2{,}887\,TG + 0{,}127\,EWT + 0{,}165\,V_1 - 4{,}225 \quad (32), (33)$$

$$P_c = \frac{1}{1 + \exp(-V_c)},\qquad EWT = \min\!\Big(40,\ w + t_f + \frac{L_2}{V_2}\Big),\qquad \text{đi khi } U_i < P_c \quad (34), (35)$$

**Đi được.**

$$b^{[1]} = \frac{\Delta v^2}{2(D_f - v_u t_u - \Delta v\,\tau_f)},\quad b^{[2]} = \frac{2(v_f t_u - D_f)}{(t_u - \tau_f)^2},\quad b^{[3]} = \frac{v_f^2}{2(D_f - v_f\tau_f)},\quad b_{req} \le b_{safe} = 3 \quad (41), (42), (43)$$

**Quyết định.**

$$d_q = \frac{v^2}{2b} + s_g + 2,\quad x_w = a_{in,1} - s_g,\quad \mathrm{GO} = \bigwedge \mathrm{OK}_{ph} \wedge \bigwedge \mathrm{OK}_{ch} \wedge \mathrm{DAM},\quad \text{ĐI} = \mathrm{GO} \vee \mathrm{KDK} \quad (45), (46), (49), (50)$$

$$\kappa \leftarrow \kappa \vee [\neg\mathrm{BAM} \wedge (C_A \vee C_B)],\quad C_A = \mathrm{GO} \wedge \neg CS(v;\ b,\ a_{in,1} - s_g - x_u),\quad C_B = \text{thân trong vùng có đối thủ khác nhánh} \quad (51)$$

---

## Phụ lục B. Mô hình nằm ở đâu trong code, phần chưa làm

Mọi hàm ở bảng này nằm trong `python-simulation/simulation/python_simulation/junction_negotiation.py`, trừ khi ghi khác.

| Nội dung | Mục, công thức | Hàm |
| --- | --- | --- |
| Hình học, connector | 2.1–2.7, (1)–(9) | `scripts/build_layout.py` |
| Điểm nhập $M$ | 2.8 | `SimulatorAdapter._merge_point` |
| Vùng xung đột | 2.9, (10), (11) | `ZoneMap._compute`, `_body_half` |
| Bốn quan hệ | 2.10 | `_uturn_relation`; bỏ vùng kề bên khi dựng danh sách trong `decide` |
| Hệ số quãng $\chi$, quãng thật | 7.2 | `python_sim._curve_profile`, `path_distance` |
| $U_i$ | 4.4, (24) | `_driver_draw`, `splitmix64` |
| $t_u$, $t_f$, $TG$ | 7, (25)–(28) | `travel_time`, `_uturn_times` |
| Đi sau, đi trước | 7.5, (29)–(31) | `arrival`, `leave`, `zone_verdict` |
| Dám đi, $EWT$ | 8, (32)–(36) | `accept_probability`, `_uturn_path`, `_platoon_length` |
| Đi được | 9, (38)–(43) | `follow_decel`, `_uturn_times` |
| Luồng phụ, xe sót | 10 | `zone_verdict`, `weave`, `order_active` |
| Quyết định | 11.1–11.4, (45)–(50) | `_uturn_path`, `decide` |
| Hành lang rẽ trái, $\ell$, $H_1$, luật đoạn, lấn dòng | 11.3, (46a) | `_left_span`, `SimulatorAdapter.left_corridor_bands`, `decide` |
| Cam kết | 11.5, (51) | `decide` |
| Xe đi thẳng phản ứng | 12.1, (52) | `eval_edge` trong `decide` |

**Chưa làm:**

- đi **sau** một xe đi thẳng ở vùng nhập: vẫn chờ xe đó ra hết connector;
- luồng phụ, xe đã cam kết, xe sót: dùng mốc thời gian (29), chưa nhân $\chi$; sau khi cam kết, cặp kề bên vẫn bị coi là xung đột, và xe đi thẳng vẫn có thể bị giữ vì một xe quay đầu chạy kề bên;
- phản ứng của xe đi thẳng theo cỡ khe (đi tiếp, né, nhường);
- lách dần sang làn muốn khi đang quay (giai đoạn 2 theo kiểu Vu & Shimizu): xe vẫn đi trên một cung cố định; xe máy chưa quay sát rồi tách ra làn ngoài. Sẽ được thay bằng quay đầu theo động học (mục 0, `MO_HINH_QUAY_DAU_DONG_HOC.md`);
- ba sai lệch động học ở mục 3.1 (trần tốc độ trên cung ngắn và đoạn chữ S, hệ số quãng bị chặn 1,6, xe máy đang chạy vẫn trượt ngang): đang sửa;
- chọn làn ra theo tình trạng lúc tới nút;
- xe quay đầu không có quyền ưu tiên nào so với xe rẽ phải và rẽ trái. Ở SE và NW, phần lớn thời gian ô tô đứng chờ ở vạch là vì xe rẽ phải nhập vào làn ra, chứ không phải vì dòng đi thẳng. Luật lấn dòng chỉ ép được xe đi thẳng. Công tắc thử `uturn_force_right` (tắt) cho ép thêm xe rẽ phải chưa cam kết;
- xe đã vào hành lang mà bị chặn ngay sau đó vẫn có thể đứng lại trong hành lang (seed 3, xe 819 ở SE đứng 23 s). Công tắc thử `uturn_commit_entry` (tắt) chưa giải quyết được;
- phép rút crc32 của xe rẽ trái (tương quan giữa các cặp).

---

## Tài liệu tham khảo

- Vu A. T., Shimizu T. (2010). *An analysis of the interactions between vehicle groups at intersections under mixed traffic flow conditions*. J. EASTS 8. Logit chấp nhận khe (Bảng 1), nhóm xe, phản ứng của xe đi thẳng (Hình 6).
- Sil G. và cs. (2018). *Merging process of U-turns at uncontrolled median openings under mixed traffic conditions*. Transport 33(2): 370 đến 379. Các kiểu nhập dòng khi quay đầu.
- AASHTO (2011). *A Policy on Geometric Design of Highways and Streets (Green Book)*, Bảng 2-2b: bán kính quay tối thiểu của xe thiết kế P và SU.
- SUMO: `NBRequest::setBlocking` (luồng quay đầu luôn là bên bị cấm); `jmTimegapMinor`; xe sót và `MSLink::blockedByFoe`.
- Luật Trật tự, an toàn giao thông đường bộ số 36/2024/QH15, Điều 11 và Điều 15.
- Treiber M., Hennecke A., Helbing D. (2000). Mô hình IDM. Kesting A. và cs. (2007): MOBIL (đổi làn).
- Ben-Akiva M., Lerman S. (1985). *Discrete Choice Analysis*: logit đa thức.
- Naseri và cs. (2017); Trinh và cs. (2018); Kanagaraj và Treiber (2018): đường Bezier cho dịch ngang và nón hướng $\delta_{max}$.
- Chauhan, Dhamaniya, Arkatkar (2022), Transportation Research Part F 89: 222 đến 235: quyết định dừng hoặc đi khi đèn vàng.
- Chiou Y.-C., Chang C.-H. (2010), Accident Analysis & Prevention 42: 1057 đến 1065: quyết định dừng hoặc đi khi có đếm ngược đèn xanh.
- McGee H. và cs. (2012): thời gian phản ứng phanh khi đèn vàng.
- Lee, Polak, Bell (2009): chọn khoảng trống ngang của xe máy khi lách.
