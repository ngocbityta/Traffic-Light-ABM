# Dàn ý mục 3.3.2 *U-turn maneuvers*

Người viết: Nguyễn Duy. Vị trí: khung `\ownerpart{Duy}` ở `manuscript.tex`, mục `sec:uturn`.
Độ dài dự kiến: khoảng 1 trang. Mục này chỉ mô tả luật mặc định đang chạy (*U-turn creeping*).

Các ý dưới đây đã đối chiếu với code hiện tại (HEAD `e7175d1`, 17/12/2026) và với thuật ngữ, số
hình, số bảng, số công thức trong `manuscript.pdf`. Đường dẫn code tính từ gốc repo.

Xem file này bằng **Markdown Preview** (`Ctrl+Shift+V`) để hiện công thức và hình.

---

## Thuật ngữ và ký hiệu theo bài

| Dùng trong bài | Ý nghĩa | Chỗ định nghĩa trong bài |
|---|---|---|
| *U-turn creeping* | luật mặc định của xe quay đầu (nhích và claim vùng xung đột) | mục 3.3.1, luật 4 |
| *group claiming*, *keep-clear stopping*, *row spreading* | ba luật rẽ trái | mục 3.3.1 |
| *claim* (a conflict zone) | giữ quyền vào một vùng xung đột | mục 3.3.1, luật 1 |
| *conflict zone*, tập $\mathcal{Z}$ | vùng xung đột | mục 3.1, Table 1 |
| *box* | khu vực trong nút | mục 3.3.1, 3.4 |
| *left-turn path* | đường đi của xe rẽ trái | mục 3.3.1, 4.2 |
| *leftover vehicle* | xe sót từ pha trước | mục 3.3.3 (v) |
| *emergency deceleration* | phanh khẩn | mục 3.3.1, luật 1 |
| *opposing through vehicle* $j$ | xe đi thẳng ngược chiều | Eq. (5) |
| $T_g$ | khe: thời gian tới của $j$ trừ thời gian $i$ cần để thoát vùng | Eq. (5) |
| $\text{EWT}_i$, $N_{\mathrm{mc},i}$, $P_{\text{accept}}(i,j)$ | các đại lượng của logit | Eq. (5) |
| $s_i, v_i$; $a, b, T, s_0$ | vị trí, tốc độ; tham số IDM | Table 1, Table 3 |
| $v_{\text{cap}}(s)$, $v_{\text{road}}$, $a_{\text{lat}}$, $R(s)$ | giới hạn tốc độ trên cung | mục 3.2.1 |
| MC, Car, HV | ba loại xe | Table 3 |

Số trong PDF hiện tại: Fig. 1 = sơ đồ 4 lớp (TikZ); **Fig. 2 = hình học nút (`fig:site`), Fig. 2b là
box có đường quay đầu**; Fig. 3 = cơ học. Table 3 = tham số xe (`tab:fleet`). Eq. (5) = logit
(`eq:logit_gap`). Khi viết LaTeX dùng `\ref`/`\eqref`, không gõ số.

Ký hiệu **không được dùng lại** vì bài đã dùng cho việc khác:

- $U$ là hàm đếm ngược ở mục 3.4, nên số ngẫu nhiên của người lái đặt là $\xi_i$.
- $\tau$ là các hằng $\tau_{\text{claim}}, \tau_{\text{wd}}, \tau_{\text{sq}}$, nên hàm thời gian đặt là
  $\mathcal{T}(\cdot)$.
- $T$ là time headway của IDM (0,6 s MC; 1,2 s Car), nên khoảng an toàn khi đàm phán (0,5 s; 1,0 s)
  đặt là $h_j$.
- Bài dùng $j$ cho xe ngược chiều, không dùng $f$.

Ký hiệu riêng của mục này: $i$ là xe quay đầu; $z_i^{\text{in}}, z_i^{\text{out}}$ là hai mốc của vùng
xung đột trên đường đi của $i$ (tương tự $z_j^{\text{in}}$ cho $j$); $L_i$ là chiều dài xe (Table 3);
$v_{0,i}$ là tốc độ mong muốn, đã giới hạn bởi $v_{\text{cap}}(s)$.

Đề xuất đưa vào bài 4 công thức **(U1), (U3), (U4), (U6)**. Các công thức còn lại chỉ để kiểm tra,
trong bài mô tả bằng lời.

---

## Câu mở đầu

- Mục này áp dụng cho pha cho phép (permissive): xe quay đầu có xanh cùng lúc với xe rẽ trái cùng
  nhánh và với opposing through vehicles. Khi đó xe quay đầu là luồng phải nhường nhiều nhất trong
  box.

---

## Đoạn 1: Đường đi và chọn sublane ra

- Connector nằm trong box (Hình U1). Từ vạch dừng, connector đi thẳng một đoạn ngắn, quay nửa vòng
  tròn quanh một tâm ngay trước mũi median, rồi đi thẳng ra chiều ra.
- Điểm xuất phát (đếm sublane từ median ra):
  - MC ở sublane sát median;
  - Car ở sublane thứ ba, tức chừa hai sublane sát median.
- Sublane ra $e$ được rút một lần lúc sinh xe:
  - MC: tối đa 4 lựa chọn, từ sublane ra gần median nhất có connector tới 3 sublane xa hơn; rút theo
    (U1);
  - Car: tối đa 3 cặp sublane, gồm cặp nằm giữa đường ra và một cặp mỗi bên; bỏ cặp nào chạm hai
    sublane trong cùng hoặc hai sublane ngoài cùng (để dành cho MC); rút đều.
  - Số lựa chọn thực tế tùy bề rộng đường ra. Ở nút nghiên cứu, mọi nhánh đều đủ 4 (MC) và 3 (Car).
- HV không quay đầu. Xe HV được sinh với hướng quay đầu thì chuyển thành rẽ trái (cùng hành lang,
  cùng pha).
- Tốc độ trên cung theo $v_{\text{cap}}(s) = \min\big(v_{\text{road}}, \sqrt{a_{\text{lat},i}R(s)}\big)$
  của mục 3.2.1.

**(U1) Chọn sublane ra — đưa vào bài**

$$
P_i(e) = \frac{q^{\,e-e_{\min}}}{\sum_{e' \in \mathcal{E}_i} q^{\,e'-e_{\min}}},
\qquad \mathcal{E}_i \subseteq \{e_{\min}, \dots, e_{\min}+3\},\qquad q = 0.5
$$

Áp dụng cho MC. Với Car: $P_i(e) = 1/|\mathcal{E}_{\text{Car}}|$, $|\mathcal{E}_{\text{Car}}| \le 3$.
Với $q = 0{,}5$ và đủ 4 lựa chọn: 53 / 27 / 13 / 7 %.

> **Nguồn và việc cần làm.** Công thức là giả định mô hình (commit `0f85f43`, 30/11/2026), không lấy
> từ dữ liệu. Nó là logit đa thức với tiện ích giảm tuyến tính theo khoảng cách tới sublane trong
> cùng, và $q = 0{,}5$ là giá trị tự chọn.
> **Trích dẫn khi viết:** \cite{benakiva1985} (Ben-Akiva & Lerman 1985, *Discrete Choice Analysis*),
> đã thêm vào `references.bib` ngày 17/12/2026. Trích cho dạng logit đa thức, không phải cho giá trị $q$.
> **Cần kiểm tra với số liệu thực** trước khi đưa vào bài: dùng video để đo xe quay đầu ra sublane
> nào, ước lượng lại $q$, và xem lựa chọn có phụ thuộc vào giao thông lúc đó không (nếu có thì phải
> đổi dạng công thức).

**Hình U1 — một hình duy nhất cho cả mục** (file cho bài: `fig_uturn.pdf`, vẽ bằng
`manuscript/mo_phong/fig_uturn.py` từ simulator hiện tại)

![Hình U1: đường quay đầu, sublane ra và các dòng xe gặp phải](fig_uturn.png)

Cách đọc:

- Xe quay đầu đi vào từ dải "U-turners" trên chiều vào (phía trên, đi sang trái) và qua vạch dừng.
- Xe vòng quanh median, rồi ra chiều ra của cùng nhánh (phía dưới, đi sang phải).
- Mỗi đường mảnh là đường tâm của một lựa chọn sublane ra: MC xanh dương, Car cam. Nhánh vẽ trong hình
  có đủ số lựa chọn tối đa (MC 4, Car 3).
- Hai dải mờ là hai dòng xe mà xe quay đầu gặp: tím là dòng rẽ trái của cùng nhánh, xám là dòng đi
  thẳng từ nhánh đối diện.

Hình là mô hình tổng quát nên không ghi tên hướng. Mọi nhánh có chỗ quay đầu qua median đều có cùng
cách bố trí các dòng xe. Hình đúng tỷ lệ (có thước 5 m), mọi thứ lấy thẳng từ simulator:

- **Đường, sublane, vạch dừng:** lấy từ hình học đường. Mũi median bo tròn, bán kính bằng nửa bề rộng
  median.
- **Luồng vào:** gộp làm một dải, gồm mọi sublane mà xe quay đầu có thể xuất phát. MC xuất phát ở
  sublane sát median; Car xuất phát ở cặp sublane cách median 2 sublane.
- **Đường quay đầu:** đường tâm connector của từng lựa chọn, không vẽ thân xe.
- **Hai dòng xe:** vẽ đủ mọi sublane của mỗi dòng.
- **Chỗ gặp nhau** (theo vùng xung đột của simulator):
  - MC chỉ gặp sublane rẽ trái trong cùng, đi chung một đoạn ngay sau vạch dừng. Với dòng đi thẳng,
    MC gặp vài sublane sát median, ở chỗ nhập dòng.
  - Car đi vòng rộng hơn, nên cắt qua nhiều sublane rẽ trái, rồi cắt qua nhiều sublane đi thẳng trước
    khi nhập dòng.
  - Hình chỉ ghi hai nhãn: "cross the left turners" và "merge into through traffic". Vùng xung đột
    không được tô riêng.

Hình dùng cho cả ba đoạn: đoạn 1 (đường đi, sublane ra), đoạn 2 (đối thủ: dòng đi thẳng), đoạn 3
(dòng rẽ trái).

Code (`python-simulation/simulation/python_simulation/python_sim.py`): `UTURN_CAR_MIN_START` (183),
`UTURN_DELTA_MAX = 3` (177), `uturn_exit_weights` (211), dựng lựa chọn (1863–1889),
`_draw_uturn_option` (2535), HV đổi sang rẽ trái (2636–2643), `curve_lat_accel = 3.0` (1674),
`road_cap = 40 km/h` (1499).

---

## Đoạn 2: Quyết định đi hay chờ

- **Đối thủ:** opposing through vehicle $j$ đang có xanh, chưa cam kết, chưa vào vùng và sẽ tới vùng
  trước khi xe quay đầu đi qua. Xe nào sẽ qua trước thì không tính.
- **Trường hợp đặc biệt:**
  - $j$ đang đứng bị kẹt thì xe quay đầu được đi;
  - $j$ đứng chờ quá 2,0 s (MC) hoặc 3,0 s (Car) thì *take back* vùng, xe quay đầu phải chờ
    (cơ chế (i) của mục 3.3.3, chỉ cần dẫn lại).
- **Trước điểm quyết định:** chưa quyết gì (U10).
- **Tại điểm quyết định:**
  - nếu $j$ phải phanh quá 3 m/s² thì chờ (sàn an toàn, U5);
  - nếu leader của nhóm vừa đi thì xe sau theo leader, như xe rẽ trái ở mục 3.3.1;
  - còn lại xét **một** khe là $T_g$ nhỏ nhất trong các đối thủ (U3), rồi quyết định bằng logit (U4).
- **Logit:** Eq. (5) với hệ số của Tuan and Shimizu \cite{tuan2010}. Ghi rõ đây là mô hình ước lượng
  cho xe rẽ trái, mượn sang cho xe quay đầu.
- **EWT định nghĩa lại:** ở Eq. (5), $\text{EWT}_i$ là thời gian $i$ đã chờ. Với xe quay đầu, EWT cộng
  thêm thời gian cho đoàn xe đi thẳng phía sau $j$ qua hết (U4). Cần nói rõ trong bài.
- **Số ngẫu nhiên:** mỗi người lái có một $\xi_i \sim \mathcal{U}(0,1)$ cố định cả đời xe, xét lại ở
  mọi bước. Khác xe rẽ trái, vốn rút một số cho mỗi cặp $(i, j)$ (mục 3.3.1).
- **Cam kết:** đã đi thì không quay lại.

**(U2) Thời gian đi hết quãng $d$ — chỉ để kiểm tra, dùng trong (U3) và (U8)**

$$
\mathcal{T}(d;\,v_0,a,v_{\max}) =
\begin{cases}
\dfrac{-v_0+\sqrt{v_0^2+2ad}}{a}, & d \le d_{\text{acc}} \\[2ex]
\dfrac{v_{\max}-v_0}{a} + \dfrac{d-d_{\text{acc}}}{v_{\max}}, & d > d_{\text{acc}}
\end{cases}
\qquad d_{\text{acc}} = \frac{v_{\max}^2-v_0^2}{2a}
$$

**(U3) Khe $T_g$ của xe quay đầu — đưa vào bài**

$$
T_{g,ij} = t_j - t_i,
\qquad
t_j =
\begin{cases}
d_j / v_j, & v_j \ge 2~\text{m/s} \\
\mathcal{T}(d_j;\,v_j,a_j,v_{0,j}), & \text{otherwise}
\end{cases}
$$

$$
t_i = \mathcal{T}\!\left(d_i;\ \min(v_i,v_{0,i}),\ \tfrac{1}{2}a_i,\ v_{0,i}\right),
\qquad
T_{g,i}^{*} = \min_j T_{g,ij}
$$

$d_j$ là quãng từ mũi xe $j$ tới vùng; $d_i$ là quãng xe quay đầu phải đi tới khi thoát vùng, cộng
$L_i$ nếu cắt ngang dòng. Gia tốc của $i$ lấy một nửa để thận trọng.

**(U4) EWT và luật quyết định — đưa vào bài**

$$
\text{EWT}_i = \min\!\left(\text{EWT}_{\max},\ t^{\text{wait}}_i + t_j + \frac{L^{\text{pl}}_j}{\max(v_j,\,2)}\right),
\qquad
\text{go}_i \iff \xi_i < P_{\text{accept}}(i,j^{*})
$$

$\text{EWT}_{\max} = 40$ s; $L^{\text{pl}}_j$ là chiều dài đoàn xe đi thẳng phía sau $j$ (khoảng hở
≤ 4,0 m); EWT giữ cố định khi xe đã chạy ($v_i \ge 0{,}1$ m/s). $j^{*}$ là đối thủ có khe nhỏ nhất.
$P_{\text{accept}}(i,j)$ là Eq. (5), tính với $T_{g,i}^{*}$ và $\text{EWT}_i$ ở trên.

**(U5) Sàn an toàn — mô tả bằng lời**

Xe quay đầu chờ nếu $b_{\text{req}} > b_{\text{safe}} = 3$ m/s². $b_{\text{req}}$ là mức phanh đều nhỏ
nhất mà $j$ phải dùng, sau thời gian phản ứng $h_j$ (0,5 s MC; 1,0 s Car), để mũi xe ở sau vùng cho
tới khi xe quay đầu thoát vùng.

**(U10) Điểm quyết định — mô tả bằng lời**

$$
z^{\text{in}}_{i,1} - s_i > \frac{v_i^2}{2b_i} + s_{0,i} + 2.0~\text{m}
\quad\Longrightarrow\quad \text{before the decision point}
$$

$z^{\text{in}}_{i,1}$ là vùng đầu tiên phía trước. Trước điểm này, xe chỉ đi tiếp nếu $T_g \ge 3$ s
và $j$ tới vùng sau khi $i$ đã ra khỏi vùng cộng $h_i$.

**Hình:** xem Hình U1 ở đoạn 1. Đối thủ là dòng đi thẳng (dải xám): đường của MC ôm sát median nên
chủ yếu **nhập dòng**; đường của Car vòng rộng nên **cắt ngang** nhiều sublane đi thẳng rồi mới nhập
dòng, vì vậy Car có nhiều đối thủ hơn. Dòng rẽ trái (dải tím) là chỗ áp dụng luật ở đoạn 3.

Code (`python-simulation/simulation/python_simulation/junction_negotiation.py`): `_uturn_path`
(1079–1168), `travel_time` (562), `_uturn_times` (954), chọn khe nhỏ nhất (1149),
`_platoon_length` (978), `follow_decel` (576), `uturn_safe_decel = 3.0` và `uturn_ewt_max = 40.0`
(409–410), `timegap_moto`/`timegap_car` (241–242), `group_gap = 4.0` (270), `reclaim_after_*`
(1112–1117), `decision_margin = 2.0` (371), `logit_far_gap = 3.0` (361), `_driver_draw` (890),
`_draw` của xe rẽ trái (885).

---

## Đoạn 3: Luật *U-turn creeping*

- **Lý do:** nếu chờ cả đường đi trống, xe quay đầu đứng lâu ở vạch dừng lúc xanh và chặn hàng phía sau.
- **Nhích (creep):** đi qua từng conflict zone một, tiến tới sát vùng đang bị chặn, tối đa 1,0 m/s
  khi phía trước còn vùng bị chặn hoặc đang được claim (U9).
- **Claim vùng xung đột (U6):** khi cách vùng bị chặn ≤ 2 m, xe quay đầu claim vùng đó. Opposing
  through vehicle chưa vào vùng phải dừng nếu còn dừng được với 60 % emergency deceleration, cùng
  ngưỡng với group claiming. Ý tưởng nhập làn hợp tác lấy từ \cite{hidas2005} (đã có trong bib,
  chưa được trích ở đâu trong bài).
- **Xe rẽ phải chưa cam kết (U7):** xe rẽ phải đi vào cùng chiều ra với xe quay đầu thì nhường sớm
  bằng phanh êm $b$ khi xe quay đầu đứng đầu hàng lúc xanh.
- **Giữ claim** cho tới khi qua vùng, không dừng rồi đi liên tục.
- **Không nhích muộn (U8):** không vượt vạch dừng khi xanh còn lại ngắn hơn thời gian cho cả lượt quay.
- **Không bao giờ claim với:** xe rẽ trái, leftover vehicles, xe đã cam kết, xe không dừng kịp.
- **Với xe rẽ trái cùng nhánh:**
  - xe quay đầu chỉ vào vùng nằm trên left-turn path khi vùng đó trống;
  - MC rẽ trái được lách vòng qua xe quay đầu đang đứng.

**(U6) Điều kiện claim — đưa vào bài**

$$
\text{claim}_{i \to j}
\iff
\underbrace{z_i^{\text{in}} - s_i \le d_{\text{claim}}}_{i\ \text{is at the zone}}
\ \wedge\
\underbrace{\frac{v_j^2}{2\,\phi\,b^{\text{emg}}_j} \le z_j^{\text{in}} - s_j - s_{0,j}}_{j\ \text{can still stop}},
\qquad d_{\text{claim}} = 2~\text{m},\quad \phi = 0.6
$$

$b^{\text{emg}}$ là emergency deceleration (7,5 m/s² trong code), nên $\phi\, b^{\text{emg}} = 4{,}5$
m/s². Không áp dụng nếu $j$ đã ở trong vùng.

**(U7) Xe rẽ phải nhường sớm — mô tả bằng lời**

$$
\frac{v_j^2}{2\,b_j} \le z_j^{\text{in}} - s_j - s_{0,j}
$$

Như vế 2 của (U6) nhưng dùng phanh êm $b$ (Table 3) và không cần vế 1. Áp dụng khi xe quay đầu đứng
đầu hàng lúc xanh và xe rẽ phải (đi vào cùng chiều ra) chưa cam kết.

**(U8) Không nhích muộn — mô tả bằng lời**

$$
g^{\text{rem}} \ge \mathcal{T}\!\left(d^{\text{path}}_i + L_i;\ v_i,\ a_i,\ v_{0,i}\right)
$$

$g^{\text{rem}}$ là thời gian xanh còn lại, không tính vàng; $d^{\text{path}}_i$ là phần đường quay đầu
còn lại. Không thỏa thì xe không vượt vạch dừng.

**(U9) Tốc độ nhích — mô tả bằng lời**

$$
v_i \le 1.0~\text{m/s} \quad \text{while a zone ahead is blocked or claimed}
$$

Ngoài ra vẫn áp dụng $v_{\text{cap}}(s)$ của mục 3.2.1.

**Hình U3 — tùy chọn: sơ đồ U-turn creeping.** Chưa có, phải vẽ mới bằng TikZ, cùng kiểu với Fig. 1.
Các ô gợi ý:

1. Xe quay đầu tới gần vạch dừng, đèn xanh
2. Xanh còn đủ cho cả lượt quay? (U8) → không: chờ ở vạch dừng
3. Trước điểm quyết định? (U10) → có: chỉ đi nếu $T_g \ge 3$ s
4. Với từng $j$: sàn an toàn (U5) → theo leader → logit với $\xi_i$ (U3, U4)
5. Bị chặn → nhích tới sát vùng, $v \le 1{,}0$ m/s (U9)
6. Cách vùng ≤ 2 m và $j$ dừng kịp? (U6) → có: claim, $j$ dừng; giữ claim tới khi qua vùng
7. Đã đi → cam kết, không quay lại

Nhánh phụ: xe rẽ phải chưa cam kết nhường sớm (U7); không claim với xe rẽ trái, leftover vehicles,
xe đã cam kết.

Code (`junction_negotiation.py`): `uturn_creep_claim`, `uturn_creep_speed = 1.0`,
`uturn_claim_distance = 2.0` (455–463), `logit_force_decel_share = 0.6` (358), `_claims`
(1043–1066), `can_stop` (756), `_uturn_clear_time` (1068), kiểm tra hết xanh (1980–1983), MC rẽ trái
lách vòng (4167–4170). Trong code công tắc tên là `uturn_creep_claim`; trong bài chỉ gọi là
*U-turn creeping*.

---

## Bảng tham số

Có thể làm bảng riêng nhỏ, hoặc chú thích dưới Table 3.

| Tham số | Giá trị | Nguồn |
|---|---|---|
| Hệ số logit | Eq. (5) | Tuan and Shimizu \cite{tuan2010}, mượn từ rẽ trái |
| Sàn phanh an toàn $b_{\text{safe}}$ | 3 m/s² | tự chọn |
| $\text{EWT}_{\max}$ | 40 s | tự chọn |
| Khoảng tạo nhóm | 4,0 m | dùng chung với group claiming |
| Tốc độ nhích | 1,0 m/s | tự chọn |
| Khoảng claim $d_{\text{claim}}$ | 2 m | tự chọn |
| Phần emergency deceleration khi bị claim $\phi$ | 0,6 | dùng chung với group claiming |
| $q$ chọn sublane ra (MC) | 0,5 | tự chọn; dạng công thức theo \cite{benakiva1985}; cần kiểm bằng video |
| $a_{\text{lat}}$ trên cung (MC, Car) | 3 m/s² | dùng chung |
| Số lựa chọn sublane ra tối đa | MC 4, Car 3 | tự chọn (`UTURN_DELTA_MAX = 3`; cặp giữa ± 1) |
| Vị trí xuất phát của Car | sublane thứ ba tính từ median | tự chọn |

Đầu vào riêng của nút nghiên cứu (không phải tham số của mô hình, nên tách khỏi bảng trên khi viết):

| Đầu vào | Giá trị ở nút nghiên cứu | Nguồn |
|---|---|---|
| $v_{\text{road}}$ | 40 km/h | giới hạn tốc độ của đường |
| Hình học: bề rộng median, số sublane các nhánh | theo Fig. 2 | đo trên ảnh vệ tinh |
| Tỷ lệ quay đầu | lấy từ video | mô hình chưa hiệu chỉnh: 1/3 tỷ lệ rẽ trái |
| Pha đèn cho phép quay đầu | theo kế hoạch pha | quan sát tại nút |

---

## Hình không dùng

- `hinh01b_hinh_hoc.png` và `hinh07_vung_xung_dot_NE.png`: đã được thay bằng `fig_uturn.pdf` (Hình U1).
  `hinh07` vẽ Car trên connector `NE_NE_k1`, không còn nằm trong lựa chọn của Car.
- `hinh08_luong_quyet_dinh.png`: sơ đồ quyết định ngày 29/11. Còn bước "(g) chờ đủ khe cả đường"
  và không có claim, nên sai với bản mặc định hiện tại.
- `hinh12_lan_ra_ngau_nhien.png`: Car vẫn chọn sublane ra theo luật hình học và xuất phát ở j = 0, 1.
  Đã cũ từ ngày 06/12.
- Các hình còn lại (`hinh01a`, `hinh02`–`hinh06`, `hinh09`–`hinh11`) là hình kỹ thuật nội bộ (hệ toạ
  độ, mối nối, bổ đề logit, đồ thị chờ), không cần cho bài.

## Cần chốt trước khi viết

1. Đưa bốn công thức (U1), (U3), (U4), (U6) vào bài như đề xuất, hay ít hơn?
2. Bảng tham số đứng riêng hay gộp vào Table 3?
3. Hình: chỉ dùng `fig_uturn.pdf` (Hình U1), hay thêm cả Hình U3 (sơ đồ)? Bài đã khá dày.

## Để dành cho mục 7.5 (không viết ở 3.3.2)

Biến thể *Ref-UTurn* chỉ dùng để so sánh trong thí nghiệm, nên chỉ cần định nghĩa một câu ở mục 7.5:

- Ref-UTurn = vẫn nhích từng conflict zone nhưng tắt claim, giới hạn 1,0 m/s, xe rẽ phải nhường
  sớm, kiểm tra hết xanh, MC rẽ trái lách vòng. Code: `manuscript/mo_phong/run_experiments.py`
  dòng 227 (`uturn_creep=True, uturn_creep_claim=False`).
- Không mô tả nó là "wait until the whole path is clear" và không trích \cite{sil2018}: gợi ý cũ
  trong khung `\ownerpart` sai ở điểm này.
- Câu ở mục 3.3.1, luật 4 ("Its reference variant is called Ref-UTurn") đang trỏ sang 3.3.2. Nhờ
  Khải đổi thành trỏ sang mục 7.5.

## Việc liên quan ở phần của người khác (báo Khải)

- Mục 3.3.1 (dòng 416 của `manuscript.tex`) nói mọi xe rút một số ngẫu nhiên cho mỗi xe ngược chiều.
  Đúng với xe rẽ trái, không đúng với xe quay đầu. Hoặc sửa câu đó, hoặc để mục 3.3.2 nói rõ ngoại lệ.
- Mục 3.3.1 định nghĩa $\text{EWT}_i$ là thời gian $i$ đã chờ; xe quay đầu dùng định nghĩa mở rộng (U4).
- Table 3: điền $a_{\text{lat}} = 3$ m/s² cho MC và Car (bài đang ghi "--").
- Ghi giá trị emergency deceleration (7,5 m/s²) ở mục 3.3.1 hoặc Table 3.
