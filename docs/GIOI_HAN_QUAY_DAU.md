# Giới hạn hình học và tốc độ khi quay đầu: cách tính và cách chọn

*Viết ngày 04/12/2026. Bổ sung cho `MO_HINH_QUAY_DAU.md` (mục 2.2, 2.3, 3.1), để tính tay và kiểm tra lại.*

Hai giới hạn quyết định một xe quay đầu đi đường nào và nhanh đến đâu:

1. **Bán kính quay tối thiểu $R_P$**: chặn đường đi. Đi chậm đến đâu cũng không được cua gắt hơn mức này.
2. **Gia tốc ngang cho phép $a_{lat}$**: chặn tốc độ trên đường đã chọn.

Cả hai là **tham số do mô hình đặt**. Giá trị phải nằm trong mức mà chiếc xe đang mô phỏng làm được ngoài thực tế.

## 1. Số đầu vào

| Ký hiệu | Ý nghĩa | Giá trị | Loại |
|---|---|---|---|
| $W$ | bề rộng sublane | 1,05 m | mô hình |
| $m$ | bề rộng dải phân cách | SE 2,5 · NW 2,6 · NE 7,8 · SW 7,9 m | đo trên bản đồ (`build_layout.py`) |
| $n_{out}$ | số sublane đường ra | SE 8 · NW 9 · NE 12 · SW 11 | đo trên bản đồ |
| $N_s$ | số sublane xe chiếm | xe máy 1, ô tô 2, xe nặng 3 | mô hình |
| $j$ | vị trí xuất phát, đếm từ dải phân cách | 0, 1, 2 (hành lang rẽ trái) | luật |
| $k$ | họ connector `{arm}_{arm}_k{k}` | 0, 1, 2, … | |
| $e = j + k$ | sublane ra; ô tô chiếm $e$ và $e+1$ | | |
| $\ell \times B$ | ô tô dài × rộng | 4,5 × 1,7 m | mô hình |
| $R_P$ | bán kính quay tối thiểu của ô tô | 6,4 m | `min_turn_radius`, giả định theo AASHTO P |
| $a_{lat}$ | gia tốc ngang cho phép | 3,0 m/s²; xe nặng 1,5 | `curve_lat_accel`, `lat_accel` |
| $b_{cua}$ | giảm tốc trước cua | 2,0 m/s² | `curve_decel` |

## 2. Giới hạn 1: bán kính quay tối thiểu

### 2.1. Bán kính đường tâm thân xe

Các sublane của một connector là những cung tròn đồng tâm. Xe chiếm $N_s$ sublane, xuất phát ở vị trí $j$:

$$R(j,k) = \frac{m + kW}{2} + \Big(j + \frac{N_s}{2}\Big)W \tag{1}$$

$R$ đo tại **tâm thân xe**: trong code, ô tô là hình chữ nhật cứng, tâm nằm trên đường đi, hướng theo tiếp tuyến.

*Ví dụ:* ô tô SE, $j = 2$, $k = 4$: $(2{,}5 + 4{,}2)/2 + 3 \cdot 1{,}05 = 3{,}35 + 3{,}15 = 6{,}50$ m.

### 2.2. Điều kiện $R \ge R_P$, viết theo $j$, $k$ (ô tô)

Thay $N_s = 2$ vào (1): $\frac m2 + \frac{kW}{2} + (j+1)W \ge R_P$. Chuyển vế rồi nhân hai vế với $2/W$:

$$k + 2j \ \ge\ K,\qquad K = \Big\lceil \frac{2(R_P - m/2)}{W} - 2 \Big\rceil \tag{2}$$

Code đo lại bán kính trên đường đã dựng (`_path_min_radius`) và chấp nhận khi $R \ge R_P - 0{,}05$ m. Muốn khớp code tuyệt đối, thay $R_P$ bằng $R_P - 0{,}05$ trong $K$. Hai cách chỉ cho kết quả khác nhau khi $K$ sát một số nguyên. Ví dụ NW với $R_P = 5$: không trừ thì $5{,}05 \to 6$, có trừ thì $4{,}95 \to 5$.

### 2.3. Ràng buộc thêm

- $j \le 2$: xuất phát trong ba vị trí sát dải phân cách.
- Ô tô nằm trọn trong đường ra: $e + 1 \le n_{out} - 1$, tức $e \le n_{out} - 2$ (SE $e \le 6$, NW $e \le 7$). Trong code, điều này là $j + 2 \le n_k$ với $n_k = \min(n_{in}, n_{out} - k)$.

### 2.4. Tìm làn ra gần nhất

1. Với từng $j = 0, 1, 2$: $k = \max(0,\ K - 2j)$, $e = j + k$.
2. Bỏ các $e > n_{out} - 2$.
3. Lấy $e$ nhỏ nhất; nếu bằng nhau thì lấy $j$ nhỏ hơn.

*Ví dụ SE, $R_P = 6{,}4$:* $K = \lceil 2(6{,}4 - 1{,}25)/1{,}05 - 2 \rceil = \lceil 7{,}81 \rceil = 8$.

- $j = 0$: $k = 8$, $e = 8 > 6$, bỏ.
- $j = 1$: $k = 6$, $e = 7 > 6$, bỏ.
- $j = 2$: $k = 4$, $e = 6$, đạt. Vậy $e_{min} = 6$.

*Ví dụ NE, $R_P = 6{,}4$:* $K = \lceil 2(6{,}4 - 3{,}9)/1{,}05 - 2 \rceil = \lceil 2{,}76 \rceil = 3$.

- $j = 0$ cho $e = 3$; $j = 1$ cho $e = 2$; $j = 2$ cho $e = 2$.
- Bằng nhau nên lấy $(1, 1)$, $e_{min} = 2$. Khớp bảng ở mục 2.3 của `MO_HINH_QUAY_DAU.md`.

### 2.5. Làn ra gần nhất của ô tô theo $R_P$

Đã tính với sai số 0,05 của code:

| $R_P$ (m) | SE: $K$ → $e_{min}$ $(j,k)$ | NW | NE / SW |
|---|---|---|---|
| 6,4 (hiện tại) | 8 → 6 (2,4) | 8 → 6 (2,4); thêm $e = 7$ từ $j = 1$ | 3 → 2 (1,1) |
| 5,0 | 6 → 4 (2,2) | 5 → 3 (2,1) | ≤ 0 → 0 (0,0), sát ngưỡng |
| 4,5 | 5 → 3 (2,1) | 4 → 2 (2,0) | 0 (0,0) |
| 4,3 | 4 → 2 (2,0) | 4 → 2 (2,0) | 0 (0,0) |

Ở SE và NW, $R_P$ quyết định ô tô phải cắt ngang bao nhiêu sublane của dòng đi thẳng. Kết quả mô phỏng rất nhạy với số này.

### 2.5a. Ô tô xuất phát ở $j$ nào

$j$ của ô tô không cố định. Thứ tự quyết định:

1. Khi sinh xe, rút làn ra mong muốn $e^*$ trong tập $\{e_{min}, \dots, e_{min} + 3\}$ có lời giải (`UTURN_DELTA_MAX = 3`).
2. Với $e^*$ đó, lấy $j$ nhỏ nhất trong $\{0, 1, 2\}$ thoả (2) và mục 2.3, rồi $k = e^* - j$.
3. Trên đường vào, xe chuyển về làn xuất phát $j$ (ô tô chiếm sublane $j$ và $j+1$, đếm từ dải phân cách) trước vạch dừng.

Các phương án hiện tại ($R_P = 6{,}4$), tính bằng tay theo mục 2.4:

| Nhánh | $K$ | Phương án $e$ $(j, k)$ |
|---|---|---|
| SE | 8 | 6 (2, 4). $e = 7$ cần sublane 7–8, nhưng đường ra chỉ có 0–7. |
| NW | 8 | 6 (2, 4); 7 (1, 6) |
| NE, SW | 3 | 2 (1, 1); 3 (0, 3); 4 (0, 4); 5 (0, 5) |

- **NW, $e = 7$:** cách tính là $j = 0$ cho $k + 2j = 7 < 8$, không đạt; $j = 1$, $k = 6$ cho $8$, đạt. Ra xa hơn thì lại xuất phát gần dải phân cách hơn.
- **NE, $e = 2$:** $j = 0$, $k = 2$ cho $2 < 3$, không đạt; $j = 1$, $k = 1$ cho $3$, đạt. Từ $e = 3$ trở đi thì $j = 0$ đã đủ.
- **Bước 2 (`uturn_retarget`):** khi bị chặn, ô tô giữ nguyên $j$ nhưng chuyển sang connector ôm cua rộng `{arm}_{arm}_k{k}_s{Δ}`. Đoạn S lệch phải $\Delta$ sublane, nên xe quay đầu ở $j' = j + \Delta$. Theo thiết kế: SE/NW từ $j = 2$ có `k2_s1` (ra $e = 5$) và `k0_s2` (ra $e = 4$); NE/SW từ $j = 0$ có `k1_s1` (ra $e = 2$). Code đang làm, chưa kiểm tra.

### 2.6. $R_P$ lấy từ góc lái như thế nào

Dùng mô hình xe hai trục ở tốc độ thấp, không trượt. Ký hiệu: góc lái $\delta$, chiều dài cơ sở $L$, khoảng cách từ trục sau tới tâm thân xe $x_c$.

$$r = \frac{L}{\tan\delta}\ \ \text{(tâm trục sau)},\qquad R_f = \frac{L}{\sin\delta}\ \ \text{(tâm trục trước)},\qquad R_c = \sqrt{r^2 + x_c^2}\ \ \text{(tâm thân xe)} \tag{3}$$

**Giá trị hiện tại 6,4 m.**

- Đây là bán kính tâm trục trước của xe thiết kế P (AASHTO 2011, Bảng 2-2b): $L = 3{,}35$ m, $R_f = 21$ ft $= 6{,}4$ m. Từ đó $\sin\delta = 3{,}35/6{,}4 = 0{,}523$, tức $\delta = 31{,}6°$. Góc này tự suy ra từ hai số trên, chưa đối chiếu với bảng gốc.
- Mô hình lấy số đó làm bán kính **tâm thân** của một ô tô 4,5 m. Có hai chỗ lệch:
  - xe P dài 5,8 m, lớn hơn xe trong mô hình;
  - điểm đo là trục trước, không phải tâm thân xe.
- Cả hai chỗ lệch đều làm giá trị nghiêng về bảo thủ (bán kính lớn hơn thực tế).

**Ô tô 4,5 m.** Bảng dưới dùng số giả định $L = 2{,}55$, nhô trước 0,9, nhô sau 1,05, nên $x_c = 2{,}25 - 1{,}05 = 1{,}20$ m. Cần thay bằng số của mẫu xe đại diện.

| $\delta$ | $r$ (m) | $R_f$ (m) | $R_c$ (m) |
|---|---|---|---|
| 31,6° | 4,15 | 4,87 | **4,32** |
| 35° | 3,64 | 4,45 | 3,83 |
| 40° | 3,04 | 3,97 | 3,27 |

**Tính ngược: cần đánh lái bao nhiêu cho một $R_c$.** $r = \sqrt{R_c^2 - x_c^2}$, rồi $\delta = \arctan(L / r)$.

| Trường hợp ở SE | $R_c$ (m) | $\delta$ cần |
|---|---|---|
| $(j,k) = (0,0)$ | 2,30 | ≈ 52°, vượt góc lái của xe con (giả định 30–40°), nên không làm được |
| $(2,0)$ | 4,40 | 31,1° |
| $(2,4)$, đang dùng | 6,50 | 21,8° |

**Đổi từ thông số của hãng.** "Bán kính quay tối thiểu" do hãng công bố thường đo ở tâm bánh trước phía ngoài. Đổi về $r$ bằng $r = \sqrt{R_{hãng}^2 - L^2} - T/2$, với $T$ là vệt bánh xe, rồi tính $R_c$ theo (3).

**Lỗi dễ mắc.** Đừng lấy thẳng $R_f$ hay $R_{hãng}$ làm $R_P$. Mô hình đo $R$ ở tâm thân xe, nên phải đổi về $R_c$ trước. Ví dụ ở góc 31,6°: $R_f = 4{,}87$ m nhưng $R_c = 4{,}32$ m.

### 2.7. Thân xe chìa ra ngoài 2 sublane

Ô tô là hình chữ nhật tiếp tuyến với đường đi tại tâm. Góc trước phía ngoài chìa ra khỏi dải 2 sublane một đoạn:

$$\text{chìa} = \sqrt{(R + B/2)^2 + (\ell/2)^2} - (R + W) \tag{4}$$

| $R$ (m) | 6,5 | 6,4 | 5,0 | 4,4 | 4,3 |
|---|---|---|---|---|---|
| chìa (m) | 0,14 | 0,14 | 0,22 | 0,26 | 0,27 |

- Mô hình hiện đã chấp nhận khoảng 0,14 m.
- Kiểm tra thân xe chìa ra (`body_sweep`) chỉ áp cho xe có trục (xe nặng), không áp cho ô tô.

### 2.8. Xe máy

- **Luật chọn:** với mỗi làn ra, lấy $j$ nhỏ nhất mà bán kính đạt (vòng `for j in range(3)` trong bảng `_uturn_options` của `python_sim.py`).
- **Giả định:** xe máy không có bán kính tối thiểu. Vì vậy xe máy luôn có $j = 0$, $k = e$:

$$R_{xm}(0, e) = \frac{m + eW}{2} + \frac W2 \tag{5}$$

| | SE | NW | NE | SW |
|---|---|---|---|---|
| $R_{xm}$, $k = 0$ (m) | 1,78 | 1,83 | 4,43 | 4,48 |

Nếu cho xe máy xuất phát ở $j > 0$ thì, với cùng làn ra $e$: $R = \frac m2 + \frac{(e + j + 1)W}{2}$. $j$ càng lớn thì cua càng rộng. Ví dụ SE, $e = 2$: $j = 0$ cho 2,83 m, $j = 2$ cho 3,88 m.

**Chưa giống thực tế:**
- Xe máy quay đầu xếp một hàng dọc ở sublane sát dải phân cách. Ngoài thực tế chúng thường đứng 2–3 xe hàng ngang.
- Xe máy thật cũng có bán kính tối thiểu (ước đoán cỡ 2 m, chưa có nguồn). Nếu đúng vậy thì $1{,}78$ m ở SE hơi gắt.

## 3. Giới hạn 2: gia tốc ngang

### 3.1. Công thức

$$v \le \min\Big\{\frac{40}{3{,}6},\ \sqrt{a_{lat}R}\Big\},\qquad \omega = \frac vR = \sqrt{\frac{a_{lat}}{R}},\qquad T_{180°} = \pi\sqrt{\frac{R}{a_{lat}}} \tag{6}$$

Phanh trước cua với $b_{cua} = 2$ m/s², quãng phanh từ $v_1$ xuống $v_2$:

$$s_{phanh} = \frac{v_1^2 - v_2^2}{2 b_{cua}} \tag{7}$$

Trong code, trần tốc độ tính theo độ lệch ngang thực của xe (`_curve_profile(road, shift)`). Vì vậy nó đổi theo sublane xe đang chạy, kể cả khi xe máy lách ra giữa cung.

*Ví dụ ô tô SE, $R = 6{,}5$ m, $a_{lat} = 3$:*
- $v = \sqrt{19{,}5} = 4{,}42$ m/s (15,9 km/h).
- $\omega = 0{,}68$ rad/s $= 38{,}9°$/s; $T_{180°} = 4{,}62$ s.
- Quãng phanh từ 40 km/h: $(11{,}11^2 - 19{,}5)/4 = 26{,}0$ m.

$\omega$ tỉ lệ với $1/\sqrt R$. Xe ở sublane ngoài ($R$ lớn) chạy nhanh hơn về tốc độ dài nhưng quay chậm hơn về góc. Hai xe song song trên hai cung đồng tâm vì thế không giữ được hàng ngang.

### 3.2. Giá trị hiện tại

- $a_{lat} = 3{,}0$ m/s² vào code ngày 15/11/2026 (commit `9408844`), không ghi nguồn. Đây là **giả định**.
- Xe nặng dùng 1,5 m/s²: ngưỡng "khó chịu" của hành khách đứng trên xe buýt (Nguyen và cs.).

### 3.3. Cách chọn từ dữ liệu thực đo

Dùng dữ liệu AMIT-SI (6 nút có đèn ở Đài Loan, 10 Hz). Bảng tổng hợp có sẵn ở `validation/results/amit_field_key_metrics.csv`. Cách tính (`validation/amit_events.py`, `validation/amit_metrics.py`):

1. Với mỗi xe: $a_{lat}(t) = |v \cdot d\psi/dt|$. $\psi$ là hướng chạy, lấy từ vị trí đã làm trơn, sai phân trên 0,5 s.
2. Lấy giá trị lớn nhất của xe đó trong nút.
3. Ở mỗi nút: lấy phân vị 85 theo loại xe và hướng rẽ.
4. Qua 6 nút: lấy trung vị (xếp 6 số tăng dần, trung bình số thứ 3 và thứ 4).

**Vì sao phân vị 85:** $a_{lat}$ là trần, giống cách chọn tốc độ thiết kế theo V85. Đây là quy ước chọn, không phải định luật.

**Vì sao xem rẽ phải:** đó là cua gắt nhất có số đo, gần với quay đầu nhất. Người lái chấp nhận gia tốc ngang lớn hơn khi cua gắt ở tốc độ thấp: rẽ phải cao hơn rẽ trái, và các tài liệu thiết kế đường cũng nói như vậy.

Phân vị 85 của gia tốc ngang lớn nhất mỗi xe (m/s²):

| Nút | Ô tô trái | Ô tô phải | Xe máy trái | Xe máy phải |
|---|---|---|---|---|
| A01 | 2,070 | 2,505 | 2,264 | 3,048 |
| A02 | 1,744 | 1,796 | 3,962 | 3,059 |
| A03 | 2,410 | 3,143 | 3,350 | 3,374 |
| A04 | 2,421 | 2,357 | 2,238 | 3,279 |
| A05 | 2,372 | 2,830 | 2,262 | 3,558 |
| A06 | 2,353 | 3,007 | 2,803 | 4,018 |
| **Trung vị** | **2,36** | **2,67** | **2,53** | **3,33** |

Dữ liệu SHRP2 ở Mỹ cho kết quả tương tự: rẽ trái có đỉnh khoảng 2,5 m/s², trung bình khoảng 1,66 m/s².

**Đối chiếu:** 3,0 nằm quanh phân vị 85 của cua gắt.
- Với ô tô, 3,0 hơi cao (số đo 2,67).
- Với xe máy, 3,0 hơi thấp (số đo 3,33).

**Số cho quay đầu:** xem mục 3.5 (đo ngày 04/12/2026 trên dữ liệu gốc, 2 trong 6 nút).

### 3.4. Độ nhạy

$v$ tỉ lệ với $\sqrt{a_{lat}}$:

| $a_{lat}$ (m/s²) | Ô tô $R = 6{,}5$: $v$ / $T_{180°}$ | Xe máy $R = 1{,}78$: $v$ / $T_{180°}$ |
|---|---|---|
| 2,7 | 4,19 m/s / 4,87 s | 2,19 m/s / 2,55 s |
| 3,0 | 4,42 m/s / 4,62 s | 2,31 m/s / 2,42 s |
| 3,3 | 4,63 m/s / 4,41 s | 2,42 m/s / 2,31 s |

### 3.5. Số đo xe quay đầu thật (AMIT, 04/12/2026)

**Mẫu.**

- Chỉ tải được 2 nút: A01 (Đài Nam, vạch sơn giữa đường, không có dải phân cách cứng) và A03 (Trung Lịch). Bốn nút còn lại bị máy chủ chặn tải (lỗi 429, rồi 403).
- Xe quay đầu được nhận theo hình học: đoạn đổi hướng 160° gắt nhất của mỗi xe. Không dùng nhãn của AMIT, vì nhiều xe gắn nhãn U thực ra quay đầu giữa đoạn đường.
- Có 42 lần quay hợp lệ: 37 xe máy, 4 ô tô, 1 xe nặng. 10 lần trong nút, 32 lần trên nhánh hoặc giữa đoạn; 41 lần ở A01.
- Bán kính đo theo **tâm hộp bao**, cùng quy ước tâm thân của mô hình. Các giá trị lớn nhất chỉ lấy ở mẫu có $v \ge 1$ m/s.
- Kịch bản và bảng đầy đủ: `~/.claude/plans/uturn_probes/amit_uturn/` (`report_tables.py`, `tables_out4.txt`), chưa đưa vào repo.

**Nền nhiễu.** Chạy cùng cách đo trên xe đi thẳng:

- Bán kính và tốc độ quay thân rõ hơn nhiễu nhiều.
- $\dot\kappa$ chỉ gấp 2–3 lần nhiễu, nên chỉ phân vị cao có nghĩa.
- Bán kính trên cửa sổ 2 m có thể sai tới khoảng 4 m ngay cả trên đường thẳng, nên tin "R trên 45°" hơn.

Quay đầu, p15 / p50 / p85 (xe máy, n = 37):

| Đại lượng | Xe máy | Ô tô (n = 4, chỉ để tham khảo) |
|---|---|---|
| R nhỏ nhất trên 45° đổi hướng (m) | 1,22 / 1,79 / 3,15 | 3,71 / 3,89 / 4,11 (nhỏ nhất 3,65) |
| R nhỏ nhất, cửa sổ 2 m (m) | 1,28 / 1,71 / 2,68 | 1,87 / 2,77 / 3,10 |
| $\omega$ lớn nhất, dây cung 0,6 s (°/s) | 38 / 52 / 67 | 37 / 38 / 43 (lớn nhất 46) |
| $a_{lat} = v\omega$ lớn nhất (m/s²) | 1,40 / 1,97 / 3,02 | 1,44 / 1,76 / 2,11 (lớn nhất 2,35) |
| $\dot\kappa$ lớn nhất, cửa sổ 2 m (1/(m·s)) | 0,26 / 0,46 / 0,81 | 0,21 / 0,23 / 0,48 |
| Tốc độ ở đỉnh cung (m/s) | 1,05 / 1,34 / 2,50 | 1,15 / 1,88 / 2,75 |
| Tốc độ nhỏ nhất khi quay (m/s) | 0 / 0,12 / 2,13 | 0 / 0,40 / 1,92 |
| Thời gian quay 160°, chỉ lúc chạy (s) | 4,3 / 6,9 / 15,2 | 6,3 / 9,1 / 10,9 |
| Mở cua trong 10 m trước khi quay (m, dương là ra xa tim đường) | −1,3 / +0,6 / +1,9 | −0,5 / +0,6 / +0,9 |

Rẽ trái (n = 336, nhiều hơn nên ổn định hơn), p85 của $a_{lat}$: ô tô 2,39, xe máy 2,76 m/s²; p85 của $\omega$: ô tô 32, xe máy 61 °/s; p85 của $\dot\kappa$: ô tô 0,20, xe máy 0,53 1/(m·s).

**Giá trị đề xuất** (quy ước: $R_{min}$ lấy p15, các trần khác lấy p85):

| Ký hiệu | Xe máy | Ô tô | Đang dùng trong thiết kế |
|---|---|---|---|
| $R_{min}$ (tâm thân) | 1,3 m | 3,7 m (nhỏ nhất của 4 lần quay; khớp ≈ 4,3 m tính ở mục 2.6) | ô tô 6,4; xe máy $2{,}0 + 0{,}25v$ |
| $\omega_{max}$ | 1,15 rad/s (66 °/s) | 0,8 rad/s (46 °/s) | ô tô 0,7; xe máy 1,0 |
| $a_{lat}$ | 3,0 m/s² | 2,4 m/s² (theo rẽ trái, n lớn) | 3,0 chung |
| $\dot\kappa_{max}$ | 0,75 1/(m·s) | 0,25–0,3 1/(m·s), lẫn nhiễu | ô tô 0,10; xe máy 0,30 |

**Đọc kết quả.**

- Xe máy: số đo đủ dùng. $R_{min}$ 1,3 m nhỏ hơn 1,78 m của code, nên xe máy không cần $R_{min}$ chặn ở làn 0.
- Ô tô: 4 lần quay đều có R tâm thân 3,6–4,2 m, xa dưới 6,4 m. Ô tô thật quay gắt hơn mô hình nhiều. Nhưng mẫu chỉ có 4 xe, đều ở A01 trên đường không có dải phân cách cứng, nên chưa đủ để chốt.
- Quay đầu thật thường có lúc đứng hoặc gần đứng: trung vị tốc độ nhỏ nhất là 0,1 m/s, và nhiều xe đứng chờ ngay trong nút. Mô hình cần có pha chờ trong nút.
- Mở cua trước khi quay có nhưng nhỏ: trung vị 0,6 m, p85 khoảng 2 m (xe máy), không lần nào quá 3,7 m.
- Dữ liệu là của Đài Loan, nơi tỉ lệ xe máy cao; không phải Hà Nội.

## 3a. Ghép các giới hạn cho quay đầu theo động học

Mô hình mới (`MO_HINH_QUAY_DAU_DONG_HOC.md`) bỏ cung cố định. Mỗi tick ($\Delta t = 0{,}2$ s) xe tự chọn độ cong $\kappa = 1/R$ (dấu là chiều quẹo) trong giới hạn:

$$|\kappa| \le \kappa_{max}(v) = \min\Big(\frac{1}{R_{min}},\ \frac{\omega_{max}}{v},\ \frac{a_{lat}}{v^2}\Big),\qquad |\kappa_{t+1} - \kappa_t| \le \dot\kappa_{max}\,\Delta t \tag{8}$$

Viết theo bán kính, bán kính nhỏ nhất ở tốc độ $v$ là:

$$R_{min}(v) = \max\Big(R_{min},\ \frac{v}{\omega_{max}},\ \frac{v^2}{a_{lat}}\Big) \tag{9}$$

| Giới hạn | Ý nghĩa | Chặn khi |
|---|---|---|
| $R_{min}$ | góc lái tối đa (mục 2.6); ô tô có, xe máy chưa có số | chạy chậm |
| $\omega_{max}$ | tốc độ quay thân xe | tốc độ trung bình |
| $a_{lat}$ | gia tốc ngang (mục 3) | chạy nhanh |
| $\dot\kappa_{max}$ | tốc độ bẻ lái: vô-lăng không nhảy tức thì | khi đổi chiều lái, ví dụ đoạn chữ S |

Mỗi tick, hướng xe đổi $\Delta\psi = \kappa\, v\, \Delta t$, nên $|\Delta\psi| \le \min(v\Delta t/R_{min},\ \omega_{max}\Delta t,\ a_{lat}\Delta t/v)$.

**Chỉ giới hạn góc mỗi tick thì chưa đủ.** Ví dụ nón 0,3 rad mỗi 0,2 s tương đương $\omega_{max} = 1{,}5$ rad/s. Khi đó $R_{min}(v) = v/1{,}5$, còn 0,33 m ở 0,5 m/s, nghĩa là xe xoay tại chỗ. Ô tô không làm được vậy, nên phải có $R_{min}$ theo góc lái.

Thử với $\omega_{max} = 1{,}5$ rad/s, $a_{lat} = 3$:

| $v$ (m/s) | $v/\omega_{max}$ | $v^2/a_{lat}$ | $R_{min}(v)$ ô tô ($R_P = 6{,}4$) | $R_{min}(v)$ xe máy (chưa có $R_{min}$) |
|---|---|---|---|---|
| 1 | 0,67 | 0,33 | 6,4 | 0,67 |
| 2 | 1,33 | 1,33 | 6,4 | 1,33 |
| 3 | 2,00 | 3,00 | 6,4 | 3,00 |
| 4,4 | 2,93 | 6,45 | 6,45 | 6,45 |

Với ô tô, $\omega_{max} = 1{,}5$ rad/s không bao giờ là giới hạn chặt nhất. Cần lấy $\omega_{max}$ và $\dot\kappa_{max}$ từ số đo xe quay đầu thật (AMIT, đang đo).

**Lách làn hiện tại, để so sánh.** Code giới hạn góc lệch so với hướng của đường (nón hướng), không giới hạn tốc độ đổi góc:
- xe máy $\tan 30°$;
- ô tô và xe nặng $\tan 0{,}3$; ô tô nhập làn bắt buộc $\tan 0{,}45$;
- ô tô đứng yên không lách.

Mỗi cú lách đi theo đường $3u^2 - 2u^3$ trong thời gian $T = \max(0{,}4;\ \sqrt{3D} \cdot f)$, với $f$ = 0,6 (xe máy), 1,0 (ô tô), 1,3 (xe nặng). Gia tốc ngang của cú lách là $6D/T^2$: ô tô 2 m/s², xe máy 5,6 m/s². Tốc độ đổi hướng do lách khoảng $6D/(T^2 v)$.

## 4. Việc chưa chốt

| Việc | Lựa chọn | Ảnh hưởng |
|---|---|---|
| $R_P$ ô tô | giữ 6,4 (AASHTO P, bảo thủ), hoặc tính $R_c$ theo (3) cho một mẫu xe con đại diện (≈ 4,3 m nếu $\delta = 31{,}6°$, $L = 2{,}55$), hoặc số đo AMIT 3,7 m (mục 3.5, chỉ 4 xe) | làn ra của ô tô ở SE/NW (mục 2.5); bước 2 "ôm cua rộng" ít cần hơn nếu $R_P$ giảm; phần thân chìa ra (mục 2.7) |
| $a_{lat}$ | giữ 3,0 chung, hoặc tách theo loại xe từ AMIT (rẽ phải: ô tô 2,67, xe máy 3,33; quay đầu, mục 3.5: ô tô 2,4, xe máy 3,0; xe nặng 1,5) | tốc độ và thời gian quay đầu (mục 3.4) |
| Xe máy | giữ $j = 0$, hoặc cho dàn hàng $j = 0..2$; bán kính tối thiểu đo được 1,3 m (mục 3.5), nhỏ hơn 1,78 m của làn 0 | độ dài hàng chờ quay đầu, mức chặn hành lang rẽ trái |
| $\omega_{max}$, $\dot\kappa_{max}$ | đề xuất từ AMIT (mục 3.5): $\omega_{max}$ ô tô 0,8, xe máy 1,15 rad/s; $\dot\kappa_{max}$ ô tô 0,25–0,3, xe máy 0,75 1/(m·s) | giới hạn (8), (9) của quay đầu theo động học |
| Số đo quay đầu | đã đo ở 2/6 nút (mục 3.5); 4 nút còn lại bị chặn tải. Thử tải lại để có thêm ô tô | ô tô mới có 4 mẫu nên $R_P$ chưa chốt được |

Đổi $R_P$ hay $a_{lat}$ sẽ đổi bảng làn ra và kết quả mô phỏng. Nên đổi sau khi bước 2 (`uturn_retarget`) đã đo xong, rồi chạy lại các seed so sánh.

## Nguồn

- AASHTO (2011). *A Policy on Geometric Design of Highways and Streets*, Bảng 2-2b (xe thiết kế P: chiều dài cơ sở 11 ft, bán kính tâm 21 ft). Trích lại qua [Iowa DOT Design Manual 6A-2](https://iowadot.gov/design-manual/chapter-6-geometric-design/6a-2-intersection-design-vehicle) và [NAP, chương về kích thước xe thiết kế](https://nap.nationalacademies.org/read/23379/chapter/16).
- [Lateral and Tangential Accelerations of Left Turning Vehicles from Naturalistic Observations (SHRP2)](https://jsheld.com/uploads/PDFs/Lateral-and-Tangential-Accelerations-of-Left-Turning-Vehicles-from-Naturalistic-Observations.pdf).
- [TxDOT Roadway Design Manual 4.7](https://www.txdot.gov/manuals/des/rdw/chapter-4--basic-design-criteria/4-7-horizontal-alignment.html): ở tốc độ thấp người lái chấp nhận gia tốc ngang lớn hơn.
- AMIT-SI, NYCU Dataverse, doi:10.57770/2SFJ2G (CC BY-NC 4.0); xem `validation/README.md`.
