# Quay đầu tại nút Lê Văn Lương – Hoàng Đạo Thúy: lý thuyết, chứng minh, vấn đề

*Cập nhật 30/11/2026. Đây là file duy nhất về tính năng quay đầu; nó gộp tài liệu nghiên cứu, chứng minh và ghi chú đợt sửa cũ. Hình vẽ từ hình học và code hiện tại, nằm ở `tai_lieu/hinh_quay_dau/` (script `ve_hinh_quay_dau.py`). Bài gốc: [tai_lieu/Vu_Shimizu_2010_EASTS.pdf](tai_lieu/Vu_Shimizu_2010_EASTS.pdf), [tai_lieu/Sil_2018_Transport_U-turn_merging.pdf](tai_lieu/Sil_2018_Transport_U-turn_merging.pdf).*

Mỗi mệnh đề ghi rõ loại:

- **giải tích**: chứng minh trên giấy;
- **kiểm bằng số**: tính trên hình học thật của mô phỏng;
- **giả định**: không chứng minh được, cần số liệu.

**Mục lục**

- 0: tổng quan, trạng thái, **vấn đề còn mở**
- 1–7: lý thuyết và chứng minh
- 8: kiểm chứng
- 9: mức độ chặt chẽ
- 10: những gì đã sửa đợt 29–30/11
- 11: đề xuất làn ra ngẫu nhiên
- 12: bằng chứng thực nghiệm và bối cảnh
- nguồn tham khảo

## 0. Tổng quan

### 0.1. Mô hình gồm những gì

Mô hình không có tên riêng. Nó ghép các mô hình có tên sau, và có thể gọi là *mô hình quay đầu dựa trên chấp nhận khe logit (Vu & Shimizu, 2010), tích hợp vào mô hình đàm phán nút kiểu SUMO trên nền IDM và sublane*.

| Phần | Mô hình | Nguồn | Mục |
| --- | --- | --- | --- |
| Hình học | hai connector mỗi nhánh (xe máy, ô tô); mép trái là nửa vòng tròn; ô tô cần $R \ge$ 6,4 m | AASHTO 2011, xe P | 1 |
| Tốc độ | IDM với $v_0 \le \sqrt{a_{lat}R}$ | Treiber và cs. (2000); vật lý | 2 |
| Tỷ lệ | $p_U$ = 0,03, lấy từ phần đi thẳng; xe nặng chuyển sang rẽ trái | giả định | 3, 6 |
| Đi/chờ | logit chấp nhận khe, chờ đủ khe cả đường, cam kết | Vu & Shimizu (2010); SUMO | 4 |
| Quyền ưu tiên | quay đầu luôn nhường | SUMO `NBRequest::setBlocking`; Luật 36/2024 Điều 15.3 | 5 |
| Dịch ngang | sublane, đường Bezier, gắn với quãng đi tới trong nón hướng $\delta_{max}$ | SUMO sublane; Naseri và cs. (2017); Trinh và cs. (2018); Kanagaraj & Treiber (2018) | 7 |

### 0.2. Trạng thái

- **Code đã có** đủ các luật ở mục 1–7, và biên dịch được. Các file: `build_layout.py`, `roads.geojson`, `python_sim.py`, `junction_negotiation.py`, `demand.py`, `junction_conflicts.py`, `sim_config.py`, `trajectory.py`, `ui/observer.html`, các script train/đánh giá/GAMA, `validation/`.
- **Chưa chạy test và kiểm chứng** sau đợt sửa 29–30/11 (mục 8).
- Chế độ `gama_2025_6_4` không có quay đầu. Mọi đường chạy GAMA và đánh giá run cũ dùng $p_U = 0$.
- Chưa commit.

### 0.3. Vấn đề còn mở

| # | Vấn đề | Hiện trạng | Cần gì | Mục |
| --- | --- | --- | --- | --- |
| 1 | Làn ra đang tất định | mỗi loại xe ở mỗi nhánh có đúng một làn ra | **quyết** phân phối, $\Delta_{max}$, $q$, ô tô NW; rồi cài | 11 |
| 2 | Kiểu nhập dòng "từ từ" (nhích vào dòng) đã bỏ, trong khi ngoài thực tế nó là một trong hai kiểu phổ biến nhất | mô hình chỉ có kiểu "nhanh": chờ đủ khe cả đường rồi đi | **quyết** có cho lại không (kèm điều kiện tránh kẹt); cần tỷ lệ từ video | 4.5, 12.2 |
| 3 | Né: ô tô bắt đầu né từ 1 m/s, thấp hơn ngưỡng bắt đầu dịch ngang 2 m/s | `evade_min_speed` = 1 m/s, có sẵn từ trước | **quyết** giữ hay nâng lên 2 m/s | 7 |
| 4 | Chưa kiểm chứng đợt sửa | code xong, chưa chạy | chạy test và bảng kiểm ở mục 8 | 8 |
| 5 | Vùng nhập dòng đòi xe ra hẳn khỏi connector: $LG_{50}$ ≈ 10 s (≈ 140 m) | cách xử lý có sẵn, thiên về an toàn | so với video | 4.3 |
| 6 | Hệ số logit đo cho xe rẽ trái **cắt ngang**, đem dùng cho xe quay đầu **nhập dòng** | giả định | hiệu chỉnh bằng video | 4.1 |
| 7 | Nút có cho quay đầu không (biển P.124a "Cấm quay đầu") | chưa xác minh | khảo sát hiện trường hoặc video | 12.3 |
| 8 | $p_U$ = 0,03 | giá trị giữ chỗ | đếm từ video; quét độ nhạy 0 / 2 / 5 / 10 % | 3 |
| 9 | Tham số chưa hiệu chỉnh: $a_{lat}$ = 3 m/s²; $\delta_{max}$; $v_{start}$ 1 / 2 m/s; điều kiện $D$; $T_{fb}$ = 10 s; ngưỡng cam kết 0,5 m/s; khoảng hở 0,1 m; nửa gia tốc và 40 km/h trong `leave()`; khe 0,5 s của xe máy | giả định | hiệu chỉnh | 9 |
| 10 | Mọi ô tô dùng bán kính xe P (6,4 m), trong khi xe P là xe lớn | **đã quyết 30/11:** config chỉ có một loại ô tô (4,5 × 1,7 m, cỡ cố định), nên giữ nguyên, không xét cỡ xe | — | 1.3 |

**Số liệu cần đếm từ video tại nút** (giải quyết vấn đề 1, 2, 5–8):

- tỷ lệ xe quay đầu theo loại xe;
- làn ra của từng xe quay đầu;
- kiểu nhập dòng (nhanh / từ từ / ép);
- khe chấp nhận, khe bị từ chối, thời gian chờ;
- có biển cấm quay đầu hay không.

---

## Ký hiệu

| Ký hiệu | Ý nghĩa | NE | SW | SE | NW |
| --- | --- | --- | --- | --- | --- |
| $W$ | bề rộng một sublane | 1,05 m | | | |
| $m$ | bề rộng dải phân cách | 7,8 | 7,9 | 2,5 | 2,6 |
| $n_{in}$ / $n_{out}$ | số sublane đường vào / đường ra, $\lfloor w/W \rfloor$ | 12 / 12 | 12 / 11 | 12 / 8 | 11 / 9 |
| $k$ | độ lệch đầu ra của connector (sublane): xe máy / ô tô | 0 / 1 | 0 / 1 | 0 / 4 | 0 / 4 |
| $n = \min(n_{in}, n_{out} - k)$ | số sublane của connector: xe máy / ô tô | 12 / 11 | 11 / 10 | 8 / 4 | 9 / 5 |
| $j$ | vị trí xuất phát (sublane, đếm từ dải phân cách, từ 0): xe máy / ô tô | 0 / 1 | 0 / 1 | 0 / 2 | 0 / 2 |
| $e = j + k$ | vị trí làn ra (sublane, đếm từ dải phân cách) của ô tô | 2 | 2 | 6 | 6 |

Hằng số: $R_P$ = 6,4 m (bán kính quay tối thiểu ô tô, AASHTO P); $a_{lat}$ = 3 m/s² (`curve_lat_accel`); nửa bề rộng thân $h$ = 0,35 m (xe máy), 0,85 m (ô tô).

---

## 1. Hình học: hai connector quay đầu

$$\Gamma(\varphi) = (s_c - r\sin\varphi,\ t_c + r\cos\varphi),\ \varphi\in[0,\pi];\qquad r = \frac{m + kW}{2},\quad t_c = t_i - r,\quad s_c = \min(s_{stop}, s_{nose}, s_{exit}) - 0{,}5$$

Mỗi nhánh có hai connector cùng công thức, khác $k$: `{nhánh}_{nhánh}_m` cho xe máy ($k = 0$) và `{nhánh}_{nhánh}` cho ô tô ($k$ ở mục 1.3).

### 1.1. Hệ toạ độ và đường tham chiếu $\Gamma$

- **Tâm nút** $O$: trung bình toạ độ 4 điểm giao của ngã tư trên OpenStreetMap (21,005326° B; 105,804685° Đ).
- $s$: khoảng cách từ $O$ dọc trục nhánh. Xe đi vào thì $s$ giảm, đi ra thì $s$ tăng.
- $t$: lệch ngang so với trục nhánh. $t_i$, $t_o$ là mép dải phân cách phía chiều vào và chiều ra, $t_i - t_o = m$.

$s_c$ là chỗ bắt đầu quay. Nó phải sâu hơn (nhỏ hơn) cả ba mốc: đã qua vạch dừng, đã qua mũi dải phân cách (nếu không, cung quay đâm vào dải phân cách), và chưa vượt đầu đường ra (nếu không, đoạn đi ra phải đi ngược). Trừ thêm 0,5 m khoảng hở.

| Nhánh | $s_{stop}$ | $s_{nose}$ | $s_{exit}$ | Mốc quyết định | $s_c$ |
| --- | --- | --- | --- | --- | --- |
| NE | 19,8 | **17,4** | 26,5 | mũi dải phân cách | 16,9 m |
| SW | 24,9 | **21,8** | 27,6 | mũi dải phân cách | 21,3 m |
| SE | 28,5 | 28,3 | **26,5** | đầu đường ra | 26,0 m |
| NW | 25,4 | 23,7 | **23,4** | đầu đường ra | 22,9 m |

$\Gamma$ là **mép trái** của connector (phía tâm quay), gồm ba đoạn theo thứ tự xe chạy:

1. $L_1$: đi thẳng vào dọc $t = t_i$, từ $s_{stop}$ xuống $s_c$.
2. $C$: nửa vòng tròn tâm $(s_c, t_c)$. Hai đầu của nó là $(s_c, t_i)$ và $(s_c, t_o - kW)$, cách nhau $m + kW$. Đoạn nối hai đầu một nửa vòng tròn là đường kính, nên $r = (m + kW)/2$.
3. $L_2$: đi thẳng ra dọc $t = t_o - kW$, từ $s_c$ lên $s_{exit}$.

Ở NE: $L_1$ = 2,9 m, $L_2$ = 9,6 m. Connector ô tô có $r$ = 4,425 m, dài 2,9 + π·4,425 + 9,6 ≈ 26,4 m. Connector xe máy có $r$ = 3,9 m, dài ≈ 24,8 m. Cả hai khớp độ dài mô phỏng đọc từ GeoJSON (26,43 / 24,78 m).

![Hình 1a](tai_lieu/hinh_quay_dau/hinh01a_he_toa_do.png)

*Hình 1a. (a) Toàn cảnh ngã tư, xoay để nhánh NE nằm ngang, với tâm nút $O$ và hai trục $s$, $t$. (b) Nhánh NE: các mốc trên trục $s$ và $t$, và ba đoạn của $\Gamma$ ô tô ($L_1$ → $C$ → $L_2$, $k$ = 1). Nét đứt là $\Gamma$ xe máy ($k$ = 0, $r = m/2$).*

**Mệnh đề 1 ($\Gamma$ liên tục và trơn bậc 1).** *Giải tích.*

- $\Gamma(0) = (s_c, t_i)$ là cuối $L_1$, và $\Gamma'(0) = (-r, 0)$ cùng hướng với $L_1$.
- $\Gamma(\pi) = (s_c, t_i - 2r) = (s_c, t_o - kW)$ là đầu $L_2$, và $\Gamma'(\pi) = (r, 0)$ cùng hướng với $L_2$.
- $L_1$ bắt đầu ở mép trái đường vào, $L_2$ kết thúc ở $(s_{exit}, t_o - kW)$ theo hướng đường ra. ∎

### 1.2. Sublane là các cung đồng tâm

**Mệnh đề 2.** *Giải tích.* Sublane cách mép trái một khoảng $o$ có bán kính $R(o) = r + o$.

*Chứng minh.* Pháp tuyến hướng ra xa tâm là $N(\varphi) = (\Gamma(\varphi) - (s_c, t_c))/r$. Điểm của sublane là $\Gamma + oN$, cách tâm $r + o$ với mọi $\varphi$. ∎

Theo `vehicle_geometry.Road._pose`, tâm của xe chiếm `occ` sublane ở làn $\ell$ (đếm từ phải) cách mép trái $(n - \ell - \tfrac{occ}{2})W$. Xe máy ở sublane trong cùng có $o = W/2$; ô tô xuất phát ở vị trí $j$ có $o = (j+1)W$. Do đó:

$$R_{xm} = \frac{m}{2} + \frac{W}{2}\ (k = 0), \qquad R_{ôtô}(j, k) = \frac{m + kW}{2} + (j + 1)W$$

**Mệnh đề 3 (không cắt dải phân cách).** *Giải tích.*

- Dải phân cách là $\{s \ge s_{nose},\ t_o \le t \le t_i\}$. Mọi điểm của cung có $s \le s_c < s_{nose}$.
- $L_1$ chạy dọc $t = t_i$, còn $L_2$ ở $t = t_o - kW \le t_o$.
- Mép trong của thân xe cách tâm $R - h$. Với xe máy là $r + W/2 - 0{,}35 > r$; với ô tô là $r + (j+1)W - 0{,}85 > r$. ∎

![Hình 1b](tai_lieu/hinh_quay_dau/hinh01b_hinh_hoc.png)

*Hình 1b. Hai connector ở NE (dải phân cách rộng) và SE (hẹp). Đường xanh là xe máy trên connector `_m`; đường cam là ô tô; dải mờ là bề rộng thân. Mọi đường là cung đồng tâm (Mệnh đề 2). Mũi tên $k$ là độ lệch đầu ra của connector ô tô.*

### 1.3. Chọn $k$ và $j$

**Xe máy: $k = 0$, $j = 0$.** Mô hình không có bán kính tối thiểu cho xe máy (giả định), nên xe máy quay sát dải phân cách và vào đúng sublane trong cùng của đường ra:

$$R_{xm} = \frac{m + W}{2},\qquad v_{max} = \sqrt{a_{lat} R_{xm}}$$

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| $R_{xm}$ (m) | 4,43 | 4,48 | 1,78 | 1,83 |
| $v_{max}$ (km/h) | 13,1 | 13,2 | 8,3 | 8,4 |

Nếu xe máy dùng chung connector với ô tô, nó buộc phải ra ở sublane $k$, tức là cắt thêm $k$ làn đi thẳng mà không cần thiết.

**Ô tô: làn ra gần nhất.**

$$\min_{j,k}\ (e = j + k,\ \text{rồi } j) \quad\text{với}\quad R(j,k) \ge R_P,\quad j \le 2,\quad j + 2 \le n = \min(n_{in},\ n_{out} - k),\quad k \ge 0$$

Ràng buộc $j \le 2$: xuất phát trong 3 vị trí sát dải phân cách (hành lang rẽ trái), theo luật quay đầu từ làn trái. Ràng buộc $j + 2 \le n$: ô tô (2 sublane) nằm trọn trong connector.

*Lời giải.* Thay $k = e - j$:

$$R = \frac{m}{2} + \frac{(e + j + 2)\,W}{2} \ge R_P \iff e \ge \frac{2(R_P - m/2)}{W} - j - 2$$

Với cùng $e$, $j$ lớn hơn thì $R$ lớn hơn. Vì vậy $e_{min} = \min_{j \le 2} \max\big(j,\ \lceil 2(R_P - m/2)/W - j - 2\rceil\big)$; hoà thì lấy $j$ nhỏ hơn.

| | $2(R_P - m/2)/W$ | $(j, k)$ | Làn ra $e$ | $R$ (m) |
| --- | --- | --- | --- | --- |
| NE | 4,76 | (1, 1) | 2 | 6,53 |
| SW | 4,67 | (1, 1) | 2 | 6,58 |
| SE | 9,81 | (2, 4) | 6 | 6,50 |
| NW | 9,71 | (2, 4) | 6 | 6,55 |

Ví dụ NE với $e = 2$: $(0, 2)$ cho $R$ = 6,0 m < 6,4 nên không đạt; $(1, 1)$ cho 6,53 m, đạt. $e = 1$ không có cặp nào đạt. Kết quả khớp với `build_layout.py` (`uturn_design`).

**Vì sao ô tô ở SE và NW phải ra làn xa.** Đường kính vòng quay bằng tổng khoảng ngang ở hai đầu: $2R = m + o_{vào} + o_{ra} \ge 2R_P$. Xuất phát trong làn trái nên $o_{vào} \le 3W$ = 3,15 m. Suy ra $o_{ra} \ge 2R_P - m - 3{,}15$: SE 7,15 m (đường ra rộng 9,2 m), NW 7,05 m. Đây là ràng buộc hình học, không phải lựa chọn của mô hình.

![Hình 2](tai_lieu/hinh_quay_dau/hinh02_chon_k_j.png)

*Hình 2. Bán kính tâm ô tô theo $k$, với ba vị trí xuất phát $j$. Điểm đặc là ô tô vừa connector, điểm rỗng là không vừa. Ngôi sao là cặp có làn ra $e = j + k$ nhỏ nhất trong các cặp đạt $R \ge$ 6,4 m (hoà thì $j$ nhỏ hơn).*

### 1.4. Mối nối với đường vào và đường ra

**Mệnh đề 4 (mối nối connector → đường ra là ánh xạ đồng nhất).** *Giải tích.*

- Trên cả 8 connector có $n_{in} \ge n_{out} - k$, nên $n = n_{out} - k$. Với ô tô: 12 ≥ 11; 12 ≥ 10; 12 ≥ 4; 11 ≥ 5. Với xe máy: $n = n_{out}$.
- Cuối connector, mép trái ở $t_o - kW$ và có $n$ sublane về phía phải. Biên phải của nó là $t_o - (k + n)W = t_o - n_{out}W$, đúng biên phải đường ra.
- Tâm sublane $\ell$ (đếm từ phải) của connector là $t_o - kW - (n - \ell - \tfrac12)W = t_o - (n_{out} - \ell - \tfrac12)W$, đúng tâm sublane $\ell$ của đường ra. ∎

Cách ánh xạ mặc định "căn theo dải phân cách" sẽ cho $\ell + k$, nên xe quay đầu có nhánh riêng trong `_mapped_lane`, tính theo hình học `_continuous_seam_pose`. Chiều ngược lại (đường ra → connector) dùng phép tìm ngược của chính ánh xạ đó.

**Mối nối đường vào → connector:** mép trái của hai đường cùng ở $t_i$ tại $s_{stop}$, nên $\ell_{in} = \ell_{conn} + n_{in} - n$. Đây là công thức trong `_uturn_lane`. Ví dụ NE: ô tô ở làn connector 8 thì ở làn vào 8 + 12 − 11 = 9, tức chiếm sublane 9–10 của 12, cách dải phân cách $j$ = 1.

![Hình 3](tai_lieu/hinh_quay_dau/hinh03_moi_noi.png)

*Hình 3. Mệnh đề 4 ở connector ô tô SE ($n$ = 4 = 8 − 4): làn $\ell$ của connector nối thẳng sang làn $\ell$ của đường ra (mũi tên xanh). Ánh xạ căn theo dải phân cách đẩy sai sang làn $\ell + k$ (mũi tên cam đứt).*

### 1.5. Hai đường quay đầu, và các đường cùng nhánh

**Mệnh đề 4a (đường xe máy và đường ô tô không cắt nhau).** *Giải tích + kiểm bằng số.* Hai nửa vòng tròn có tâm cùng ở $s = s_c$, lệch ngang nhau $d_c = kW/2$ ($k$ của ô tô). Đường ô tô bao trọn đường xe máy, kể cả bề rộng thân, nếu

$$d_c + R_{xm} + h_{xm} \le R_{ôtô} - h_{ôtô}$$

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| Vế trái (m) | 5,30 | 5,35 | 4,22 | 4,28 |
| Vế phải (m) | 5,68 | 5,73 | 5,65 | 5,70 |

Hai đoạn thẳng ở hai đầu cách nhau ít nhất $(j_{ôtô} + 1)W - W/2 \ge$ 1,575 m, lớn hơn tổng nửa bề rộng hai thân (1,2 m). `ZoneMap` không cho vùng xung đột nào giữa hai đường này, ở cả 4 nhánh. Khi xe máy lách ra ngoài, điều kiện có thể không còn đúng; lúc đó bộ đàm phán xử lý cặp xe như mọi cặp cắt nhau. ∎

**Mệnh đề 4b (đường quay đầu cắt những đường nào cùng nhánh).** *Giải tích.* Đường quay đầu xuất phát ở vị trí $j$ cắt mọi đường cùng nhánh xuất phát ở các sublane $0, \dots, j-1$ rồi đi tiếp vào nút. Với $j = 0$ thì không cắt đường nào.

*Chứng minh (đường cong Jordan).* Đường quay đầu, cùng với mép dải phân cách từ vạch dừng tới đầu đường ra, tạo thành một đường cong kín. Một đường xuất phát bên trong nó và kết thúc ở nhánh khác thì phải ra ngoài. Nó không đi qua được dải phân cách, nên phải cắt đường quay đầu. Với $j = 0$, bên trong không có điểm xuất phát nào: các đường cùng nhánh chỉ chung điểm đầu (vùng tách làn). ∎

*Kiểm bằng số* (`ZoneMap`, vùng kiểu cắt ngang):

| Nhánh | Ô tô quay đầu cắt | Xe máy quay đầu |
| --- | --- | --- |
| NE ($j$ = 1) | rẽ trái `NE_SE@7`, đi thẳng `NE_SW@10` | chỉ tách làn |
| SW ($j$ = 1) | rẽ trái `SW_NW@8`, đi thẳng `SW_NE@11` | chỉ tách làn |
| SE ($j$ = 2) | rẽ trái `SE_SW@9, 10`, đi thẳng `SE_NW@7, 8`; xe máy quay đầu đã lách xa `SE_SE_m@2, 3` | chỉ tách làn |
| NW ($j$ = 2) | rẽ trái `NW_NE@9, 10`, đi thẳng `NW_SE@6, 7`; xe máy quay đầu đã lách xa `NW_NW_m@3, 4` | chỉ tách làn |

Hệ quả: luật xét cặp xe cùng nhánh (Mệnh đề 12) cần ở cả 4 nhánh với ô tô. Xe máy quay đầu chỉ cắt dòng đi thẳng ngược chiều.

### 1.6. Số đo trên connector đã dựng

*Kiểm bằng số* (`_path_min_radius`):

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| $R_{xm}$ lý thuyết / đo (m) | 4,43 / 4,41 | 4,48 / 4,47 | 1,78 / 1,86 | 1,83 / 1,87 |
| $R_{ôtô}$ lý thuyết / đo (m) | 6,53 / 6,51 | 6,58 / 6,56 | 6,50 / 6,48 | 6,55 / 6,54 |

Ô tô: sai số dưới 0,4 %, đều ≥ $R_P - 0{,}05$ (dung sai của `_uturn_lane`). Xe máy SE/NW: số đo lớn hơn lý thuyết khoảng 5 %, vì phép ước lượng dùng cửa sổ ±4 m trong khi cả nửa vòng tròn chỉ dài khoảng 5,6 m.

---

## 2. Tốc độ trên cung quay

**Mệnh đề 5.** *Giải tích.*

- Chuyển động tròn có $a_n = v^2/R$, nên $a_n \le a_{lat} \iff v \le \sqrt{a_{lat}R}$.
- Từ $v_{i+1}^2 = v_i^2 - 2b\,\Delta s$: tốc độ lớn nhất tại điểm $i$ mà vẫn phanh kịp xuống $v_{i+1}$ là $\sqrt{v_{i+1}^2 + 2b\,\Delta s}$. Đây là bước lùi trong `_curve_profile`, với $b$ = `curve_decel` = 2,0 m/s². ∎

| m/s | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| Xe máy $\sqrt{3R}$ lý thuyết / mô phỏng | 3,64 / 3,64 | 3,66 / 3,66 | 2,31 / 2,36 | 2,34 / 2,43 |
| Ô tô $\sqrt{3R}$ lý thuyết / mô phỏng | 4,42 / 4,36 | 4,44 / 4,50 | 4,42 / 4,35 | 4,43 / 4,37 |

Chênh lệch dưới 4 % là do `_curve_profile` ước lượng $R$ trên cửa sổ ±4 m. Trên connector cũ, tốc độ thực có lúc vượt giới hạn tại vị trí của xe tới 0,6 m/s (rẽ trái, rẽ phải có sẵn: tới 0,8 m/s). Đây là độ trễ có sẵn của cách IDM bám giới hạn cua; test dùng dung sai 0,8 m/s. Chưa đo lại trên connector mới.

![Hình 4](tai_lieu/hinh_quay_dau/hinh04_toc_do.png)

*Hình 4. Connector xe máy NE_NE_m: giới hạn tốc độ (xanh) giảm dần trước cua, nằm phẳng ở $\sqrt{3R}$ trên nửa vòng tròn, rồi tăng lại trên đoạn ra. Đường cam là tốc độ thực của một xe máy quay đầu trong mô phỏng.*

**Mệnh đề 5b (nửa vòng tròn là đường quay 180° êm nhất).** *Giải tích.* Trong mọi đường quay 180° một chiều nối hai điểm cách nhau $D$, nửa vòng tròn có bán kính cong nhỏ nhất lớn nhất, bằng $D/2$.

*Chứng minh.* Gọi $\theta$ là góc hướng xe ($0 \to \pi$) và $\rho(\theta)$ là bán kính cong. Độ dời ngang là $D = \int_0^\pi \sin\theta\,\rho(\theta)\,d\theta$. Nếu $\rho \ge R_{min}$ thì $D \ge 2R_{min}$, tức $R_{min} \le D/2$, và dấu bằng xảy ra chỉ khi $\rho \equiv D/2$. ∎

| Kết luận | Mức độ |
| --- | --- |
| Xe nặng không quay được (Mệnh đề 13) | **chắc chắn**: đường êm nhất cũng không đủ bán kính |
| Ô tô quay được ($R$ ≈ 6,5 m, cần 6,4 m) | **trường hợp tốt nhất**: xe thật có đoạn chuyển tiếp nên có chỗ gắt hơn; biên chỉ 0,1 m |
| Tốc độ trần $\sqrt{3R}$ | **cận trên** của tốc độ trên cung |

---

## 3. Phân bố hướng đi và tính bất biến

**Mệnh đề 6.** *Giải tích.* Với $U \sim \mathcal U[0,1)$, xe chọn hướng trái nếu $U < p_L$; phải nếu $U < p_L + p_R$; quay đầu nếu $U < p_L + p_R + p_U$; còn lại đi thẳng. Khi đó $P(\text{quay đầu}) = p_U$. Mặc định là 0,20 / 0,20 / 0,03 / 0,57. ∎

**Mệnh đề 7 (dòng xe không đổi khi $p_U = 0$).** *Giải tích + kiểm bằng số.* Khi $p_U = 0$, khoảng quay đầu rỗng nên mọi $U$ cho đúng hướng cũ. Mỗi lượt sinh xe gọi bộ sinh số theo cùng thứ tự (xe đến, hướng, loại xe, làn, tốc độ). Quy nạp theo (tick, nhánh): trạng thái bộ sinh số và mọi dòng demand trùng bản cũ. Đã kiểm bằng sha256 của file demand (test `test_three_movement_stream_is_unchanged_at_zero`). ∎

**Phạm vi.** Mệnh đề 7 nói về **dòng xe sinh ra**. Kết quả mô phỏng ở chế độ `safe` với $p_U = 0$ không còn trùng mốc trước đợt sửa, vì động học dịch ngang (mục 7) đổi cho mọi xe. Chế độ `gama_2025_6_4` không bị ảnh hưởng theo thiết kế: nó bỏ qua $p_U$, và mục 7 chỉ áp cho chế độ `safe`.

![Hình 5](tai_lieu/hinh_quay_dau/hinh05_dai_xac_suat.png)

*Hình 5. Một lần rút $U$ chọn hướng: dải quay đầu [0,40; 0,43) cắt từ phần đi thẳng; khi $p_U = 0$ dải rỗng.*

Xe nặng (3 %) được chuyển sang rẽ trái (mục 6), nên tỷ lệ xe thực sự quay đầu là $0{,}03 \times 0{,}97$ = 2,91 %.

---

## 4. Chấp nhận khe và quyết định đi/chờ

### 4.1. Logit

$$P = \frac{1}{1 + e^{-V}},\quad V_{xm} = 2{,}449\,TG - 0{,}045\,EWT + 0{,}198\,MC1 - 2{,}257,\quad V_{ôtô} = 2{,}887\,TG + 0{,}127\,EWT + 0{,}165\,V_1 - 4{,}225$$

**Mệnh đề 8.** *Giải tích.* $\partial P/\partial TG = \beta_{TG}P(1-P) > 0$. Ngưỡng 50 % (MC1 = 1, EWT = 0, V1 = 0): $TG^*_{xm}$ = 0,84 s, $TG^*_{ôtô}$ = 1,46 s. ∎

Hệ số lấy từ Bảng 1 của Vu & Shimizu (2010), [tai_lieu/Vu_Shimizu_2010_EASTS.pdf](tai_lieu/Vu_Shimizu_2010_EASTS.pdf). **Áp cho xe quay đầu là giả định.**

### 4.2. Thời gian rời vùng $LaG$

$TG = LG - LaG$, với $LaG = T(d;\ v_0, a', v_m)$ là thời gian đi hết quãng $d$ (từ đuôi xe tới cuối vùng), với $a' = a/2$ và $d_{acc} = (v_m^2 - v_0^2)/(2a')$:

$$T = \begin{cases} \dfrac{-v_0 + \sqrt{v_0^2 + 2a'd}}{a'} & d \le d_{acc} \\[2ex] \dfrac{v_m - v_0}{a'} + \dfrac{d - d_{acc}}{v_m} & d > d_{acc} \end{cases}$$

Với xe quay đầu: $v_m = \min(v_{mong\ muốn};\ 40\ \text{km/h};\ \min_s v_{cap}(s))$. Xe rẽ trái giữ $\min(v_{mong\ muốn}; 40)$.

**Bổ đề 1 ($T$ không tăng theo $v_m$).** *Giải tích.* Với $d \le d_{acc}$, $T$ không phụ thuộc $v_m$. Với $d > d_{acc}$:

$$\frac{\partial T}{\partial v_m} = -\frac{d - d_{acc}}{v_m^2} < 0. \qquad ∎$$

**Hệ quả.** Giới hạn cua làm $LaG$ không giảm, nên $TG$ không tăng, nên $P$ không tăng (Mệnh đề 8). Vậy giới hạn cua chỉ làm xe quay đầu thận trọng hơn. Lấy $v_m$ bằng giới hạn nhỏ nhất trên cả đường, cộng với việc dùng nửa gia tốc, cho $LaG$ thiên về an toàn.

![Hình 6](tai_lieu/hinh_quay_dau/hinh06_bo_de_logit.png)

*Hình 6. (a) Bổ đề 1 với $d$ = 20 m, xuất phát đứng yên: hạ trần từ 11,1 m/s xuống 3,64 m/s (giới hạn cua xe máy NE) làm $T$ tăng từ 6,3 s lên 7,3 s. (b) Mệnh đề 8: $P$ tăng ngặt theo $TG$.*

### 4.3. Vùng xung đột ở NE

*Kiểm bằng số.* Đối thủ là dòng đi thẳng SW→NE chạy 50 km/h; xe quay đầu xuất phát đứng yên ở vạch. Bảng cho khe dọc cần để P = 50 %: $LG_{50} = LaG + TG^*$.

| Xe | Vùng (sublane đi thẳng) | Kiểu | Vị trí trên đường đi (m) | $LG_{50}$ không / có giới hạn cua |
| --- | --- | --- | --- | --- |
| xe máy `NE_NE_m@11` | 11 | nhập dòng | 12,4–24,8 | 8,2 / **10,0 s** (≈ 139 m) |
| ô tô `NE_NE@8` | 11 | cắt | 11,5–13,5 | 6,8 / 7,3 s |
| | 10 | cắt | 12,5–15,0 | 7,0 / 7,7 s |
| | 9, 8 | nhập dòng | 13,5–26,4 | 8,5 / **10,3 s** (≈ 143 m) |
| xe máy rẽ trái `NE_SE@7` | 11 → 8 | cắt | 21,4–25,9 | 7,9–8,3 s |

Nhận xét:

1. Xe máy quay vào đúng sublane trong cùng của đường ra, nên không cắt làn đi thẳng nào mà chỉ nhập dòng.
2. Ràng buộc quyết định của cả hai loại xe là vùng **nhập dòng**. Vùng này kéo tới hết connector, nên `leave()` đòi xe ra hẳn khỏi connector trước khi xe đi thẳng tới đầu vùng. Đây là cách xử lý nhập dòng có sẵn trong code, thiên về an toàn; nó có thể làm xe quay đầu chờ lâu hơn thực tế (cần video để hiệu chỉnh).

![Hình 7](tai_lieu/hinh_quay_dau/hinh07_vung_xung_dot_NE.png)

*Hình 7. Bảng trên vẽ trên bản đồ: xe máy quay đầu (xanh) chỉ nhập dòng vào sublane 11; ô tô quay đầu (cam) cắt sublane 11, 10 rồi nhập dòng vào 9, 8. Đoạn xanh ngọc là vùng xung đột do `ZoneMap` tính.*

### 4.4. Quyết định trong một tick

Gọi $Z_1, \dots, Z_n$ là các vùng xung đột còn ở phía trước trên đường đi của xe quay đầu $u$, theo thứ tự, mỗi vùng với đối thủ $f_i$:

$$\text{ok}(Z_i) = \begin{cases} U_{draw} < P(TG_i)\ \wedge\ \text{an toàn}_i & f_i \text{ là luồng chính (đi thẳng đang xanh, chưa cam kết)} \\ t_{f,rời} + g \le t_{u,tới}\ \vee\ t_{f,tới} \ge t_{u,rời} + \tau & f_i \text{ là luồng phụ hoặc xe đã cam kết} \end{cases}$$

- An toàn: $t_{f,tới} \ge t_{u,rời} + \tau$, hoặc xe đi thẳng còn dừng kịp: $v_f^2/(2 \cdot 0{,}6\,b_{max}) \le d_f - s_0$.
- $g$ = 0,3 s / 0,5 s (xe máy / ô tô); $\tau$ = 0,5 s / 1,0 s (`jmTimegapMinor` của SUMO); $s_0$ = `min_gap`.

**Bảng 4.** Các bước, theo chữ cái trên Hình 8:

| | Bước | Luật |
| --- | --- | --- |
| (a) | Đèn | xanh thì xét tiếp; vàng thì dừng nếu dừng kịp; khi đếm ngược thì tự chọn dừng nếu không kịp qua |
| (b) | Quyền vào nút | chỉ vào khi đường ra còn chỗ (entry grant) |
| (c) | Đối thủ là luồng chính | logit Vu & Shimizu cộng điều kiện an toàn |
| (d) | Đối thủ là luồng phụ hoặc xe đã cam kết | chỉ đi sau $f$ hoặc đi trước $f$ đủ khe $\tau$; ngược lại `uturn_yield` |
| (e) | Đi theo nhóm | được đi nếu xe dẫn cùng nhóm đã đi trước $f$ và $f$ còn phanh kịp |
| (f) | Đã nhường $f$ | chờ $f$ như chờ một luồng chính (`conceded`) |
| (g) | Chờ đủ khe cả đường | mục 4.5 |
| (h) | Cam kết | mục 4.5 |
| (i) | Không dừng kịp trước vùng | đi; đối thủ nhường nếu nó còn phanh kịp |
| (j) | Chuyển động | IDM với $v_0 = \min(v_{mong\ muốn};\ 40\ \text{km/h};\ \sqrt{a_{lat}R})$ |
| (k) | Lách / né | xe máy quay đầu được lách ra ngoài khi $v \ge$ 1 m/s; xe đi thẳng được né xe quay đầu (mục 7) |
| (l) | Không đổi ý | không bỏ quay đầu, không đổi đường giữa chừng |
| (m) | Lưới an toàn | chặn chồng thân, ép qua sau 8 s, `_break_cycles`, gỡ xe đứng trong nút quá 120 s |

![Hình 8](tai_lieu/hinh_quay_dau/hinh08_luong_quyet_dinh.png)

*Hình 8. Luồng quyết định trong một tick. Viền xanh là hai luật thêm ngày 29/11: (g) chờ đủ khe cả đường, (h) cam kết.*

### 4.5. Chờ đủ khe cả đường và cam kết

**Luật (g):**

$$\text{đi} \iff \bigwedge_{i=1}^{n} \text{ok}(Z_i); \qquad\text{ngược lại dừng tại } a_{in}(Z_1) - s_0 \text{ và không nhận vùng nào}$$

Vùng mà thân xe đang nằm trong thì vẫn giữ. Mọi vùng khác đã nhận trong tick đó đều bị huỷ, kể cả các cạnh "đi trước" đã ghi cho đối thủ. Tick sau xét lại từ đầu, với cùng số ngẫu nhiên của logit.

**Luật (h):** đặt $t_{commit}$ khi

$$\neg\,\text{bám} \ \wedge\ \Big[\big(\textstyle\bigwedge_i \text{ok}(Z_i) \wedge \text{đã qua vạch dừng} \wedge v > 0{,}5\ \text{m/s}\big) \vee \text{thân đã nằm trong một } Z_i \text{ có đối thủ}\Big]$$

- Vế thứ nhất nghĩa là "đã được đi và đã bắt đầu chạy".
- Vế thứ hai theo SUMO: xe đã vào nút thì giữ quyền qua.
- "Bám" là trường hợp xe đang bám sau một xe rẽ trái cùng nhánh mà hai đường tách nhau (`diverge`).
- Sau khi cam kết, xe đi thẳng nhường nếu phanh được với $1{,}5\,b$, và `uturn_yield` không còn áp cho xe này.

**Vì sao không cho nhích từng vùng như xe máy rẽ trái.** Nếu $u$ đã chiếm $Z_j$ và chờ $Z_{j+1}$, đồ thị chờ có cả cạnh $u \to T$ (xe đi thẳng trong làn của $Z_j$ chờ $u$) lẫn $T' \to u$. Với dòng xe đến ngẫu nhiên (Poisson) cường độ $\lambda$, thời gian chờ trung bình để có một khe $\ge \tau$ là (công thức trễ của Adams):

$$\mathbb E[W] = \frac{e^{\lambda\tau} - \lambda\tau - 1}{\lambda}$$

Ví dụ ô tô quay đầu ở SE, phải cắt gần hết dòng đi thẳng: $\lambda$ = 3000 · 0,57 / 3600 ≈ 0,475 xe/s và $\tau \approx$ 10 s (mục 4.3) cho $\mathbb E[W] \approx$ 231 s; ở 2400 xe/h là ≈ 105 s. Cả hai đều dài hơn nhiều so với pha xanh 40 s. Như vậy một xe vào nút giữa chừng sẽ đứng giữa dòng gần suốt pha xanh. Với luật (g), xe chờ trước vùng đầu tiên, không chặn ai, và thường chỉ đi được cuối pha.

**Vì sao cần (h).** Nếu không cam kết, một luồng phụ đến sau (ví dụ xe rẽ phải khi đỏ nhập vào đúng chỗ ô tô SE/NW ra) làm $u$ phải nhường giữa chừng, tức lại đứng giữa dòng.

**Vì sao loại trừ "bám".** Nếu $u$ cam kết khi đang bám, các xe đi thẳng mà nó cắt chờ $u$, $u$ chờ xe dẫn, xe dẫn chờ các xe đi thẳng đó. Quan hệ bám xe không phải cạnh mà `_break_cycles` thấy, nên vòng này không được phá (seed 2: nút SE bị khoá 2 phút).

---

## 5. Quyền ưu tiên và vòng chờ

Đồ thị chờ của một tick có cạnh $X \to Y$ khi $Y$ bị giữ vì $X$. Ở lượt xét luồng phụ, các xe được xét theo khoá `(là xe quay đầu, −front)`.

**Mệnh đề 9 (không luồng phụ nào chờ một xe quay đầu chưa cam kết).** *Giải tích.*

- Luồng phụ $x$ chỉ bị giữ bởi xe trong `active` (luồng chính, xe đã cam kết) hoặc trong `claimed` (luồng phụ đã xét trước $x$).
- Xe quay đầu chưa cam kết không thuộc `active`.
- Theo khoá sắp xếp, mọi xe quay đầu được xét sau mọi luồng phụ khác. Khi đang chờ theo luật (g), xe chỉ giữ những vùng mà thân nó đang nằm trong. ∎

**Mệnh đề 10 (xe quay đầu chưa cam kết nhường mọi luồng phụ và mọi xe đã cam kết).** *Giải tích, theo thứ tự các nhánh trong `zone_verdict`.* $u$ chỉ được vào vùng chung với $f$ khi:

1. $u$ đã ở trong vùng;
2. $f$ đang ở trong vùng nhưng rời đi trước khi $u$ tới, cộng khoảng đệm $g$;
3. $t_{f,rời} + g \le t_{u,tới}$ ($u$ đi sau $f$);
4. $t_{f,tới} \ge t_{u,rời} + \tau$ ($u$ đi trước, đủ khe);
5. $f$ là xe sót của pha trước: áp luật luồn qua có sẵn (`weave`).

Ngoài năm trường hợp trên, kết quả là `("block", "uturn_yield")`. Ở trường hợp 3 và 4, $f$ không phải đổi tốc độ. Đây là luật của SUMO trong `NBRequest::setBlocking`: luồng quay đầu luôn là bên bị cấm. ∎

**Mệnh đề 11 (xe quay đầu ở các nhánh khác nhau không tương tác).** *Kiểm bằng số.* `ZoneMap` không cho vùng nào giữa 8 đường quay đầu (xe máy và ô tô của 4 nhánh) thuộc hai nhánh khác nhau.

**Hệ quả.**

- Mọi cạnh mà luật `uturn_yield` tạo ra đều đi **vào** xe quay đầu chưa cam kết. Không có cạnh nào đi ra tới luồng phụ khác (Mệnh đề 9) hay tới xe quay đầu nhánh khác (Mệnh đề 11).
- Vì vậy ở lượt xét luồng phụ, xe quay đầu chưa cam kết không thể nằm trên một chu trình.
- Xe quay đầu **đã** cam kết thì như mọi xe đã cam kết: chu trình qua nó (nếu có) là cạnh vật lý và được phá bằng cơ chế có sẵn (`_break_cycles`, `squeeze_after`). Trường hợp mà cơ chế này không thấy, tức bám xe, bị loại khỏi luật cam kết (mục 4.5).

Đây là lập luận về các luật mới, chưa phải chứng minh cho toàn bộ hệ thống.

![Hình 9](tai_lieu/hinh_quay_dau/hinh09_do_thi_cho.png)

*Hình 9. Đồ thị chờ ở lượt xét luồng phụ: các luồng phụ khác xét trước (①), xe quay đầu xét sau cùng (②). Mọi mũi tên của luật mới đều đi vào xe quay đầu.*

**Mệnh đề 12 (xét cặp xe cùng nhánh).** *Giải tích + kiểm bằng số.* Lượt xét luồng phụ trước đây bỏ qua đối thủ cùng nhánh (chỉ bám xe). Nay cặp cùng nhánh được xét khi một xe là xe quay đầu **và** vùng gặp nhau là kiểu cắt ngang; vùng tách làn vẫn chỉ bám xe. Theo Mệnh đề 4b, vùng cắt ngang cùng nhánh có ở cả 4 nhánh với ô tô ($j \ge 1$), và không bao giờ có với xe máy ($j = 0$). ∎

![Hình 10](tai_lieu/hinh_quay_dau/hinh10_cung_nhanh_SE.png)

*Hình 10. Mệnh đề 12 ở SE: ô tô quay đầu (cam) xuất phát ở sublane 2–3 tính từ dải phân cách, nên cắt đường xe máy rẽ trái và đi thẳng ở các sublane trong cùng (dấu ×). Xe máy quay đầu (xanh ngọc) đi cung bên trong, không cắt ai cùng nhánh.*

---

## 6. Xe nặng không quay đầu được

**Mệnh đề 13.** *Giải tích.* Không tồn tại $(j, k)$ nào với $j \in \{0, 1, 2\}$, $j + 3 \le n(k)$ (xe nặng chiếm 3 sublane), và $\frac{m + kW}{2} + (j + 1{,}5)W \ge$ 11,6 m (AASHTO SU-30).

*Chứng minh.* Với mỗi $k$, bán kính tăng theo $j$, nên lấy $j = \min(2,\ n(k) - 3)$. Tăng $k$ làm giảm $n$, nên buộc giảm $j$. Bán kính lớn nhất trên mọi $k$:

| | NE | SW | SE | NW |
| --- | --- | --- | --- | --- |
| $(k, j)$ tốt nhất | (7, 2) | (6, 2) | (3, 2) | (4, 2) |
| $R_{max}$ (m) | 11,25 | 10,78 | 6,50 | 7,08 |

Đều < 11,6 m. ∎

Trên connector ô tô đã dựng, simulator đo bán kính lớn nhất trong hành lang của xe nặng: NE 8,08; SW 8,14; SE 5,96; NW 7,06 m. Vì vậy xe nặng được chuyển sang rẽ trái và đếm vào `uturns_rerouted`. Đây là việc **bắt buộc về hình học**, chừng nào vẫn giữ luật quay đầu từ làn trái.

![Hình 11](tai_lieu/hinh_quay_dau/hinh11_xe_nang.png)

*Hình 11. Mệnh đề 13: bán kính lớn nhất xe nặng đạt được khi xuất phát trong hành lang rẽ trái, xét mọi $k$. Không cột nào chạm đường 11,6 m.*

---

## 7. Động học dịch ngang (mọi xe, chỉ chế độ `safe`)

**Trước đây:**

$$u_{k+1} = u_k + r(v)\frac{\Delta t}{T_{lat}},\qquad r(v) = \max\!\Big(0{,}25;\ \min\!\big(1;\ \tfrac{v}{v_{min}}\big)\Big),\qquad y = y_0 + \Delta y\,B(u),\quad B(u) = 3u^2 - 2u^3$$

Nhập hành lang bắt buộc thì $r = 1$. Hệ quả: khi $v = 0$ vẫn có $\dot y \ne 0$, tức trượt ngang.

**Bây giờ:** $u^* = u_k + r(v)\,\Delta t/T_{lat}$ (như cũ), rồi chặn theo quãng đi tới $\Delta x_k \ge 0$ trong tick:

$$u_{k+1} = \max\{\,u \in [u_k, u^*] : |\Delta y|\,(B(u) - B(u_k)) \le \Delta x_k \tan\delta_{max}\,\}$$

với $\tan\delta_{max}$ = $\tan 30°$ = 0,577 (xe máy) và $\tan 0{,}2$ = 0,203 (ô tô, xe nặng), là nón hướng của mô hình né.

**Mệnh đề 14.** *Giải tích.*

1. **Tìm được bằng chia đôi.** $B'(u) = 6u(1-u) > 0$ trên $(0, 1)$, nên $B$ tăng ngặt. Tập trong định nghĩa là một đoạn $[u_k, \bar u]$, và chia đôi 40 lần cho sai số $2^{-40}$.
2. **Không trượt.** $\Delta x_k = 0 \Rightarrow B(u) \le B(u_k) \Rightarrow u_{k+1} = u_k$.
3. **Hướng đi giới hạn.** $\Delta y_k = |\Delta y|(B(u_{k+1}) - B(u_k)) \le \Delta x_k\tan\delta_{max}$, tức $\tan\theta_k \le \tan\delta_{max}$.
4. **Không đổi khi xe chạy đủ nhanh.** Cách cũ có $\dot y = |\Delta y| B'(u)\dot u \le 1{,}5|\Delta y|/T_{lat}$. Ràng buộc mới chỉ có tác dụng khi $v\tan\delta_{max}$ nhỏ hơn mức này, tức $v < v^* = 1{,}5|\Delta y|/(T_{lat}\tan\delta_{max})$. Với một sublane: $v^* \approx$ 2,5 m/s (xe máy), 4,4 m/s (ô tô).
5. **Thời gian tối thiểu.** Cộng điều kiện 3 qua các tick: $|\Delta y| \le \tan\delta_{max}\sum\Delta x_k$. Ở tốc độ không đổi $v$: $t \ge |\Delta y|/(v\tan\delta_{max})$. Với một sublane ở 1 m/s: xe máy 1,8 s, ô tô 5,2 s. ∎

**Điều kiện bắt đầu.** Dịch ngang không bắt buộc từ $y$ sang $y'$ chỉ bắt đầu khi

$$v \ge v_{start} \qquad\text{và}\qquad D\tan\delta_{max} \ge |y' - y|,\qquad D = d_{trước} - s_0 + \frac{v_L^2}{2b_L}\ \ (\text{đèn đỏ: } D \le d_{vạch})$$

- $v_{start}$ = 1 m/s (xe máy), 2 m/s (ô tô, xe nặng).
- $D$ là quãng còn đi được trước khi phải dừng sau xe dẫn mới hoặc trước vạch.
- Điều kiện thứ hai suy từ Mệnh đề 14.5: nếu không đủ quãng, xe sẽ đứng vắt ngang hai làn.

| Loại dịch ngang | Ngưỡng bắt đầu |
| --- | --- |
| Đổi làn tự nguyện, lọc trong hàng chờ | $v_{start}$ và điều kiện $D$ |
| Lách trong nút (xe máy rẽ trái, quay đầu) | 1 m/s |
| Né xe rẽ trái / quay đầu (xe đi thẳng) | 1 m/s cho mọi loại xe và khoảng trống tới xe trước ≥ 4 m (`evade_min_speed`, có sẵn; với ô tô thấp hơn $v_{start}$, **cần review**) |
| Nhập hành lang bắt buộc | không có ngưỡng; chỉ tiến triển khi xe nhích |

**Lối thoát chống kẹt.** Một tick được tính là đứng yên nếu xe đi tới dưới 1 cm. Nếu $u_k < 1$ và tổng thời gian đứng yên vượt $T_{fb}$ = 10 s, xe dịch nốt theo cách cũ ($r$ = 0,25), với điều kiện dải đích bên cạnh trống. Các tick này được đếm vào `lateral_fallback_moves`.

**Lập luận không kẹt** (chưa phải chứng minh): xe vắt ngang hai làn chỉ đứng mãi khi chuyển động dọc của nó bị chặn mãi.

- Trong hàng chờ có đèn, bị chặn sẽ hết khi đèn xanh.
- Hai xe giữ nhau thì có cơ chế sẵn (`MERGE_PATIENCE` 8 s, `_release_mutual_merge`) cho một xe đi tới, và đi tới thì kéo theo dịch ngang.
- Lối thoát $T_{fb}$ phủ phần còn lại.

**Bộ chống chồng thân.** Cú đẩy ngang 0,15 m chỉ được nhận nếu không đưa xe vào cùng dải với một xe bên cạnh trên cùng đường mà trước đó hai xe chưa chung dải. Hai xe được coi là chung dải khi

$$|y_v - y_o| < h_v + h_o + 0{,}1\ \text{m}\quad\text{và}\quad |x_v - x_o| < \frac{L_v + L_o}{2} + c,\qquad c = \begin{cases} 0 & \text{xe sau đứng yên} \\ \max(1, s_{0,v}, s_{0,o}) & \text{ngược lại}\end{cases}$$

Lý do: bộ chống chồng thân trên đường coi hai xe chung dải như bám nhau và đẩy xe sau lùi lại. Ví dụ ở seed 4, một xe máy đứng yên bị đẩy ngang 0,3 m sát một ô tô, và ô tô bị đẩy lùi 2,85 m.

**Xe máy quay đầu lách.** $\Gamma$ và các cung đồng tâm vẫn là khung toạ độ của connector. Xe máy quay đầu xuất phát ở sublane trong cùng nên chỉ lách được ra ngoài: $o$ chỉ tăng, thân xe không vượt $\Gamma$, và Mệnh đề 3 vẫn đúng. Quỹ đạo khi lách gồm cung bán kính $r + o_1$, đoạn chuyển làn, rồi cung bán kính $r + o_2 > r + o_1$. Đoạn chuyển làn bị chặn bởi nón hướng $\delta_{max}$ (Mệnh đề 14.3), còn tốc độ trần vẫn tính theo sublane hiện tại. Đây là xấp xỉ.

**Giao diện.** Góc lái vẽ bằng $\delta = \operatorname{atan2}(\Delta y_k, \Delta x_k)$, bằng 0 khi xe đứng yên.

---

---

## 8. Kiểm chứng

**Trạng thái (30/11/2026):** code của đợt sửa đã có đủ các luật trên và biên dịch được, nhưng **chưa chạy kiểm chứng**. Các số đo trước đợt sửa (một connector, nhích từng vùng, dịch ngang cũ; 8 cặp × 3000 tick ở 2400 xe/h) không còn đại diện cho bản hiện tại. Khi đó: 0 xe kẹt, 0 chồng thân chưa gỡ; xe qua giảm 0,5 %. Ở seed 1, nhánh vào SE (nơi phanh gấp tăng nhiều nhất), không lần phanh gấp nào do một xe quay đầu ngay phía trước.

Kiểm chứng cho bản hiện tại đối chiếu với các giá trị đã chốt ở trên (đọc log, không chụp màn hình):

| Mục | Kiểm | Đạt khi |
| --- | --- | --- |
| 1 | $(j, k)$, $R$ đo, số sublane | khớp mục 1.3, 1.6 và bảng ký hiệu |
| 1.5 | vùng xung đột giữa các đường quay đầu và với đường cùng nhánh | khớp Mệnh đề 4a, 4b và 11 |
| 4.5 | xe quay đầu đã cam kết có dừng bên trong một vùng không; số lần cam kết, số lần chờ cả đường | không dừng |
| 7 | số tick có $\lvert\Delta y\rvert$ > 1 cm trong khi $\lvert\Delta x\rvert$ < 1 cm | ≈ 0, ngoài các tick của lối thoát |
| 7 | góc hướng mỗi tick | $\tan\theta \le$ 0,577 / 0,203 |
| 7 | tốc độ lúc bắt đầu mỗi lần dịch ngang tự nguyện | ≥ 1 / 2 m/s |
| 7 | `lateral_fallback_moves` | ≈ 0 |
| chung | `jam_removed`, `body_guard_unresolved` | = 0 |

Test tự động: `python-simulation/tests/test_uturn_20261129.py` có test cho hai connector mỗi nhánh, bán kính, mối nối, đường ô tô nằm ngoài đường xe máy (MĐ 1–4a), dòng xe khi $p_U = 0$ (MĐ 7), xe nặng (MĐ 13), giới hạn cua trong `leave()` (Bổ đề 1), nhường (MĐ 9–10), chờ cả đường, cam kết và ngoại lệ "bám" (mục 4.5), và kịch bản giao diện "không xe quay đầu nào đứng giữa dòng". Chưa có test cho mục 7. Chạy bằng `PYTHONPATH=simulation:tests python3 -m unittest` trong `python-simulation`.

---

## 9. Tóm tắt mức độ chặt chẽ

| Nội dung | Loại | Tình trạng |
| --- | --- | --- |
| Connector liên tục, trơn, không cắt dải phân cách (MĐ 1, 3) | giải tích | chứng minh |
| Sublane đồng tâm, $R = (m + kW)/2 + o$ (MĐ 2) | giải tích + số | chứng minh; khớp số dưới 0,4 % (ô tô), 5 % (xe máy SE/NW, do cách ước lượng) |
| Chọn $k$, $j$: xe máy $k = 0$, ô tô làn ra gần nhất (mục 1.3) | giải tích + số | chứng minh, khớp `build_layout.py` |
| Mối nối là ánh xạ đồng nhất (MĐ 4) | giải tích | chứng minh |
| Hai đường quay đầu không cắt nhau; cắt đường cùng nhánh khi $j \ge 1$ (MĐ 4a, 4b) | giải tích + số | chứng minh, khớp `ZoneMap` |
| $v \le \sqrt{a_{lat}R}$, phanh trước cua; nửa vòng tròn êm nhất (MĐ 5, 5b) | giải tích | chứng minh |
| Phân bố hướng; dòng xe không đổi khi $p_U = 0$ (MĐ 6, 7) | giải tích + số | chứng minh (chỉ cho dòng xe, xem phạm vi ở mục 3) |
| Giới hạn cua chỉ làm xe quay đầu thận trọng hơn (Bổ đề 1) | giải tích | chứng minh |
| Chờ đủ khe cả đường, cam kết (mục 4.5) | lập luận (Adams) | chưa kiểm bằng chạy |
| Xe quay đầu chưa cam kết nhường; không luồng phụ nào chờ nó (MĐ 9, 10) | giải tích | chứng minh |
| Không vòng chờ do luật mới ở lượt xét luồng phụ (Hệ quả mục 5) | lập luận | có điều kiện (MĐ 11 kiểm số) |
| Xe nặng không quay được (MĐ 13) | giải tích | chứng minh |
| Dịch ngang: không trượt, hướng ≤ $\delta_{max}$, không đổi khi $v > v^*$ (MĐ 14) | giải tích | chứng minh |
| Không kẹt vì dịch ngang (mục 7) | lập luận | chưa kiểm bằng chạy |
| $p_U$ = 0,03; logit dùng cho xe quay đầu; $R_P$ = 6,4 m; xe máy không có $R_{min}$; $a_{lat}$ = 3; $\delta_{max}$; $v_{start}$; $T_{fb}$; ngưỡng cam kết 0,5 m/s; xử lý nhập dòng thiên về an toàn | **giả định** | cần số liệu: video tại nút, quỹ đạo xe |

---

## 10. Những gì đã sửa đợt 29–30/11/2026

So với bản quay đầu đã cài sáng 29/11:

1. Một connector quay đầu mỗi nhánh → **hai** connector: một cho xe máy, một cho ô tô.
2. Quy tắc chọn đường của ô tô: $j$ nhỏ nhất trước → **làn ra gần nhất** trước.
3. Xe quay đầu nhích từng vùng xung đột → **chờ đủ khe cho cả đường đi**, kèm luật **cam kết** mới.
4. Dịch ngang chạy theo thời gian (trượt cả khi xe đứng yên) → **gắn với quãng đi tới**, áp cho mọi xe.

### 10.1. Hình học quay đầu

| | Trước | Sau |
| --- | --- | --- |
| Số connector mỗi nhánh | 1: `{nhánh}_{nhánh}`, dùng chung cho xe máy và ô tô | 2: `{nhánh}_{nhánh}_m` (xe máy), `{nhánh}_{nhánh}` (ô tô) |
| $k$ của xe máy | dùng $k$ của ô tô | $k = 0$ |
| Quy tắc chọn $(j, k)$ của ô tô | $j$ nhỏ nhất, rồi $k$ nhỏ nhất | làn ra $e = j + k$ nhỏ nhất, rồi $j$ nhỏ nhất |
| $(j, k)$ ô tô: NE / SW / SE / NW | (0, 3) / (0, 3) / (2, 4) / (1, 6) | (1, 1) / (1, 1) / (2, 4) / (2, 4) |
| Làn ra $e$ của ô tô | 3 / 3 / 6 / 7 | 2 / 2 / 6 / 6 |
| $R$ ô tô (m) | 6,52 / 6,58 / 6,50 / 6,55 | 6,53 / 6,58 / 6,50 / 6,55 |
| $R$ xe máy (m) | 6,00 / 6,05 / 3,88 / 4,98 | 4,43 / 4,48 / 1,78 / 1,83 |
| Số sublane connector: xe máy / ô tô | 9 / 8 / 4 / 3 (chung) | 12/11 · 11/10 · 8/4 · 9/5 |

**Vì sao.**

- Xe máy dùng chung connector thì buộc phải ra ở sublane thứ $k$ của đường ra, tức là cắt thêm $k$ làn đi thẳng mà không cần thiết. Nay nó quay sát dải phân cách vào đúng sublane trong cùng, nên không cắt làn đi thẳng nào mà chỉ nhập dòng.
- Ô tô cũng rẽ được vào làn gần hơn nếu xuất phát lệch ra một sublane. NE/SW ra làn 2 thay vì 3; NW ra làn 6 thay vì 7. SE giữ nguyên vì ràng buộc hình học đã ép đúng nghiệm đó.

**Hệ quả mới.**

- Ở NE và SW, ô tô nay xuất phát ở $j = 1$, nên cắt đường xe máy rẽ trái và đi thẳng ở sublane trong cùng. Trước đây chỉ SE và NW có chuyện này. Luật xét cặp xe cùng nhánh vì vậy áp ở cả 4 nhánh (Mệnh đề 4b, 12).
- Đường xe máy và đường ô tô cùng nhánh không cắt nhau (Mệnh đề 4a).

**Không đổi:** công thức $\Gamma(\varphi)$, $s_c$, $r = (m + kW)/2$, $R = r + o$; ánh xạ mối nối; xe nặng chuyển sang rẽ trái.

Code: `build_layout.py` (`uturn_design`, `uturn_connector`), `roads.geojson` (thêm 4 feature `_m`, 20 road cũ giữ nguyên), `python_sim.py` (`uturn_connector_id`, `_uturn_lane`, `Vehicle.conn_road`). Lý thuyết: mục 1.

### 10.2. Đi hay chờ, và cam kết

| | Trước | Sau |
| --- | --- | --- |
| Cách nhận vùng xung đột | như xe máy rẽ trái: nhận **từng vùng** theo thứ tự trên đường đi, dừng trước vùng đầu tiên chưa được phép (có thể đứng giữa dòng xe đi thẳng) | **cả đường hoặc không**: chỉ đi khi mọi vùng còn ở phía trước đều được phép; nếu không thì dừng trước vùng đầu tiên và không nhận vùng nào (trừ vùng thân xe đang nằm trong) |
| Khi nào cam kết | luật chung của luồng phụ: chỉ khi không còn vùng xung đột nào với ai và đã vào nút | thêm hai trường hợp: (1) cả đường được phép, đã qua vạch dừng và đang chạy (> 0,5 m/s); (2) thân xe đã nằm trong một vùng có đối thủ |
| Ngoại lệ | không có | không cam kết khi đang bám sau xe rẽ trái cùng nhánh (`diverge`) |

**Vì sao.**

- Ô tô quay đầu ở SE phải cắt gần hết dòng đi thẳng. Theo công thức trễ Adams, thời gian chờ trung bình một khe ≈ 10 s là 231 s ở 3000 xe/h, dài hơn nhiều so với pha xanh 40 s. Nhích từng vùng làm xe đứng giữa dòng gần suốt pha xanh và chặn các làn phía sau. Đây là đợt kẹt 30–50 s thấy trên giao diện.
- Cam kết: không có nó, một luồng phụ đến sau (ví dụ xe rẽ phải khi đỏ) làm xe quay đầu phải nhường giữa chừng.
- Ngoại lệ "bám": nếu cam kết, xe đi thẳng chờ xe quay đầu, xe quay đầu chờ xe dẫn, xe dẫn chờ xe đi thẳng. Vòng chờ này `_break_cycles` không thấy (seed 2: nút SE khoá 2 phút).

**Không đổi:** logit Vu & Shimizu, $LaG$ có giới hạn cua (Bổ đề 1), luật `uturn_yield`, thứ tự xét (xe quay đầu sau cùng).

Code: `junction_negotiation.py` `decide` (cờ `uturn_whole_path`, `commit_now`, nhánh "cả đường ok, đang chạy", `diverge_followers`). Lý thuyết: mục 4.4–4.5 và 5.

### 10.3. Động học dịch ngang (mọi xe, chỉ chế độ `safe`)

| | Trước | Sau |
| --- | --- | --- |
| Tiến độ dịch ngang mỗi tick | $u_{k+1} = u_k + r(v)\,\Delta t/T_{lat}$, với sàn $r \ge 0{,}25$ ($r = 1$ khi nhập hành lang bắt buộc) | như cũ, rồi chặn thêm: $\lvert\Delta y\rvert\,(B(u_{k+1}) - B(u_k)) \le \Delta x_k \tan\delta_{max}$ |
| Khi xe đứng yên | vẫn dịch ngang (trượt) | không dịch; đứng vắt hai làn quá 10 s thì dịch nốt theo cách cũ nếu dải đích trống |
| Bắt đầu đổi làn tự nguyện, lọc hàng chờ | không có ngưỡng | $v \ge$ 1 m/s (xe máy) / 2 m/s (ô tô), và còn đủ quãng $D$ để dịch xong: $D\tan\delta_{max} \ge \lvert\Delta y\rvert$ |
| Bắt đầu lách trong nút (xe máy) | không có ngưỡng | $v \ge$ 1 m/s |
| Bắt đầu né (xe đi thẳng) | 1 m/s (`evade_min_speed`) | **không đổi** (ô tô thấp hơn ngưỡng 2 m/s ở trên: cần review) |
| Cú đẩy ngang 0,15 m của bộ chống chồng thân | nhận nếu hết chồng thân | thêm điều kiện: không đưa xe vào cùng dải với xe bên cạnh trên cùng đường |
| Góc lái trên giao diện | $\operatorname{atan}(v_y / \max(1{,}5, v))$, không khớp chuyển động | $\operatorname{atan2}(\Delta y, \Delta x)$, bằng 0 khi đứng yên |

$\tan\delta_{max}$ = 0,577 (xe máy, 30°) và 0,203 (ô tô, 0,2 rad), lấy từ nón hướng của mô hình né.

**Vì sao.** Cách cũ cho $\dot y \ne 0$ khi $v = 0$: xe trượt ngang. Xe thật chỉ dịch ngang được khi đi tới. Ràng buộc mới không đổi gì khi xe chạy nhanh hơn $v^*$ ≈ 2,5 m/s (xe máy) / 4,4 m/s (ô tô) (Mệnh đề 14). Ngưỡng bắt đầu và điều kiện $D$ tránh việc xe bắt đầu dịch rồi phải đứng vắt hai làn. Điều kiện của cú đẩy ngang tránh ca ở seed 4: một xe máy đứng yên bị đẩy ngang 0,3 m sát một ô tô, và ô tô bị đẩy lùi 2,85 m.

Code: `python_sim.py` (`_lateral_step`, `LATERAL_TAN_*`, `LATERAL_START_SPEED_*`, `LATERAL_FALLBACK_AFTER`, `road_band_ok` trong `_resolve_body_overlaps`), `junction_negotiation.py` (`filter_min_speed`), `ui/observer.html`. Lý thuyết: mục 7.

**Hệ quả:** chạy chế độ `safe` với `p_uturn = 0` không còn trùng mốc cũ, vì mục 10.3 đổi động học cho mọi xe; dòng xe sinh ra vẫn trùng (Mệnh đề 7). Số đo sức khỏe cũ không còn đại diện (mục 8).

---

## 11. Đề xuất: làn ra ngẫu nhiên (chưa cài, chờ duyệt)

**Trước (hiện tại):** mỗi loại xe ở mỗi nhánh có đúng một làn ra: xe máy $e = 0$, ô tô $e = e_{min}$ (mục 1).

**Đề xuất:** mỗi xe quay đầu rút làn ra $e$ lúc được sinh ra, từ một tập khả thi, với xác suất giảm dần khi xa dải phân cách. Lý do: các nguồn ở mục 12.1 cho thấy làn gần nhất là phổ biến nhất, nhưng làn ra là một lựa chọn chứ không cố định.

### 11.1. Tập làn ra khả thi

Với loại xe $c$ ở nhánh $a$:

$$E_{a,c} = \{\,e : e_{min} \le e \le \min(e_{min} + \Delta_{max},\ e_{max}),\ \exists\, j \le 2 \text{ thoả ràng buộc mục 1}\,\}$$

- Xe máy: $j = 0$, $k = e$, không có ràng buộc bán kính; $e_{min} = 0$.
- Ô tô: với mỗi $e$, lấy $j$ nhỏ nhất thoả $R(j, e - j) \ge R_P$ và $j + 2 \le n(e - j)$. Tức là ô tô muốn ra làn xa hơn sẽ xuất phát sát dải phân cách hơn.
- $\Delta_{max}$ = 3 sublane (≈ 3,15 m, khoảng một làn kẻ vạch tính thêm từ làn gần nhất). **Giả định.**

Tính trên hình học thật:

| Nhánh | Xe máy: $e$ ($R$, m) | Ô tô: $e$ ($j$, $k$, $R$) |
| --- | --- | --- |
| NE | 0 (4,42), 1 (4,95), 2 (5,48), 3 (6,00) | 2 (1, 1, 6,53), 3 (0, 3, 6,52), 4 (0, 4, 7,05), 5 (0, 5, 7,58) |
| SW | 0 (4,48), 1 (5,00), 2 (5,53), 3 (6,05) | 2 (1, 1, 6,58), 3 (0, 3, 6,58), 4 (0, 4, 7,10), 5 (0, 5, 7,62) |
| SE | 0 (1,77), 1 (2,30), 2 (2,82), 3 (3,35) | **chỉ** 6 (2, 4, 6,50) |
| NW | 0 (1,83), 1 (2,35), 2 (2,88), 3 (3,40) | 6 (2, 4, 6,55), 7 (1, 6, 6,55) |

Ở SE, hình học chỉ cho ô tô một làn ra, nên ô tô SE vẫn tất định. Ở NW, ô tô có hai lựa chọn: làn sát lề (sublane 7–8) hoặc làn kế đó.

### 11.2. Phân phối

Phân phối hình học cụt, với tỷ số $q \in [0, 1)$:

$$P(e) = \frac{q^{\,e - e_{min}}}{\sum_{e' \in E_{a,c}} q^{\,e' - e_{min}}}$$

- $q = 0$: luôn làn gần nhất, **trùng mô hình hiện tại**.
- $q$ = 0,5 với 4 lựa chọn: 53 % / 27 % / 13 % / 7 %.
- $q$ là **giả định**, cần đếm từ video tại nút (tỷ lệ xe vào từng làn ra theo loại xe). Đề xuất mặc định $q$ = 0,5 cho cả hai loại xe.

Rút $e$ bằng một bộ sinh số **riêng** (seed suy từ seed của mô phỏng), không dùng bộ sinh số chính. Hệ quả: dòng xe (thời điểm đến, hướng, loại xe, làn, tốc độ) không đổi khi thay $q$; với $p_U = 0$ không có lần rút nào nên vẫn trùng như cũ (Mệnh đề 7). Chế độ replay demand cũng rút theo bộ sinh số riêng này.

### 11.3. Hình học: connector theo $k$

Mỗi giá trị $k$ đã dùng ở một nhánh là một connector `{nhánh}_{nhánh}_k{k}`, dùng chung cho mọi loại xe. Công thức $\Gamma$, $r = (m + kW)/2$ giữ nguyên; các connector cùng nhánh có tâm quay lệch nhau $\Delta k\,W/2$.

| Nhánh | $k$ cần | Số connector |
| --- | --- | --- |
| NE, SW | 0, 1, 2, 3, 4, 5 | 6 mỗi nhánh |
| SE | 0, 1, 2, 3, 4 | 5 |
| NW | 0, 1, 2, 3, 4, 6 | 6 |

Tổng 23 connector, so với 8 hiện tại. `ZoneMap` phải tính thêm vùng xung đột cho các connector này (tốn thời gian khởi tạo).

### 11.4. Hệ quả cho lý thuyết đã chứng minh

- **Mệnh đề 4a không còn đúng.** Xe máy và ô tô cùng nhánh giờ có thể ra cùng sublane hoặc cắt nhau.
- **Mở rộng Mệnh đề 4b (Jordan).** Hai đường quay đầu cùng nhánh $(j_1, e_1)$ và $(j_2, e_2)$:
  - nếu thứ tự đảo, $(j_1 - j_2)(e_1 - e_2) < 0$, thì **chắc chắn cắt nhau**: điểm đầu của đường này nằm trong đường cong kín của đường kia, còn điểm cuối nằm ngoài;
  - nếu $e_1 = e_2$ thì nhập cùng một sublane (vùng nhập dòng);
  - nếu cùng thứ tự thì số lần cắt là chẵn, cần kiểm bằng `ZoneMap` rằng nó bằng 0.

  Ví dụ ở NE: xe máy chọn $e = 3$ ($j = 0$) cắt ô tô chọn $e = 2$ ($j = 1$).
- **Bộ đàm phán phải xử lý cặp xe quay đầu cùng nhánh.**
  - Vùng cắt ngang: luật có sẵn cho hai luồng phụ, tức xe tới vùng trước thì giữ vùng.
  - Vùng nhập dòng: hiện cặp cùng nhánh bỏ qua vùng loại này (chỉ bám xe), nhưng hai xe ở trên hai connector khác nhau thì không bám nhau được. Cần xét vùng nhập dòng như vùng cắt ngang khi cả hai là xe quay đầu ở hai connector khác nhau.
- **Mệnh đề 5 (tốc độ):** $R$ tăng theo $e$, nên trần $\sqrt{3R}$ tăng theo. Không cần sửa gì.
- **Luật chờ đủ khe cả đường:** làn ra xa hơn thì cắt nhiều làn đi thẳng hơn, nên tự nhiên phải chờ lâu hơn. Không cần sửa gì.
- **Mệnh đề 11** (khác nhánh không tương tác) và **Mệnh đề 13** (xe nặng): kiểm lại bằng `ZoneMap` trên 23 connector; về lý thuyết không đổi.

### 11.5. Giải thích ba điều cần quyết

**(1) Dạng phân phối: hình học cụt hay đều.**

| | Đều | Hình học cụt |
| --- | --- | --- |
| Công thức | $P(e) = 1/N$ | $P(e) \propto q^{\,e - e_{min}}$ |
| Ý nghĩa | mọi làn khả thi như nhau | mỗi sublane xa thêm thì khả năng chỉ bằng $q$ lần sublane trước |
| NE, ô tô, $N$ = 4 | 25 / 25 / 25 / 25 % | ($q$ = 0,5) 53 / 27 / 13 / 7 % |
| Khớp bằng chứng (mục 12.1: làn gần nhất phổ biến nhất)? | không | có |
| Số tham số | 0 | 1 ($q$) |

Nên chọn hình học cụt, vì ba lý do:

- **Nó chứa cả hai trường hợp biên.** $q = 0$ là mô hình hiện tại (luôn làn gần nhất). $q \to 1$ là phân phối đều. Chọn họ này không loại trừ phương án nào; video sẽ quyết giá trị $q$.
- **Nó là một logit đa thức.** Nếu tiện ích của làn $e$ là $U(e) = -\beta\,(e - e_{min}) + \varepsilon$, với $\varepsilon$ có phân phối Gumbel độc lập, thì $P(e) = e^{-\beta(e - e_{min})} / \sum e^{-\beta(e' - e_{min})}$. Đây đúng là hình học cụt với $q = e^{-\beta}$. Vậy nó là mô hình tiện ích ngẫu nhiên kiểu Lin và cs. (2024), với một biến duy nhất là "số sublane vượt thêm". Về sau có thể thêm biến (làn ra có xe, tốc độ) mà không đổi khung.
- **Ước lượng được từ số đếm.** Với các độ lệch quan sát $d_i = e_i - e_{min}$, ước lượng hợp lý cực đại của $q$ là nghiệm của $\bar d = \mathbb E_q[d]$, giải bằng số vì phân phối bị cụt.

**(2) $\Delta_{max}$ = 3 sublane và $q$ = 0,5.**

- **$\Delta_{max}$ là chỗ cụt.** Nếu không cụt, ô tô ở NE có thể chọn tới sublane 10, tức cắt ngang cả đường ra để vào sát lề, dù xác suất nhỏ. Điều đó không thực tế và cần thêm connector. 3 sublane ≈ 3,15 m, xấp xỉ một làn kẻ vạch (3–3,5 m). Như vậy tập lựa chọn là "làn gần nhất, hoặc lệch thêm tối đa khoảng một làn". Tăng $\Delta_{max}$ thì phải thêm connector (mỗi giá trị $k$ là một connector).
- **$q$ quyết định xe vào làn xa thường xuyên đến đâu:**

| $q$ | 4 lựa chọn (NE, SW; xe máy mọi nhánh) | 2 lựa chọn (ô tô NW) | Độ lệch trung bình (sublane) |
| --- | --- | --- | --- |
| 0 | 100 / 0 / 0 / 0 % | 100 / 0 % | 0 |
| 0,3 | 71 / 21 / 6 / 2 % | 77 / 23 % | 0,40 |
| **0,5** | **53 / 27 / 13 / 7 %** | **67 / 33 %** | **0,73** |
| 0,7 | 39 / 28 / 19 / 14 % | 59 / 41 % | 1,07 |
| → 1 | 25 / 25 / 25 / 25 % | 50 / 50 % | 1,50 |

- 0,5 là mức giữa: vẫn ưu tiên rõ làn gần nhất, nhưng gần một nửa số xe chọn làn khác. Không có số liệu nào chống đỡ con số này. Nên chạy thêm $q \in \{0;\ 0{,}3;\ 0{,}5;\ 0{,}7\}$ để biết kết quả nhạy với $q$ tới đâu.
- **Ảnh hưởng của $q$ lên mô phỏng:**
  - $q$ lớn thì nhiều xe ra làn xa, tức cắt thêm sublane đi thẳng (thêm vùng xung đột, chờ lâu hơn theo luật chờ đủ khe cả đường) và gặp nhau nhiều hơn giữa các xe quay đầu cùng nhánh.
  - Với xe máy: ra sublane $e$ nghĩa là cắt thêm $e$ sublane trong cùng của dòng đi thẳng ngược chiều.

**(3) Ô tô ở NW: một hay hai làn ra.**

| | $e$ = 6 (hiện tại) | $e$ = 7 (thêm) |
| --- | --- | --- |
| $(j, k)$ | (2, 4) | (1, 6) |
| Thân xe ở đường ra (sublane đếm từ dải phân cách, đường ra có 9 sublane) | 6–7 | 7–8, sát lề |
| $R$ | 6,55 m | 6,55 m |
| Connector | `NW_NW_k4` (5 sublane), chỉ ô tô dùng (xe máy chỉ dùng $k \le 3$) | `NW_NW_k6` (3 sublane), chỉ ô tô dùng; ô tô chiếm 2 trong 3 sublane |
| Xuất phát | sublane 2–3: cắt đường xe xuất phát ở sublane 0–1 cùng nhánh (Mệnh đề 4b) | sublane 1–2: chỉ cắt đường xe ở sublane 0 |
| Ở đường ra | | nằm hẳn trong dòng xe rẽ phải từ nhánh bên cạnh nhập vào lề |
| Xác suất với $q$ = 0,5 | 67 % | 33 % |

- Cả hai làn đều sát lề: dải phân cách NW chỉ 2,6 m, nên ô tô buộc phải vòng ra làn ngoài (mục 1.3). Lựa chọn chỉ là "sublane 6–7 hay 7–8".
- **Nên cho cả hai**, vì đây là cùng một quy tắc áp cho mọi nhánh, không phải ngoại lệ riêng cho NW. Cái giá là một connector nữa (`k = 6`).
- Nếu muốn ít connector hơn, có thể giữ một làn. Khi đó NW giống SE: ô tô tất định vì hình học, còn xe máy vẫn ngẫu nhiên.
- **SE không có lựa chọn này:** đường ra SE chỉ có 8 sublane và ô tô cần $e \ge 6$, nên sublane 6–7 là hai sublane cuối cùng.

**Đề xuất tổng:**

- dùng hình học cụt;
- $\Delta_{max}$ = 3, $q$ = 0,5 làm mặc định, cộng quét độ nhạy $q$;
- cho ô tô NW chọn cả hai làn;
- $q$ tách theo loại xe ($q_{xm}$, $q_{ôtô}$) để hiệu chỉnh riêng khi có video; mặc định bằng nhau.

Sau khi duyệt, phần code sẽ giao cho một subagent chạy Sonnet. Phạm vi:

- `build_layout.py`: connector theo $k$;
- `_create_vehicle`: rút $e$ bằng bộ sinh số riêng, chọn $j$ và connector;
- bảng `_uturn_lane` theo $(a, c, e)$;
- luật cho cặp xe quay đầu cùng nhánh trong `decide`;
- test.

---

## 12. Bằng chứng thực nghiệm và bối cảnh

Hai câu hỏi: (1) xe quay đầu có luôn vào làn gần nhất không; (2) nó quyết định đi hay chờ theo cơ chế nào.

### 12.1. Làn ra: không phải lúc nào cũng gần nhất

**Không tìm thấy nghiên cứu nào đo tỷ lệ xe quay đầu vào từng làn ra.** Bằng chứng gần nhất:

| Nguồn | Nội dung | Loại bằng chứng |
| --- | --- | --- |
| Luật 36/2024/QH15, Điều 15.2 | trước khi chuyển hướng (gồm quay đầu) phải "chuyển dần sang làn gần nhất với hướng rẽ" | luật, về làn **vào**; luật không quy định làn ra |
| Luật 36/2024/QH15, Điều 13.2 | "mỗi lần chuyển làn đường chỉ được phép chuyển sang một làn đường liền kề" | luật, áp cho việc đổi làn sau khi quay |
| FDOT Median Handbook (2006), mục 5.1, dựa trên AASHTO | xe P cần dải phân cách khoảng 30 ft (9,1 m) để quay từ làn rẽ vào **làn ngoài** của đường 4 làn; hẹp hơn thì lấn ra lề. "Phần lớn ô tô nhỏ hơn xe P", nên quay gắt hơn được | giả định thiết kế, không phải số đo hành vi |
| Hướng dẫn lái xe (Mỹ) | quay gọn được thì vào làn trong cùng; quay rộng thì vào thẳng làn ngoài, nhưng phải để ý xe trong làn đó | khuyến nghị, không phải số đo |
| PLOS ONE (2019), quay đầu trên đường 6 làn ở Trung Quốc, quỹ đạo từ camera | dòng quay đầu chủ yếu nhập **làn trong**, trộn với dòng đi thẳng ở làn đó; gần như không có xe chuyển sang làn giữa khi lưu lượng lớn | quan sát, không cho tỷ lệ |
| Sil và cs. (2018), 7 chỗ mở dải phân cách ở Ấn Độ, 1498 xe quay đầu | khoảng 80 % xe quay đầu dừng chờ với thân lấn khoảng 1/3 bề rộng làn sát dải phân cách của chiều đối diện; điểm nhập xong dòng chỉ cách mũi dải phân cách 2,0 m (xe máy) đến 3,0 m (ô tô) | quan sát; gián tiếp cho thấy xe nhập làn gần |
| Lin và cs. (2024), J. Transp. Eng. Part A 150(3), rẽ trái ở Thượng Hải, quay bằng drone | **làn ra là một lựa chọn**, mô hình tiện ích ngẫu nhiên; ảnh hưởng có ý nghĩa: góc rẽ, **vị trí làn vào**, **tốc độ**; biến được xét thêm: loại xe, khoảng cách bám xe, vị trí xe dẫn ở làn ra | mô hình hành vi, cho **rẽ trái** (chỉ đọc qua tóm tắt) |
| Alhajyaseen và cs. (2011), EASTS 9 | quỹ đạo rẽ khác nhau rõ theo góc giao, **số làn ra** và loại xe | quan sát, rẽ trái |

**Kết luận.**

- "Vào làn gần nhất mà bán kính quay cho phép" là một quy tắc mặc định hợp lý. Nó khớp với: luật (vào từ làn gần nhất, mỗi lần chỉ đổi một làn), quan sát dòng quay đầu chủ yếu nhập làn trong, và giả định thiết kế của AASHTO/FDOT (không đủ bán kính thì phải vòng ra làn ngoài).
- Nhưng **ngoài thực tế, làn ra là một lựa chọn có tính ngẫu nhiên**. Nó phụ thuộc vào cỡ xe (bán kính quay thật), tốc độ, làn xuất phát, xe đang chạy trong các làn ra, và nơi xe định đến tiếp theo (ví dụ sắp rẽ phải thì vào làn ngoài).

**So với mô hình hiện tại:**

| Điểm | Mô hình | Thực tế theo các nguồn trên |
| --- | --- | --- |
| Quy tắc | tất định: mỗi loại xe ở mỗi nhánh có đúng một làn ra | ngẫu nhiên; làn gần nhất là phổ biến nhất khi hình học cho phép |
| Bán kính ô tô | mọi ô tô = xe P (6,4 m) | xe P là xe lớn (cỡ SUV); phần lớn ô tô quay gắt hơn. Vì vậy ở NE/SW, mô hình cho ô tô ra làn 2, trong khi nhiều xe thật vào được làn 0–1 |
| Xe máy | luôn vào sublane trong cùng | hợp lý (bán kính nhỏ), chưa có số đo |
| Làn ra có xe | không xét khi chọn (chỉ xét khi đàm phán đi/chờ) | là một biến của mô hình chọn làn ra (Lin và cs.) |
| Đích tiếp theo | không có (xe rời mô phỏng ở cuối đường ra) | ảnh hưởng, nhưng nằm ngoài phạm vi mô phỏng |

### 12.2. Cơ chế quyết định đi hay chờ

**Luật 36/2024/QH15, Điều 15.3:** khi chuyển hướng phải "nhường đường cho người đi bộ, xe thô sơ, xe đi ngược chiều và chỉ chuyển hướng khi không gây trở ngại hoặc nguy hiểm cho người, phương tiện khác". Đây là cơ sở pháp lý để coi xe quay đầu là bên nhường, dùng mô hình chấp nhận khe.

**Hành vi quan sát được** (Sil và cs. 2018, Ấn Độ, chỗ mở dải phân cách không có đèn, giao thông hỗn hợp). Các kiểu nhập dòng:

| Kiểu | Định nghĩa | Xe đi thẳng phải làm gì |
| --- | --- | --- |
| Tự do | khe > 12 s, không phải chờ | không |
| **Nhanh (swift)** | dừng chờ tới khi có khe ≥ khe tới hạn $t_c$, rồi đi một mạch | không |
| **Từ từ (gradual)** | chờ rồi lăn bánh rất chậm, nhích dần vào dòng, có thể dừng giữa vùng xung đột | giảm tốc **và đổi làn** |
| Ép (aggressive) | nhận khe ngắn hơn $t_c$; xảy ra nhiều hơn khi chờ lâu | phanh gấp hoặc đánh lái tránh |

- Hai kiểu "nhanh" và "từ từ" là phổ biến nhất ngoài hiện trường; bài không cho tỷ lệ.
- Thời gian chờ trung bình: xe máy 6,8 s, ô tô 9,4 s.
- Thời gian nhập dòng: xe máy 2,5 s, ô tô 3,6 s; giảm khi dòng đối diện đông hơn.
- Kiểu "từ từ" nhập dòng lâu hơn kiểu "nhanh" (kiểm định t có ý nghĩa).

**Khe tới hạn** ở chỗ mở dải phân cách: 5,8–7,4 s qua 10 điểm (phương pháp Raff và logit; TRID 717464); 4,5 s trên đường liên tỉnh ở Ấn Độ. **Thời gian chờ** làm xe chấp nhận khe nhỏ hơn (Wolelaw và cs. 2022; Sil và cs. 2018). Ở Hà Nội, Vu & Shimizu (2010) đo cho xe **rẽ trái**: quyết định phụ thuộc khe tổng và cỡ nhóm; ô tô nhạy với thời gian chờ dự kiến, xe máy thì không.

**So với mô hình hiện tại:**

| Kiểu quan sát | Mô hình hiện tại |
| --- | --- |
| Nhanh | **có**: chờ đủ khe cả đường rồi đi, khe theo logit Vu & Shimizu |
| Từ từ | **đã bỏ** từ tối 29/11. Bản trước có (nhận từng vùng, dừng giữa dòng) nhưng gây kẹt, vì xe đi thẳng phía sau không giảm tốc rồi đổi làn tránh đủ như ngoài thực tế |
| Ép | một phần: nhánh `forced` (đối thủ còn phanh kịp) và phản ứng né của xe đi thẳng; thời gian chờ có trong logit (EWT), nhưng hệ số đo cho xe rẽ trái |

**Lưu ý phạm vi.**

- Các số đo về quay đầu ở trên lấy ở chỗ mở dải phân cách **không có đèn** (Ấn Độ, Jordan, Ethiopia). Nút Lê Văn Lương – Hoàng Đạo Thúy có đèn, xe quay đầu đi cùng pha với rẽ trái.
- Chưa tìm được nghiên cứu nào về quay đầu ở nút có đèn tại Việt Nam.

### 12.3. Chưa xác minh

1. **Nút này có cho quay đầu không:** chưa xác minh. Cần xem có biển P.124a "Cấm quay đầu" ở hiện trường hay trong video không. Nếu có cấm thì mô hình quay đầu chỉ phục vụ kịch bản giả định.
2. **Tỷ lệ quay đầu:** file đếm xe trong repo ([train/benchmarks/gama/data/traffic_data_NT_KDT.csv](train/benchmarks/gama/data/traffic_data_NT_KDT.csv), nút Nguyễn Trãi – Khuất Duy Tiến) chỉ có số theo hướng, không tách riêng quay đầu. Cần đếm từ video. Nguồn tạm thời: dữ liệu AMIT-SI (Đài Loan) đã gắn nhãn xe quay đầu (`MOVES` trong [validation/amit_events.py](validation/amit_events.py#L23), xe quay đầu đi theo đèn rẽ trái), nhưng bảng tổng hợp `amit_field_key_metrics.csv` chưa xuất tỷ lệ này. Mặc định 0,03 là giá trị giữ chỗ; nên chạy thêm quét độ nhạy (ví dụ 0 / 2 / 5 / 10 %) để biết kết quả phụ thuộc vào con số này tới đâu.
3. **Bản gốc chưa đọc:** hệ số của Carter & Hummer và Adams & Hummer, khe tới hạn của Yang (2001) chỉ thấy qua trích dẫn lại. Bảng xe thiết kế AASHTO mới đối chiếu qua bản sao của Iowa DOT và TxDOT.
4. **Hệ số logit:** Vu & Shimizu ước lượng cho xe rẽ trái **cắt ngang** dòng đi thẳng (240 lần gặp khe có xe máy dẫn đầu, 150 lần có ô tô dẫn đầu, nút 2 pha ở Hà Nội). Áp cho xe quay đầu **nhập dòng** là giả định, cần hiệu chỉnh.

### 12.4. Ảnh hưởng tới năng lực (để kiểm định, không để cài đặt)

| Nguồn | Kết quả |
| --- | --- |
| Carter & Hummer (2005) | Lưu lượng bão hòa của làn rẽ trái giảm **1,8 % cho mỗi 10 %** xe quay đầu. Giảm thêm 1,5 % cho mỗi 10 % nếu xe quay đầu phải nhường luồng rẽ phải có pha bảo hộ |
| Adams & Hummer (1993) | Không thấy ảnh hưởng khi xe quay đầu < 50 % làn rẽ trái. Hệ số 0,9 khi 65–85 %, 0,8 khi > 85 % |
| HCM | Coi quay đầu như rẽ trái khi tính lưu lượng bão hòa |

Có thể thêm các mốc này vào [validation/layer2_theory.py](validation/layer2_theory.py) để kiểm tra hiệu ứng mà mô phỏng tự sinh ra.

### 12.5. Bối cảnh Hà Nội

- Bich và cs. (2025, PTV Vissim) nghiên cứu phương án cấm rẽ trái, cho xe đi thẳng rồi quay đầu cách nút 100–650 m. Ba nút được khảo sát: Trần Thái Tông – Duy Tân, Quang Trung – Lê Trọng Tấn – Văn Khê, Võ Chí Công – Xuân La.
- Đó là **quay đầu giữa đoạn**, khác với quay đầu trong nút.
- Nếu muốn thử kịch bản này ở Lê Văn Lương, phải kéo dài đường vào. Hiện mỗi nhánh chỉ dài khoảng 125 m.

---

## Nguồn tham khảo

**Mô hình và chứng minh**

- AASHTO (2011). *A Policy on Geometric Design of Highways and Streets* (Green Book), Bảng 2-2b. Đối chiếu qua bản sao của [Iowa DOT](https://ia.iowadot.gov/design/dmanual/06a-02.pdf) và [TxDOT](https://www.txdot.gov/manuals/des/rdw/chapter-13--intersections/13-10-additional-intersection-design-consideration/13-10-1-minimum-turning-radii.html).
- SUMO: [NBRequest.cpp](https://github.com/eclipse-sumo/sumo/blob/main/src/netbuild/NBRequest.cpp) (`setBlocking`), [Simulation/Turnarounds](https://sumo.dlr.de/docs/Simulation/Turnarounds.html).
- Adams W. F. (1936). *Road traffic considered as a random series.* J. Institution of Civil Engineers 4: 121–130. Công thức trễ chờ khe.
- Nón hướng $\delta_{max}$: Trinh và cs. (2018) cho xe máy, Kanagaraj & Treiber (2018) cho ô tô; trích theo chú thích trong code, chưa đối chiếu bản gốc.
- Đường cong Bezier của chuyển làn: Naseri và cs. (2017), mục 3.1, theo chú thích trong code.

**Việt Nam**

- Bich N. V. và cs. (2025). *Research on traffic organisation to prohibit left turn at signalised intersections in Hanoi.* JSTCE (HUCE) 19(2): 1–17. [PDF](https://stce.huce.edu.vn/index.php/en/article/download/3315/1586) · doi:10.31814/stce.huce2025-19(2)-01
- Trinh T. A. và cs. – Mô hình lý thuyết trò chơi cho hành vi xe máy ở nút có đèn: [TRID](https://trid.trb.org/view/1539747)
- Minh C. C., Sano K. – Gia tốc và giảm tốc xe máy ở nút có đèn, "làn xe máy động": [EASTS](https://www.jstage.jst.go.jp/article/easts/7/0/7_0_2396/_article/-char/en)
- Vu A. T., Shimizu T. (2010). *An analysis of the interactions between vehicle groups at intersections under mixed traffic flow conditions.* Journal of the Eastern Asia Society for Transportation Studies, Vol. 8. [J-STAGE](https://www.jstage.jst.go.jp/article/easts/8/0/8_0_1999/_article/-char/ja), bản PDF lưu tại [tai_lieu/Vu_Shimizu_2010_EASTS.pdf](tai_lieu/Vu_Shimizu_2010_EASTS.pdf) – mô hình chấp nhận khe cho nhóm xe rẽ trái, đã dùng trong mô phỏng (Bảng 1; xem [python-simulation/README.md](python-simulation/README.md)). Bản hội nghị EASTS 2009: [J-STAGE](https://www.jstage.jst.go.jp/article/eastpro/2009/0/2009_0_376/_article/-char/ja)

**Chọn làn ra và nhập dòng (mục 7)**

- Luật Trật tự, an toàn giao thông đường bộ số 36/2024/QH15, Điều 13, 15 (Công báo số 977+978 ngày 24/8/2024). Đã đọc nguyên văn từ [bản PDF](https://songoaivu.hatinh.gov.vn/imagess/seoworld/36-2024-qh15.pdf).
- Sil G., Mohapatra S. S., Dey P. P., Chandra S. (2018). *Merging process of U-turns at uncontrolled median openings under mixed traffic conditions.* Transport 33(2): 370–379. doi:10.3846/16484142.2016.1247295 ([trang bài](https://journals.vilniustech.lt/index.php/Transport/article/view/193)). Đã đọc toàn văn; bản PDF (CC BY 4.0) lưu tại [tai_lieu/Sil_2018_Transport_U-turn_merging.pdf](tai_lieu/Sil_2018_Transport_U-turn_merging.pdf).
- FDOT (2006). *Median Handbook*, Interim Version, mục 4.8 và 5.1. [PDF](https://www.cutr.usf.edu/oldpubs/pcm/files/FDOT%20Median%20Handbook.pdf). Đã đọc phần U-turn.
- Lin và cs. (2024). *Modeling of Vehicle Left-Turn Trajectories and Exit Lane Selection at Signalized Intersections.* J. Transp. Eng. Part A 150(3). [ASCE](https://ascelibrary.org/doi/10.1061/JTEPBS.TEENG-8054). Chỉ đọc qua tóm tắt; trang gốc chặn truy cập tự động.
- Alhajyaseen W., Asano M., Nakamura H., Suzuki K. (2011). Mô hình quỹ đạo rẽ trái. J. EASTS 9. [J-STAGE](https://www.jstage.jst.go.jp/article/easts/9/0/9_0_1543/_article). Chỉ đọc qua tóm tắt.
- *Evaluating the sustainable traffic flow operational features of an exclusive spur dike U-turn lane design.* PLOS ONE (2019). [Bài](https://journals.plos.org/plosone/article?id=10.1371%2Fjournal.pone.0214759). Chỉ đọc qua tóm tắt.
- *The gap acceptance study of U-turn at median openings.* [TRID 717464](https://trid.trb.org/View/717464). Chỉ đọc qua tóm tắt.

**Chấp nhận khe và năng lực**

- Wolelaw và cs. (2022). *Modeling Behavior of U-Turning Vehicles at the Median Opening Using a Merging Behavior Approach.* Comput Intell Neurosci: [PMC9731756](https://pmc.ncbi.nlm.nih.gov/articles/PMC9731756/)
- Carter, Hummer và cs. – *Effects of Increased U-turns at Intersections on Divided Facilities* (NCDOT 2003-05): [PDF](https://connect.ncdot.gov/projects/research/RNAProjDocs/2003-05FinalReport.pdf)
- Bài tổng hợp trích Carter & Hummer, Adams & Hummer: [CJT](https://journalhosting.ucalgary.ca/index.php/cjt/article/download/15839/12524/51801)
- Luận văn NCSU về quay đầu ở nút có đèn: [NCSU](https://repository.lib.ncsu.edu/items/f956620f-a2b1-4806-98fb-8b92d2707375/full)
- Dash và cs. – khe tới hạn ở chỗ mở dải phân cách: [TRR](https://journals.sagepub.com/doi/10.1177/03611981211035761)
- IIT Bhubaneswar – năng lực quay đầu ở chỗ mở dải phân cách: [IDR](https://idr.iitbbs.ac.in/items/18bc1fe3-a174-4a6a-b3d5-1024d4b16df3/full)
- Tổng quan an toàn quay đầu: [arXiv 2502.12556](https://arxiv.org/pdf/2502.12556)

**Pháp lý**

- [Vị trí không được quay đầu xe từ 1/1/2025](https://thuvienphapluat.vn/hoi-dap-phap-luat/tu-112025-nguoi-lai-xe-khong-duoc-quay-dau-xe-tai-cac-vi-tri-nao-138032337.html)
- [Biển P.124a "Cấm quay đầu"](https://thuvienphapluat.vn/hoi-dap-phap-luat/bien-so-p124a-bien-cam-quay-dau-xe-co-duoc-re-trai-khong-138069834.html)
