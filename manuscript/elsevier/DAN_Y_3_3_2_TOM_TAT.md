# Dàn ý rút gọn — mục 3.3.2 *U-turn maneuvers*

Chỉ giữ ý chính. Chi tiết, công thức đầy đủ và chỗ trong code: xem `DAN_Y_3_3_2_QUAY_DAU.md`.
Chỗ có `[CITE: …]` là chỗ Claude sẽ thêm trích dẫn sau khi Duy viết xong.

---

## Mở đầu

- Mục này áp dụng cho pha cho phép (permissive): xe quay đầu có xanh cùng lúc với xe rẽ trái cùng
  nhánh và với dòng đi thẳng ngược chiều.
- Xe quay đầu là luồng phải nhường nhiều nhất trong box: phải cắt qua dòng rẽ trái và nhập vào dòng
  đi thẳng. `[CITE: quay đầu qua dải phân cách trong dòng xe hỗn hợp]`

## Đoạn 1 — Đường đi và chọn sublane ra

- Đường đi của xe quay đầu: thẳng qua vạch dừng, quay nửa vòng quanh mũi median, rồi thẳng ra chiều
  ra (Hình U1 hoặc Fig. 2b).
- Điểm xuất phát: MC ở sublane sát median; Car chừa hai sublane sát median.
- Sublane ra được rút một lần khi sinh xe:
  - MC: tối đa 4 lựa chọn, càng gần median càng dễ được chọn (U1). `[CITE: logit đa thức]`
  - Car: tối đa 3 cặp sublane ở giữa đường ra, rút đều.
- HV không quay đầu, đổi thành rẽ trái. `[CITE: bán kính quay tối thiểu của xe nặng]`
- Tốc độ trên cung giới hạn bởi gia tốc ngang, như mục 3.2.1.

## Đoạn 2 — Quyết định đi hay chờ

- Đối thủ là xe đi thẳng ngược chiều sẽ tới vùng xung đột trước khi xe quay đầu đi qua.
- Xét một khe duy nhất: khe nhỏ nhất trong các đối thủ (U3).
- Quyết định bằng logit chấp nhận khe của xe rẽ trái, mượn sang cho xe quay đầu (U4).
  `[CITE: logit chấp nhận khe]`
- Hai điểm khác xe rẽ trái:
  - thời gian chờ EWT cộng thêm thời gian cho đoàn xe đi thẳng phía sau qua hết;
  - mỗi người lái có một số ngẫu nhiên cố định suốt đời xe, chứ không rút lại cho từng xe ngược chiều.
- Sàn an toàn: không đi nếu xe ngược chiều phải phanh quá mạnh.
- Đã đi thì cam kết, không quay lại.

## Đoạn 3 — Luật *U-turn creeping*

- Lý do: nếu chờ cả đường đi trống, xe quay đầu đứng lâu ở vạch dừng và chặn hàng phía sau.
- Nhích chậm qua từng vùng xung đột, tới sát vùng đang bị chặn.
- Khi đã sát vùng, xe quay đầu claim vùng đó; xe đi thẳng phải dừng nếu còn dừng kịp (U6).
  `[CITE: nhập làn hợp tác / ép nhập làn]`
- Xe rẽ phải đi vào cùng chiều ra thì nhường sớm.
- Không nhích khi xanh còn lại không đủ cho cả lượt quay.
- Không claim với xe rẽ trái, xe sót từ pha trước, xe đã cam kết, xe không dừng kịp.

---

## Công thức và hình

LaTeX viết sẵn ở `sec_uturn_latex.tex`. Mỗi khối có ghi chú đặt ở đâu; chép vào `manuscript.tex`.

| Khối | Label | Đặt ở |
|---|---|---|
| (U1) chọn sublane ra | `eq:uturn_exit` | Đoạn 1 |
| (U3) khe $T_g$ | `eq:uturn_gap` | Đoạn 2 |
| (U4) EWT và luật đi | `eq:uturn_ewt` | Đoạn 2 |
| (U6) điều kiện claim | `eq:uturn_claim` | Đoạn 3 |
| Hình | `fig:uturn` | chưa chốt: hình riêng hay chỉ trỏ tới Fig. 2b |
| Bảng tham số | `tab:uturn` | chưa chốt: bảng riêng hay gộp vào Table 3 |

Trong văn bản, gọi công thức bằng `Eq.~\eqref{eq:uturn_exit}`, hình bằng `Fig.~\ref{fig:uturn}`.
