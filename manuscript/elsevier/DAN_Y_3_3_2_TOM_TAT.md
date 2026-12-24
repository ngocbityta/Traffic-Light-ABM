# Dàn ý viết — mục 3.3.2 *U-turn maneuvers*

`▸ CHÈN` = chép khối LaTeX từ `sec_uturn_latex.tex`. `[CITE]` = Claude thêm trích dẫn sau.
Đã đối chiếu code ngày 23/12/2026.

**Đừng lẫn hai bộ ba:**

- **Mục 3.3.2 có 3 phần:** (1) xe đi đường nào, (2) khi nào được đi, (3) nhích lên thế nào.
- **Đường quay đầu có 3 đoạn:** thẳng vào → nửa vòng tròn → thẳng ra.
- *Creeping* **không phải** một đoạn đường. Nó là cách xe nhích trên chính đường đó (phần 3).

```text
             (2) nửa vòng
            ╭───────────╮
            │           │
            │    ╭─╮    │
            │    │ │    │   (1) thẳng vào
            │    │ │  ──┼──   vạch dừng
(3) thẳng ra▼    │ │    ▲
  đường ra  dải phân cách  đường vào
```

---

## Phần 1 — Geometry and Trajectory (xe đi đường nào)

1. Xe quay đầu chạy theo một đường định sẵn trong nút, từ đường vào sang đường ra của **cùng nhánh**.
2. Đường đó gồm 3 đoạn như hình trên. Chỗ ra càng xa dải phân cách thì vòng càng rộng.
3. Chỗ bắt đầu: xe máy đi ở sublane sát dải phân cách; ô tô bắt đầu từ sublane thứ ba.
4. Chỗ ra được chọn ngẫu nhiên **một lần**, lúc xe xuất hiện, và không đổi nữa.
   - Xe máy có 4 chỗ. Càng gần dải phân cách càng hay được chọn: 53 – 27 – 13 – 7 %.
     ▸ CHÈN `eq:uturn_exit`
   - Ô tô có 3 chỗ quanh giữa đường ra, khả năng bằng nhau.
   - Phải nói rõ: quy luật "lùi ra một chỗ thì khả năng còn một nửa" là **giả định**, chưa đo từ video.
5. Xe nặng không quay đầu, mô hình cho rẽ trái. `[CITE]`
6. Trên đoạn cong xe đi chậm lại. Bài đã có công thức $v_{\text{cap}}$, chỉ cần nhắc một câu.

## Phần 2 — Interaction Behavior Between Vehicles (khi nào được đi)

Hai bên: **xe quay đầu** và **xe đi thẳng ngược chiều** đang có đèn xanh. Xe quay đầu phải nhường.

1. Xe đi thẳng nào qua khỏi chỗ giao trước khi xe quay đầu tới thì bỏ qua (cứ đi sau nó).
2. Với các xe còn lại, tính **số giây dư**: thời gian xe kia tới chỗ giao, trừ thời gian mình cần để
   qua khỏi. Chỉ xét xe dư ít giây nhất. ▸ CHÈN `eq:uturn_gap`
3. Quyết định đi hay chờ: dùng lại công thức xác suất của xe rẽ trái, Eq. (5). Dư càng nhiều giây
   càng dễ đi. Phải nói rõ là **mượn hệ số của xe rẽ trái**. `[CITE]`
   - "Thời gian chờ" đưa vào công thức = đã chờ + thời gian đợi đoàn xe đó đi hết.
     ▸ CHÈN `eq:uturn_ewt`
   - Mỗi xe quay đầu rút số ngẫu nhiên **một lần cho cả chuyến** (xe rẽ trái rút lại với mỗi xe mới).
4. Ba luật kèm theo:
   - Không đi nếu xe kia sẽ phải phanh quá 3 m/s².
   - Xe đầu được đi thì các xe quay đầu bám sát phía sau đi theo.
   - Đã đi thì không dừng lại đổi ý.
5. Xe đi thẳng đã phải đứng chờ quá lâu (2 s xe máy, 3 s ô tô) thì được đi trước.

## Phần 3 — U-turn Creeping Rule (nhích lên thế nào)

1. **Lý do:** nếu chờ cả đường trống mới đi, xe quay đầu đứng lâu ở vạch dừng và chặn hàng phía sau.
2. **Cách nhích:** đường quay đầu cắt nhiều luồng xe, mỗi chỗ cắt là một *conflict zone*. Xe qua từng
   chỗ, dừng ngay trước chỗ còn bị chặn. Khi phía trước còn bị chặn, tốc độ tối đa 1,0 m/s.
3. **Xin đường (claim):** khi còn cách chỗ cắt không quá 2 m, xe đi thẳng phải dừng nhường nếu nó
   còn phanh kịp. ▸ CHÈN `eq:uturn_claim` `[CITE]`
4. **Với xe rẽ phải** đi vào cùng đường ra: xe rẽ phải nhường xe quay đầu, nếu nó còn phanh êm được.
5. **Giới hạn:**
   - Đèn xanh còn lại không đủ để quay hết thì đứng tại vạch dừng.
   - Không xin đường của: xe rẽ trái cùng đường vào, xe đã quyết định đi, xe còn sót từ pha trước,
     xe không phanh kịp.

---

## Từ tiếng Anh dùng khi viết

| Ý | Từ trong bài |
| --- | --- |
| nhánh đường | arm |
| đường vào / đường ra | approach / exit leg |
| đường đi định sẵn trong nút | connector |
| dải phân cách | median |
| làn nhỏ | sublane |
| chỗ hai luồng cắt nhau | conflict zone |
| nhích lên | creep |
| xin đường | claim |

## Chưa chốt

- Hình: thêm `fig_uturn.pdf` làm hình riêng, hay chỉ trỏ tới Fig. 2b. (Hình chưa vẽ lại theo
  sublane 0,80 m.)
- Bảng `tab:uturn`: bảng riêng hay gộp vào Table 3.
