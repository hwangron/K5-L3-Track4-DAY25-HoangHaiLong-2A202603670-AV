# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Hoàng Hải Long
- MSSV: 2A202603670
- Repo: https://github.com/hwangron/K5-L3-Track4-DAY25-HoangHaiLong-2A202603670-AV

Số đo lấy từ `results.json` và `results/*.csv` (thư mục `src/av/`); phép tính tay ghi công thức và tham số. Mọi kết quả là mô phỏng trong AV-SIM; trễ actuator là phần bọc ngoài của lab (`av_lab/delay.py`), không phải tính năng của AV-SIM gốc. Số dùng dấu phẩy thập phân; "trung vị" = trung vị trên 4 seed.

## 0. Dự đoán so với kết quả

Dự đoán chép nguyên văn từ `results.json` → `predictions` (kèm thời điểm ghi).

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Xe có thể không thể đỗ được bãi nào thẳng 1 mạch vì góc cua hẹp hơn bán kính quay của xe, nhưng hành lang đủ rộng để xe có thể đỗ cả 3 bãi." (`2026-12-11T12:36:12+07:00`) | 1/3 bãi thành công (tới đích và không va chạm). Độ cong lớn nhất của đường kế hoạch: 0,333 / 0,560 / 0,334 1/m ở 3 seed (`parking.csv`, `max_curvature`). | Đúng một phần: vế "không đỗ thẳng một mạch vì góc cua gắt hơn bán kính quay" đúng (fillet 3 m cần κ = 0,333 1/m > κ_max ≈ 0,219 1/m), nhưng vế "đỗ được cả 3 bãi" sai vì chỉ 1/3 bãi thành công. | Đường kế hoạch đòi độ cong vượt khả năng lái của xe (0,333–0,560 1/m so với κ_max ≈ 0,219 1/m) nên xe không bám đúng đường vẽ ra, và hành lang không đủ rộng để chứa sai lệch đó nên 2/3 bãi va chạm. |
| A | "Stanley hỏng trước, xảy ra ngay ở tốc độ thấp nhất và mức trễ nhỏ nhất (15 m/s với độ trễ 0,1 s), vì thuật toán này đo sai số tại vị trí hiện tại (trục trước) mà không nhìn trước để bù trừ quãng đường trễ." (`2026-12-11T17:04:34+07:00`) | Stanley: `completed` ở τ ≤ 0,2 s tại 15 m/s, off_road ở τ = 0,3 s; ở 23 và 30 m/s `completed` ở τ ≤ 0,1 s, off_road ở τ = 0,2 và 0,3 s. Pure pursuit: `completed` ở τ ≤ 0,2 s, off_road ở τ = 0,3 s, cả ba tốc độ (`delay_sweep.csv`, đường không xe khác, 1 seed). | Đúng một phần: vế "Stanley hỏng trước" đúng (Stanley hỏng ở τ = 0,2 s tại 23 và 30 m/s, pure pursuit tới τ = 0,3 s mới hỏng), vế "15 m/s, 0,1 s" sai vì Stanley vẫn hoàn thành ở đó (CTE rms 0,0575 m); vế cơ chế (không nhìn trước) phù hợp với số đo. | Ở τ = 0,1 s quãng trễ v·τ chỉ 1,5–3,0 m nên cả hai luật còn chịu được; Stanley chỉ hỏng khi v·τ đạt 4,5–6,0 m, và hỏng sớm hơn ở tốc độ cao vì v·τ tăng theo v. |
| B | "Tham số chọn ở trễ 0,1 s sẽ làm xe dao động mạnh và hỏng (off_road) ở trễ 0,2 s vì độ trễ tăng làm quãng đường trễ lớn hơn, trong khi Stanley chỉ đo lỗi ở trục trước" (`2026-12-11T17:12:42+07:00`) | `k_lat` = 2,5, `k_soft` = 1,0. Eval, trung vị 4 seed: `completed` 4/4, 4/4, 0/4, 0/4 ở τ = 0, 0,1, 0,2, 0,3 s; CTE rms 0,243, 0,242, 1,033, 0,992 m; cả 4 seed ở τ = 0,2 và 0,3 s kết thúc bằng `off_road` (`eval.csv`, `safety` = 0). | Đúng: hoàn thành 4/4 ở τ ≤ 0,1 s nhưng 0/4 ở τ = 0,2 s với cả 4 seed off_road; vế "dao động mạnh" phù hợp gián tiếp với `jerk_max_settled` trung vị tăng từ 6,21 lên 387,8 m/s³ và gia tốc ngang từ 1,13 lên 88,6 m/s². | Tham số chỉ được chọn ở τ = 0,1 s (v·τ = 23 × 0,1 = 2,3 m); khi trễ lên 0,2 s quãng trễ gấp đôi (4,6 m), lệnh lái tính từ sai số tại trục trước đến quá muộn, xe sửa quá đà và văng khỏi đường (xem mục 3). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `L = 2,8 m`: R = L / tan(δ_max) = 2,8 / tan(0,55) ≈ 4,57 m, tức độ cong tối đa κ_max = 1/R ≈ 0,219 1/m.
- So với bán kính fillet 3 m của `plan_parking` (độ cong 1/3 ≈ 0,333 1/m) và giới hạn 0,40 1/m của `check_path`: 0,333 1/m lớn hơn κ_max của xe nhưng nhỏ hơn ngưỡng 0,40 1/m của bộ kiểm; seed 2 có `max_curvature` = 0,560 1/m, vượt cả hai. Đường "hợp lệ" theo bộ kiểm vẫn có thể gắt hơn khả năng lái thật của xe, nên qua được `check_path` không bảo đảm xe bám được.

Nguồn: `results/parking.csv`. "Thành công" = `reached` = 1 và `collision` = 0.

| Seed | `valid` | Độ cong lớn nhất (1/m) | Độ dài (m) | `reached` | `collision` |
|---|---|---|---|---|---|
| 14234148167053778213 | 1 | 0,333 | 36,12 | 1 | 0 |
| 8931397793657638233 | 1 | 0,560 | 33,82 | 0 | 1 |
| 9252357937107479734 | 1 | 0,334 | 41,98 | 0 | 1 |

Số bãi thành công: 1/3 (`results.json` → `parking.n_ok` = 1). Dòng tổng kết của CLI in "1/3 seed hợp lệ, tới đích, không va chạm" nhưng `collision` = 1 ở hai seed sau; báo cáo dùng số trong CSV.

Nhận xét: Chỉ seed 14234148167053778213 thành công; seed 8931397793657638233 hỏng vì đường kế hoạch vượt cả ngưỡng bộ kiểm (0,560 > 0,40 1/m), còn seed 9252357937107479734 không vượt ngưỡng (0,334 1/m, gần bằng seed thành công) nhưng vẫn va chạm, cho thấy khi độ cong vượt κ_max ≈ 0,219 1/m thì va chạm còn phụ thuộc bố trí từng bãi chứ không chỉ vào ngưỡng 0,40 1/m.

## 2. Trễ actuator (TN A)

Điều kiện: đường không xe khác, seed tuning đầu tiên, 1 lượt mỗi ô, trễ τ ∈ {0; 0,1; 0,2; 0,3} s. Nguồn: `results/delay_sweep.csv`. Ô ghi `completed` (ok = hoàn thành) · CTE rms (m); với lượt off_road, CTE rms tính đến lúc ra khỏi đường nên không so được với lượt hoàn thành.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok · 0,0149 | ok · 0,0148 | ok · 0,0148 | off_road · 0,378 |
| pure pursuit | 23 | ok · 0,0233 | ok · 0,0227 | ok · 0,0227 | off_road · 0,443 |
| pure pursuit | 30 | ok · 0,0290 | ok · 0,0276 | ok · 0,0274 | off_road · 0,529 |
| Stanley | 15 | ok · 0,0574 | ok · 0,0575 | ok · 0,0577 | off_road · 0,301 |
| Stanley | 23 | ok · 0,0831 | ok · 0,0832 | off_road · 0,389 | off_road · 0,322 |
| Stanley | 30 | ok · 0,0987 | ok · 0,0987 | off_road · 0,425 | off_road · 0,323 |

- Luật hỏng trước (metric `completed`, 1 seed đường, không xe khác): Stanley ở 23 và 30 m/s hỏng đầu tiên, cùng ở τ = 0,2 s (CTE rms 0,389 và 0,425 m); Stanley ở 15 m/s hỏng ở τ = 0,3 s. Pure pursuit chỉ hỏng ở τ = 0,3 s, cả ba tốc độ.
- Cơ chế (tính tay):
  - Quãng xe đi trong thời gian trễ `v·τ`: 23 m/s × 0,2 s = 4,6 m; 30 m/s × 0,2 s = 6,0 m.
  - Khoảng nhìn trước của pure pursuit `l_d = max(4; 0,5·v)`: 15 m/s → 7,5 m; 23 m/s → 11,5 m; 30 m/s → 15,0 m (mặc định `ld_gain` = 0,5, `ld_min` = 4,0 của `LaneKeeper` trong `solution.py`).
  - Vì `l_d = 0,5·v` ở cả ba tốc độ nên `v·τ / l_d = 2τ`: τ = 0,1 s → 0,2; τ = 0,2 s → 0,4; τ = 0,3 s → 0,6.
  - Pure pursuit nhắm điểm cách xe l_d = 0,5·v nên quãng trễ chỉ bằng 2τ·l_d (0,4·l_d ở τ = 0,2 s) và điểm nhắm vẫn ở phía trước khi lệnh tới; Stanley sửa sai số đo ngay tại trục trước nên khi lệnh tới xe đã đi thêm v·τ (4,6–6,0 m ở 23–30 m/s, τ = 0,2 s), lệnh đã cũ và gây sửa quá đà, và quãng này dài ra theo tốc độ nên Stanley hỏng sớm hơn ở tốc độ cao.
- Độ êm: so bằng `jerk_max_settled` (bỏ 1 s đầu), không bằng `jerk_max`, vì `jerk_max` cả lượt bị chi phối bởi bước nhảy lệnh lúc hàng đợi trễ vừa đầy (60,0 so với 1,091 m/s³ ở pure pursuit 15 m/s, τ = 0,1 s), đó là hiện tượng khởi động chứ không phải độ êm khi bám đường.

## 3. Controller cao tốc (TN B)

Nguồn: `results.json` → `eval.quality.medians`, `results/tune.csv`, `results/eval.csv`. Điều kiện tune/eval: có xe cắt vào, `v_set` = 23 m/s.

**Lý do chạy lại.** `park` và `sweep-delay` lần 1 lệch `solution_sha` vì TODO 3–7 và hai khối bonus được viết sau đó, nên chạy `all --mpc --safety` một lần (17:16–17:19, `solution_sha` = `b7209f3cb204`). Số liệu lần 1 giống hệt lần 2; số trong báo cáo là của lần 2.

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 tổ hợp hoàn thành 4/4 nên chọn theo CTE rms trung vị nhỏ nhất, 0,2419 m ở tổ hợp 2,5 / 1,0.
- Seed eval ở trễ 0 (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | có |
| CTE rms (m) | 0,243 | ≤ 0,30 | có |
| `jerk_max_settled` (m/s³) | 6,099 | ≤ 8 | có |
| Gia tốc ngang lớn nhất (m/s²) | 1,083 | ≤ 3,0 | có |
| Thời gian hoàn thành (s) | 51,75 | | |

- Ở trễ 0,1 / 0,2 / 0,3 s (eval, không safety, trung vị 4 seed, `v_set` = 23 m/s):

| Trễ (s) | Hoàn thành | `progress_frac` trung vị | CTE rms trung vị (m) | `jerk_max_settled` trung vị (m/s³) | Kết thúc |
|---|---|---|---|---|---|
| 0 | 4/4 | 1 | 0,243 | 6,10 | goal |
| 0,1 | 4/4 | 1 | 0,242 | 6,21 | goal |
| 0,2 | 0/4 | 0,078 | 1,033 | 387,8 | off_road (4/4 seed) |
| 0,3 | 0/4 | 0,057 | 0,992 | 446,5 | off_road (4/4 seed) |

  Vì sao tham số chọn ở trễ 0,1 s không còn tốt ở trễ 0,2 s: Ở `v_set` = 23 m/s quãng trễ tăng từ 2,3 m lên 4,6 m nên lệnh lái tính từ sai số tại trục trước (với `k_lat` = 2,5 khá mạnh) đến khi xe đã qua chỗ đo, sửa quá đà sang phía ngược lại và dao động lớn dần đến off_road ở 4/4 seed sau chỉ khoảng 8% quãng đường (`progress_frac` trung vị 0,078), trong khi lúc tune ở τ = 0,1 s không có lượt nào cho thấy giới hạn này.

## 4. Giới hạn

1. TN A chỉ dùng 1 seed đường, mỗi ô 1 lượt và lưới τ bước 0,1 s, nên chỉ biết ngưỡng hỏng nằm trong một khoảng (ví dụ Stanley 23 m/s hỏng ở đâu đó giữa 0,1 và 0,2 s) và chưa đo được độ phân tán.
2. Tune và eval chỉ ở một tốc độ `v_set` = 23 m/s và tune chỉ ở τ = 0,1 s, nên tham số `k_lat` = 2,5, `k_soft` = 1,0 chưa được kiểm ở tốc độ khác và đã hỏng 0/4 khi trễ lên 0,2 s.
3. Mọi số là mô phỏng AV-SIM với trễ actuator cố định do `delay.py` bọc ngoài, và TN C chỉ có 3 bãi đỗ nên tỉ lệ 1/3 chưa đủ để khái quát về planner đỗ xe.

Thảo luận diffusion planner (`docs/READING.md` mục 1, hai câu hỏi):
- Câu 1: Không thay đổi vì diffusion chỉ sinh quỹ đạo, vẫn cần controller(Stanley/Pure Pursuit) bám theo.
- Câu 2: Kiểm tra bằng bộ lọc ràng buộc an toàn (safety checker) giống như planner viết tay, đảm bảo độ cong và không va chạm.

## 5. Bonus

Đã làm: MPC (+3), safety filter (+3), biểu đồ trình bày (+2). Không làm: mức thử thách `tier`.

### 5.1 MPC, có và không bù trễ

Điều kiện như mục 2 (đường không xe khác, seed tuning đầu tiên, 1 lượt mỗi ô); nguồn `results/delay_sweep.csv`, `kind` = `mpc`. "MPC + bù trễ" = dự đoán trước qua hàng đợi với `comp_delay = τ` (không có ô τ = 0). Ô: `completed` · CTE rms (m).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| MPC không bù trễ | 15 | ok · 0,0109 | ok · 0,0110 | off_road · 0,324 | off_road · 0,282 |
| MPC + bù trễ | 15 | | ok · 0,0139 | ok · 0,0168 | ok · 0,0198 |
| MPC không bù trễ | 23 | ok · 0,0135 | ok · 0,0142 | off_road · 0,341 | off_road · 0,361 |
| MPC + bù trễ | 23 | | ok · 0,0181 | ok · 0,0225 | ok · 0,0268 |
| MPC không bù trễ | 30 | ok · 0,0158 | ok · 0,0160 | off_road · 0,364 | off_road · 0,454 |
| MPC + bù trễ | 30 | | ok · 0,0191 | ok · 0,0256 | ok · 0,0295 |

MPC không bù trễ bám sát nhất ở τ ≤ 0,1 s (CTE rms 0,0135 m so với 0,0233 m của pure pursuit và 0,0831 m của Stanley ở 23 m/s, τ = 0) nhưng hỏng ở τ = 0,2 s như Stanley, còn MPC + bù trễ hoàn thành cả 9 ô kể cả τ = 0,3 s nơi hai luật kia đều off_road, vì nó dự đoán trạng thái xe sau τ giây qua hàng đợi lệnh rồi tối ưu từ đó nên lệnh tới đúng lúc, đổi lại `jerk_max_settled` cao hơn pure pursuit (9,44–10,68 so với 1,18–1,26 m/s³ ở 23 m/s, τ = 0,1–0,2 s).

### 5.2 Safety filter

Điều kiện: seed eval (4 seed), có xe cắt vào, `v_set` = 23 m/s, `k_lat` = 2,5, `k_soft` = 1,0; nguồn `results/eval.csv`, cột `safety` = 0 (không filter) và 1 (có filter); trung vị 4 seed. Phanh của filter bị chặn ở −6 m/s² (`a_brake`).

| Trễ (s) | Filter | Hoàn thành | CTE rms (m) | `jerk_max_settled` (m/s³) | `lat_acc_max` (m/s²) |
|---|---|---|---|---|---|
| 0 | không | 4/4 | 0,243 | 6,10 | 1,08 |
| 0 | có | 4/4 | 0,243 | 41,46 | 1,08 |
| 0,1 | không | 4/4 | 0,242 | 6,21 | 1,13 |
| 0,1 | có | 4/4 | 0,242 | 41,29 | 1,13 |
| 0,2 | không | 0/4 | 1,033 | 387,8 | 88,6 |
| 0,2 | có | 4/4 | 0,262 | 41,79 | 3,21 |
| 0,3 | không | 0/4 | 0,992 | 446,5 | 96,9 |
| 0,3 | có | 4/4 | 0,411 | 89,67 | 3,30 |

Filter cứu được các lượt trễ lớn (4/4 hoàn thành ở τ = 0,2 và 0,3 s, CTE rms 0,262 và 0,411 m, so với 0/4 khi không filter) nhưng đổi lại `jerk_max_settled` trung vị tăng mạnh do các cú phanh gắt (41,46 so với 6,10 m/s³ ở τ = 0, vượt ngưỡng 8 m/s³), và bản đơn giản này chỉ kẹp lái theo a_lat cố định cùng phanh tối đa −6 m/s² nên không bảo đảm dừng kịp, gia tốc ngang vẫn vượt 3,0 m/s² (3,21–3,30 m/s²) và `min_gap` xuống 1,082 m ở τ = 0,3 s.

### 5.3 Trình bày (biểu đồ)

Vẽ bằng `src/av/figures/plot.py` từ `results/delay_sweep.csv` và `results/eval.csv`.

![TN A: CTE rms theo trễ actuator, mỗi luật một đường, 3 tốc độ](../../src/av/figures/cte_vs_delay.png)

Hình 1. TN A: CTE rms (m, thang log) theo trễ τ (s) ở 15 / 23 / 30 m/s, đường không có xe khác; x đỏ = lượt không hoàn thành.

![TN B: CTE rms trung vị theo trễ, có và không safety filter](../../src/av/figures/eval_vs_delay.png)

Hình 2. TN B (eval): CTE rms trung vị (m) theo trễ τ (s), có và không safety filter; điểm 0/4 của bản không filter ở τ = 0,2 và 0,3 s là dấu x đỏ ở đáy trục, không phải giá trị CTE.

### 5.4 Mức thử thách (`tier`)

Không làm (chưa có mã lớp).

## Ghi nhận hỗ trợ

- Công cụ AI: Claude Code (Anthropic) viết code các khối TODO 1–7, hai khối bonus (`mpc_step`, `safety_filter`) trong `src/av/av_lab/solution.py` và `src/av/figures/plot.py`.
- Các lệnh chạy thí nghiệm do agent chạy theo duyệt của người dùng; bảng số do agent chép/tính từ `results.json` và `results/*.csv`.
- Phần nhận định, giải thích, giới hạn và so sánh bonus do AI soạn từ số liệu đã chạy theo yêu cầu của người dùng; người dùng duyệt.
- Ba dự đoán C, A, B và hai câu diffusion do người dùng tự viết.
- Tài liệu dùng: `src/av/README.md`, `src/av/RULES.md`, `docs/READING.md`; AV-SIM (AI20K-AV-SIM của anh Nguyễn Mậu Dũng, giấy phép MIT).
- Bạn học: không
