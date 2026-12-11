# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Vũ Quang Hải
- MSSV: 2A202603935
- Repo: https://github.com/HaiVuQ/K5-L3-Track4-DAY25-VuQuangHai-2A202603935-AV

Mọi số đo thực nghiệm trong báo cáo được lấy từ `src/av/results.json` và `src/av/results/*.csv` sinh bởi code nộp hiện tại. Mọi kết quả đều là **mô phỏng** trong AI20K-AV-SIM (có bọc hàng đợi trễ actuator bên ngoài qua `av_lab/delay.py`, không sửa simulator gốc), không suy ra cho xe thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán 3/3 bãi đỗ sẽ thành công với đường đi hợp lệ và độ cong lớn nhất <= 0.40 1/m, vì bán kính quay tối thiểu của xe ở góc lái 0.55 rad là R = 2.8/tan(0.55) ~ 4.57 m (độ cong ~0.22 1/m), còn fillet bán kính 3 m kèm biên làm phồng dự phòng (fallback từ 2 về 0 ô) giúp tránh vật cản trong khi vẫn giữ góc bo đủ êm để pure pursuit bám ở 1.5 m/s. | 3/3 bãi đỗ thành công (`valid=True`, `reached=True`, `collision=False`); độ cong lớn nhất lần lượt là 0,333 1/m, 0,617 1/m và 0,335 1/m (2/3 seed đạt `max_curvature <= 0,40 1/m`). | Đúng một phần | Tỉ lệ đỗ thành công 3/3 đúng dự đoán, nhưng ở seed `15225627795262072192` có đảo vật cản ngay trước cửa ô đỗ (khoảng trống dọc chỉ 3 m) nên một góc nối giữa hai đoạn ngắn bị `fillet` co bán kính nhỏ hơn 3 m, làm `max_curvature = 0,617 1/m > 0,40 1/m` dù xe vẫn vào ô không va chạm. |
| A | Mình đoán Stanley sẽ hỏng (lệch đường/dao động mất ổn định) trước pure pursuit khi trễ actuator tăng lên 0.2 s hoặc 0.3 s ở tốc độ cao 23-30 m/s (CTE rms tăng mạnh hoặc không hoàn thành), vì Stanley đo sai số ngang trực tiếp tại trục trước (cách tâm chỉ L/2 = 1.4 m) nên rất nhạy với trễ pha v*tau (lên tới 4.6-9 m ở 23-30 m/s), trong khi pure pursuit nhìn trước một khoảng l_d = max(4, 0.5*v) (11.5-15 m) đóng vai trò như bộ giảm chấn tự nhiên. | Ở tốc độ 23 m/s và 30 m/s, Stanley hỏng trước (`off_road`) ngay từ trễ τ = 0,2 s (CTE rms 0,324 m và 0,360 m), trong khi pure pursuit vẫn hoàn thành ở τ = 0,2 s trên cả 3 tốc độ 15 / 23 / 30 m/s (CTE rms 0,015 / 0,023 / 0,027 m) và chỉ hỏng ở τ = 0,3 s. | Đúng | Cơ chế đúng như dự đoán: ở 23–30 m/s và τ = 0,2 s, quãng trễ `v·τ` = 4,6–6,0 m lớn hơn khoảng cách trục trước 1,4 m của Stanley hơn 3–4 lần, khiến phản hồi sai số tức thời lệch pha và khuếch đại dao động; còn pure pursuit có `l_d` = 11,5–15,0 m lớn hơn `v·τ` nên vẫn ổn định tới τ = 0,2 s. |
| B | Mình đoán tham số (k_lat, k_soft) chọn trên seed tuning ở trễ 0.1 s sẽ ưu tiên k_lat nhỏ hoặc vừa (0.8-1.5) và k_soft lớn hơn (2-4) để giảm độ nhạy với trễ; khi đánh giá trên seed eval ở trễ 0 s sẽ hoàn thành 4/4 với CTE rms <= 0.30 m, nhưng sang trễ 0.2 s và 0.3 s tỉ lệ hoàn thành sẽ giảm và CTE rms tăng mạnh vì Stanley kết hợp đổi làn đa thức bậc 5 bị lệch pha khi quãng trễ v*tau vượt xa trục trước 1.4 m. | Trên seed tuning ở trễ 0,1 s, bộ chọn là `k_lat = 2,5`, `k_soft = 1,0` (4/4 hoàn thành, CTE rms trung vị 0,243 m). Trên seed eval: trễ 0 s và 0,1 s hoàn thành 4/4 (CTE rms trung vị 0,243 m và 0,242 m), nhưng ở trễ 0,2 s và 0,3 s hoàn thành 0/4 (`off_road`, CTE rms trung vị 1,042 m và 0,977 m). | Đúng một phần | Đoán đúng hoàn toàn kết quả trên seed eval (4/4 ở 0–0,1 s và sụp đổ 0/4 ở 0,2–0,3 s), nhưng đoán sai về bộ tham số được chọn ở `tune`: tại τ = 0,1 s cả 9 tổ hợp đều hoàn thành 4/4 nên tiêu chí CTE rms trung vị nhỏ nhất đã chọn độ lợi lớn nhất (`k_lat = 2,5`, `k_soft = 1,0`), làm controller càng dễ mất ổn định khi sang τ = 0,2 s. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `L = 2,8 m`:
  $$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{2{,}8}{\tan(0{,}55)} \approx \frac{2{,}8}{0{,}6131} \approx 4{,}567\text{ m}$$
  tức độ cong cực đại của trục sau là $\kappa_{\max} = \frac{1}{R_{\min}} = \frac{\tan(0{,}55)}{2{,}8} \approx 0{,}219\text{ m}^{-1}$.
- So với bán kính fillet `radius = 3,0 m` ($\kappa = 1/3 \approx 0{,}333\text{ m}^{-1}$) của `plan_parking` và giới hạn độ cong `0,40 1/m` của `check_path`: cung bo bán kính 3,0 m gắt hơn bán kính quay tối thiểu thực tế của xe (~4,57 m), nên xe không thể bám sát tâm cung tròn mà sẽ cắt nhẹ góc (tạo sai số `max_cte`). Tuy vậy ở tốc độ thấp 1,5 m/s với pure pursuit look-ahead 1,0 m và khoảng biên an toàn của đường đi, xe vẫn vào gọn ô đỗ mà không va chạm.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 16515447057476234089 | True | 0,333 | 42,1 | True |
| 15225627795262072192 | True | 0,617 | 47,2 | True |
| 14165150525668113285 | True | 0,335 | 41,0 | True |

Nhận xét: Cả 3/3 bãi đỗ cá nhân đều hợp lệ, tới đích và không va chạm (lần chạy 2 sau khi bổ sung kiểm tra `point_free` và điểm tiếp cận thẳng mũi xe vào ô đỗ; lần chạy 1 chỉ đạt 1/3 vì đường cắt ngắn đi chéo vào cửa ô đỗ). Hai seed `16515447057476234089` và `14165150525668113285` có `max_curvature` lần lượt 0,333 1/m và 0,335 1/m (đạt ngưỡng ≤ 0,40 1/m, `max_cte` chỉ 0,34–0,35 m). Riêng seed `15225627795262072192` có đảo vật cản sát cửa ô đỗ nên điểm tiếp cận chỉ đặt được cách đích 3,0 m, khiến một đoạn ngoặt có `max_curvature = 0,617 1/m` và `max_cte = 2,41 m`, nhưng xe vẫn hoàn thành trong 32,45 s không va chạm.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`7278106446834531522`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,027 | ok / 0,027 | off_road / 0,518 |
| Stanley | 15 | ok / 0,057 | ok / 0,057 | ok / 0,058 | off_road / 0,391 |
| Stanley | 23 | ok / 0,083 | ok / 0,083 | off_road / 0,324 | off_road / 0,326 |
| Stanley | 30 | ok / 0,098 | ok / 0,098 | off_road / 0,360 | off_road / 0,351 |

![TN A · CTE rms theo trễ actuator và tốc độ](../../src/av/figures/delay_sweep_cte.png)

- Luật hỏng trước: **Stanley** hỏng trước (`off_road`) ở tốc độ **23 m/s** và **30 m/s** tại mức trễ **τ = 0,2 s** (CTE rms nhảy từ 0,083 m lên 0,324 m ở 23 m/s, và từ 0,098 m lên 0,360 m ở 30 m/s; `jerk_max_settled` vọt lên 476,3 và 509,6 m/s³). Trong khi đó tại cùng điều kiện **23 m/s và 30 m/s, τ = 0,2 s**, **pure pursuit** vẫn hoàn thành (`ok`) với CTE rms chỉ 0,023 m và 0,027 m (`jerk_max_settled` 1,3 và 8,0 m/s³). Ở tốc độ 15 m/s, cả hai luật đều qua τ = 0,2 s và cùng hỏng (`off_road`) ở τ = 0,3 s.
- Cơ chế: Quãng xe đi trong thời gian trễ $v \cdot \tau$: tại $v = 23\text{ m/s}$ và $\tau = 0{,}2\text{ s}$, $v \cdot \tau = 23 \times 0{,}2 = 4{,}6\text{ m}$; tại $v = 30\text{ m/s}$ và $\tau = 0{,}2\text{ s}$, $v \cdot \tau = 30 \times 0{,}2 = 6{,}0\text{ m}$ (và lên tới $9{,}0\text{ m}$ ở $\tau = 0{,}3\text{ s}$). Khoảng nhìn trước của pure pursuit là $l_d = \max(4;\ 0{,}5 v)$ = 7,5 m (15 m/s), 11,5 m (23 m/s) và 15,0 m (30 m/s). Ngược lại, Stanley đo sai số ngang trực tiếp tại **trục trước** (cách tâm xe chỉ $L/2 = 1{,}4\text{ m}$). Vì vậy khi $v \cdot \tau$ (4,6–6,0 m) vượt xa $1{,}4\text{ m}$, lệnh lái của Stanley phản hồi cho sai số của vị trí cũ, gây trễ pha vượt ngưỡng ổn định (đánh lái ngược pha với chuyển động ngang hiện tại) và khuếch đại thành dao động lệch khỏi đường (`off_road`). Với pure pursuit, khoảng nhìn trước $l_d$ lớn hơn $v \cdot \tau$ giúp làm mượt phản hồi nên chịu được tới $\tau = 0{,}2\text{ s}$, nhưng tới $\tau = 0{,}3\text{ s}$ ($v \cdot \tau$ đạt 4,5–9,0 m, trễ pha 6 bước 20 Hz) vòng kín cũng mất ổn định.
- Độ êm: so bằng `jerk_max_settled` (bỏ 1 s đầu), không bằng `jerk_max`, vì khi có trễ actuator, `n = round(τ / 0,05)` bước đầu hàng đợi FIFO còn rỗng nên xe chạy thẳng không nhận lệnh, sau đó lệnh đầu tiên tác dụng như một bước nhảy (step) khiến `jerk_max` toàn lượt luôn đạt ~36–40 m/s³ ở mọi luật lái, che lấp sự khác biệt độ êm thực tế trong quá trình bám đường.

## 3. Controller cao tốc (TN B)

Ghi chú quy trình: `tune` và `eval` đều chỉ chạy đúng 1 lần (`attempt = 1` trong `results.json` và `results/runs.csv`) với đúng bản `solution.py` nộp cuối cùng.

- Tham số chọn trên 4 seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `results/tune.csv`): cả 9 tổ hợp trên lưới `k_lat ∈ {0,8; 1,5; 2,5} × k_soft ∈ {1,0; 2,0; 4,0}` đều hoàn thành 4/4 seed tuning ở trễ 0,1 s, nên tiêu chí thứ hai (CTE rms trung vị nhỏ nhất) chọn `k_lat = 2,5, k_soft = 1,0` với CTE rms trung vị **0,243 m** (nhỏ hơn so với 0,246–0,248 m ở `k_lat = 1,5` và 0,260–0,265 m ở `k_lat = 0,8`).
- Seed eval ở trễ 0 s (trung vị 4 seed, từ `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0,243 | ≤ 0,30 | Có |
| `jerk_max_settled` (m/s³) | 6,13 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1,09 | ≤ 3,0 | Có |
| Thời gian hoàn thành (s) | 51,975 | | |

- Ở trễ 0,1 / 0,2 / 0,3 s (trên 4 seed eval, tốc độ đặt `v_set = 23 m/s`, không dùng safety filter):
  - **τ = 0,1 s:** hoàn thành **4/4**, tiến độ trung vị **1,000**, CTE rms trung vị **0,242 m**, `jerk_max_settled` trung vị **6,2 m/s³**, `lat_acc_max` trung vị **1,16 m/s²**.
  - **τ = 0,2 s:** hoàn thành **0/4** (4/4 `off_road`), tiến độ trung vị **0,077**, CTE rms trung vị **1,042 m**, `jerk_max_settled` trung vị **389,0 m/s³**.
  - **τ = 0,3 s:** hoàn thành **0/4** (4/4 `off_road`), tiến độ trung vị **0,058**, CTE rms trung vị **0,977 m**, `jerk_max_settled` trung vị **416,0 m/s³**.
  - **Vì sao:** Bộ tham số `k_lat = 2,5, k_soft = 1,0` được tối ưu cho CTE ở τ = 0,1 s có độ lợi ngang rất gắt (hệ số `k_lat / (v + k_soft)` lớn nhất lưới). Như cơ chế ở mục 2, vì `Controller` dùng Stanley đo sai số tại trục trước (1,4 m), khi sang τ = 0,2 s ($v \cdot \tau \approx 4{,}0\text{–}4{,}6\text{ m}$ ở 20–23 m/s) độ lợi lớn càng làm tăng biên độ đánh lái trễ pha, khiến xe dao động mạnh và văng khỏi đường chỉ sau ~6–8% quãng đường. Điều này chứng minh bộ tham số tốt nhất ở trễ 0,1 s không còn ổn định khi trễ tăng lên 0,2 s.

## 4. Giới hạn

1. **Chỉ là mô phỏng động học đơn giản hóa:** Mọi kết quả đo được trong AI20K-AV-SIM dùng mô hình xe đạp động học (không trượt ngang lốp, không động lực học giảm xóc, mặt đường lý tưởng) và trễ actuator giả lập bằng hàng đợi FIFO cố định (`av_lab/delay.py`), nên không thể suy thẳng sang xe tự hành ngoài thực tế.
2. **Một cấu hình đường và không có xe khác cho TN A:** TN A chỉ chạy trên một seed đường trống (`7278106446834531522`) với một khúc cua cố định (38°, 260 m), chưa đánh giá tác động đồng thời của trễ actuator với khúc cua gắt hơn, nhiễu định vị hay các thao tác đánh lái tránh xe cắt làn.
3. **Cỡ mẫu seed và lưới tham số nhỏ ở TN B:** `tune` chỉ quét 3×3 giá trị `(k_lat, k_soft)` trên 4 seed ở đúng một mức trễ 0,1 s, còn `eval` chỉ có 4 seed; ngoài ra giao thông trong AV-SIM là kịch bản định trước (không phản ứng lại xe ego), nên xác suất va chạm hay tỉ lệ thành công có thể khác trong giao thông tương tác thật.

Thảo luận diffusion planner: Dù thay planner viết tay (đa thức bậc 5, A*) bằng **diffusion planner** học từ dữ liệu, kết quả thí nghiệm trễ actuator (TN A) về bản chất **không thay đổi** nếu tầng bám quỹ đạo bên dưới vẫn là Stanley hay pure pursuit không bù trễ, vì sự mất ổn định do trễ pha $v \cdot \tau$ nằm trong vòng kín giữa bộ điều khiển bám đường và cơ cấu chấp hành (actuator). Nếu diffusion planner chỉ sinh quỹ đạo trạng thái $(x, y)$ rồi giao cho controller bám, trễ 0,2–0,3 s vẫn sẽ làm Stanley dao động `off_road`. Trước khi gửi quỹ đạo do diffusion sinh ra cho xe, cần một lớp kiểm tra/lọc tường minh (như kiểm tra va chạm trên hình chiếu xe, giới hạn độ cong $\kappa \le \kappa_{\max}$, gia tốc ngang và jerk nằm trong ngưỡng vật lý, hoặc CBF-QP safety filter có xét trễ).

## 5. Bonus

- **MPC (`mpc_step`), có và không bù trễ, so với pure pursuit và Stanley (TN A, đường trống):**
  - **Không bù trễ (`comp_delay = 0`):** ở τ = 0 s và 0,1 s, MPC bám đường chính xác nhất trong cả 3 luật trên mọi tốc độ 15 / 23 / 30 m/s (CTE rms chỉ **0,011–0,016 m**, tốt hơn pure pursuit 0,015–0,029 m và Stanley 0,057–0,098 m). Tuy nhiên ở τ = 0,2 s và 0,3 s, MPC không bù trễ hỏng (`off_road`) ở cả 3 tốc độ (CTE rms 0,282–0,407 m, `jerk_max_settled` 96,5–326,7 m/s³), tức kém bền với trễ hơn pure pursuit (vốn qua được τ = 0,2 s) vì MPC tối ưu phản hồi chặt theo sai số hiện tại mà không biết lệnh mình gửi bị trễ 4–6 bước.
  - **Có bù trễ (`comp_delay = τ`):** khi dự đoán trước trạng thái sai số qua hàng đợi các lệnh lái đã gửi (`MpcKeeper`), **MPC +bù trễ hoàn thành 100% (9/9 lượt)** ở mọi tốc độ 15 / 23 / 30 m/s và mọi mức trễ **0,1 / 0,2 / 0,3 s**, giữ CTE rms cực thấp chỉ **0,014–0,030 m** (ngay cả ở 30 m/s, τ = 0,3 s chỉ 0,030 m và `jerk_max_settled` = 11,0 m/s³), vượt trội hoàn toàn so với pure pursuit và Stanley (đều `off_road` ở τ = 0,3 s).

- **Safety filter (`safety_filter`, TN B trên 4 seed eval, `k_lat = 2,5, k_soft = 1,0`):**

| Trễ τ (s) | Không filter (`completed` / CTE rms / `jerk_max_settled`) | Có safety filter (`completed` / CTE rms / `jerk_max_settled`) | Số bước kẹp ngang / phanh (tổng 4 seed) |
|---|---|---|---|
| 0,0 | 4/4 / 0,243 m / 6,1 m/s³ | 4/4 / 0,243 m / 6,1 m/s³ | 0 / 0 |
| 0,1 | 4/4 / 0,242 m / 6,2 m/s³ | 4/4 / 0,242 m / 6,2 m/s³ | 0 / 0 |
| 0,2 | 0/4 / 1,042 m / 389,0 m/s³ | **4/4** / **0,261 m** / **63,1 m/s³** | 2695 / 2 |
| 0,3 | 0/4 / 0,977 m / 416,0 m/s³ | **3/4** / **0,546 m** / **82,4 m/s³** | 2901 / 8 |

  - Nhận xét: Ở τ = 0 s và 0,1 s, filter hoàn toàn không can thiệp (0 bước) nên giữ nguyên chất lượng lái êm (CTE rms 0,243 / 0,242 m, `jerk_max_settled` 6,1 / 6,2 m/s³). Ở τ = 0,2 s và 0,3 s, nhờ kẹp góc lái theo giới hạn gia tốc ngang `a_lat_max = 3,0 m/s²`, filter chặn được dao động đánh lái biên độ lớn, cứu tỉ lệ hoàn thành từ **0/4 lên 4/4** (τ = 0,2 s) và **0/4 lên 3/4** (τ = 0,3 s, 1 seed bị `collision`), đồng thời giảm CTE rms từ 1,042 m xuống 0,261 m (τ = 0,2 s). Cái giá phải trả là khi kẹp liên tục (2695–2901 bước), lệnh lái bị cắt cụt nên `jerk_max_settled` vẫn cao (63,1–82,4 m/s³) và ở τ = 0,3 s giới hạn kẹp ngang làm xe khó né kịp xe khác trong 1/4 seed (`collision`).

![TN B · So sánh Controller có và không có Safety Filter](../../src/av/figures/eval_safety_comparison.png)

- **Trình bày (biểu đồ):** Hai biểu đồ trên được vẽ tự động từ `src/av/results/delay_sweep.csv` và `src/av/results/eval.csv` bằng script `src/av/figures/plot.py` và lưu tại `src/av/figures/delay_sweep_cte.png` (120,5 KB) và `src/av/figures/eval_safety_comparison.png` (114,1 KB).

## Ghi nhận hỗ trợ

- Sử dụng trợ lý AI (Antigravity) hỗ trợ cài đặt môi trường, rà soát công thức toán học và cài đặt mã nguồn cho các TODO 1–7 cùng 2 phần bonus (`mpc_step`, `safety_filter`) trong `src/av/av_lab/solution.py`, viết script vẽ biểu đồ `src/av/figures/plot.py` và trình bày báo cáo. Toàn bộ kết quả thực nghiệm được chạy trực tiếp và kiểm chứng bằng `pytest` và `verify.py --rerun`.


---

# Nhánh phụ

Phần dưới đây ghi kết quả thực hiện nhánh phụ **Robot** (`src/robot/`) với cùng MSSV `2A202603935`. Mọi kết quả đều là **mô phỏng numpy 2D** trong `robot_lab/world.py` (robot tròn bán kính 0,2 m, unicycle 20 Hz, không trượt bánh), không suy ra cho robot thật.

## 0. Dự đoán so với kết quả (Robot)

| TN | Dự đoán (chép từ `src/robot/results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Mình đoán ở v_ref = 0.6 m/s, cặp A* + làm mượt (hoặc RRT* + làm mượt) với khoảng nhìn trước vừa l_d = 0.6 m (hoặc nhỏ l_d = 0.3 m) sẽ đạt tỉ lệ tới đích cao nhất và thời gian TB ngắn hơn A* thô, trong khi l_d = 1.0 m dễ va chạm hơn do pure pursuit cắt góc quá rộng sát vật cản (biên làm phồng chỉ 5 cm ngoài bán kính robot 0.2 m). | Cặp thắng trên 5 seed tuning ở `v_ref = 0,6 m/s` là **`rrtstar_smooth` + `l_d = 0,3 m`** (5/5 tới đích, 0 va chạm, thời gian TB 11,1 s, nhanh hơn `astar` thô 11,3 s). Ở `l_d = 1,0 m`, mọi planner đều va chạm nhiều (4/5 ở `astar`, 2/5 ở 3 planner còn lại). | Đúng | Với biên làm phồng chỉ 0,05 m, `l_d = 0,3 m` giúp pure pursuit bám sát đường (CTE rms 0,028–0,033 m) nên giữ khoảng hở dương (> 0,05 m), còn `l_d = 1,0 m` cắt góc mạnh làm CTE rms tăng lên 0,144–0,180 m, vượt quá biên 0,05 m và đâm vào vật cản. |
| B | Mình đoán ở v_ref = 0.6 m/s trên hành lang zig-zag rộng W (0.6 đến 1.6 m), ranh giới tới đích nằm quanh quan hệ tuyến tính l_d <= k*(W - 0.4) (vì robot có đường kính 2*R = 0.4 m nên khoảng hở mỗi bên là W/2 - 0.2 m); khi l_d quá lớn so với W, dây cung pure pursuit sẽ cắt qua góc trong hành lang gây va chạm, còn khi W tăng thì l_d chọn được cũng tăng theo. | Ranh giới trên lưới `W × l_d` tạo thành đường chéo rất rõ: tỉ lệ tới đích 5/5 khi **`l_d ≤ W − 0,2 m`**, tụt xuống 0/5–1/5 ngay khi `l_d ≥ W` (trừ `W = 1,6 m` đạt 5/5 tới hết `l_d = 1,4 m`). `l_d` chọn tăng đơn điệu từ 0,4 m (`W = 0,6 m`) lên 1,2 m (`W = 1,4–1,6 m`). | Đúng | Quan hệ tuyến tính theo bề rộng `W` và cơ chế cắt góc trong của dây cung pure pursuit hoàn toàn khớp thực nghiệm; độ dịch thực tế là `l_d ≲ W − 0,2 m` (hệ số góc `k ≈ 1`). |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: **117/200** điểm với tới được, sai số FK lớn nhất **$3{,}78 \times 10^{-16}\text{ m}$**. Số điểm kỳ vọng theo vành khuyên $|l_1 - l_2| \le r \le l_1 + l_2$ ($0{,}1 \le r \le 0{,}7\text{ m}$): **117**.
- Điểm `(0,5; 0,2)` (có $r = \sqrt{0{,}5^2 + 0{,}2^2} = \sqrt{0{,}29} \approx 0{,}5385\text{ m} \in (0{,}1;\ 0{,}7)$): có **2 nghiệm IK**:
  - Khuỷu trên (`elbow_up=True`, $q_2 \le 0$): `(q1, q2) = (0,9620; -1,4033) rad`.
  - Khuỷu dưới (`elbow_up=False`, $q_2 \ge 0$): `(q1, q2) = (-0,2010; 1,4033) rad`.
- Một vật cản điểm sau khi làm phồng bán kính `0,25 m` trên lưới `0,05 m` ($r_{\text{ô}} = 0{,}25 / 0{,}05 = 5$ ô): tập các ô nguyên $(di, dj)$ thoả $di^2 + dj^2 \le 25$ gồm đúng **81 ô** (so với diện tích đĩa liên tục $\pi \cdot 5^2 \approx 78{,}54$ ô). Làm phồng vật cản thêm bán kính robot $R = 0{,}2\text{ m}$ (cộng 0,05 m biên) tương đương phép tổng Minkowski nên planner chỉ cần kiểm tra va chạm cho tâm robot như một chất điểm.

## 2. Planner × controller (TN A · Robot)

Seed tuning (5 phòng), `v_ref = 0,6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/0 · 11,3 s | 4/1 · 11,1 s | 1/4 · 10,3 s | 11,0 | 14,18 |
| A* + làm mượt | 5/0 · 11,2 s | 4/1 · 11,2 s | 3/2 · 12,6 s | 28,4 | 4,97 |
| RRT* | 5/0 · 11,2 s | 5/0 · 11,6 s | 3/2 · 12,7 s | 420,6 | 5,87 |
| RRT* + làm mượt | 5/0 · 11,1 s | 5/0 · 11,6 s | 3/2 · 12,7 s | 445,0 | 8,60 |

- Cặp được chọn trên seed tuning ở `v_ref = 0,6 m/s`: **`rrtstar_smooth`**, **`l_d = 0,3 m`**. Trên 5 seed eval ở cùng `v_ref = 0,6 m/s`: tới đích **5/5**, thời gian TB **12,28 s**, CTE rms trung vị **0,028 m**, khoảng hở nhỏ nhất **0,067 m**.
- Thời gian lập kế hoạch (trung vị trên 5 seed tuning): **A\*** nhanh hơn **RRT\*** gần 38 lần (**11,0 ms** với trung vị **1361** ô mở rộng, so với **420,6 ms** và trung vị **967** nút của RRT\* sau 1500 vòng lặp). Làm mượt bằng `shortcut` thêm ~17–24 ms và giảm độ cong lớn nhất của A* từ 14,18 1/m xuống 4,97 1/m.
- Cơ chế của các lượt va chạm: Lưới làm phồng chỉ chừa biên an toàn $\Delta = 0{,}05\text{ m}$ ngoài bán kính robot $R = 0{,}20\text{ m}$. Ở góc rẽ 45°–90° của đường A* thô (`max_abs_curvature` 14,18 1/m), khi dùng `l_d = 1,0 m`, khoảng cắt góc của dây cung pure pursuit ở góc 90° xấp xỉ $\Delta_{\text{cut}} \approx \frac{l_d}{2\sqrt{2}} \approx 0{,}35\text{ m}$ (lớn gấp 7 lần biên 0,05 m). Do đó tại `l_d = 1,0 m` CTE rms tăng lên 0,144–0,180 m và khoảng hở tụt xuống âm (`-0,025 m` với A*, `-0,006` đến `-0,009 m` với các planner khác), gây va chạm. Ở `l_d = 0,3 m`, CTE rms chỉ 0,028–0,033 m < 0,05 m nên cả 4 planner đều đạt 5/5 không va chạm.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B · Robot)

Seed tuning (5 hành lang zig-zag), đường tham chiếu = tâm hành lang, `v_ref = 0,6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 1 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- Quan hệ gần đúng của ranh giới (ở `v_ref = 0,6 m/s`, góc ngoặt 60°–110°): **`l_d ≲ W − 0,2 m`**. Cụ thể, mỗi hàng đều đạt 5/5 tới ô `l_d = W − 0,2 m` (`W = 0,6 → l_d = 0,4`; `W = 0,8 → l_d = 0,6`; `W = 1,0 → l_d = 0,8`; `W = 1,2 → l_d = 1,0`; `W = 1,4 → l_d = 1,2`) và rơi ngay xuống 0/5–1/5 ở ô kế tiếp `l_d = W`.
- Giải thích hình học: Xét góc hành lang vuông $\theta = 90^\circ$ (khoảng giữa của dải 60°–110°). Khi robot ở trên đoạn tới cách đỉnh góc $a = l_d / \sqrt{2}$ và điểm nhìn trước nằm trên đoạn sau cách đỉnh góc $a = l_d / \sqrt{2}$, đoạn thẳng nối hai điểm cách đỉnh góc trong một khoảng $d_{\text{in}} = \frac{l_d}{2\sqrt{2}} \approx 0{,}354\,l_d$ so với tâm hành lang. Do khoảng trống từ tâm hành lang tới tường chỉ là $W/2$ và robot có bán kính $R = 0{,}2\text{ m}$, khoảng hở tối đa được phép cắt góc là $W/2 - 0{,}2\text{ m}$. Để không chạm tường cần $0{,}354\,l_d \lesssim W/2 - 0{,}2 \implies l_d \lesssim 1{,}41\,W - 0{,}56\text{ m}$ (tại $W = 0{,}8\text{ m}$ cho $l_d \lesssim 0{,}57\text{ m}$; tại $W = 1{,}0\text{ m}$ cho $l_d \lesssim 0{,}85\text{ m}$; khớp sát với ranh giới đo được $0{,}6\text{ m}$ và $0{,}8\text{ m}$).
- Khi nào quan hệ này có thể sai và cách kiểm: Quan hệ sẽ dịch chuyển khi góc hành lang gắt hơn (ví dụ 120°–150°, độ cắt góc tăng mạnh làm ranh giới `l_d` hạ thấp hơn), hoặc tăng `v_ref` lên 0,8 m/s (giới hạn gia tốc góc `A_W` làm robot bám chậm hơn ở góc), hoặc dùng đường A* thay cho tâm hành lang (A* đi sát mép trong hơn). Có thể kiểm bằng cách gọi `phase_map(..., v_ref=0.8)` hoặc `phase_map(..., path_source="astar")` trên cùng 5 seed tuning.
- `l_d` chọn tăng theo `W` (từ 0,4 m ở `W = 0,6 m` lên 1,2 m ở `W = 1,4–1,6 m`) và đạt 5/5 trên mọi bề rộng eval (thời gian TB giảm nhẹ từ 18,8 s xuống 18,2 s), vì quy tắc `choose` ưu tiên tỉ lệ tới đích 5/5 trước rồi chọn thời gian ngắn nhất: trong vùng an toàn, `l_d` lớn hơn giúp robot cắt góc mượt hơn (quãng đường ngắn hơn, ít bị giới hạn `w_max` làm giảm tốc `v`) nên đi nhanh hơn.

## 4. Giới hạn (Robot)

1. **Chỉ là mô phỏng hình học 2D đơn giản:** `robot_lab/world.py` dùng mô hình unicycle 20 Hz không trượt bánh, không quán tính động lực học, vật cản tĩnh hình tròn/hộp 2D và bản đồ đã biết sẵn ở TN A–B, nên không phản ánh đầy đủ sai số thực tế của robot bánh vi sai.
2. **Chỉ đo ở một tốc độ đặt `v_ref = 0,6 m/s`:** Cả TN A và TN B chỉ khảo sát tại `v_ref = 0,6 m/s` (dưới `V_MAX = 0,8 m/s`), chưa đánh giá ảnh hưởng của giới hạn gia tốc dài/góc (`A_V`, `A_W`) khi chạy nhanh hơn.
3. **Số lượng seed nhỏ (5 tuning, 5 eval) và hành lang có góc cố định trong [60°, 110°]:** Ranh giới `l_d ≲ W − 0,2 m` chỉ đúng cho phân bố góc và độ dài đoạn 2–3 m của `corridor_world`.

Thảo luận diffusion planner (Robot): Nếu thay A*/RRT* bằng diffusion planner, kết quả TN B (ranh giới `W × l_d` khi bám tâm hành lang) **không thay đổi** vì nó là tính chất hình học của bộ điều khiển pure pursuit; còn ở TN A, diffusion planner có thể sinh đường mượt hơn (tương tự `astar_smooth`/`rrtstar_smooth`), nhưng nếu dùng `l_d = 1,0 m` quá lớn so với biên an toàn vật cản thì pure pursuit vẫn cắt góc và va chạm.

## 5. So sánh hai nhánh (AV và Robot)

Ở cả hai nhánh, sai số bám đường (**CTE rms**) đều phản ánh sự đánh đổi giữa **độ bám sát hình học** và **độ ổn định / biên an toàn** theo điều kiện chạy, nhưng theo hai cơ chế ngược chiều nhau:

- **Ở nhánh AV (cao tốc, `v_set = 23 m/s`, đường trống TN A và có xe khác TN B):** yếu tố chi phối CTE là **trễ actuator $\tau$** tương đối với khoảng nhìn trước. Khi $\tau$ tăng từ `0 s` lên `0,2 s` ở `23 m/s`, **Stanley** (đo sai số tại trục trước `1,4 m`) có CTE rms nhảy vọt từ `0,083 m` lên `0,324 m` và `off_road`, còn `Controller` (dùng Stanley với `k_lat = 2,5, k_soft = 1,0` trên 4 seed eval) tăng CTE rms trung vị từ `0,243 m` (trễ `0 s`) lên `1,042 m` (trễ `0,2 s`, hoàn thành `0/4`). Ngược lại, **pure pursuit** nhờ nhìn trước xa (`l_d = 11,5 m` ở `23 m/s`) lại **giữ CTE rms thấp và ổn định (`0,023 m`)** suốt từ $\tau = 0\text{ s}$ đến `0,2 s`. Tức ở tốc độ cao có trễ, **nhìn trước đủ xa giúp giảm dao động và giữ ổn định**.
- **Ở nhánh Robot (trong nhà, `v_ref = 0,6 m/s`, không trễ actuator):** không có trễ pha lớn nhưng không gian hẹp (biên làm phồng chỉ `0,05 m` ở TN A và hành lang rộng `W = 0,6–1,6 m` ở TN B), nên **khoảng nhìn trước `l_d` lớn lại làm tăng CTE rms do cắt góc hình học**. Cụ thể ở TN A (`v_ref = 0,6 m/s`, 5 seed tuning, `rrtstar_smooth`), tăng `l_d` từ `0,3 m` lên `0,6 m` rồi `1,0 m` làm CTE rms tăng gần 5 lần: từ **`0,031 m`** (`5/5` tới đích) → **`0,070 m`** (`5/5`) → **`0,152 m`** (`3/5`, 2 va chạm); và trên hành lang TN B, khi `l_d` vượt ngưỡng `W − 0,2 m` (như `l_d = 0,6 m` ở `W = 0,6 m`), độ cắt góc vượt quá khoảng hở tường `W/2 − 0,2 m` khiến tỉ lệ tới đích tụt từ `5/5` xuống `0/5`.

Tóm lại: chọn `l_d` lớn giúp ổn định trước trễ pha ở tốc độ cao (AV), nhưng lại làm tăng sai số cắt góc CTE và gây va chạm trong môi trường chật hẹp, góc gắt (Robot).
