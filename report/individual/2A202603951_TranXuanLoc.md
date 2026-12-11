# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Trần Xuân Lộc
- MSSV: 2A202603951
- Repo: [Fork Day 25 AV](https://github.com/Kaylez-TXL/K5-L3-Track4-Day25-TranXuanLoc-2A202603951-AV)

Số đo lấy từ [kết quả AV](../../src/av/results.json) và [kết quả Robot](../../src/robot/results.json). AV dùng AI20K-AV-SIM. Trễ actuator do lớp bọc của lab đưa vào vòng điều khiển.

## 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trước | Kết quả và đối chiếu |
|---|---|---|
| C | Tôi dự đoán 3/3 bãi đỗ thành công với độ cong tối đa dưới 0,40 1/m vì cung bo bán kính 3 m và kiểm khoảng trống trước khi cắt tắt. | Đúng với lời giải cuối. Cả 3 bãi tới đích, độ cong lớn nhất xấp xỉ 0,334 1/m. Lượt đầu chỉ được 2/3, vì cách tiếp cận chỉ theo trục ô đỗ không tìm được đường hợp lệ ở bãi bị đảo chắn. |
| A | Ở tốc độ đặt 30 m/s và trễ 0,3 s, tôi dự đoán CTE rms của Stanley tăng mạnh hơn pure pursuit vì Stanley sửa theo sai số trục trước trong khi pure pursuit nhìn xa. | Sai theo CTE rms ở 0,3 s. Tại 30 m/s, Stanley tăng từ 0,097 lên 0,346 m, pure pursuit tăng từ 0,028 lên 0,503 m. Stanley rời đường ở mức trễ thấp hơn, từ 0,2 s. CTE của lượt hỏng được tính trên đoạn đã chạy. |
| B | Tôi dự đoán controller hoàn thành 4/4 seed ở trễ 0 với tốc độ đặt 23 m/s, nhưng CTE rms tăng ở 0,3 s do lệnh lái và phanh đến sau trạng thái quan sát. | Đúng. Với 23 m/s, cấu hình cố định hoàn thành 4/4 ở trễ 0 và 0/4 ở 0,3 s. CTE rms trung vị lần lượt là 0,248 và 0,936 m. |

## 1. Động học và đỗ xe (TN C)

Ở góc lái 0,55 rad, bán kính quay trục sau R = L/tan(0,55) = 2,8/tan(0,55) ≈ 4,567 m, tương ứng độ cong 0,219 1/m. Cung fillet 3 m có độ cong danh nghĩa 0,333 1/m, dưới ngưỡng hình học 0,40 1/m của bãi. Cung 3 m gắt hơn đường tròn quay của trục sau, nên kiểm tra hình học cần đi kèm kết quả bám đường vòng kín.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---:|---:|---|
| 17861717628807686378 | Có | 0,334 | 35,136 | Có, không va chạm |
| 17185626580975250479 | Có | 0,334 | 38,548 | Có, không va chạm |
| 12489054725711055955 | Có | 0,334 | 31,692 | Có, không va chạm |

Ở tốc độ đặt 1,5 m/s của bộ bám đường đỗ xe, bãi thứ hai có đường dài nhất 38,548 m và cần 25,800 s, so với 31,692 m và 21,200 s ở bãi thứ ba. Planner thử điểm tiếp cận ở các khoảng cách và góc quanh trục ô đỗ, chạy A* đến điểm đó rồi kiểm tra hình học của đường đã bo góc.

## 2. Trễ actuator (TN A)

Đường trống, seed tuning 1007834048902600375. Mỗi ô ghi trạng thái và CTE rms (m).

| Luật lái | Tốc độ đặt (m/s) | 0 s | 0,1 s | 0,2 s | 0,3 s |
|---|---:|---:|---:|---:|---:|
| Pure pursuit | 15 | Đích · 0,015 | Đích · 0,015 | Đích · 0,015 | Rời đường · 0,370 |
| Pure pursuit | 23 | Đích · 0,023 | Đích · 0,023 | Đích · 0,023 | Rời đường · 0,443 |
| Pure pursuit | 30 | Đích · 0,028 | Đích · 0,027 | Đích · 0,027 | Rời đường · 0,503 |
| Stanley | 15 | Đích · 0,058 | Đích · 0,058 | Đích · 0,058 | Rời đường · 0,316 |
| Stanley | 23 | Đích · 0,083 | Đích · 0,083 | Rời đường · 0,324 | Rời đường · 0,326 |
| Stanley | 30 | Đích · 0,097 | Đích · 0,097 | Rời đường · 0,360 | Rời đường · 0,346 |

Ở tốc độ đặt 23 và 30 m/s, Stanley rời đường từ trễ 0,2 s, còn pure pursuit vẫn tới đích ở mức đó. Lấy 30 m/s làm vận tốc danh nghĩa, xe đi khoảng 30 × 0,2 = 6 m trong lúc chờ lệnh. Khoảng này lớn hơn bốn lần mức 1,4 m từ trọng tâm đến trục trước, nơi Stanley đo sai số. Pure pursuit nhắm xa l_d = max(4, 0,5 × 30) = 15 m, nên quãng trễ danh nghĩa chiếm 40% look-ahead. Phản hồi từ sai số gần dễ sửa quá muộn rồi sửa quá mức. Pure pursuit cũng rời đường ở 0,3 s, khi quãng danh nghĩa lên 9 m. Phép tính dùng tốc độ đặt, trong khi xe có giảm tốc ở cua.

So độ êm bằng jerk_max_settled để bỏ giây đầu khi hàng đợi lệnh còn trống và lệnh đầu tạo bước nhảy. Ở 23 m/s, trễ 0,2 s, pure pursuit có jerk_max_settled 1,263 m/s³ và tới đích, còn Stanley đạt 476,266 m/s³ và rời đường.

## 3. Controller cao tốc (TN B)

Chọn k_lat = 0,8 và k_soft = 1,0 trên 4 seed tuning, trễ 0,1 s, tốc độ đặt 23 m/s. Cấu hình đạt 4/4 và có CTE rms trung vị thấp nhất theo độ chính xác đầy đủ trong các cấu hình cùng đạt 4/4. Lượt tune đầu dùng bản chưa lọc lệnh lái và còn giới hạn jerk mặc định. Lần 2 sinh lại park và tune sau khi chỉnh cách tiếp cận bãi đỗ, lọc lệnh lái qua nhiều tick và giới hạn jerk theo kết quả tuning. Cả hai lượt tune xảy ra trước eval. Số dưới đây dùng mã cuối. [Nhật ký AV](../../src/av/results/runs.csv)

| Metric trên 4 seed eval ở trễ 0 | Đo được | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms trung vị (m) | 0,248 | ≤ 0,30 | Có |
| Jerk_max_settled trung vị (m/s³) | 4,361 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất, trung vị (m/s²) | 1,100 | ≤ 3,0 | Có |
| Thời gian tới đích trung vị (s) | 51,400 | | |

| Trễ (s) | Hoàn thành | Tiến độ trung vị | CTE rms trung vị (m) |
|---|---:|---:|---:|
| 0,1 | 4/4 | 100% | 0,248 |
| 0,2 | 0/4 | 28,78% | 0,960 |
| 0,3 | 0/4 | 15,54% | 0,936 |

Ở tốc độ đặt 23 m/s, quãng đi danh nghĩa trong khi chờ lệnh tăng từ 2,3 m ở 0,1 s lên 6,9 m ở 0,3 s. Trễ cộng với bộ lọc lệnh lái làm bước hiệu chỉnh đến muộn. CTE của lượt hỏng ở 0,3 s thấp hơn mức 0,2 s một chút trong khi xe đi được ít đường hơn, nên cần đọc cùng tiến độ.

## 4. Giới hạn

1. TN A dùng đường trống và một hình dạng đường, quét ba tốc độ đặt 15–30 m/s. Ngưỡng trễ có thể đổi theo bán kính và độ gắt vào cua.
2. TN B có bốn seed eval trong cùng một họ giao thông. CTE đo đến tâm làn gần nhất, nên một phần CTE đến từ đổi làn chủ đích.
3. Mô hình dùng trễ cố định theo bước 0,05 s. Dữ liệu chưa mô tả trễ dao động hoặc đặc tính chấp hành và bám đường của xe thật.

Diffusion planner có thể đề xuất đường đổi làn ít cong hơn, làm đổi sai số và mức trễ mà controller chịu được. Lệnh lái vẫn phải qua hàng đợi, nên đường đề xuất cần được kiểm khả năng bám, độ cong và va chạm. TN A dùng đường tham chiếu theo làn, nên kết quả TN A chỉ đổi nếu đường tham chiếu hoặc cách bám của luật lái cũng đổi.

## 5. Bonus AV

### MPC

Cùng tốc độ đặt 23 m/s trên đường trống:

| Trễ (s) | Pure pursuit | Stanley | MPC | MPC bù trễ |
|---|---:|---:|---:|---:|
| 0,1 | Đích · 0,023 m | Đích · 0,083 m | Đích · 0,014 m | Đích · 0,018 m |
| 0,2 | Đích · 0,023 m | Rời đường · 0,324 m | Rời đường · 0,334 m | Đích · 0,022 m |
| 0,3 | Rời đường · 0,443 m | Rời đường · 0,326 m | Rời đường · 0,350 m | Đích · 0,027 m |

Ở trễ 0,3 s, MPC bù trễ còn tới đích tại tốc độ đặt 15 m/s với CTE rms 0,020 m và tại 30 m/s với 0,030 m. Dự đoán trạng thái từ lệnh đã gửi giúp chọn lệnh mới cho lúc nó tới actuator. Tại 23 m/s và 0,1 s, cả hai bản MPC tới đích. Bản bù có jerk_max_settled 9,442 m/s³, so với 7,201 m/s³ khi không bù. [CSV quét trễ](../../src/av/results/delay_sweep.csv)

![CTE rms theo độ trễ và tốc độ đặt](../../src/av/figures/cte-theo-tre.png)

### Safety filter

Bốn seed eval, tốc độ đặt 23 m/s. CTE và jerk là trung vị.

| Trễ (s) | Hoàn thành tắt → bật | CTE rms (m) tắt → bật | Jerk_max_settled (m/s³) tắt → bật |
|---|---:|---:|---:|
| 0 | 4/4 → 4/4 | 0,248 → 0,369 | 4,361 → 41,527 |
| 0,1 | 4/4 → 4/4 | 0,248 → 0,359 | 4,753 → 42,205 |
| 0,2 | 0/4 → 4/4 | 0,960 → 0,387 | 82,618 → 86,829 |
| 0,3 | 0/4 → 2/4 | 0,936 → 0,785 | 65,336 → 82,077 |

Ở 0,2 s, filter đưa số lượt hoàn thành lên 4/4 và giảm trung vị gia tốc ngang lớn nhất từ 22,854 xuống 3,189 m/s², với jerk cao hơn 4,211 m/s³. Ở 0 s, filter có hai bước kích phanh trên bốn lượt, jerk trung vị tăng 37,166 m/s³ và số lượt hoàn thành giữ ở 4/4. Lệnh phanh theo TTC có thể đổi đột ngột. Kẹp lệnh theo vận tốc hiện tại cũng có thể dẫn đến gia tốc thực vượt 3,0 m/s² khi có trễ. [CSV đánh giá](../../src/av/results/eval.csv)

## Ghi nhận hỗ trợ

Dùng Codex để triển khai TODO và bonus, ghi giả thuyết ban đầu, chạy và kiểm tra thí nghiệm, vẽ biểu đồ và soạn báo cáo.

# Nhánh phụ: Robot

## 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trước | Kết quả và đối chiếu |
|---|---|---|
| A | Ở 0,6 m/s, tôi dự đoán A* làm mượt với look-ahead 0,3 m cho nhiều lượt tới đích và ít va chạm, vì cắt các đoạn thẳng dư nhưng vẫn nhìn gần ở góc. | Đúng. Ở 0,6 m/s và 0,3 m, A* làm mượt tới đích 5/5, không va chạm và có thời gian trung bình 14,23 s. Các planner khác cũng đạt 5/5 tại cùng look-ahead, nên thời gian là tiêu chí phân hạng cấu hình ở đây. |
| B | Ở 0,6 m/s, tôi dự đoán hành lang càng hẹp thì look-ahead lớn càng làm giảm số lượt tới đích, vì robot hướng vào dây cung cắt phía trong góc. | Đúng. Với look-ahead 0,6 m tại 0,6 m/s, số lượt tới đích tăng từ 0/5 ở W = 0,6 m lên 5/5 ở W = 0,8 m. |

## 1. Tay máy và lưới chiếm chỗ

- Với l1 = 0,4 m, l2 = 0,3 m, vành với tới là 0,1 ≤ r ≤ 0,7 m. Đếm trên 200 điểm của lượt kiểm thử cho 117 điểm kỳ vọng. IK giải được 117/200 và sai số FK lớn nhất là 3,775 × 10⁻¹⁶ m.
- Tại điểm (0,5 m, 0,2 m), cos(q2) = (0,5² + 0,2² − 0,4² − 0,3²)/(2 × 0,4 × 0,3) = 1/6. Hai cặp (q1, q2) xấp xỉ (−0,201, 1,403) và (0,962, −1,403) rad.
- Lưới 0,05 m với bán kính phồng 0,25 m cho bán kính 5 ô. Đếm các cặp số nguyên i² + j² ≤ 25 theo i từ −5 đến 5 cho 1 + 7 + 9 + 9 + 9 + 11 + 9 + 9 + 9 + 7 + 1 = 81 ô, tính cả ô gốc.

## 2. Planner và điều khiển (TN A)

Seed tuning, tốc độ đặt 0,6 m/s. Mỗi ô ghi số lượt tới đích, số lượt va chạm và thời gian trung bình của các lượt tới đích.

| Planner | l_d = 0,3 m | l_d = 0,6 m | l_d = 1,0 m | Lập kế hoạch trung vị (ms) | Độ cong cực đại trung vị (1/m) |
|---|---:|---:|---:|---:|---:|
| A* | 5/5 · 0 · 14,80 s | 5/5 · 0 · 14,97 s | 2/5 · 3 · 15,60 s | 17,506 | 13,877 |
| A* làm mượt | 5/5 · 0 · 14,23 s | 5/5 · 0 · 14,68 s | 3/5 · 2 · 15,07 s | 22,101 | 4,483 |
| RRT* | 5/5 · 0 · 14,37 s | 5/5 · 0 · 14,80 s | 3/5 · 2 · 15,15 s | 191,718 | 7,673 |
| RRT* làm mượt | 5/5 · 0 · 14,27 s | 5/5 · 0 · 14,72 s | 4/5 · 1 · 15,50 s | 189,485 | 8,863 |

- Cấu hình chọn trên tuning là A* làm mượt, l_d = 0,3 m. Tại 0,6 m/s trên 5 seed eval, kết quả là **5/5**, thời gian trung bình **11,740 s**, CTE rms trung vị **0,030 m**, khoảng hở nhỏ nhất **0,049 m**.
- Trên cùng năm bản đồ tuning tại 0,6 m/s và l_d = 0,3 m, A* chưa làm mượt có thời gian lập kế hoạch trung vị 17,506 ms, với 3.482 ô mở rộng trung vị. RRT* chưa làm mượt dùng 191,718 ms với 957 nút trung vị. Một ô mở rộng và một nút cây có chi phí khác nhau. RRT* còn kiểm tra các đoạn nối và đổi cha.
- Với seed 13903477175679949789, A* chưa làm mượt, l_d = 1,0 m và 0,6 m/s, khoảng hở là −0,010 m khi va chạm và độ cong cực đại của đường là 14,203 1/m. Bán kính cục bộ tương ứng khoảng 1/14,203 = 0,070 m. Nếu chạy ở 0,6 m/s dọc theo cung đó thì cần khoảng 8,52 rad/s, vượt giới hạn 2,0 rad/s. Lượt này có thể đã cắt góc khi điểm ngắm vượt qua đỉnh ngoặt. Số đo xác nhận va chạm, còn cơ chế là diễn giải hình học.

## 3. Khoảng nhìn trước và bề rộng hành lang (TN B)

Tâm hành lang, tốc độ đặt 0,6 m/s. Các ô là số lượt tới đích trên 5 seed tuning, cột cuối là lượt tới đích trên 5 seed eval.

| W (m) / l_d (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | l_d chọn (m) | Eval |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- Trên lưới đã đo, quy tắc gần đúng cho 5/5 là l_d ≤ W − 0,2 m tại 0,6 m/s. Chẳng hạn W = 1,0 m đạt 5/5 ở l_d = 0,8 m và 0/5 ở 1,0 m. Cấu hình chọn tăng đến 1,2 m rồi giữ nguyên khi W tăng từ 1,4 lên 1,6 m, vì quy tắc ưu tiên số lượt tới đích rồi tối thiểu hóa thời gian trung bình.
- Với bán kính robot 0,2 m, ở W = 0,6 m tâm robot chỉ có 0,6/2 − 0,2 = 0,1 m để lệch khỏi tâm hành lang phía tường. Với góc vuông lý tưởng, nếu đoạn thẳng tới điểm ngắm nối hai điểm cách đỉnh cùng một khoảng thì trung điểm dây cung cách mỗi nhánh tâm l_d/(2√2). Tại l_d = 0,6 m, con số minh họa là 0,212 m, lớn hơn 0,1 m. Robot đi theo cung và góc thực thay đổi, nên phép tính giải thích nguy cơ cắt góc mà chỉ cho ước lượng.
- Góc gắt hoặc chuỗi hai góc liền nhau có thể làm ranh giới đổi. Có thể giữ W, l_d và tốc độ cố định, tăng dải góc ngoặt trên các seed tuning mới rồi so tỉ lệ tới đích và khoảng hở nhỏ nhất.

## 4. Giới hạn của kết luận Robot

1. Ranh giới được ước lượng trên bước lưới 0,2 m với 5 phòng mỗi ô và tốc độ đặt 0,6 m/s.
2. Mô phỏng unicycle 2D chạy 20 Hz, chưa có trượt bánh hay động lực học chấp hành.
3. TN A dùng bản đồ đã biết. Số đo đó chưa bao gồm lỗi định vị và nhiễu khi tự dựng bản đồ.

Một diffusion planner có thể đề xuất đường đi giữa hành lang với độ cong thấp hơn, làm đổi số lượt va chạm trong TN A. Nếu TN B vẫn dùng cùng đường tâm, tốc độ và pure pursuit, đổi phương pháp sinh đường ở TN A sẽ không làm đổi số đo TN B. Với đường mới, cần kiểm tra khoảng hở và chạy lại cùng controller theo cùng điều kiện.

## Ghi nhận hỗ trợ của nhánh Robot

Dùng Codex để triển khai TODO, ghi giả thuyết ban đầu, chạy và kiểm tra thí nghiệm, tổng hợp bảng và soạn phân tích.

## So sánh CTE giữa hai nhánh

Trên đường trống AV ở tốc độ đặt 23 m/s, Stanley tăng CTE rms từ 0,083 m tại trễ 0,1 s lên 0,324 m tại 0,2 s và rời đường. Pure pursuit tại cùng tốc độ và hai mức trễ vẫn tới đích, CTE rms đều xấp xỉ 0,023 m. Với Robot chạy tâm hành lang tại v_ref = 0,6 m/s, W = 0,8 m, tăng look-ahead từ 0,4 lên 0,6 m làm CTE rms trung vị tăng từ 0,029 lên 0,054 m, cả hai đạt 5/5. Giữ look-ahead 0,6 m và thu hẹp W từ 0,8 xuống 0,6 m thì CTE rms trung vị giảm từ 0,054 xuống 0,022 m, nhưng 5/5 lượt đều va chạm và dừng sớm, với khoảng hở nhỏ nhất giảm từ 0,046 xuống −0,013 m. Khi tăng W từ 0,8 lên 1,2 m ở cùng look-ahead và tốc độ, hai cấu hình đều tới đích 5/5 và có cùng CTE rms trung vị 0,054 m. Trễ làm AV lái theo trạng thái cũ, còn Robot bị giới hạn bởi khoảng trống để đi qua góc khi điểm ngắm xa. Hai thí nghiệm dùng đường tham chiếu khác nhau và các lượt hỏng kết thúc sớm, nên mỗi CTE được đọc cùng điều kiện và trạng thái hoàn thành.
