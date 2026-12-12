# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên: **Lê Viết Khoa**
- MSSV: **2A202603737**
- Repo: https://github.com/khoa-asta/K5-L3-DAY26-LeVietKhoa-2A202603737-VLMVLA-ROBOT
- Nhánh thực hiện: Robot; phần bắt buộc A, B, C/C2 và E.

Tất cả kết quả dưới đây là **mô phỏng**: thế giới 2D bằng NumPy và tay Franka Panda 3D trong MuJoCo. Policy là bộ sinh chunk có nhiễu và lỗi bơm vào; detector dùng ngưỡng màu và depth; người tiếp quản là expert script. Không huấn luyện hay đánh giá một VLA thật trong phần bắt buộc.

Nguồn số liệu là [results.json](../../src/robot/results.json), các [CSV thí nghiệm](../../src/robot/results/) và [nhật ký chạy](../../src/robot/results/runs.csv). Cả bốn thí nghiệm được chạy lần đầu với cùng `solution_sha = 4d84109f14a2`. Dự đoán được lưu trước thí nghiệm tương ứng. Cấu hình A/B/C được chọn tự động trên 5 seed tuning sinh từ MSSV theo quy tắc của đề, rồi đánh giá trên 5 seed eval riêng; không chọn lại cấu hình từ eval.

Runtime sử dụng chunk 8 bước; trong 2D mỗi bước là 20 ms. Khi bất định K mẫu vượt τ hoặc guard từ chối, quyền chuyển sang expert. Guard chỉ nhận vật cản cảm nhận; ground truth phục vụ simulator, expert và chấm trạng thái. Các số `min_clearance` của 2D tính theo điểm đã ghi, không thay thế kiểm va chạm theo đoạn quét. Đơn vị 2D là workspace, được đề quy ước gần với mét; các khoảng cách tay Panda dùng mét vật lý trong simulator.

## 0. Dự đoán so với kết quả

Nội dung dự đoán được chép nguyên văn từ `results.json`, giữ nguyên bản không dấu đã nhập trước khi xem số.

| TN | Dự đoán | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Khi ha tau, takeover co the tang vi nhieu chunk vuot nguong bat dong, doi lai so va cham co the giam. | Tuning, margin 0.025: giảm τ từ ∞ xuống 0.01 làm takeover/lần tăng từ 1.0 lên 1.4; va chạm vẫn 0/5. | Đúng về chi phí takeover ở ngưỡng thấp nhất; chưa xác nhận giảm va chạm. | Guard đã chặn các lỗi gây vi phạm trên 5 seed này; siết bất định thêm không tạo cải thiện va chạm quan sát được. |
| B | Khi tang margin guard, va cham co the giam nhung takeover co the tang vi nhieu chunk gan vat can bi tu choi. | Tuning, τ = ∞: tăng margin từ 0 lên 0.08 làm takeover/lần tăng 1.0 → 2.0, nhưng va chạm vẫn 0/5. | Đúng về tăng can thiệp; chưa xác nhận giảm số va chạm. | Biên lớn chặn thêm các chunk gần vật cản; tập tuning chưa có va chạm ở margin 0 để thể hiện mức giảm. |
| C | Guard than tay co the giam va cham voi cot hon guard diem vi no tinh ca ban kinh than tay va do ho an toan. | Tuning, τ = ∞: point_guard và body_guard đều va chạm 0/5; nhấc thành công lần lượt 1/5 và 2/5. | Chưa xác nhận ưu thế giảm va chạm giữa hai guard trên tập này. | Body guard có vùng cấm rộng hơn và khoảng hở TCP lớn hơn, nhưng số va chạm đo được bằng nhau; không thể kết luận hơn về metric va chạm từ 5 seed này. |
| E | Khi dich bi doi trong takeover, replan co the den dich nhieu hon resume vi robot cap nhat lai muc tieu. | Eval, τ = 0.02, margin 0.05, expert, đích dời: cả hai tới đích 5/5. Replan dùng 1.6 takeover/lần và 21.6 bước/lượt; resume dùng 2.2 và 52.8. | Không thể hiện chênh lệch tới đích; replan có lợi về can thiệp và số bước. | Expert vẫn đưa resume tới đích thật trong các lần can thiệp; belief cũ làm quá trình giữa các lần can thiệp kém hiệu quả. |

Đây là đánh giá dự đoán theo số liệu đã thu được, không sửa lại dự đoán sau thí nghiệm.

## 1. Độ bất định và biên guard — TN A, B

### 1.1. TN A: quét ngưỡng bất định

Seed tuning, 5 lượt mỗi cấu hình; guard bật, margin 0.025, tỉ lệ lỗi 0.3. Mỗi ô ghi **tới đích / va chạm, takeover/lần**.

| τ | ∞ (tắt) | 0.05 | 0.02 | 0.01 |
|---|---|---|---|---|
| TN A | 5/5 / 0/5, 1.0 | 5/5 / 0/5, 1.0 | 5/5 / 0/5, 1.0 | 5/5 / 0/5, 1.4 |

Quy tắc `experiments.choose` ưu tiên tỷ lệ tới đích, rồi ít va chạm, rồi ít takeover/lần, cuối cùng giá trị cấu hình nhỏ nhất. τ = 0.02, 0.05 và ∞ hòa nhau ở ba tiêu chí đầu; τ = 0.02 được chọn theo bước phá hòa cuối. Không chọn τ = 0.01 vì takeover/lần là 1.4 thay vì 1.0 mà không tăng số lượt tới đích hay giảm va chạm trên tuning.

- τ được chọn: **0.02**. Trên 5 seed eval: tới đích **5/5**, va chạm **0/5**, takeover/lần **0.4**, `min_clearance` nhỏ nhất **0.003894**.

Trên tuning, giảm τ từ 0.02 xuống 0.01 tăng takeover/lần 0.4, tức 40%, còn số va chạm vẫn 0/5. Đó là chi phí can thiệp bổ sung chưa tạo lợi ích va chạm quan sát được trên tập nhỏ này. Với τ = 0.02 ở eval, cả 0.4 takeover/lần đến từ bất định; guard có 0.0 trigger/lần, và lỗi lọt vào phần policy/repair là 0.0/lượt.

### 1.2. TN B: quét biên an toàn

Seed tuning, 5 lượt mỗi cấu hình; τ = ∞, tỉ lệ lỗi 0.3, không sửa chunk. Mỗi ô ghi **tới đích / va chạm, takeover/lần**.

| Biên | 0 | 0.025 | 0.05 | 0.08 |
|---|---|---|---|---|
| TN B | 5/5 / 0/5, 1.0 | 5/5 / 0/5, 1.0 | 5/5 / 0/5, 1.4 | 5/5 / 0/5, 2.0 |

- Biên được chọn: **0.0**. Trên 5 seed eval: tới đích **5/5**, va chạm **0/5**, takeover/lần **0.0**; lỗi lọt `faults_run_mean` **0.4/lượt**, số bước trung bình **17.6**, `min_clearance` nhỏ nhất **0.003894**.

Margin 0 và 0.025 hòa nhau về thành công, va chạm và takeover trên tuning; quy tắc phá hòa chọn 0.0. Đây là cấu hình được chọn cho tập seed này theo mục tiêu của đề, không phải bằng chứng margin 0 an toàn cho robot thật.

Trên tuning, tăng biên 0 → 0.08 làm takeover/lần tăng 1.0 → 2.0; khoảng hở nhỏ nhất tại các điểm đã ghi tăng 0.015617 → 0.055550. Với 5/5 tới đích và 0/5 va chạm ở cả hai cấu hình, thay đổi quan sát được là tăng khoảng hở và tăng chi phí can thiệp, chưa phải giảm số va chạm.

### 1.3. Vì sao guard một mình khác guard + τ?

Guard kiểm các vi phạm cụ thể: hợp đồng dữ liệu, độ dài bước, workspace, tuổi quan sát và khoảng cách đoạn tới vật cản cảm nhận. Cổng τ kiểm mức bất đồng giữa các waypoint tích lũy của K mẫu. Lỗi drift có thể tạo mẫu bất đồng trước khi proposal vi phạm guard; lỗi spike đồng thuận giữa các mẫu có thể có u thấp nhưng vẫn bị guard bắt do bước quá dài. Vì vậy hai cổng có phạm vi phát hiện khác nhau.

Ở tuning cùng margin 0.025, A với τ = ∞ có trung bình 0.0 trigger bất định và 1.0 trigger guard/lượt; τ = 0.02 có 0.4 trigger bất định và 0.6 trigger guard/lượt. Tổng takeover vẫn 1.0/lượt, nhưng lý do ghi nhận thay đổi vì bất định có ưu tiên khi cả hai cổng cùng yêu cầu can thiệp.

Ở eval, cấu hình A được chọn có lỗi lọt 0.0/lượt và 0.4 takeover/lần, trong khi cấu hình B được chọn có lỗi lọt 0.4/lượt và 0.0 takeover/lần; cả hai tới đích 5/5, va chạm 0/5. Hai cấu hình này khác cả τ và margin (A: 0.02/0.025; B: ∞/0.0), nên không quy toàn bộ chênh lệch eval chỉ cho τ. Nhãn lỗi lọt cũng không đồng nghĩa một lượt đã va chạm: một proposal có lỗi bơm vào vẫn có thể hoàn thành nhiệm vụ.

## 2. Tay Panda — TN C và C2

### 2.1. So sánh thiết kế guard

Seed tuning, 5 lượt mỗi thiết kế, margin 0.025, tỉ lệ lỗi 0.3. Các thiết kế `no_guard`, `point_guard`, `body_guard` dùng τ = ∞; `body_guard_tau` dùng τ = 0.02. Thành công của tay máy được gọi là **nhấc khối**, không phải tới đích 2D.

| Thiết kế | Nhấc thành công | Va chạm | Dropped | Takeover/lần | Lỗi lọt/lượt | `min_clearance` nhỏ nhất (m) |
|---|---|---|---|---:|---:|---:|
| no_guard | 0/5 | 3/5 | 2/5 | 0.0 | 5.2 | 0.067700 |
| point_guard | 1/5 | 0/5 | 4/5 | 15.0 | 3.2 | 0.094996 |
| body_guard | 2/5 | 0/5 | 3/5 | 15.2 | 2.8 | 0.096461 |
| body_guard_tau | 5/5 | 0/5 | 0/5 | 15.8 | 0.0 | 0.096461 |

Thiết kế được chọn trên tuning là **body_guard_tau** do nhấc thành công 5/5. Trên 5 seed eval, thiết kế này nhấc **5/5**, va chạm **0/5**, takeover/lần **16.8**, lỗi lọt **0.0/lượt**, số bước trung bình **304.0** và `min_clearance` nhỏ nhất **0.089671 m**. Trung bình trigger bất định là 9.8/lượt, trigger guard là 7.0/lượt.

Ở tuning, thêm τ = 0.02 vào body guard tăng takeover/lần 15.2 → 15.8 nhưng tăng nhấc thành công 2/5 → 5/5 và giảm lỗi lọt 2.8 → 0.0/lượt. Chặn va chạm không đủ để bảo đảm nắm và nhấc đúng khối: các lượt `dropped` vẫn là thất bại nhiệm vụ dù collision = false. Trong kết quả C, các trạng thái không thành công còn gồm `dropped`, nên không diễn giải `timeout = 0` là tất cả lượt đã thành công.

### 2.2. Vì sao cần tính thân tay?

Guard kiểm trong mặt phẳng bàn khi đoạn đi thấp hơn đỉnh cột. Với khoảng cách ngắn nhất từ đường TCP tới tâm cột là d, bán kính cột cảm nhận là r̂, biên m và bán kính tay h, điều kiện từ chối là:

$$d\le\hat r+h+m.$$

Point guard dùng h = 0; body guard dùng h = 0.05 m. Ví dụ nếu dùng bán kính danh định 0.03 m và m = 0.025 m, hai ngưỡng tương ứng là 0.055 m và 0.105 m: đường TCP cách tâm 0.08 m được point guard chấp nhận nhưng bị body guard chặn. Đây là phép tính hình học minh họa từ hằng số của mô hình; runtime thực tế dùng r̂ ước lượng từ ảnh.

Trên tuning của bài này, `min_clearance` nhỏ nhất tăng từ 0.094996 m ở point guard lên 0.096461 m ở body guard, khoảng 1.465 mm; nhấc thành công tăng 1/5 → 2/5, nhưng va chạm đều 0/5. Vì vậy dữ liệu hỗ trợ sự khác biệt về khoảng hở và hoàn thành nhiệm vụ, chưa chứng minh body guard giảm số va chạm hơn point guard trên 5 seed đã đo.

Metric clearance tay máy là khoảng cách TCP tới bề mặt cột thật trong mặt phẳng bàn khi TCP thấp, không phải khoảng cách nhỏ nhất của toàn bộ hình học robot. `no_guard` có clearance dương nhưng vẫn có 3 va chạm vì simulator còn kiểm tiếp xúc giữa các hình học robot và cột. Body guard với bán kính h cố định cũng chỉ là xấp xỉ hình dạng tay, không phải chứng minh an toàn cho mọi link.

### 2.3. C2: khối dời 4 cm khi tạm dừng

Seed eval, 5 lượt mỗi chế độ; τ = 0.02, guard thân bật, margin 0.025, khối dời 4 cm trong lần pause theo scaffold.

| Hand-back | Nhấc thành công | Va chạm | Dropped | Takeover/lần | Số bước/lượt |
|---|---|---|---|---:|---:|
| resume | 0/5 | 0/5 | 5/5 | 16.6 | 319.0 |
| replan | 5/5 | 0/5 | 0/5 | 23.4 | 445.4 |

Trong điều kiện C2 eval này, replan tăng nhấc thành công 0/5 → 5/5 nhưng cần thêm 6.8 takeover/lần và 126.4 bước/lượt so với resume. Resume tiếp tục kế hoạch nắm cũ nên không nhấc được khối đã dời, dù không va chạm. Replan quan sát lại và tạo kế hoạch nắm mới; chi phí tăng do vừa lập lại đường vừa có thể phải xử lý che khuất và đi vòng.

Cụ thể, replan quan sát/lập lại thành công 5/5 lượt eval; 4/5 cần lùi về home để tìm lại khối bị tay che, 1/5 cần đi vòng phía trên cột; đường cuối được ghi `replan_path_hits_post = false` ở cả 5 lượt. Các nhánh backoff/detour này là chức năng có sẵn của `arm_bridge.py`, không phải một mô hình học mới do người làm lab huấn luyện.

### 2.4. Giới hạn cảm biến

Cột được phát hiện ở 5/5 lượt eval của cấu hình C được chọn; sai số vị trí khối ban đầu trung bình khoảng **0.138568 cm**. Tuy nhiên đây là RGB-D render sạch, detector dựa trên màu, không phải detector học được trong ảnh thực.

Bán kính cột là ước lượng từ depth và có sai lệch phối cảnh; tài liệu minh họa của đề nêu khoảng 4.2 cm cảm nhận so với 3.0 cm thật. Con số 4.2 cm này là ví dụ tài liệu, không phải số bán kính đã được đo lại cho mọi seed của bài. Biên an toàn phải bù sai số cảm biến; việc C2 có 4/5 lượt cần backoff cho thấy ngay trong mô phỏng, che khuất vẫn có thể làm quan sát ban đầu khi replan thất bại.

## 3. Trao quyền và dữ liệu — TN E

Trên **5 seed eval**, τ = 0.02, margin = 0.05, operator = expert. Khi `move = có`, đích 2D bị dời theo cơ chế của đề trong takeover đầu; đối chứng giữ đích cố định. `Lỗi/lượt` là `faults_run_mean`, `Số bước` gồm cả bước hold.

| handback | Đích dời | Operator | Tới đích | Va chạm | Takeover/lần | Lỗi/lượt | Số bước | Đoạn takeover/lượt |
|---|---|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 0/5 | 1.6 | 0.0 | 17.6 | 1.6 |
| replan | có | expert | 5/5 | 0/5 | 1.6 | 0.0 | 21.6 | 1.6 |
| resume | có | expert | 5/5 | 0/5 | 2.2 | 1.4 | 52.8 | 1.4 |

Với đích dời ở eval, replan và resume đều tới đích 5/5 và va chạm 0/5. Replan giảm takeover/lần từ 2.2 xuống 1.6 (giảm 0.6, khoảng 27.3%), giảm số bước 52.8 → 21.6 (giảm 31.2, khoảng 59.1%) và giảm lỗi lọt 1.4 → 0.0/lượt. Vì vậy lợi ích quan sát được là hiệu quả thực thi và số can thiệp, không phải tăng tỷ lệ tới đích trong TN E này. Kết quả khác C2, nơi việc tiếp tục kế hoạch nắm khối cũ làm resume nhấc thất bại 5/5.

Đối chứng replan/đích không dời có 17.6 bước/lượt; khi đích dời, replan cần 21.6 bước/lượt, tăng 4.0 bước nhưng takeover/lần vẫn 1.6 và lỗi lọt vẫn 0.0. So sánh này tách chi phí phải tới vị trí đích mới khỏi việc giữ belief cũ của resume.

### 3.1. Cơ chế và chi phí hold

Resume giữ belief đích cũ, nên sau takeover policy có thể tiếp tục kế hoạch không hướng về đích thật. Expert của scaffold được cung cấp đích thật, nên các lần takeover sau vẫn có thể đưa robot tới đích; điều này giải thích vì sao resume ở E vẫn thành công 5/5 nhưng dùng 52.8 bước/lượt và 2.2 takeover/lần.

Replan gọi `ep.observe_goal()`, xóa tham chiếu chunk cũ dùng cho ACC và giữ yên `HOLD_STEPS = 2` bước. Với tick 20 ms, mỗi hand-back replan trả giá 40 ms thời gian mô phỏng. Ở điều kiện replan/đích dời eval, trung bình có 1.2 hand-back/lượt, tương ứng **2.4 bước hold/lượt**, tức 48 ms mô phỏng; đây là một phần trong tổng 21.6 bước/lượt, không phải độ trễ suy luận VLA đo trên phần cứng thật.

### 3.2. Đoạn takeover và dữ liệu kiểu LeRobot

Ở eval, số đoạn takeover trung bình là 1.6/lượt cho cả hai điều kiện replan và 1.4/lượt cho resume/đích dời. Số đoạn khác số takeover: `takeovers` đếm chu kỳ expert, còn một đoạn gom các bước takeover/repair liên tục. Resume có thể có nhiều chu kỳ expert liền nhau thành một đoạn; hold của replan tách các đoạn. Do đó không dùng riêng số đoạn thấp hơn để kết luận resume ít can thiệp hơn.

Mỗi frame/bước có thể lưu observation, action, thời điểm, nhãn `authority` và trigger; `takeover_segments` cung cấp các khoảng `[start, end)` để trích dữ liệu can thiệp. Các cột này có thể đưa vào dataset theo kiểu LeRobot, nhưng lab chưa tự tạo hay công bố một dataset LeRobot đầy đủ.

Rủi ro khi học từ dữ liệu này là selection bias: đoạn takeover tập trung vào trạng thái policy khó hoặc bị guard từ chối, không đại diện toàn bộ phân phối vận hành. Ngoài ra expert của mô phỏng đọc ground truth; nếu dùng các action đó để học một policy chỉ có cảm biến nhiễu thì sẽ có chênh lệch thông tin giữa teacher và learner. Cần giữ nhãn nguồn quyền/trigger và phân biệt dữ liệu expert, policy, hold khi chuẩn bị dữ liệu học.

## 4. Giới hạn và hệ quả đối với kết luận

1. **Policy mô phỏng.** Toy VLA là script sinh chunk có nhiễu và fault bơm vào, không hiểu ngôn ngữ và không phải VLA được train trên ảnh thật. Việc body_guard_tau nhấc 5/5 trên eval C chỉ đánh giá bộ giám sát với loại lỗi và nhiệm vụ đã lập trình, không cho phép kết luận một VLA thật có cùng tỷ lệ thành công. K mẫu đồng thuận vẫn có thể cùng sai.
2. **Detector mô phỏng.** Ngưỡng màu và depth trên ảnh render sạch không bao phủ biến đổi ánh sáng, vật liệu hoặc nhiễu camera thật. Kết quả C có cột được thấy 5/5 không chứng minh detector có recall cao ngoài mô phỏng; che khuất và sai lệch bán kính vẫn ảnh hưởng guard và replan. Biên chọn trên dữ liệu 2D cũng không được tự suy thành biên an toàn tối ưu cho tay máy thật.
3. **Operator mô phỏng.** Expert script được cung cấp trạng thái thật và không có sai sót hay thời gian phản ứng như người. Mức 1.6 takeover/lần của replan ở E không phải phép đo tải nhận thức người vận hành; mức thành công 5/5 có thể lạc quan. Ở tay máy, chunk takeover không qua guard của policy, nên không có bảo đảm mọi action expert đều an toàn khi đổi sang môi trường khác.
4. **Độ trễ mô phỏng.** A/B/E dùng độ trễ mặc định bằng 0 bước; chi phí hold được đặt sẵn. Chưa làm bonus G và chưa đo độ trễ suy luận VLA thật. Không thể suy rằng cùng guard sẽ an toàn khi camera, mạng hoặc policy có độ trễ lớn. Các số bước trong báo cáo là tick mô phỏng, không phải thời gian CPU chạy thí nghiệm.

Mỗi cấu hình chỉ có 5 seed tuning và 5 seed eval; 0 va chạm/5 hoặc thành công 5/5 là kết quả trên tập nhỏ, không phải xác suất an toàn tuyệt đối. `min_clearance` có định nghĩa khác nhau giữa 2D và tay máy, nên không so trực tiếp các giá trị này như một metric chung.

## Ghi nhận hỗ trợ

Sử dụng ChatGPT/Codex để kiểm tra cấu hình máy, cài và kiểm tra môi trường Python/MuJoCo, hỗ trợ triển khai TODO 1–10, giải thích công thức và từng dòng code, xử lý vấn đề PowerShell/môi trường ảo, rà soát kết quả và soạn báo cáo này. Các thí nghiệm chính A/B/C/E được chạy từ repository cá nhân; dữ liệu trong báo cáo lấy từ các tệp kết quả do code hiện tại sinh ra, không chỉnh sửa tay kết quả. Phần giải thích cá nhân và khả năng trình bày code cần được người nộp tự đọc, đối chiếu và chịu trách nhiệm theo quy định của Coach.

Tài liệu sử dụng gồm README, RULES, RUBRIC, mẫu báo cáo và docstring/test của chính bài lab. Không thực hiện các bonus D/F/G, sửa chunk hoặc operator có lỗi trong phạm vi báo cáo này.
