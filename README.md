# Ảnh → G-code cho máy vẽ ESP32-S3

<p align="center">
  <img src="assets/may_ve_thuc_te.jpg" alt="Máy vẽ CNC hai trục thực tế: khung nhôm 350 × 350 mm, đầu bút servo, hộp điện chứa ESP32-S3 và driver TB6600" width="520">
</p>

**Video demo và tài liệu:** [Google Drive](https://drive.google.com/drive/folders/1qcvygMbAfRwJZWyDo7XucU_DSysAIUE8?usp=drive_link)
· Đồ án chuyên ngành – Nhóm N09, Khoa Kỹ thuật Máy tính, UIT · GVHD: ThS. Trần Hoàng Lộc

Web chuyển **ảnh đường nét** (tranh nét, chữ viết, sketch đen trắng) thành G-code cho máy vẽ của đồ án, rồi gửi qua Wi-Fi tới ESP32-S3.
Firmware `esp32s3_plotter/` là **chuẩn duy nhất**: mọi lệnh, giới hạn và mô hình thời gian của web đều lấy từ đó (`FW` trong `js/core.js`).

```
index.html, styles.css, js/   web (JS thuần, không framework, không CDN)
esp32s3_plotter/              firmware hiện dùng: MỘT chip ESP32-S3 (N16R8) làm cả mạng lẫn chuyển động
esp32_plotter/, pico_cnc/     firmware cũ 2 chip (ESP32 + Pico), giữ để tham khảo
test/                         script test + kết quả (ảnh test ở ../Anh_test)
```

## Kiến trúc: hai lõi của ESP32-S3

Bản cũ dùng hai chip: ESP32 lo Wi-Fi/web, Pico lo G-code và phát xung, nối với nhau qua UART 115200 (gửi 1 dòng, chờ `ok`).
Bản ESP32-S3 giữ nguyên nguyên tắc **"mạng không bao giờ chen vào vòng phát xung"**, nhưng tách bằng **hai lõi** thay vì hai chip:

| | Lõi 0 | Lõi 1 |
|---|---|---|
| Chạy gì | Wi-Fi SoftAP, web server, WebSocket, đọc job, servo bút, USB serial | **Chỉ** `motionTask`: parser G-code, Bresenham, gia tốc hình thang |
| Ghi chú | Wi-Fi được khởi tạo trong task ghim lõi 0 nên ngắt Wi-Fi nằm ở lõi 0 | Không task nào khác chạy cùng; watchdog lõi 1 được tắt vì một nét có thể chạy liên tục cả phút |

| Thành phần | Bản cũ (ESP32 + Pico) | Bản ESP32-S3 |
|---|---|---|
| Liên lạc mạng ↔ chuyển động | UART 115200, gửi 1 dòng rồi chờ `ok` | Hàng đợi FreeRTOS 32 dòng, lõi 1 lấy dòng kế tiếp ngay khi xong dòng trước |
| Lưu job | File trên SPIFFS (flash) | **PSRAM**, tối đa 4 MB (không có PSRAM: 64 KB RAM trong) |
| STOP | Pico kiểm tra mỗi 256 bước | Kiểm tra **mỗi bước**; mỗi lần STOP tăng "thế hệ", dòng xếp hàng trước đó bị bỏ |
| Vị trí bút trên web | Cập nhật sau mỗi dòng (từ câu `ok X Y`) | Đọc thẳng bộ đếm bước, cập nhật cả giữa một dòng |
| Servo | PWM phần cứng RP2040, slew trên core 1 của Pico | LEDC 50 Hz 14 bit, slew trong task ở lõi 0 — cùng mô hình 552 ms |

Job để trong PSRAM chứ không trong flash, vì đọc/ghi flash làm tạm dừng bộ nhớ đệm của **cả hai** lõi, xung bước sẽ khựng.
Parser G-code, `moveTo`, `arcInterpolate`, thông số máy và servo giữ **y hệt** `pico_cnc.ino`, nên toàn bộ phần web (kiểm tra G-code, ước lượng thời gian) dùng tiếp không cần sửa.
Đường dẫn HTTP, mã trả về và JSON WebSocket giữ nguyên như `esp32_plotter.ino`, cộng thêm phần tiếp tục job:

- `POST /resume`: vẽ tiếp job vừa bị STOP. Trả `200 ok`, hoặc `409` khi không có job dừng dở hay máy đang bận.
- JSON WebSocket có thêm trường `"resume": true|false`, cho biết lúc này có tiếp tục được không.

## Phần cứng và nạp firmware

| Tín hiệu | ESP32-S3 | (Pico cũ) |
|---|---|---|
| X STEP / DIR | GPIO4 / GPIO5 | GP2 / GP3 |
| Y STEP / DIR | GPIO6 / GPIO7 | GP4 / GP5 |
| EN (mức thấp = bật motor) | GPIO15 | GP6 |
| Spindle (không dùng cho bút) | GPIO16 | GP7 |
| Servo bút (PWM 50 Hz) | GPIO17 | GP8 |

- X_STEP/X_DIR nối 2 driver (trục X 2 động cơ), EN nối cả 3 driver. Các chân này được đặt dòng ra mạnh nhất vì kéo trực tiếp LED opto của driver.
- Mức logic 3,3 V như Pico. Servo cấp nguồn 5 V riêng, **GND chung** với nguồn động cơ.
- Các chân đã tránh: strapping (0/3/45/46), USB (19/20), flash (26–32), PSRAM octal (33–37), UART0 (43/44), LED RGB (38/48).

Nạp bằng Arduino IDE, core **arduino-esp32 2.x hoặc 3.x**, thư viện **ESPAsyncWebServer** + **AsyncTCP**:

1. Chép `esp32s3_plotter/secrets.example.h` thành `secrets.h` và đặt mật khẩu Wi-Fi (8–63 ký tự). `secrets.h` nằm trong `.gitignore`. Thiếu file này thì biên dịch báo `#error`.
2. **Giữ file `esp32s3_plotter/build_opt.h`** cạnh file `.ino`. Core esp32 tự đọc file này và dồn mọi task mạng (web server `async_tcp`, sự kiện Wi-Fi, `setup()`) về lõi 0. Thiếu file này, `async_tcp` có thể nằm ở lõi 1, bị `motionTask` chiếm suốt một nét dài, rồi watchdog 5 s reset chip giữa job (log: `task_wdt: - async_tcp (CPU 1)`). Lúc khởi động Serial phải in `[S3] async_tcp: core 0 OK`.
3. Board **ESP32S3 Dev Module**, Flash Size **16MB**, PSRAM **OPI PSRAM** (N16R8 = PSRAM 8 MB octal). Chọn sai PSRAM thì firmware vẫn chạy nhưng in cảnh báo và giới hạn job 64 KB.
4. Cắm cổng USB native mà muốn xem log thì bật **USB CDC On Boot: Enabled**. Có thể gõ G-code trực tiếp trong Serial Monitor (115200) để debug; `STOP` chạy ngay.
5. **Giữ file `esp32s3_plotter/web_assets.h`**: web chính (index.html, styles.css, js/) nén gzip (~42 KB) để ESP32-S3 phục vụ tại `http://192.168.4.1/`. File này do `node tools/build-web.js` sinh ra, không sửa tay. **Mỗi lần sửa web chính: chạy `node tools/build-web.js` rồi nạp lại firmware.** `node test/run-tests.js` báo FAIL nếu quên đóng gói lại.

## Cách dùng

1. Điện thoại hoặc laptop bắt Wi-Fi `MayVe_ESP32` của máy vẽ.
2. Mở web bằng một trong ba cách:
   - **`http://192.168.4.1`** (điện thoại hay laptop, không cần cài gì): web chính **đầy đủ tính năng** do ESP32-S3 phục vụ. Trang tự điền địa chỉ máy và tự **Kết nối**. Trên màn hình điện thoại, phần ảnh → xem trước → gửi nằm trên, thông số nằm cuối trang.
   - **`http://192.168.4.1/lite`**: web gọn (jog, upload file `.gcode`, khổ giấy, STOP / Tiếp tục / Về Home) — dự phòng, nhẹ hơn.
   - Mở trực tiếp `index.html` trên laptop (bản trong thư mục dự án, có thể mới hơn bản trong firmware).
   - Khi đang sửa code web, chạy `node tools/dev-server.js` rồi mở `http://localhost:5173`: trang **tự tải lại** mỗi khi `index.html`, `styles.css` hay `js/` thay đổi, khỏi bấm F5. Server chỉ nghe trên máy này; web vẫn điều khiển ESP32-S3 bình thường.
   - Thông số đã lưu gắn với cách mở trang: mở bằng `file://` và bằng `http://localhost` là hai bộ thông số riêng.
3. Chọn ảnh → chỉnh ngưỡng nếu cần → xem trước → **Gửi lên máy**.
4. Nút **Kết nối** mở WebSocket `/ws` để theo dõi vị trí bút trực tiếp.
5. Các nút điều khiển:
   - Jog: gửi `G91 G1 X.. Y.. F..` rồi `G90`.
   - Home: `G28`. Máy về gốc logic (0,0) chứ không có công tắc hành trình.
   - Set Zero: `G92 X0 Y0`.
   - Nhấc/Hạ bút.
   - Tắt motor: `M18`. Trục quay tự do để đẩy tay, mất vị trí. **Firmware không tự bật lại motor khi nhận lệnh di chuyển**: phải gửi `M17` (ô lệnh trực tiếp) trước khi jog hay vẽ, rồi Set Zero lại.
   - STOP: kiểm tra phản hồi của ESP32. Nếu không gửi được (lỗi HTTP hoặc quá 2 s không trả lời), web hiện thanh đỏ **"CHƯA DỪNG ĐƯỢC"** và tự gửi lại mỗi 1 s cho tới khi ESP32 xác nhận.
   - **Mẫu hiệu chuẩn**: sinh G-code đo máy, không cần ảnh (xem bên dưới).
   - **Khung A4 (setup)**: sinh G-code vẽ lên mặt bàn 2 khung A4 (xem [Khổ giấy A4](#khổ-giấy-a4)).
   - **Khổ giấy** (mục "Kích thước & vùng vẽ"): *Tùy chỉnh / A4 dọc / A4 ngang*. Chọn A4 thì vùng vẽ = tờ giấy, và tờ giấy hiện trên khung xem trước.
   - **Gửi file .gcode có sẵn**: mở file làm sẵn (Inkscape, CAM…). File được mô phỏng từng dòng theo parser của firmware, có xem trước và ước lượng thời gian (kể cả cung `G2`/`G3` I/J và `G4`), rồi gửi **nguyên văn** nếu hợp lệ. Nếu có lỗi, web liệt kê số dòng và lý do (20 lỗi đầu). Các lỗi bị chặn:
     - `G1X10` (thiếu dấu cách);
     - dòng `X.. Y..` không có `G` (firmware không nhớ G modal);
     - dòng có số thứ tự `N10 …`;
     - `G2`/`G3` dạng `R`;
     - `M3`/`M5`, dòng `Z` đứng một mình, `STOP` nằm trong file;
     - nhiều lệnh trên 1 dòng, dòng > 96 ký tự;
     - điểm ngoài vùng vẽ, kể cả điểm trên cung tròn;
     - file vượt ngưỡng an toàn của web (1000 KB).
   - **Lệnh trực tiếp**: gửi qua `/cmd`, tối đa 191 byte, không tự về Home. Web hiện phản hồi `← 200 ok` hoặc `← 409 Máy đang bận`.

## Quy trình chạy máy thật

1. **Bật nguồn** máy: driver động cơ, ESP32-S3. Khi khởi động, firmware nhấc bút, bật motor và coi vị trí hiện tại là (0,0).
2. **Đưa bút về góc gốc bằng tay.** Đó là góc X nhỏ nhất, Y nhỏ nhất, tức góc dưới-trái trên khung xem trước. Máy không có công tắc hành trình, nên góc này do bạn đặt.
   - Motor được bật ngay khi khởi động nên trục bị khóa. Muốn đẩy tay: gửi `M18` (nút Tắt motor), đẩy xe trượt về góc gốc, rồi gửi **`M17`** để bật lại motor trước khi làm bước 5.
3. **Bắt Wi-Fi** `MayVe_ESP32` trên laptop (mật khẩu trong `esp32s3_plotter/secrets.h`).
4. **Mở web**: mở `index.html` → bấm **Kết nối**. Ô trạng thái phải báo "Đã kết nối" và hiện "Idle".
5. **Set Zero** (`G92 X0 Y0`): lấy vị trí bút hiện tại làm (0,0).
   - Lần đầu chạy, nên jog thử 10 mm theo +X và +Y để chắc chiều trục khớp với khung xem trước. Nếu ngược chiều, sửa `INVERT_X/Y` trong firmware.
   - Sau khi jog thử, đưa bút về góc gốc rồi bấm Set Zero lại.
6. **Gửi file**: chọn ảnh (hoặc bấm **Mẫu hiệu chuẩn**) → kiểm tra khung xanh "G-code hợp lệ" → **Gửi lên máy**.
   - **Dò vùng vẽ trước khi vẽ** (mặc định bật; ô *Dò vùng vẽ trước khi vẽ* ở mục "Tốc độ & file", web nhúng có ô tương tự):
     1. Firmware **nhấc bút cưỡng bức** (lệnh nội bộ `PENCAL`): ghi thẳng góc nhấc cho servo và luôn chờ đủ 552 ms, kể cả khi servo bị lệch (vừa bật nguồn, bị đẩy bằng tay…).
     2. Máy chạy `G0` một vòng quanh **khung bao của hình** (đúng vùng bút sắp đi tới), bút vẫn nhấc. Trên khung xem trước, vòng này là hình chữ nhật chấm đỏ.
     3. Hãy nhìn máy trong lúc dò: nếu vướng kẹp giấy, dây, mép khung… thì bấm **STOP**, dọn vật cản rồi bấm **Tiếp tục** hoặc gửi lại.
     - Vòng dò là các dòng `G0` đặt ở đầu file G-code (file `.gcode` có sẵn được chèn vào đầu, phần còn lại giữ nguyên văn). Thời gian ước tính và "Quãng chạy không" đã tính cả vòng dò.
     - Máy không có cảm biến va chạm: vòng dò để **người dùng quan sát**, máy không tự phát hiện vật cản.
   - Trong lúc vẽ, chấm xanh trên khung xem trước cho biết vị trí bút.
   - Khi xong, firmware tự chạy thêm `G28`: bút nhấc lên và về (0,0).
   - Bấm **STOP** thì máy dừng ngay, nhấc bút và **không** về gốc.
7. **Sau khi STOP**, có hai nút:
   - **Về Home** (`G28`): nhấc bút, đưa bút về (0,0). Dùng được bất cứ lúc nào máy không chạy.
   - **Tiếp tục** (nút xanh, chỉ sáng khi có job dừng dở): firmware nhấc bút, chạy tới đúng chỗ dừng, hạ bút nếu lúc dừng bút đang hạ, rồi vẽ tiếp. Đoạn đang vẽ dở được vẽ lại từ đầu đoạn đó. Vết bút trên khung xem trước được giữ nguyên.
   - Có thể bấm Về Home, jog, thay bút… rồi mới bấm Tiếp tục: máy vẫn quay lại đúng chỗ.
   - Nút Tiếp tục bị tắt khi: **Tắt motor** (M18 / RELEASE), **Set Zero** (G92), gửi file mới, hoặc job đã vẽ xong. Lý do: sau các thao tác này firmware không còn biết chắc bút đang ở đâu so với hình.

## Khổ giấy A4

Máy đi được khoảng 330 × 330 mm nên A4 dọc (210 × 297) và A4 ngang (297 × 210) đều vừa; A3 (297 × 420) thì không. Tờ giấy luôn đặt ở góc dưới-trái **X0 Y0**, tức góc giấy trùng gốc (0,0) đặt bằng Set Zero. Lề mặc định 10 mm nên bút không vẽ sát mép giấy.

**Setup lần đầu — vẽ khung A4 lên mặt bàn:**

1. Đưa bút về góc gốc và bấm **Set Zero** (xem [Quy trình chạy máy thật](#quy-trình-chạy-máy-thật)).
2. **Đánh dấu cố định vị trí gốc** trên khung máy (vạch bút, băng keo…). Máy không có công tắc hành trình: khung A4 chỉ đúng khi lần sau bạn **Set Zero tại đúng chỗ này**.
3. Không đặt giấy. Kẹp bút dạ hoặc bút chì phù hợp với mặt bàn.
4. Bấm **Khung A4 (setup)** → kiểm tra xem trước → **Gửi lên máy**. Máy hạ bút một lần, vẽ liền khung dọc 210 × 297 rồi khung ngang 297 × 210, chung góc dưới-trái X0 Y0 (gốc), xong tự về (0,0).
5. Bấm **Thoát khung A4** để quay về ảnh.

**Mỗi lần vẽ sau đó:**

1. Đưa bút về dấu gốc → **Set Zero**.
2. Đặt tờ A4 khớp khung trên mặt bàn (dọc hoặc ngang), cố định giấy.
3. Chọn **Khổ giấy** đúng hướng giấy. Vùng vẽ tự đổi thành tờ giấy (lề tối thiểu 10 mm) và hình tự co vừa tờ giấy. Nét nào ra ngoài tờ giấy thì bị chặn gửi.
4. Tự sửa ô Gốc/Rộng/Cao thì khổ giấy trở về *Tùy chỉnh*.

**Web gọn trong ESP32-S3** (`http://192.168.4.1/lite`) có thẻ **Khổ giấy** riêng:

- Chọn *Không kiểm tra / A4 dọc / A4 ngang*; lựa chọn được nhớ trong trình duyệt.
- Chọn file `.gcode` thì khung nhỏ hiện tờ giấy và đường đi của file (nét vẽ màu sáng, chạy không màu đỏ nhạt; cung `G2`/`G3` được chia nhỏ để xét cả phần phình ra).
- **Upload & Chạy** bị chặn nếu có điểm nằm ngoài tờ giấy. Muốn chạy vẫn chạy thì chọn *Không kiểm tra*.
- Nút **Vẽ khung A4 lên bàn (setup)** gửi đúng G-code của nút *Khung A4 (setup)* trên web chính, có hộp thoại xác nhận trước khi hạ bút.
- Web nhúng chỉ kiểm tra vị trí; kiểm tra đầy đủ cú pháp theo firmware vẫn nằm ở web chính.

## Mẫu hiệu chuẩn (đo độ chính xác)

Nút **Mẫu hiệu chuẩn** sinh G-code trực tiếp, không qua xử lý ảnh, không RDP, không sắp thứ tự. Hình đặt ở góc dưới-trái vùng vẽ, cách gốc vùng vẽ 10 mm (lề 5 mm + 5 mm):

| Hình | Đo gì |
|---|---|
| Hình vuông 100 × 100 mm | Kích thước thật theo X và Y. Lệch thì hiệu chỉnh `STEPS_PER_MM_X/Y` theo công thức `mới = cũ × 100 / đo được`. Đo thêm 2 đường chéo để kiểm tra độ vuông góc. |
| Đường tròn Ø80, 360 cạnh | Đường kính đo theo X và theo Y (méo thành elip nếu hai trục lệch nhau), độ khép kín ở điểm đầu/cuối (độ rơ). |
| 8 nhóm × 5 vạch dài 30 mm, khoảng cách 2; 1,5; 1; 0,8; 0,6; 0,4; 0,3; 0,2 mm | Khoảng cách nhỏ nhất mà các vạch còn tách rời. Kết quả phụ thuộc cả nét bút lẫn độ rơ. Mọi vạch đều tiếp cận theo chiều +X nên độ rơ trục X không ảnh hưởng. |

Firmware đổi tọa độ sang bước bằng cách cắt phần lẻ (`(long)(mm·80)`), nên mỗi điểm có thể lệch tối đa 1 bước (0,0125 mm). Sai số này nhỏ hơn nhiều so với độ rộng nét bút.

Firmware đã có header CORS để web mở từ `file://` gọi được. Nếu trình duyệt hỏi quyền truy cập mạng cục bộ, chọn **Cho phép**.

## G-code sinh ra (khớp parser của firmware)

```
G21 G90          ; applyModalWords
G0 Z1            ; Z>0 → Z_ANGLE_UP (Z_MAP_MODE 0)
G0 F4800         ; rapidRate — F modal RIÊNG của G0
G1 F3000         ; feedRate  — F modal của G1, đặt 1 lần
G0 X.. Y..       ; mỗi nét: chạy không tới điểm đầu
G1 Z0            ;          hạ bút
G1 X.. Y..       ;          vẽ (2 chữ số thập phân; 1 bước = 1/80 mm)
G0 Z1            ;          nhấc bút
```

- Không có lệnh kết thúc. Khi hết file (không bị STOP), firmware tự chạy `G28`: nhấc bút, về (0,0).
- Không bao giờ sinh dòng `Z…` đứng một mình, vì firmware hiểu dòng đó là góc servo.
- Không dùng `M3`/`M5`, vì hai lệnh này bật chân spindle.
- Mỗi dòng ≤ 96 ký tự (`MAX_LINE_LEN`).
- Bộ kiểm tra chạy theo **danh sách trắng**: chỉ chấp nhận đúng các dạng lệnh trên. Lệnh bị chặn khi:
  - điểm nằm ngoài vùng vẽ (kể cả điểm của lệnh G0);
  - `G0` chạy khi bút đang hạ;
  - F vượt 4800;
  - file vượt ngưỡng an toàn của web (1000 KB; firmware S3 nhận tới 4 MB nếu có PSRAM).

## Ước lượng thời gian = mô phỏng firmware

`estimateJob()` chạy "khô" chính file G-code giống hệt cách firmware xử lý:

| Thành phần | Theo firmware |
|---|---|
| Chuyển động | `moveTo()`: bước = `(long)(mm·80)` / `(mm·79)`; mỗi bước `10 µs + d`; `dMin = 1e6/(v·80)`, `dMax = 4·dMin`; ramp tuyến tính theo bước, dài `v²/(2·400)·80` bước, tỉ lệ ≥ 0.15; **dừng hẳn ở cuối mỗi dòng** |
| Bút | (105−50−1)·8 ms + 120 ms = **552 ms**, chỉ tính khi góc servo thực sự đổi; cộng thêm 1 lần 552 ms cho `PENCAL` đầu job |
| Truyền | Web vẫn cộng **8 ms/dòng** (`lineOverheadMs`) — giá trị của đường UART cũ. Trên ESP32-S3 dòng đi qua hàng đợi trong chip nên gần 0: ước lượng hơi dư (mandala dư ~11 s) |
| Cuối job | `G28` do firmware tự chạy: về (0,0) bằng tốc độ G0 |

## Quy trình xử lý ảnh

| Bước | Nội dung |
|---|---|
| Tiền xử lý | Ảnh xám → thu nhỏ còn ≤ 1000 px → làm mờ → ngưỡng Otsu (chỉnh tay được) → bỏ đốm < 40 px² (tính ở 1000 px) → *lấp lỗ* |
| Đường tâm | Zhang-Suen → dựng đồ thị → cắt gai và gộp nút giao theo bán kính nét cục bộ → nối nét đi thẳng qua chỗ giao → *chấm đặc thành vòng tròn* |
| Đường viền | Marching squares, dùng cho nét rất dày hoặc hình tô đặc |
| Tối ưu (mm) | *Làm mượt* → đổi sang mm → RDP 0,25 mm → bỏ nét < 1 mm → *cắt nền trắng* (khung bao của các nét sẽ vẽ) → nối đầu mút < 0,5 mm → sắp thứ tự theo láng giềng gần nhất |

Các mục in nghiêng có công tắc bật/tắt trên giao diện.

## Test

```sh
node test/run-tests.js                 # mô hình firmware, định dạng G-code, test âm, ảnh PNG
# ở thư mục cha (Do_an_chuyen_nganh_IoT):
python -m http.server 5173 --bind 127.0.0.1
node test/run-browser.js               # 6 ảnh ../Anh_test qua chính trang web (cả JPEG)
node test/run-e2e.js                   # web mới + web nhúng ↔ ESP32 giả lập (test/mock-esp32.js):
                                       # STOP lỗi/timeout, 409, M18, lệnh trực tiếp, file .gcode có sẵn
```

Mô hình firmware trong test lấy từ `pico_cnc.ino`; `esp32s3_plotter.ino` giữ nguyên các hàm đó nên kết quả vẫn đúng cho bản S3. Một số chú thích và thông báo trên web vẫn còn chữ "Pico"/"SPIFFS" của bản cũ.

Kết quả nằm trong `test/output/`:
- `*.gcode`: G-code.
- `*_app.png`: ảnh chụp giao diện.
- `*_preview.png`: dựng lại từ G-code, có đoạn G28.
- `*_strokes.png`: mỗi nét một màu.
- `summary.md`, `summary.json`: bảng số liệu.
