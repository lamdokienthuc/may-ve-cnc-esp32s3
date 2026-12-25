/* Test giao tiếp end-to-end trên Chrome headless với ESP32 giả lập (test/mock-esp32.js).
   node test/run-e2e.js [file .ino của web nhúng]
   Tự chạy: server tĩnh cho web mới (cổng 5174) + mock ESP32 (cổng 8081).
   Kiểm tra web mới (B1–B4) và web nhúng trong firmware (A1–A4). Ảnh chụp → test/output/e2e_*.png */
"use strict";
const { spawn } = require("child_process");
const http = require("http");
const fs = require("fs");
const path = require("path");
const os = require("os");

const ROOT = path.join(__dirname, "..");
const INO = process.argv[2] || path.join(ROOT, "esp32s3_plotter", "esp32s3_plotter.ino");
const CHROME = process.env.CHROME || "C:/Program Files/Google/Chrome/Application/chrome.exe";
const OUT = path.join(__dirname, "output");
const WEB = "http://127.0.0.1:5174", ESP = "http://127.0.0.1:8081";
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let fail = 0;
const check = (name, cond, extra) => { if (!cond) fail++; console.log(`${cond ? "PASS" : "FAIL"}  ${name}${extra ? "  " + extra : ""}`); };

// Server tĩnh tối giản cho web mới
const MIME = { ".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".png": "image/png" };
const stat = http.createServer((req, res) => {
  const p = path.join(ROOT, decodeURIComponent(new URL(req.url, "http://x").pathname));
  if (!p.startsWith(ROOT) || !fs.existsSync(p) || fs.statSync(p).isDirectory()) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { "Content-Type": MIME[path.extname(p)] || "application/octet-stream" });
  fs.createReadStream(p).pipe(res);
}).listen(5174, "127.0.0.1");

async function main() {
  fs.mkdirSync(OUT, { recursive: true });
  const mock = spawn(process.execPath, [path.join(__dirname, "mock-esp32.js"), "8081", INO], { stdio: "ignore" });
  const profile = fs.mkdtempSync(path.join(os.tmpdir(), "chrome-e2e-"));
  const chrome = spawn(CHROME, ["--headless=new", "--disable-gpu", "--hide-scrollbars", "--remote-debugging-port=9335",
    `--user-data-dir=${profile}`, "about:blank"], { stdio: "ignore" });
  const mockSet = (q) => fetch(`${ESP}/_mock?${q}`).then((r) => r.json());
  const mockLog = () => fetch(`${ESP}/_log`).then((r) => r.json());
  try {
    let t;
    for (let i = 0; i < 50 && !t; i++) { try { t = await (await fetch("http://127.0.0.1:9335/json")).json(); await fetch(`${ESP}/_log`); } catch { t = null; await sleep(200); } }
    const ws = new WebSocket(t.find((x) => x.type === "page").webSocketDebuggerUrl);
    await new Promise((r) => (ws.onopen = r));
    let id = 0; const pend = new Map(); const jsErr = [];
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      if (pend.has(m.id)) { pend.get(m.id)(m); pend.delete(m.id); }
      if (m.method === "Runtime.exceptionThrown") jsErr.push(m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text);
    };
    const send = (method, params = {}) => new Promise((r) => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
    const js = async (expr) => (await send("Runtime.evaluate", { expression: expr, returnByValue: true, awaitPromise: true })).result?.result?.value;
    const shot = async (name) => {
      const r = await send("Page.captureScreenshot", { format: "png" });
      fs.writeFileSync(path.join(OUT, name), Buffer.from(r.result.data, "base64"));
    };
    const waitFor = async (expr, ms = 5000) => { for (let i = 0; i < ms / 100; i++) { if (await js(expr)) return true; await sleep(100); } return false; };
    const setFile = async (sel, file) => {
      const doc = await send("DOM.getDocument", {});
      const q = await send("DOM.querySelector", { nodeId: doc.result.root.nodeId, selector: sel });
      await send("DOM.setFileInputFiles", { nodeId: q.result.nodeId, files: [file] });
    };
    const logText = () => js("document.getElementById('log').innerText");
    await send("Runtime.enable");
    await send("DOM.enable");
    await send("Emulation.setDeviceMetricsOverride", { width: 1600, height: 1400, deviceScaleFactor: 1, mobile: false });

    /* ================= B. Web mới ================= */
    console.log("— B. Web mới (index.html) ↔ ESP32 giả lập");
    await send("Page.navigate", { url: `${WEB}/index.html` });
    await waitFor("!!window.PlotApp");
    await js(`(()=>{const h=document.getElementById('espHost');h.value='127.0.0.1:8081';h.dispatchEvent(new Event('change'));})()`);

    // B0: chưa có ảnh, chọn khổ A4 → khung xem trước vẽ lại NGAY (không cần F5)
    await sleep(300);
    const pv = () => js("document.getElementById('previewCanvas').toDataURL()");
    const pv0 = await pv();
    await js(`(()=>{const p=document.querySelector('[data-key="paper"]');p.value='a4p';p.dispatchEvent(new Event('input'));})()`);
    await sleep(200);
    check("B0 chưa có ảnh: chọn A4 dọc → xem trước hiện tờ giấy ngay", (await pv()) !== pv0);
    await js(`(()=>{const p=document.querySelector('[data-key="paper"]');p.value='custom';
      const v={areaX:10,areaY:10,areaW:330,areaH:330,margin:5};for(const k in v){const e=document.querySelector('[data-key='+k+']');e.value=v[k];e.dispatchEvent(new Event('input'));}})()`);
    await sleep(200);
    check("B0 về Tùy chỉnh → xem trước trở lại như cũ", (await pv()) === pv0);

    // B1: file .gcode hợp lệ → xem trước → gửi nguyên văn
    const okFile = path.join(__dirname, "gcode_samples", "ngoai_hop_le.gcode");
    await js("document.body.dataset.ready=''");
    await setFile("#extFileInput", okFile);
    await waitFor("document.body.dataset.ready==='1'");
    let s = await js("PlotApp.summary()");
    check("B1 file hợp lệ: chế độ ext, qua kiểm tra, có nét xem trước", s && s.ext && s.valid && s.strokes === 2, JSON.stringify(s));
    check("B1 nút Gửi được bật, nút đổi thành 'Thoát file .gcode'",
      await js("!document.getElementById('btnSend').disabled && document.getElementById('btnExtFile').textContent==='Thoát file .gcode'"));
    await shot("e2e_B1_file_hop_le.png");
    await js("document.getElementById('btnSend').click()");
    await waitFor("document.getElementById('log').innerText.includes('ESP32-S3 đã nhận file')");
    let L = await mockLog();
    const sent = L.filter((r) => r.path === "/gcode").pop();
    const extSent = await js("PlotApp.gcode()");
    check("B1 gửi lên /gcode: vòng dò vùng vẽ ở đầu + NGUYÊN VĂN file phía sau",
      sent && sent.bytes === Buffer.byteLength(extSent) && sent.body.startsWith("; Do vung ve") &&
      extSent.endsWith(fs.readFileSync(okFile, "utf8")) && /^G0 X60 Y60\nG0 X260 Y60\nG0 X260 Y200\nG0 X60 Y200\nG0 X60 Y60$/m.test(extSent),
      sent && `${sent.bytes} B`);

    // B5: vết bút thật (WebSocket) không được đè lên bản xem trước của ảnh khác
    const penPixels = () => js(`(()=>{const c=document.getElementById('penCanvas');const d=c.getContext('2d')
      .getImageData(0,0,c.width,c.height).data;let n=0;for(let i=3;i<d.length;i+=4)if(d[i]>0)n++;return n;})()`);
    const wsMsg = (o) => fetch(`${ESP}/_ws?msg=${encodeURIComponent(JSON.stringify(o))}`);
    await js("document.getElementById('btnConnect').click()");
    check("B5 kết nối WebSocket /ws", await waitFor("document.getElementById('connPill').textContent==='Đã kết nối'"));
    // Máy "vẽ" khung chữ nhật của file vừa gửi
    const path5 = [[60, 60], [160, 60], [260, 60], [260, 130], [260, 200], [160, 200], [60, 200], [60, 130], [60, 60]];
    for (const [i, [x, y]] of path5.entries()) {
      await wsMsg({ status: `Running ${Math.round(i / path5.length * 100)}%`, x, y, ready: false });
      await sleep(60);
    }
    await wsMsg({ status: "Idle", x: 0, y: 0, ready: true });
    await sleep(300);
    const withTrail = await penPixels();
    check("B5 đang xem đúng file đã gửi → hiện vết bút", withTrail > 1000, `${withTrail} px`);
    await shot("e2e_B5_vet_but_file_da_gui.png");
    // Mở ảnh MỚI → vết cũ phải ẩn (chỉ còn chấm vị trí bút)
    await js("document.body.dataset.ready=''");
    await setFile("#fileInput", path.join(__dirname, "..", "..", "Anh_test", "4_hoat_hinh_meo.png"));
    await waitFor("document.body.dataset.ready==='1' && PlotApp.summary() && !PlotApp.summary().ext", 8000);
    const afterNew = await penPixels();
    check("B5 mở ảnh mới → vết bút cũ KHÔNG đè lên (chỉ còn chấm vị trí)", afterNew < 400, `${afterNew} px`);
    await shot("e2e_B5_anh_moi_khong_chong.png");
    // Mở lại đúng file đã gửi → vết hiện lại (xóa giá trị ô chọn như nút "Gửi file .gcode có sẵn" làm,
    // nếu không trình duyệt không phát sự kiện change khi chọn lại cùng file)
    await js("document.body.dataset.ready=''; document.getElementById('extFileInput').value=''");
    await setFile("#extFileInput", okFile);
    await waitFor("document.body.dataset.ready==='1'");
    check("B5 mở lại file đã gửi → vết bút hiện lại", (await penPixels()) > 1000);
    // Job mới bắt đầu (vd. gửi từ web nhúng) → bỏ vết job trước
    await wsMsg({ status: "Running", x: 0, y: 0, ready: false });
    await wsMsg({ status: "Running 5%", x: 1, y: 1, ready: false });
    await sleep(300);
    check("B5 job mới bắt đầu → xóa vết job trước", (await penPixels()) < 400);
    await wsMsg({ status: "Idle", x: 0, y: 0, ready: true });

    // B6: STOP giữa job → Tiếp tục (giữ vết đã vẽ) / Về Home
    check("B6 chưa có job dừng dở → nút Tiếp tục tắt", await js("document.getElementById('btnResume').disabled"));
    for (const [i, [x, y]] of path5.entries()) {
      await wsMsg({ status: `Running ${i * 10}%`, x, y, ready: false, resume: false });
      await sleep(60);
    }
    await wsMsg({ status: "Stopped", x: 60, y: 60, ready: true, resume: true });
    check("B6 job dừng dở → nút Tiếp tục bật", await waitFor("!document.getElementById('btnResume').disabled"));
    await mockSet("resume=1");
    await js("document.getElementById('btnResume').click()");
    check("B6 Tiếp tục gửi POST /resume",
      await waitFor("document.getElementById('log').innerText.includes('vẽ tiếp từ chỗ dừng')") &&
      (await mockLog()).some((r) => r.path === "/resume"));
    await wsMsg({ status: "Running 50%", x: 70, y: 60, ready: false, resume: false });
    await sleep(300);
    check("B6 tiếp tục → GIỮ vết đã vẽ trước khi dừng", (await penPixels()) > 1000);
    check("B6 đang chạy → tắt nút Tiếp tục và Về Home",
      await js("document.getElementById('btnResume').disabled && document.getElementById('btnGoHome').disabled"));
    await wsMsg({ status: "Idle", x: 0, y: 0, ready: true, resume: false });
    await mockSet("resume=0");
    await sleep(200);
    await js("document.getElementById('btnGoHome').click()");
    await sleep(400);
    check("B6 Về Home gửi G28 qua /cmd", (await mockLog()).some((r) => r.path === "/cmd" && r.body === "G28"));
    await shot("e2e_B6_tiep_tuc.png");
    await js("document.getElementById('btnConnect').click()"); // ngắt WS

    // B1: file lỗi → liệt kê số dòng + lý do, chặn gửi
    await js("document.body.dataset.ready=''");
    await setFile("#extFileInput", path.join(__dirname, "gcode_samples", "ngoai_loi.gcode"));
    await waitFor("document.body.dataset.ready==='1'");
    const items = await js("[...document.querySelectorAll('#validation li')].map(li=>li.textContent)");
    s = await js("PlotApp.summary()");
    check("B1 file lỗi: chặn gửi", !s.valid && (await js("document.getElementById('btnSend').disabled")));
    check("B1 file lỗi: liệt kê lỗi kèm số dòng", items.filter((x) => /^Dòng \d+:/.test(x)).length >= 9, `${items.length} mục`);
    await shot("e2e_B1_file_loi.png");

    // B7: khung A4 (setup lần đầu) + chọn khổ giấy
    await js("document.body.dataset.ready=''");
    await js("document.getElementById('btnA4Frame').click()");
    await waitFor("document.body.dataset.ready==='1'");
    s = await js("PlotApp.summary()");
    check("B7 Khung A4 (setup): G-code hợp lệ, 1 nét liền, nút đổi thành 'Thoát khung A4'",
      s && s.calib && s.valid && s.strokes === 1 && (await js("document.getElementById('btnA4Frame').textContent")) === "Thoát khung A4",
      JSON.stringify(s));
    const frameText = await js("PlotApp.gcode()");
    check("B7 khung A4 gồm dọc 210×297 và ngang 297×210 tại gốc X0 Y0",
      /^G1 X210 Y297$/m.test(frameText) && /^G1 X297 Y210$/m.test(frameText));
    await shot("e2e_B7_khung_A4.png");
    await js("document.getElementById('btnSend').click()");
    await waitFor("document.getElementById('log').innerText.split('ESP32-S3 đã nhận file').length > 2");
    L = await mockLog();
    const sentFrame = L.filter((r) => r.path === "/gcode").pop();
    check("B7 gửi khung A4 lên /gcode", sentFrame && sentFrame.bytes === Buffer.byteLength(frameText), sentFrame && `${sentFrame.bytes} B`);
    const nCmd = (await mockLog()).filter((r) => r.path === "/cmd").length;
    await js("document.getElementById('cmdInput').value='';document.getElementById('btnCmdSend').click()");
    check("B7 bấm 'Gửi lệnh' khi ô trống → nhắc dùng 'Gửi lên máy', không gửi gì",
      await waitFor("document.getElementById('log').innerText.includes('hãy bấm nút xanh \"Gửi lên máy\"')") &&
      (await mockLog()).filter((r) => r.path === "/cmd").length === nCmd);
    await js("document.getElementById('btnA4Frame').click()"); // thoát
    const area = () => js("['areaX','areaY','areaW','areaH','margin'].map(k=>+document.querySelector(`[data-key=${k}]`).value).join(',')");
    await js(`(()=>{const p=document.querySelector('[data-key="paper"]');p.value='a4p';p.dispatchEvent(new Event('input'));})()`);
    check("B7 chọn A4 dọc → vùng vẽ X0 Y0 210×297, lề ≥ 10", (await area()) === "0,0,210,297,10", await area());
    await sleep(400);
    await shot("e2e_B7_giay_A4_doc.png");
    await js(`(()=>{const p=document.querySelector('[data-key="paper"]');p.value='a4l';p.dispatchEvent(new Event('input'));})()`);
    check("B7 chọn A4 ngang → vùng vẽ 297×210", (await area()) === "0,0,297,210,10", await area());
    await js(`(()=>{const e=document.querySelector('[data-key="areaW"]');e.value='250';e.dispatchEvent(new Event('input'));})()`);
    check("B7 tự sửa vùng vẽ → khổ giấy về 'Tùy chỉnh'", (await js("document.querySelector('[data-key=\"paper\"]').value")) === "custom");
    await js(`(()=>{const v={areaX:10,areaY:10,areaW:330,areaH:330,margin:5};for(const k in v){const e=document.querySelector('[data-key='+k+']');e.value=v[k];e.dispatchEvent(new Event('input'));}})()`);

    // B3: lệnh trực tiếp qua /cmd, hiện phản hồi kể cả 409
    await js(`(()=>{document.getElementById('cmdInput').value='G1 X50 Y50 F3000';document.getElementById('btnCmdSend').click();})()`);
    await waitFor("document.getElementById('log').innerText.includes('← 200')");
    L = await mockLog();
    check("B3 lệnh trực tiếp đi qua /cmd (không qua /gcode), hiện '← 200 ok'",
      L.some((r) => r.path === "/cmd" && r.body === "G1 X50 Y50 F3000") && (await logText()).includes("← 200 ok"));
    await mockSet("busy=1");
    await js(`(()=>{document.getElementById('cmdInput').value='G28';document.getElementById('btnCmdSend').click();})()`);
    check("B3 máy bận → hiện '409 Máy đang bận'", await waitFor("document.getElementById('log').innerText.includes('409 Máy đang bận')"));
    check("B3 lệnh bị 409 vẫn giữ trong ô để gửi lại", (await js("document.getElementById('cmdInput').value")) === "G28");
    await mockSet("busy=0");
    await js(`(()=>{document.getElementById('cmdInput').value='G1 X1 '+'Y1 '.repeat(70);document.getElementById('btnCmdSend').click();})()`);
    check("B3 lệnh > 191 byte bị chặn ở web", await waitFor("document.getElementById('log').innerText.includes('tối đa 191')"));

    // B2: Tắt motor
    await js("document.getElementById('btnMotorsOff').click()");
    await sleep(400);
    L = await mockLog();
    check("B2 nút Tắt motor gửi M18 qua /cmd", L.some((r) => r.path === "/cmd" && r.body === "M18"));

    // B4: STOP thất bại → cảnh báo đỏ + tự gửi lại → hồi phục thì ẩn
    await mockSet("stopFail=1");
    await js("document.getElementById('btnStop').click()");
    check("B4 STOP lỗi (HTTP 500): hiện 'CHƯA DỪNG ĐƯỢC'",
      await waitFor("!document.getElementById('stopWarn').hidden && document.getElementById('stopWarn').innerText.includes('CHƯA DỪNG ĐƯỢC')"));
    await sleep(2300);
    L = await mockLog();
    const nStop = L.filter((r) => r.path === "/stop").length;
    check("B4 tự gửi lại STOP mỗi 1 s", nStop >= 3, `${nStop} lần`);
    await shot("e2e_B4_stop_that_bai.png");
    await mockSet("stopFail=0");
    check("B4 ESP32 nhận STOP → ẩn cảnh báo, log 'Đã dừng (sau n lần gửi lại)'",
      await waitFor("document.getElementById('stopWarn').hidden && document.getElementById('log').innerText.includes('Đã dừng (sau')", 4000));
    await mockSet("stopHang=1");
    await js("document.getElementById('btnStop').click()");
    check("B4 STOP không phản hồi → timeout 2 s, cảnh báo đỏ",
      await waitFor("!document.getElementById('stopWarn').hidden && document.getElementById('stopWarn').innerText.includes('không phản hồi')", 4000));
    await mockSet("stopHang=0");
    check("B4 hồi phục sau timeout", await waitFor("document.getElementById('stopWarn').hidden", 6000));
    check("B: không có lỗi JS", jsErr.length === 0, jsErr.join(" | "));

    /* ================= A. Web nhúng trong firmware ================= */
    console.log(`— A. Web nhúng (${path.basename(INO)}) ↔ ESP32 giả lập`);
    jsErr.length = 0;
    await send("Emulation.setDeviceMetricsOverride", { width: 480, height: 1300, deviceScaleFactor: 1, mobile: false });
    await send("Page.navigate", { url: `${ESP}/lite` });
    await waitFor("typeof doStop==='function'");
    check("A0 web gọn ở /lite, có link về giao diện đầy đủ", await js("!!document.querySelector('a[href=\"/\"]')"));
    check("A3 bỏ mục tốc độ 6000", (await js("[...document.querySelectorAll('#spd option')].map(o=>o.value).join(',')")) === "1000,3000");
    await mockSet("stopFail=1");
    await js("doStop()");
    check("A1 STOP lỗi → cảnh báo đỏ 'CHƯA DỪNG ĐƯỢC'",
      await waitFor("getComputedStyle(document.getElementById('stw')).display!=='none' && document.getElementById('stw').textContent.includes('CHƯA DỪNG ĐƯỢC')"));
    await sleep(2200);
    L = await mockLog();
    await shot("e2e_A1_stop_that_bai.png");
    await mockSet("stopFail=0");
    check("A1 tự gửi lại rồi ẩn cảnh báo khi thành công",
      await waitFor("getComputedStyle(document.getElementById('stw')).display==='none' && document.getElementById('log').innerText.includes('Đã dừng (sau')", 4000));
    const before = (await mockLog()).length;
    await js("document.getElementById('gc').value='G1 X10 Y10 F3000';runGcode()");
    await sleep(400);
    L = (await mockLog()).slice(before);
    check("A2 'G-code trực tiếp' gửi qua /cmd, không qua /gcode",
      L.length === 1 && L[0].path === "/cmd" && L[0].body === "G1 X10 Y10 F3000", JSON.stringify(L.map((r) => r.path)));
    await js("document.getElementById('gc').value='G1 X1 '+'Y1 '.repeat(70);runGcode()");
    check("A2 nội dung > 191 byte bị chặn ở web", await waitFor("document.getElementById('log').innerText.includes('tối đa 191')"));
    await mockSet("busy=1");
    await js("doJ(1,0)");
    await sleep(400);
    check("A4 jog nhận 409 → im lặng (không báo lỗi)", !(await js("document.getElementById('log').innerText.includes('Máy đang bận')")));
    await js("cmd('G28')");
    check("A4 lệnh thường nhận 409 → báo 'Máy đang bận (409)'", await waitFor("document.getElementById('log').innerText.includes('Máy đang bận (409)')"));
    await mockSet("busy=0");

    // A5: khổ giấy A4 trong web nhúng
    const selPaper = (v) => js(`(()=>{const p=document.getElementById('pp');p.value='${v}';p.dispatchEvent(new Event('change'));})()`);
    const sample = path.join(__dirname, "gcode_samples", "ngoai_hop_le.gcode");  // X 60..260, Y 60..200
    await selPaper("a4p");
    await setFile("#gf", sample);
    check("A5 A4 dọc: file rộng tới X260 → báo điểm NGOÀI tờ giấy",
      await waitFor("document.getElementById('pvi').textContent.includes('NGOÀI tờ giấy')"), await js("document.getElementById('pvi').textContent"));
    let nGcode = (await mockLog()).filter((r) => r.path === "/gcode").length;
    await js("uploadFile()");
    check("A5 A4 dọc: chặn chạy file ra ngoài giấy (không gửi /gcode)",
      await waitFor("document.getElementById('log').innerText.includes('NGOÀI tờ giấy — không chạy')") &&
      (await mockLog()).filter((r) => r.path === "/gcode").length === nGcode);
    await selPaper("a4l");
    check("A5 A4 ngang: file nằm gọn trong tờ giấy", await waitFor("document.getElementById('pvi').textContent.includes('nằm gọn')"));
    await shot("e2e_A5_kho_giay.png");
    await js("uploadFile()");
    check("A5 A4 ngang: gửi file lên /gcode",
      await waitFor(`(async()=>0)() && document.getElementById('log').innerText.includes('Đang chạy: ngoai_hop_le.gcode')`));
    const up = (await mockLog()).filter((r) => r.path === "/gcode").pop();
    check("A6 dò vùng vẽ: đầu file có vòng G0 quanh khung bao X60..260 Y60..200 (cung tròn tới Y180)",
      up && up.body.startsWith("G21 G90\nG0 Z1\nG0 X60 Y60\nG0 X260 Y60\nG0 X260 Y200\nG0 X60 Y200\nG0 X60 Y60\n; File G-code ngoài"),
      up && JSON.stringify(up.body.slice(0, 90)));
    check("A5 nhớ khổ giấy đã chọn (localStorage)", (await js("localStorage.getItem('pp')")) === "a4l");
    await js("window.confirm=()=>true;drawA4Frame()");
    await waitFor("document.getElementById('log').innerText.includes('Đang vẽ khung A4')");
    const fr = (await mockLog()).filter((r) => r.path === "/gcode").pop();
    check("A5 'Vẽ khung A4 lên bàn' gửi khung dọc + ngang qua /gcode",
      fr && fr.body.includes("G1 X210 Y297") && fr.body.includes("G1 X297 Y210") && fr.body.startsWith("G21 G90"), fr && fr.body.slice(0, 80));
    await selPaper("");
    await shot("e2e_A_web_nhung.png");
    check("A: không có lỗi JS", jsErr.length === 0, jsErr.join(" | "));

    /* ================= C. Web chính do ESP32-S3 phục vụ (điện thoại) ================= */
    console.log("— C. Web chính do ESP32-S3 phục vụ (web_assets.h) — màn hình điện thoại");
    jsErr.length = 0;
    await send("Emulation.setDeviceMetricsOverride", { width: 412, height: 915, deviceScaleFactor: 1, mobile: true });
    await send("Page.navigate", { url: `${ESP}/` });
    check("C1 trang / tải đủ index.html + styles.css + js/ (gzip)", await waitFor("!!window.PlotApp && !!window.PlotCore"));
    check("C2 tự lấy địa chỉ ESP32 = địa chỉ trang", (await js("document.getElementById('espHost').value")) === "127.0.0.1:8081",
      await js("document.getElementById('espHost').value"));
    check("C3 tự kết nối WebSocket", await waitFor("document.getElementById('connPill').textContent==='Đã kết nối'"));
    let nG = (await mockLog()).filter((r) => r.path === "/gcode").length;
    await js("document.body.dataset.ready=''");
    await js("document.getElementById('btnCalib').click()");
    await waitFor("document.body.dataset.ready==='1'");
    await js("document.getElementById('btnSend').click()");
    check("C4 sinh G-code trên điện thoại và gửi lên /gcode",
      await waitFor("document.getElementById('log').innerText.includes('ESP32-S3 đã nhận file')") &&
      (await mockLog()).filter((r) => r.path === "/gcode").length === nG + 1);
    await js("window.scrollTo(0,0)");
    await shot("e2e_C_web_chinh_dien_thoai.png");
    check("C: không có lỗi JS", jsErr.length === 0, jsErr.join(" | "));
    ws.close();
  } finally {
    chrome.kill(); mock.kill(); stat.close();
  }
  console.log(fail ? `\nFAIL: ${fail} test` : "\nOK: tất cả test e2e đạt");
  process.exit(fail ? 1 : 0);
}
main().catch((e) => { console.error(e); process.exit(1); });
