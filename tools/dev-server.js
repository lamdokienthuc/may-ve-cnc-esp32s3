/* ================================================================
   Server phát triển: phục vụ web (index.html, styles.css, js/) và
   TỰ TẢI LẠI trang mỗi khi các file đó thay đổi — không cần bấm F5.
   Không cần cài gói nào, chỉ cần Node.

     node tools/dev-server.js [cổng=5173]
     → mở http://localhost:5173

   Chỉ nghe trên 127.0.0.1 (máy khác trong mạng không truy cập được).
   Web vẫn gửi lệnh tới ESP32-S3 như khi mở file trực tiếp: firmware có CORS.
   ================================================================ */
"use strict";
const http = require("http");
const fs = require("fs");
const path = require("path");

const ROOT = path.join(__dirname, "..");
const PORT = +process.argv[2] || 5173;
const WATCH = ["index.html", "styles.css", "js"];   // chỉ phần web, không theo dõi test/ hay firmware
const TYPES = {
  ".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8", ".js": "text/javascript; charset=utf-8",
  ".json": "application/json", ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg",
  ".svg": "image/svg+xml", ".webp": "image/webp", ".ico": "image/x-icon", ".gcode": "text/plain; charset=utf-8",
};
// Chèn vào cuối index.html: nghe /__reload, server báo thì tải lại trang
const RELOAD_SNIPPET = `<script>(()=>{const es=new EventSource("/__reload");
es.onmessage=()=>location.reload();es.onerror=()=>{es.close();setTimeout(()=>location.reload(),1500);};})();</script>`;

const clients = new Set();

const server = http.createServer((req, res) => {
  const url = new URL(req.url, "http://localhost");
  if (url.pathname === "/__reload") {
    res.writeHead(200, { "Content-Type": "text/event-stream", "Cache-Control": "no-store", Connection: "keep-alive" });
    res.write(": ok\n\n");
    clients.add(res);
    req.on("close", () => clients.delete(res));
    return;
  }
  let rel = decodeURIComponent(url.pathname);
  if (rel === "/") rel = "/index.html";
  const file = path.normalize(path.join(ROOT, rel));
  if (!file.startsWith(ROOT + path.sep)) { res.writeHead(403); return res.end("forbidden"); }
  fs.readFile(file, (err, data) => {
    if (err) { res.writeHead(404); return res.end("not found"); }
    const ext = path.extname(file).toLowerCase();
    if (file === path.join(ROOT, "index.html")) {
      const html = data.toString("utf8");
      data = Buffer.from(html.includes("</body>") ? html.replace("</body>", RELOAD_SNIPPET + "</body>") : html + RELOAD_SNIPPET);
    }
    // no-store: luôn lấy bản mới nhất, không dính cache của trình duyệt
    res.writeHead(200, { "Content-Type": TYPES[ext] || "application/octet-stream", "Cache-Control": "no-store" });
    res.end(data);
  });
});

// Gom nhiều sự kiện liên tiếp (trình soạn thảo ghi file nhiều lần) thành 1 lần tải lại
let timer = null;
function changed(name) {
  clearTimeout(timer);
  timer = setTimeout(() => {
    console.log(`[dev] ${new Date().toLocaleTimeString("vi")} đổi ${name} → tải lại ${clients.size} trang`);
    for (const c of clients) c.write("data: reload\n\n");
  }, 150);
}
for (const w of WATCH) {
  const p = path.join(ROOT, w);
  try {
    const recursive = fs.statSync(p).isDirectory();
    fs.watch(p, { recursive }, (_ev, f) => changed(recursive ? path.join(w, f || "") : w));
  } catch (e) {
    console.warn(`[dev] không theo dõi được ${w}: ${e.message}`);
  }
}

server.listen(PORT, "127.0.0.1", () => {
  console.log(`[dev] Mở http://localhost:${PORT} — trang tự tải lại khi sửa ${WATCH.join(", ")}`);
  console.log("[dev] Ctrl+C để dừng");
});
