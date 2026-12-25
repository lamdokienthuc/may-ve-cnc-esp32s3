/* ================================================================
   Đóng gói web chính vào firmware ESP32-S3.

     node tools/build-web.js

   Đọc index.html, styles.css, js/core.js, js/app.js → nén gzip → ghi
   esp32s3_plotter/web_assets.h (mảng byte trong flash). Firmware phục vụ
   các file này tại http://192.168.4.1/ (web gọn cũ chuyển sang /lite).

   Chạy lại script này rồi NẠP LẠI firmware sau mỗi lần sửa web chính.
   test/run-tests.js báo lỗi nếu web_assets.h cũ hơn mã nguồn web.
   ================================================================ */
"use strict";
const fs = require("fs");
const path = require("path");
const zlib = require("zlib");
const crypto = require("crypto");

const ROOT = path.join(__dirname, "..");
const OUT = path.join(ROOT, "esp32s3_plotter", "web_assets.h");

// path phục vụ, file nguồn, Content-Type
const ASSETS = [
  ["/", "index.html", "text/html; charset=utf-8"],
  ["/styles.css", "styles.css", "text/css; charset=utf-8"],
  ["/js/core.js", "js/core.js", "text/javascript; charset=utf-8"],
  ["/js/app.js", "js/app.js", "text/javascript; charset=utf-8"],
];

/* Dấu nhận biết chèn vào index.html khi đóng gói: app.js thấy dấu này thì biết trang do
   chính máy vẽ phục vụ → tự dùng địa chỉ trang làm địa chỉ ESP32-S3 và tự kết nối. */
const MARKER = '<meta name="served-by" content="esp32s3-plotter" />';
function transform(file, raw) {
  if (file !== "index.html") return raw;
  const s = raw.toString("utf8");
  if (!s.includes("<head>")) throw new Error("index.html không có <head>");
  return Buffer.from(s.replace("<head>", "<head>\n  " + MARKER));
}

/** Đọc lại web_assets.h → { path: { type, gz } } (cho ESP32 giả lập và test). */
function readAssets(file = OUT) {
  const s = fs.readFileSync(file, "utf8");
  const arrays = {};
  for (const m of s.matchAll(/static const uint8_t (WEB_ASSET_\d+)\[\] PROGMEM = \{([^}]*)\};/g)) {
    arrays[m[1]] = Buffer.from(m[2].split(",").map((x) => x.trim()).filter(Boolean).map((x) => parseInt(x, 16)));
  }
  const out = {};
  for (const m of s.matchAll(/\{ "([^"]+)", "([^"]+)", (WEB_ASSET_\d+), sizeof/g)) out[m[1]] = { type: m[2], gz: arrays[m[3]] };
  const h = s.match(/#define WEB_BUILD_HASH "([0-9a-f]+)"/);
  return { assets: out, hash: h ? h[1] : null };
}

/** Mã băm của mã nguồn web — để test biết web_assets.h còn khớp hay không. */
function sourceHash(root = ROOT) {
  const h = crypto.createHash("sha256");
  for (const [, file] of ASSETS) {
    h.update(file + "\0");
    h.update(fs.readFileSync(path.join(root, file)));
    h.update("\0");
  }
  return h.digest("hex").slice(0, 16);
}

function build() {
  const hash = sourceHash();
  const parts = [
    "/* TỰ SINH bởi tools/build-web.js — KHÔNG sửa tay.",
    "   Web chính (index.html, styles.css, js/core.js, js/app.js) nén gzip, nằm trong flash.",
    "   Sửa web xong: node tools/build-web.js rồi nạp lại firmware. */",
    "#pragma once",
    "#include <Arduino.h>",
    "",
    `#define WEB_BUILD_HASH "${hash}"   // src-sha256: ${hash}`,
    "",
    "struct WebAsset { const char* path; const char* type; const uint8_t* data; size_t len; };",
    "",
  ];
  const table = [];
  let rawTotal = 0, gzTotal = 0;
  ASSETS.forEach(([url, file, type], i) => {
    const raw = transform(file, fs.readFileSync(path.join(ROOT, file)));
    const gz = zlib.gzipSync(raw, { level: 9 });   // header gzip của Node có mtime = 0 → cùng nguồn, cùng kết quả
    rawTotal += raw.length; gzTotal += gz.length;
    const name = `WEB_ASSET_${i}`;
    const hex = [];
    for (let k = 0; k < gz.length; k += 20) {
      hex.push("  " + Array.from(gz.subarray(k, k + 20), (b) => "0x" + b.toString(16).padStart(2, "0")).join(","));
    }
    parts.push(`// ${file}: ${raw.length} B → gzip ${gz.length} B`);
    parts.push(`static const uint8_t ${name}[] PROGMEM = {`, hex.join(",\n"), "};", "");
    table.push(`  { "${url}", "${type}", ${name}, sizeof(${name}) },`);
  });
  parts.push("static const WebAsset WEB_ASSETS[] = {", ...table, "};");
  parts.push("static const size_t WEB_ASSET_COUNT = sizeof(WEB_ASSETS) / sizeof(WEB_ASSETS[0]);", "");
  fs.writeFileSync(OUT, parts.join("\n"));
  console.log(`[web] ${path.relative(ROOT, OUT)}: ${ASSETS.length} file, ${(rawTotal / 1024).toFixed(1)} KB → gzip ${(gzTotal / 1024).toFixed(1)} KB, hash ${hash}`);
  console.log("[web] Nhớ nạp lại firmware esp32s3_plotter để ESP32-S3 phục vụ bản web mới.");
}

module.exports = { ASSETS, MARKER, sourceHash, transform, readAssets, OUT };
if (require.main === module) build();
