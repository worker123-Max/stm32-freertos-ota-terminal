/* =====================================================================
 * ota_server.js —— 本地固件服务器（OTA 用）
 * ---------------------------------------------------------------------
 * 干什么：
 *   1. 读 Keil 编译出来的 v41_boot.hex
 *   2. 转成纯二进制（板子要的就是这个）
 *   3. 算 CRC32，连同长度一起放在 HTTP 头里
 *   4. 起一个 HTTP 服务，等板子来 GET /fw.bin
 *
 * 【为什么读 hex 而不是 bin】
 *   Keil 默认只出 .hex。与其让你每次手动用 fromelf 转一遍，
 *   不如这里直接解析 —— Intel HEX 格式很简单，30 行搞定。
 *   好处是：在 Keil 里按一下 Rebuild，这边刷新一下就是新固件，
 *   中间不用做任何事。
 *
 * 【怎么用】
 *   1. 先看下面 HEX_PATH 对不对（默认指向 v50_ota 的编译输出）
 *   2. node ota_server.js
 *   3. 浏览器打开 http://localhost:8080 能看到固件信息
 *   4. 板子那边把 OTA_SERVER_IP 改成这台电脑的局域网 IP
 *
 * 【防火墙】
 *   第一次跑，Windows 会弹窗问允不允许。必须选"允许"，
 *   否则板子连不上（表现是屏幕显示 OTA TCP FAIL）。
 * ===================================================================== */

const http = require('http');
const fs = require('fs');
const path = require('path');

/* ---------------- 配置 ---------------- */

/* Keil 输出的 hex 文件。相对路径是相对"本文件所在目录"的。 */
const HEX_PATH = path.join(__dirname, '..', 'MDK-ARM', 'v41_boot', 'v41_boot.hex');

/* 版本号。改成和你烧进去的固件一致就行（屏幕上显示的就是这个）。 */
const VERSION_FILE = path.join(__dirname, 'version.txt');

/* 监听端口。要和 App 里 esp8266_config.h 的 OTA_SERVER_PORT 一致。 */
const PORT = 8080;

/* ---------------- 访问日志 ----------------
 * 除了打到控制台，同时追加到本目录的 access.log。
 *
 * 为什么要有文件：板子报 OTA FAIL 的时候，最关键的判断是
 * 「请求到底有没有到这台电脑」——
 *   日志里有记录 → 网络通了，问题在板子侧解析或服务器返回内容
 *   日志里一片空白 → 板子压根没连上（热点隔离、IP 不对、防火墙）
 * 而控制台在会话结束后就看不到了，所以必须落盘。 */
const ACCESS_LOG = path.join(__dirname, 'access.log');

(function hookConsole() {
    const raw = console.log.bind(console);
    console.log = (...args) => {
        const s = args.map((a) => (typeof a === 'string' ? a : String(a))).join(' ');
        raw(s);
        try {
            const t = new Date().toLocaleString('zh-CN', {
                timeZone: 'Asia/Shanghai', hour12: false,
            });
            fs.appendFileSync(ACCESS_LOG, `[${t}] ${s}\n`);
        } catch (_) { /* 日志写不进去不能影响服务 */ }
    };
})();

/* ---------------- Intel HEX → 二进制 ---------------- */

/**
 * 解析 Intel HEX，返回 { buf, base }
 *
 * 记录类型：
 *   00 数据
 *   01 文件结束
 *   02 扩展段地址（用不到）
 *   04 扩展线性地址（STM32 的 hex 里常见，用来表示 0x0800xxxx）
 *
 * 这里只处理 00 / 01 / 04，够用了。
 */
function hexToBin(text) {
    const bytes = new Map();       // 地址 → 字节，用 Map 是因为 hex 不保证顺序
    let base = 0;
    let minAddr = Infinity;
    let maxAddr = -Infinity;

    for (const raw of text.split(/\r?\n/)) {
        const line = raw.trim();
        if (!line || line[0] !== ':') continue;

        const len = parseInt(line.substr(1, 2), 16);
        const addr = parseInt(line.substr(3, 4), 16);
        const type = parseInt(line.substr(7, 2), 16);

        if (type === 0x00) {
            const abs = base + addr;
            for (let i = 0; i < len; i++) {
                const b = parseInt(line.substr(9 + i * 2, 2), 16);
                bytes.set(abs + i, b);
            }
            if (abs < minAddr) minAddr = abs;
            if (abs + len - 1 > maxAddr) maxAddr = abs + len - 1;
        } else if (type === 0x04) {
            base = parseInt(line.substr(9, 4), 16) << 16;
        } else if (type === 0x01) {
            break;
        }
    }

    if (minAddr === Infinity) return { buf: Buffer.alloc(0), base: 0 };

    /* 从最低地址开始连续铺开。中间如果有空洞（一般不会有），补 0xFF ——
     * 这正是 Flash 擦除后的值，写进去等于没写。 */
    const size = maxAddr - minAddr + 1;
    const buf = Buffer.alloc(size, 0xFF);
    for (const [a, b] of bytes) buf[a - minAddr] = b;

    return { buf, base: minAddr };
}

/* ---------------- CRC32 ---------------- */
/* 必须和固件里的实现完全一致：多项式 0xEDB88320，初值 0xFFFFFFFF，末尾取反。
 * 这里手写而不是用 zlib，就是为了"一眼能对上"，不受 Node 版本影响。 */
function crc32(buf) {
    let c = 0xFFFFFFFF;
    for (let i = 0; i < buf.length; i++) {
        c ^= buf[i];
        for (let k = 0; k < 8; k++) {
            c = (c & 1) ? ((c >>> 1) ^ 0xEDB88320) : (c >>> 1);
        }
    }
    return (c ^ 0xFFFFFFFF) >>> 0;
}

/* ---------------- 缓存 ---------------- */
/* hex 文件的修改时间变了才重新解析 —— 这样在 Keil 里重新编译后，
 * 不用重启服务器，板子下次请求拿到的就是新固件。 */
let cache = { mtime: 0, bin: null, crc: 0, size: 0, ver: 0 };

function loadFirmware() {
    let st;
    try {
        st = fs.statSync(HEX_PATH);
    } catch (e) {
        return null;
    }

    if (st.mtimeMs !== cache.mtime) {
        const text = fs.readFileSync(HEX_PATH, 'utf8');
        const { buf, base } = hexToBin(text);
        if (!buf.length) return null;

        cache = {
            mtime: st.mtimeMs,
            bin: buf,
            crc: crc32(buf),
            size: buf.length,
            ver: readVersion(),
            base,
        };

        console.log(`[固件] 已加载 ${path.basename(HEX_PATH)}`);
        console.log(`       起始地址 0x${base.toString(16).toUpperCase()}`);
        console.log(`       大小     ${buf.length} 字节 (${(buf.length / 1024).toFixed(1)} KB)`);
        console.log(`       CRC32    0x${cache.crc.toString(16).toUpperCase().padStart(8, '0')}`);
        console.log(`       版本     v${cache.ver}`);
    }
    return cache;
}

function readVersion() {
    try {
        const s = fs.readFileSync(VERSION_FILE, 'utf8').trim();
        const n = parseInt(s, 10);
        return Number.isFinite(n) ? n : 0;
    } catch (e) {
        return 0;
    }
}

/* ---------------- HTTP ---------------- */

const server = http.createServer((req, res) => {
    const url = req.url.split('?')[0];

    /* 每个进来的请求先记一笔原始信息。
     * 板子出问题时这几项最有价值：
     *   - 有没有请求进来（判断网络通不通）
     *   - 请求行长什么样（判断 GET 有没有被截断、路径对不对）
     *   - 对方 IP（确认是板子而不是浏览器）
     *   - 最后返回的状态码 */
    const peer = (req.socket.remoteAddress || '').replace('::ffff:', '');
    console.log(`[来客] ${peer} ${req.method} ${req.url} UA=${req.headers['user-agent'] || '-'}`);
    res.on('finish', () => {
        console.log(`[应答] ${peer} ${url} → ${res.statusCode} (${res.getHeader('Content-Length') || 0} 字节)`);
    });

    if (url === '/fw.bin') {
        const fw = loadFirmware();
        if (!fw) {
            res.writeHead(404, { 'Content-Type': 'text/plain' });
            res.end('firmware not found');
            console.log('[请求] /fw.bin → 404（hex 文件不在？路径：' + HEX_PATH + '）');
            return;
        }

        /* 板子只认这三个头：长度、CRC、版本。
         * Content-Length 必须精确，多一个字节少一个字节都会让
         * 板子那边一直等或者提前结束。 */
        res.writeHead(200, {
            'Content-Type': 'application/octet-stream',
            'Content-Length': fw.size,
            'X-CRC32': fw.crc.toString(16).toUpperCase().padStart(8, '0'),
            'X-FW-VER': String(fw.ver),
            'Cache-Control': 'no-store',
        });
        res.end(fw.bin);

        const ip = req.socket.remoteAddress;
        console.log(`[请求] ${ip} 下载固件 ${fw.size} 字节 CRC=0x${fw.crc.toString(16).toUpperCase()}`);
        return;
    }

    /* 版本号纯文本。板子不用这个（版本走 X-FW-VER 头），
     * 但用 curl 看一眼比读网页快。 */
    if (url === '/version.txt') {
        const fw = loadFirmware();
        res.writeHead(200, { 'Content-Type': 'text/plain; charset=utf-8', 'Cache-Control': 'no-store' });
        res.end(fw ? String(fw.ver) : '0');
        return;
    }

    /* 首页：方便确认服务活着、固件对不对 */
    const fw = loadFirmware();
    res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
    res.end(`<!doctype html><meta charset="utf-8">
<title>OTA 固件服务器</title>
<style>
 body{font:14px/1.7 system-ui,sans-serif;max-width:640px;margin:40px auto;padding:0 20px;color:#222}
 h1{font-size:18px;font-weight:500;margin-bottom:20px}
 td{padding:4px 16px 4px 0}
 code{background:#f4f4f0;padding:1px 5px;border-radius:3px}
 .ok{color:#1a7f37}.no{color:#b42318}
</style>
<h1>OTA 固件服务器</h1>
${fw ? `<table>
 <tr><td>状态</td><td class="ok">就绪</td></tr>
 <tr><td>版本</td><td>v${fw.ver}</td></tr>
 <tr><td>大小</td><td>${fw.size} 字节 (${(fw.size / 1024).toFixed(1)} KB)</td></tr>
 <tr><td>CRC32</td><td><code>0x${fw.crc.toString(16).toUpperCase().padStart(8, '0')}</code></td></tr>
 <tr><td>起始地址</td><td><code>0x${fw.base.toString(16).toUpperCase()}</code></td></tr>
 <tr><td>下载地址</td><td><code>http://本机IP:${PORT}/fw.bin</code></td></tr>
</table>
<p>把上面这个地址里的"本机IP"换成电脑的局域网地址，填进固件的
<code>esp8266_config.h</code> 里的 <code>OTA_SERVER_IP</code>。</p>`
        : `<p class="no">找不到 hex 文件，先在 Keil 里编译一次。</p>
<p><code>${HEX_PATH}</code></p>`}
`);
});

server.listen(PORT, '0.0.0.0', () => {
    console.log('========================================');
    console.log(' OTA 固件服务器已启动');
    console.log(` 本机访问   http://localhost:${PORT}`);
    console.log(` 板子访问   http://<本机IP>:${PORT}/fw.bin`);
    console.log('');
    console.log(' 本机 IP 用 ipconfig 查（看 WLAN 那一段）');
    console.log(' 板子必须和电脑连同一个 WiFi');
    console.log('========================================');
    loadFirmware();
});
