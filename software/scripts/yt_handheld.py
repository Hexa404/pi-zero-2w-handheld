#!/opt/youtube/python/bin/python3
"""Lightweight YouTube player and search TUI + Web Remote for RetroPie handheld.

Runs on 512x288 (64x36 console) composite screens with gpio-keys input and
hardware-accelerated omxplayer H.264+AAC playback via ALSA default.
"""

import argparse
import curses
import html
import json
import os
import queue
import re
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

YTDLP_PATH = "/opt/youtube/yt-dlp-py"
if os.path.exists(YTDLP_PATH) and YTDLP_PATH not in sys.path:
    sys.path.insert(0, YTDLP_PATH)

import yt_dlp  # noqa: E402

HISTORY_FILE = os.path.expanduser("~/.cache/yt_handheld_history.json")
FIFO_PATH = "/tmp/yt_stream.mkv"
WEB_PORT = 8088

DEFAULT_PRESETS = [
    "Lofi Hip Hop Radio",
    "Retro Gaming Soundtrack",
    "PS1 Longplay",
    "Musik Indonesia Akustik",
    "Nintendo Switch Trailer",
]

OSK_ROWS = [
    ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0"],
    ["Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P"],
    ["A", "S", "D", "F", "G", "H", "J", "K", "L", "-"],
    ["Z", "X", "C", "V", "B", "N", "M", "_", ".", "/"],
    ["SPACE", "DEL", "CLR", "CARI", "BATAL"],
]


def get_local_ip() -> str:
    """Return the active LAN/Wi-Fi IPv4 address for display."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


def format_duration(seconds) -> str:
    """Format integer duration seconds into MM:SS or H:MM:SS."""
    if not seconds:
        return "--:--"
    total = int(seconds)
    hours, rem = divmod(total, 3600)
    mins, secs = divmod(rem, 60)
    if hours > 0:
        return f"{hours}:{mins:02d}:{secs:02d}"
    return f"{mins}:{secs:02d}"


def load_history() -> list:
    """Load saved search queries or seed defaults on first run."""
    try:
        with open(HISTORY_FILE, "r", encoding="utf-8") as fh:
            data = json.load(fh)
            if isinstance(data, list) and data:
                return [str(x) for x in data[:12]]
    except (OSError, ValueError):
        pass
    return list(DEFAULT_PRESETS)


def save_history(query: str) -> None:
    """Prepend search query to history file cleanly."""
    clean = query.strip()
    if not clean:
        return
    items = [x for x in load_history() if x.lower() != clean.lower()]
    items.insert(0, clean)
    os.makedirs(os.path.dirname(HISTORY_FILE), exist_ok=True)
    with open(HISTORY_FILE, "w", encoding="utf-8") as fh:
        json.dump(items[:12], fh, indent=2)


def normalize_youtube_url(text: str) -> str:
    """Extract clean video URL when input is a YouTube link or 11-char ID."""
    val = text.strip()
    if re.fullmatch(r"[A-Za-z0-9_-]{11}", val):
        return f"https://www.youtube.com/watch?v={val}"
    if val.startswith(("http://", "https://")) and (
        "youtube.com" in val or "youtu.be" in val
    ):
        return val
    return ""


def search_videos(query: str, limit: int = 10) -> list:
    """Search YouTube via yt-dlp extract_flat without spawning a subprocess."""
    direct = normalize_youtube_url(query)
    if direct:
        ydl_opts = {
            "quiet": True,
            "no_warnings": True,
            "skip_download": True,
            "extract_flat": True,
        }
        with yt_dlp.YoutubeDL(ydl_opts) as ydl:
            info = ydl.extract_info(direct, download=False)
        vid = info.get("id") or ""
        return [
            {
                "id": vid,
                "title": info.get("title") or "YouTube Video",
                "duration": format_duration(info.get("duration")),
                "channel": info.get("channel") or info.get("uploader") or "",
                "url": f"https://www.youtube.com/watch?v={vid}" if vid else direct,
            }
        ]

    ydl_opts = {
        "quiet": True,
        "no_warnings": True,
        "extract_flat": True,
        "skip_download": True,
    }
    with yt_dlp.YoutubeDL(ydl_opts) as ydl:
        info = ydl.extract_info(f"ytsearch{limit}:{query}", download=False)

    results = []
    for entry in info.get("entries") or []:
        if not entry:
            continue
        vid = entry.get("id") or ""
        url = entry.get("url") or (
            f"https://www.youtube.com/watch?v={vid}" if vid else ""
        )
        if not url.startswith("http"):
            url = f"https://www.youtube.com/watch?v={url}"
        results.append(
            {
                "id": vid,
                "title": entry.get("title") or "Untitled",
                "duration": format_duration(entry.get("duration")),
                "channel": entry.get("channel") or entry.get("uploader") or "",
                "url": url,
            }
        )
    return results


def resolve_stream(video_url: str) -> dict:
    """Resolve H.264 <=480p video and AAC m4a audio URLs compatible with Pi GPU."""
    # Prefer 480p/360p H.264 + AAC m4a (hardware-decoded via omx-h264 on Pi Zero 2 W).
    fmt = (
        "135+140/134+140/133+140/"
        "bestvideo[vcodec^=avc1][height<=480]+bestaudio[acodec^=mp4a]/"
        "best[vcodec^=avc1][acodec!=none][height<=480]/"
        "bestvideo[vcodec^=avc1][height<=720]+bestaudio[acodec^=mp4a]"
    )
    ydl_opts = {
        "quiet": True,
        "no_warnings": True,
        "skip_download": True,
        "format": fmt,
    }
    with yt_dlp.YoutubeDL(ydl_opts) as ydl:
        info = ydl.extract_info(video_url, download=False)

    req_formats = info.get("requested_formats")
    if req_formats and len(req_formats) >= 2:
        return {
            "title": info.get("title") or "YouTube Video",
            "duration": format_duration(info.get("duration")),
            "video_url": req_formats[0]["url"],
            "audio_url": req_formats[1]["url"],
        }
    if info.get("url"):
        return {
            "title": info.get("title") or "YouTube Video",
            "duration": format_duration(info.get("duration")),
            "video_url": info["url"],
            "audio_url": None,
        }
    raise RuntimeError("Format stream H.264/AAC tidak tersedia untuk video ini.")


class PlaybackController:
    """Coordinates active playback state and web-remote requests."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.state = "idle"
        self.current_title = ""
        self.last_error = ""
        self.play_queue: queue.Queue = queue.Queue()
        self.stop_event = threading.Event()

    def set_status(self, state: str, title: str = "", error: str = "") -> None:
        with self.lock:
            self.state = state
            self.current_title = title
            self.last_error = error

    def get_status(self) -> dict:
        with self.lock:
            return {
                "state": self.state,
                "title": self.current_title,
                "error": self.last_error,
            }

    def enqueue_play(self, url: str, title: str = "") -> None:
        self.stop_event.set()
        self.play_queue.put({"url": url, "title": title})

    def request_stop(self) -> None:
        self.stop_event.set()


WEB_HTML = """<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>YouTube Handheld Remote</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #101216; color: #f1f5f9; }
  .wrap { max-width: 720px; margin: 0 auto; padding: 14px; }
  h1 { font-size: 1.2rem; margin: 0 0 10px; color: #f87171; }
  .status { background: #1e293b; border-radius: 10px; padding: 10px 12px; margin-bottom: 12px; font-size: 0.9rem; display: flex; justify-content: space-between; align-items: center; gap: 8px; }
  .row { display: flex; gap: 8px; margin-bottom: 12px; }
  input { flex: 1; padding: 10px 12px; border-radius: 8px; border: 1px solid #334155; background: #0f172a; color: #f8fafc; font-size: 1rem; }
  button { padding: 10px 14px; border-radius: 8px; border: 0; background: #ef4444; color: #fff; font-weight: 600; cursor: pointer; }
  button.sec { background: #334155; }
  button:disabled { opacity: 0.6; }
  .card { display: flex; gap: 10px; background: #1e293b; border-radius: 10px; padding: 8px; margin-bottom: 10px; align-items: center; }
  .card img { width: 112px; height: 63px; object-fit: cover; border-radius: 6px; background: #0f172a; flex-shrink: 0; }
  .meta { flex: 1; min-width: 0; }
  .title { font-size: 0.92rem; font-weight: 600; margin-bottom: 4px; line-height: 1.25; }
  .sub { font-size: 0.78rem; color: #94a3b8; }
</style>
</head>
<body>
<div class="wrap">
  <h1>YouTube Handheld Remote</h1>
  <div class="status">
    <div id="statusText">Status: Idle</div>
    <button class="sec" onclick="stopPlayback()">Stop</button>
  </div>
  <form class="row" onsubmit="doSearch(event)">
    <input id="q" type="search" placeholder="Cari video atau tempel link YouTube..." required>
    <button id="btnSearch" type="submit">Cari</button>
  </form>
  <div id="results"></div>
</div>
<script>
async function refreshStatus() {
  try {
    const r = await fetch('/api/status');
    const s = await r.json();
    let txt = 'Status: ' + s.state;
    if (s.title) txt += ' - ' + s.title;
    if (s.error) txt += ' (' + s.error + ')';
    document.getElementById('statusText').textContent = txt;
  } catch (e) {}
}
async function doSearch(e) {
  e.preventDefault();
  const q = document.getElementById('q').value.trim();
  if (!q) return;
  const btn = document.getElementById('btnSearch');
  const box = document.getElementById('results');
  btn.disabled = true;
  box.innerHTML = '<div class="sub">Mencari di YouTube...</div>';
  try {
    const r = await fetch('/api/search?q=' + encodeURIComponent(q));
    const data = await r.json();
    if (data.error) throw new Error(data.error);
    if (!data.items.length) {
      box.innerHTML = '<div class="sub">Tidak ada hasil.</div>';
      return;
    }
    box.innerHTML = '';
    for (const item of data.items) {
      const card = document.createElement('div');
      card.className = 'card';
      const thumb = item.id ? 'https://i.ytimg.com/vi/' + encodeURIComponent(item.id) + '/mqdefault.jpg' : '';
      const img = document.createElement('img');
      if (thumb) img.src = thumb;
      const meta = document.createElement('div');
      meta.className = 'meta';
      const t = document.createElement('div');
      t.className = 'title';
      t.textContent = item.title;
      const sub = document.createElement('div');
      sub.className = 'sub';
      sub.textContent = [item.channel, item.duration].filter(Boolean).join(' • ');
      meta.appendChild(t);
      meta.appendChild(sub);
      const playBtn = document.createElement('button');
      playBtn.textContent = 'Play';
      playBtn.onclick = () => playVideo(item.url, item.title);
      card.appendChild(img);
      card.appendChild(meta);
      card.appendChild(playBtn);
      box.appendChild(card);
    }
  } catch (err) {
    box.innerHTML = '<div class="sub">Error: ' + err.message + '</div>';
  } finally {
    btn.disabled = false;
  }
}
async function playVideo(url, title) {
  await fetch('/api/play', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({url, title})
  });
  refreshStatus();
}
async function stopPlayback() {
  await fetch('/api/stop', {method: 'POST'});
  refreshStatus();
}
setInterval(refreshStatus, 1500);
refreshStatus();
</script>
</body>
</html>
"""


def make_handler(ctrl: PlaybackController):
    """Build HTTP request handler bound to PlaybackController."""

    class RemoteHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def _send_json(self, code: int, payload: dict) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path == "/":
                raw = WEB_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            if parsed.path == "/api/status":
                self._send_json(200, ctrl.get_status())
                return

            if parsed.path == "/api/search":
                qs = urllib.parse.parse_qs(parsed.query)
                query = (qs.get("q") or [""])[0].strip()
                if not query:
                    self._send_json(400, {"error": "Query kosong"})
                    return
                try:
                    items = search_videos(query, limit=12)
                    save_history(query)
                    self._send_json(200, {"items": items})
                except Exception as exc:
                    self._send_json(500, {"error": str(exc)})
                return

            self._send_json(404, {"error": "Not found"})

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length") or "0")
            body = self.rfile.read(length) if length > 0 else b"{}"
            if self.path == "/api/play":
                try:
                    data = json.loads(body.decode("utf-8"))
                    url = str(data.get("url") or "").strip()
                    title = str(data.get("title") or url).strip()
                    if not url:
                        self._send_json(400, {"error": "URL kosong"})
                        return
                    ctrl.enqueue_play(url, title)
                    self._send_json(200, {"ok": True})
                except Exception as exc:
                    self._send_json(400, {"error": str(exc)})
                return

            if self.path == "/api/stop":
                ctrl.request_stop()
                self._send_json(200, {"ok": True})
                return

            self._send_json(404, {"error": "Not found"})

    return RemoteHandler


def start_web_server(ctrl: PlaybackController, port: int = WEB_PORT):
    """Start daemon web remote server on all interfaces."""
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(ctrl))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


def _cleanup_processes(ff_proc, omx_proc) -> None:
    """Terminate ffmpeg/omxplayer processes and FIFO cleanly."""
    for proc in (omx_proc, ff_proc):
        if proc and proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
    deadline = time.time() + 1.5
    for proc in (omx_proc, ff_proc):
        if not proc:
            continue
        while proc.poll() is None and time.time() < deadline:
            time.sleep(0.05)
        if proc.poll() is None:
            try:
                proc.kill()
            except OSError:
                pass
        try:
            proc.wait(timeout=0.5)
        except Exception:
            pass
    try:
        if os.path.exists(FIFO_PATH):
            os.unlink(FIFO_PATH)
    except OSError:
        pass


def play_video(ctrl: PlaybackController, video_url: str, title: str) -> str:
    """Resolve and play a YouTube video fullscreen via omxplayer. Returns error string or ''."""
    ctrl.stop_event.clear()
    ctrl.set_status("resolving", title)

    sys.stdout.write("\033[2J\033[H")
    sys.stdout.write(f"Memuat stream:\n{title[:60]}\n\nMohon tunggu...\n")
    sys.stdout.flush()

    try:
        stream = resolve_stream(video_url)
    except Exception as exc:
        err = str(exc)
        ctrl.set_status("error", title, err)
        return err

    resolved_title = stream["title"] or title
    ctrl.set_status("playing", resolved_title)

    sys.stdout.write("\033[2J\033[H")
    sys.stdout.write(
        f"Memutar: {resolved_title[:54]}\n"
        "A/START: Pause  |  UP/DOWN: Volume\n"
        "B/L1/MENU: Stop & Kembali\n"
    )
    sys.stdout.flush()

    ff_proc = None
    omx_proc = None
    stdin_fd = sys.stdin.fileno()
    old_tty = None

    try:
        old_tty = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)

        if stream["audio_url"]:
            if os.path.exists(FIFO_PATH):
                os.unlink(FIFO_PATH)
            os.mkfifo(FIFO_PATH)
            ff_cmd = [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-reconnect",
                "1",
                "-reconnect_streamed",
                "1",
                "-reconnect_delay_max",
                "3",
                "-i",
                stream["video_url"],
                "-i",
                stream["audio_url"],
                "-map",
                "0:v:0",
                "-map",
                "1:a:0",
                "-c",
                "copy",
                "-f",
                "matroska",
                FIFO_PATH,
            ]
            ff_proc = subprocess.Popen(
                ff_cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            media_target = FIFO_PATH
        else:
            media_target = stream["video_url"]

        omx_cmd = [
            "omxplayer",
            "--aspect-mode",
            "letterbox",
            "-o",
            "alsa:default",
            media_target,
        ]
        omx_proc = subprocess.Popen(
            omx_cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        # Relay handheld gpio-keys on tty1 directly into omxplayer stdin pipe.
        while omx_proc.poll() is None:
            if ctrl.stop_event.is_set():
                try:
                    omx_proc.stdin.write(b"q")
                    omx_proc.stdin.flush()
                except OSError:
                    pass
                break

            ready, _, _ = select.select([stdin_fd], [], [], 0.08)
            if not ready:
                continue

            ch = os.read(stdin_fd, 8)
            if not ch:
                continue

            cmd_bytes = b""
            if ch in (b"z", b"Z", b"\r", b"\n", b" "):
                cmd_bytes = b"p"
            elif ch in (b"x", b"X", b"q", b"Q", b"\x1b"):
                cmd_bytes = b"q"
            elif ch == b"\x1b[A":
                cmd_bytes = b"+"
            elif ch == b"\x1b[B":
                cmd_bytes = b"-"
            elif ch in (b"s", b"S"):
                cmd_bytes = b"z"

            if cmd_bytes and omx_proc.stdin:
                try:
                    omx_proc.stdin.write(cmd_bytes)
                    omx_proc.stdin.flush()
                except OSError:
                    break
                if cmd_bytes == b"q":
                    break

        return ""
    finally:
        _cleanup_processes(ff_proc, omx_proc)
        if old_tty is not None:
            try:
                termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)
            except termios.error:
                pass
        # Flush any leftover key presses so curses doesn't immediately double-act.
        try:
            termios.tcflush(stdin_fd, termios.TCIFLUSH)
        except termios.error:
            pass
        ctrl.stop_event.clear()
        ctrl.set_status("idle")


def safe_addstr(win, y: int, x: int, text: str, attr: int = 0) -> None:
    """Write string clipped to window dimensions without throwing curses error."""
    h, w = win.getmaxyx()
    if y < 0 or y >= h or x >= w:
        return
    max_len = max(0, w - x - 1)
    if max_len <= 0:
        return
    try:
        win.addnstr(y, x, text, max_len, attr)
    except curses.error:
        pass


def draw_frame(win, title: str, footer: str) -> None:
    """Draw consistent top header bar and bottom control hint bar."""
    h, w = win.getmaxyx()
    win.erase()
    safe_addstr(win, 0, 0, (" " + title).ljust(w - 1), curses.color_pair(1) | curses.A_BOLD)
    safe_addstr(win, h - 1, 0, (" " + footer).ljust(w - 1), curses.color_pair(2))


def show_message(
    win,
    title: str,
    message: str,
    wait_key: bool = True,
    ctrl: PlaybackController = None,
) -> None:
    """Display centered wrapped message dialog."""
    h, w = win.getmaxyx()
    draw_frame(win, title, "A/START: OK" if wait_key else "Mohon tunggu...")
    lines = []
    for raw in message.splitlines():
        while len(raw) > w - 6:
            lines.append(raw[: w - 6])
            raw = raw[w - 6 :]
        lines.append(raw)
    start_y = max(3, (h - len(lines)) // 2)
    for idx, line in enumerate(lines[: h - 5]):
        safe_addstr(win, start_y + idx, 3, line)
    win.refresh()
    if wait_key:
        win.nodelay(True)
        while True:
            if ctrl is not None and not ctrl.play_queue.empty():
                break
            key = win.getch()
            if key in (ord("z"), ord("Z"), ord("x"), ord("X"), ord("\n"), ord("\r"), 10, 13, 27):
                break
            time.sleep(0.06)


def osk_input(win, initial: str = "") -> str:
    """Render D-Pad friendly On-Screen Keyboard and return query or ''."""
    text = initial
    row, col = 1, 0
    win.nodelay(True)

    while True:
        h, w = win.getmaxyx()
        draw_frame(
            win,
            "YOUTUBE - CARI VIDEO",
            "D-Pad:Pilih  A:Ketik  X:Hapus  R1:Spasi  Y:Cari  B:Batal",
        )
        safe_addstr(win, 2, 2, "Ketik kata kunci:")
        box = f"> {text}_".ljust(max(10, w - 5))
        safe_addstr(win, 3, 2, box[: w - 4], curses.color_pair(3) | curses.A_BOLD)

        start_y = 6
        for r_idx, keys in enumerate(OSK_ROWS):
            x_cur = 2
            step = 5 if r_idx < 4 else 11
            for c_idx, label in enumerate(keys):
                disp = f" {label} " if r_idx < 4 else f"[{label}]"
                attr = curses.color_pair(3) | curses.A_BOLD if (r_idx == row and c_idx == col) else 0
                safe_addstr(win, start_y + r_idx * 3, x_cur, disp, attr)
                x_cur += step

        win.refresh()
        key = win.getch()
        if key == -1:
            time.sleep(0.05)
            continue

        if key == curses.KEY_UP:
            row = (row - 1) % len(OSK_ROWS)
            col = min(col, len(OSK_ROWS[row]) - 1)
        elif key == curses.KEY_DOWN:
            row = (row + 1) % len(OSK_ROWS)
            col = min(col, len(OSK_ROWS[row]) - 1)
        elif key == curses.KEY_LEFT:
            col = (col - 1) % len(OSK_ROWS[row])
        elif key == curses.KEY_RIGHT:
            col = (col + 1) % len(OSK_ROWS[row])
        elif key in (ord("x"), ord("X"), ord("q"), ord("Q"), 27):
            return ""
        elif key in (ord("a"), ord("A"), curses.KEY_BACKSPACE, 127, 8):
            text = text[:-1]
        elif key in (ord("w"), ord("W"), ord(" ")):
            text += " "
        elif key in (ord("s"), ord("S")):
            if text.strip():
                return text.strip()
        elif key in (ord("z"), ord("Z"), ord("\n"), ord("\r"), 10, 13, curses.KEY_ENTER):
            chosen = OSK_ROWS[row][col]
            if chosen == "SPACE":
                text += " "
            elif chosen == "DEL":
                text = text[:-1]
            elif chosen == "CLR":
                text = ""
            elif chosen == "CARI":
                if text.strip():
                    return text.strip()
            elif chosen == "BATAL":
                return ""
            else:
                text += chosen.lower()


def select_from_list(
    win,
    ctrl: PlaybackController,
    title: str,
    items: list,
    label_fn,
    sub_fn=None,
) -> int:
    """Generic scrollable list menu returning selected index or -1 (back) / -2 (remote)."""
    idx = 0
    top = 0
    win.nodelay(True)

    while True:
        if not ctrl.play_queue.empty():
            return -2

        h, w = win.getmaxyx()
        per_item = 2 if sub_fn else 1
        visible = max(1, (h - 5) // per_item)
        if idx < top:
            top = idx
        elif idx >= top + visible:
            top = idx - visible + 1

        draw_frame(win, title, "D-Pad:Navigasi   A/START:Pilih   B/MENU:Kembali")
        if not items:
            safe_addstr(win, 4, 3, "(Daftar kosong)")
        else:
            for slot in range(visible):
                item_idx = top + slot
                if item_idx >= len(items):
                    break
                y = 2 + slot * per_item
                is_sel = item_idx == idx
                attr = curses.color_pair(3) | curses.A_BOLD if is_sel else 0
                prefix = "> " if is_sel else "  "
                safe_addstr(win, y, 1, (prefix + label_fn(items[item_idx])).ljust(w - 2), attr)
                if sub_fn:
                    sub_attr = curses.color_pair(4)
                    safe_addstr(win, y + 1, 3, sub_fn(items[item_idx]), sub_attr)

        win.refresh()
        key = win.getch()
        if key == -1:
            time.sleep(0.06)
            continue
        if key == curses.KEY_UP and items:
            idx = (idx - 1) % len(items)
        elif key == curses.KEY_DOWN and items:
            idx = (idx + 1) % len(items)
        elif key in (ord("z"), ord("Z"), ord("\n"), ord("\r"), 10, 13, curses.KEY_ENTER) and items:
            return idx
        elif key in (ord("x"), ord("X"), ord("q"), ord("Q"), 27):
            return -1


def run_search_and_browse(win, ctrl: PlaybackController, query: str) -> None:
    """Search YouTube for query and let user pick video to play."""
    show_message(win, "YOUTUBE", f"Mencari:\n{query}\n\nMohon tunggu...", wait_key=False)
    try:
        results = search_videos(query, limit=10)
        save_history(query)
    except Exception as exc:
        show_message(win, "YOUTUBE ERROR", f"Gagal mencari:\n{exc}")
        return

    if not results:
        show_message(win, "YOUTUBE", "Tidak ada hasil ditemukan.")
        return

    while True:
        choice = select_from_list(
            win,
            ctrl,
            f"HASIL: {query[:36]}",
            results,
            lambda it: it["title"],
            lambda it: f"[{it['duration']}] {it['channel']}",
        )
        if choice == -1:
            return
        if choice == -2:
            return
        item = results[choice]
        curses.endwin()
        err = play_video(ctrl, item["url"], item["title"])
        win.refresh()
        if err:
            show_message(win, "GAGAL MEMUTAR", err)


def handle_remote_queue(win, ctrl: PlaybackController) -> None:
    """Play any video queued by the browser Web Remote."""
    while not ctrl.play_queue.empty():
        req = ctrl.play_queue.get_nowait()
        curses.endwin()
        err = play_video(ctrl, req["url"], req["title"])
        win.refresh()
        if err:
            show_message(win, "REMOTE ERROR", err)


def tui_main(stdscr, ctrl: PlaybackController) -> None:
    """Main interactive curses menu loop."""
    curses.curs_set(0)
    curses.set_escdelay(25)
    if curses.has_colors():
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_WHITE, curses.COLOR_RED)
        curses.init_pair(2, curses.COLOR_BLACK, curses.COLOR_WHITE)
        curses.init_pair(3, curses.COLOR_BLACK, curses.COLOR_CYAN)
        curses.init_pair(4, curses.COLOR_YELLOW, -1)

    menu_items = [
        ("Cari Video (Keyboard Layar)", "Ketik kata kunci langsung dengan D-Pad"),
        ("Riwayat & Preset Pencarian", "Pilih topik populer atau pencarian terakhir"),
        ("Remote Browser HP / Laptop", "Cari & putar YouTube lewat browser HP"),
        ("Keluar ke RetroPie", "Kembali ke menu Ports / EmulationStation"),
    ]

    idx = 0
    stdscr.nodelay(True)

    while True:
        if not ctrl.play_queue.empty():
            handle_remote_queue(stdscr, ctrl)
            continue

        ip = get_local_ip()
        h, w = stdscr.getmaxyx()
        draw_frame(
            stdscr,
            "YOUTUBE HANDHELD",
            "D-Pad:Pilih  A/START:Buka  B/MENU:Keluar",
        )
        safe_addstr(stdscr, 2, 2, f"Remote Web: http://{ip}:{WEB_PORT}", curses.color_pair(4) | curses.A_BOLD)
        safe_addstr(stdscr, 3, 2, "-" * max(10, w - 4))

        for m_idx, (title, desc) in enumerate(menu_items):
            y = 5 + m_idx * 3
            is_sel = m_idx == idx
            attr = curses.color_pair(3) | curses.A_BOLD if is_sel else curses.A_BOLD
            prefix = "> " if is_sel else "  "
            safe_addstr(stdscr, y, 2, (prefix + title).ljust(w - 4), attr)
            safe_addstr(stdscr, y + 1, 4, desc)

        stdscr.refresh()
        key = stdscr.getch()
        if key == -1:
            time.sleep(0.06)
            continue

        if key == curses.KEY_UP:
            idx = (idx - 1) % len(menu_items)
        elif key == curses.KEY_DOWN:
            idx = (idx + 1) % len(menu_items)
        elif key in (ord("x"), ord("X"), ord("q"), ord("Q"), 27):
            return
        elif key in (ord("z"), ord("Z"), ord("\n"), ord("\r"), 10, 13, curses.KEY_ENTER):
            if idx == 0:
                query = osk_input(stdscr)
                if query:
                    run_search_and_browse(stdscr, ctrl, query)
            elif idx == 1:
                history = load_history()
                sel = select_from_list(
                    stdscr,
                    ctrl,
                    "RIWAYAT & PRESET",
                    history,
                    lambda s: s,
                )
                if sel == -2:
                    handle_remote_queue(stdscr, ctrl)
                elif sel >= 0:
                    run_search_and_browse(stdscr, ctrl, history[sel])
            elif idx == 2:
                ip = get_local_ip()
                show_message(
                    stdscr,
                    "REMOTE BROWSER HP / LAPTOP",
                    f"1. Pastikan HP/Laptop di Wi-Fi sama\n"
                    f"2. Buka browser ke:\n   http://{ip}:{WEB_PORT}\n"
                    f"3. Cari atau tempel link YouTube,\n   lalu tekan tombol Play!\n\n"
                    f"Video akan otomatis diputar\nlangsung di layar handheld ini.",
                    ctrl=ctrl,
                )
            elif idx == 3:
                return


def main() -> int:
    parser = argparse.ArgumentParser(description="YouTube Handheld for RetroPie")
    parser.add_argument("--test-search", help="Run JSON search self-test and exit")
    parser.add_argument("--test-resolve", help="Run stream resolve self-test and exit")
    args = parser.parse_args()

    if args.test_search:
        print(json.dumps(search_videos(args.test_search, limit=5), indent=2))
        return 0

    if args.test_resolve:
        stream = resolve_stream(args.test_resolve)
        print(
            json.dumps(
                {
                    "title": stream["title"],
                    "duration": stream["duration"],
                    "has_video": bool(stream["video_url"]),
                    "has_audio": bool(stream["audio_url"]),
                },
                indent=2,
            )
        )
        return 0

    ctrl = PlaybackController()
    server = start_web_server(ctrl, WEB_PORT)
    try:
        curses.wrapper(tui_main, ctrl)
    finally:
        server.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
