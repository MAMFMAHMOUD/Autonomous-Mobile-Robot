"""
oled_screens.py — Screen renderers for the unified OLED display node.

Every function accepts a state dict and returns a PIL Image.Image
(mode "1", 128×64 pixels).  The node owns the luma device and calls
device.display(img) — renderers never touch hardware directly.

Renderers
─────────
  render_status(state)         System info: mode, IP, CPU, RAM, uptime.
  render_navigating(state)     Nav2 goal: distance, progress bar, velocity.
  render_mapping(state)        SLAM: node count, velocity, scan indicator.
  render_notification(state)   Timed popup: level + short message.

State dict keys — see each function's docstring for the full list.
Missing keys fall back to safe defaults so partial state is always safe.
"""

from __future__ import annotations
import time
from PIL import Image, ImageDraw, ImageFont

W, H = 128, 64  # SSD1306 dimensions


# ── Font cache ────────────────────────────────────────────────────────────────

_REGULAR = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/truetype/freefont/FreeSans.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
]
_BOLD = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/truetype/freefont/FreeSansBold.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
    "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf",
]

_fcache: dict = {}


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    key = (size, bold)
    if key in _fcache:
        return _fcache[key]
    for path in _BOLD if bold else _REGULAR:
        try:
            f = ImageFont.truetype(path, size)
            _fcache[key] = f
            return f
        except (IOError, OSError):
            pass
    f = ImageFont.load_default()
    _fcache[key] = f
    return f


def _tw(text: str, font) -> int:
    """Pixel width of rendered text."""
    try:
        return font.getbbox(text)[2]
    except AttributeError:
        return font.getsize(text)[0]  # type: ignore[attr-defined]


# ── Shared drawing primitives ─────────────────────────────────────────────────


def _sep(d: ImageDraw.ImageDraw, y: int) -> None:
    """Full-width 1px horizontal separator."""
    d.line([(0, y), (W - 1, y)], fill=1, width=1)


def _hbar(d: ImageDraw.ImageDraw, x: int, y: int, w: int, h: int, pct: float) -> None:
    """Outlined horizontal progress bar.  pct clamped to 0.0–1.0."""
    pct = max(0.0, min(1.0, pct))
    d.rectangle([x, y, x + w - 1, y + h - 1], outline=1, fill=0)
    filled = int((w - 2) * pct)
    if filled > 0:
        d.rectangle([x + 1, y + 1, x + filled, y + h - 2], fill=1)


def _truncate(text: str, font, max_px: int) -> str:
    """Shorten text with an ellipsis so it fits within max_px pixels."""
    if _tw(text, font) <= max_px:
        return text
    ell = "..."
    while text and _tw(text + ell, font) > max_px:
        text = text[:-1]
    return text + ell


# ── STATUS screen ─────────────────────────────────────────────────────────────


def render_status(state: dict) -> Image.Image:
    """
    System status screen.

    Layout (128×64)
    ───────────────
      y= 1   Mode name  (13pt bold)
      y=17   ── separator ──
      y=20   IP address  (9pt)
      y=33   CPU ███░░░  XX%  (8pt label + inline bar)
      y=44   RAM ███░░░  XX%
      y=55   up H:MM:SS  (8pt)

    State keys
    ──────────
    mode_name : str    Robot mode label.   default "IDLE"
    ip        : str    IPv4 address.       default "—"
    cpu_pct   : float  CPU usage 0–100.    default 0
    ram_pct   : float  RAM usage 0–100.    default 0
    uptime_s  : float  Seconds since boot. default 0
    """
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)

    fL = _font(13, bold=True)
    fM = _font(9)
    fS = _font(8)

    # Mode name
    mode = str(state.get("mode_name", "IDLE")).upper()
    d.text((2, 1), mode, font=fL, fill=1)
    _sep(d, 17)

    # IP address
    d.text((2, 20), str(state.get("ip", "—")), font=fM, fill=1)

    # CPU bar
    cpu = float(state.get("cpu_pct", 0.0))
    lbl_cpu = f"CPU {cpu:3.0f}%"
    d.text((2, 33), lbl_cpu, font=fS, fill=1)
    lw = _tw(lbl_cpu, fS) + 3
    _hbar(d, lw, 35, W - lw - 2, 5, cpu / 100.0)

    # RAM bar
    ram = float(state.get("ram_pct", 0.0))
    lbl_ram = f"RAM {ram:3.0f}%"
    d.text((2, 44), lbl_ram, font=fS, fill=1)
    lw2 = _tw(lbl_ram, fS) + 3
    _hbar(d, lw2, 46, W - lw2 - 2, 5, ram / 100.0)

    # Uptime
    ut = float(state.get("uptime_s", 0.0))
    hrs = int(ut // 3600)
    mns = int((ut % 3600) // 60)
    scs = int(ut % 60)
    d.text((2, 55), f"up {hrs}:{mns:02d}:{scs:02d}", font=fS, fill=1)

    return img


# ── NAVIGATING screen ─────────────────────────────────────────────────────────


def render_navigating(state: dict) -> Image.Image:
    """
    Nav2 goal tracking screen.

    Layout (128×64)
    ───────────────
      y= 1   "NAVIGATING"  (9pt)
      y=13   ── separator ──
      y=16   Distance large, centred  (18pt) — e.g. "1.8 m"
      y=41   Progress bar full-width  (6px tall)
      y=50   Velocity left / ETA right  (8pt)

    State keys
    ──────────
    distance_m  : float       Metres remaining.            default 0.0
    progress    : float       0.0–1.0 fraction complete.   default 0.0
    linear_vel  : float       Forward velocity m/s.        default 0.0
    eta_s       : float|None  Estimated seconds left.      default None
    """
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)

    fH = _font(9)
    fBig = _font(18)
    fS = _font(8)

    d.text((2, 1), "NAVIGATING", font=fH, fill=1)
    _sep(d, 13)

    dist = float(state.get("distance_m", 0.0))
    dist_str = f"{dist:.1f} m"
    tw = _tw(dist_str, fBig)
    d.text(((W - tw) // 2, 16), dist_str, font=fBig, fill=1)

    _hbar(d, 2, 41, W - 4, 6, float(state.get("progress", 0.0)))

    vel_str = f"{float(state.get('linear_vel', 0.0)):.2f} m/s"
    d.text((2, 51), vel_str, font=fS, fill=1)

    eta = state.get("eta_s")
    if eta is not None and eta >= 0:
        eta_str = f"~{int(eta)}s"
        d.text((W - _tw(eta_str, fS) - 2, 51), eta_str, font=fS, fill=1)

    return img


# ── MAPPING screen ────────────────────────────────────────────────────────────


def render_mapping(state: dict) -> Image.Image:
    """
    SLAM mapping status screen.

    Layout (128×64)
    ───────────────
      y= 1   "MAPPING"  (9pt)
      y=13   ── separator ──
      y=17   Node / cell count  (13pt)
      y=34   Velocity  (9pt)
      y=54   Cycling "scanning..." indicator  (8pt, bottom-right)

    State keys
    ──────────
    linear_vel : float  Forward velocity m/s.           default 0.0
    map_nodes  : int    Known cells / SLAM node count.  default 0
    """
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)

    fH = _font(9)
    fB = _font(13)
    fS = _font(8)

    d.text((2, 1), "MAPPING", font=fH, fill=1)
    _sep(d, 13)

    nodes = int(state.get("map_nodes", 0))
    nodes_str = f"{nodes:,} cells"
    d.text((2, 17), nodes_str, font=fB, fill=1)

    vel = float(state.get("linear_vel", 0.0))
    d.text((2, 34), f"{vel:.2f} m/s", font=fH, fill=1)

    # Cycling scan-dot animation driven by wall-clock time
    n_dots = int(time.monotonic() * 1.5) % 4
    scan_str = "scanning" + "." * n_dots
    d.text((W - _tw(scan_str, fS) - 2, 54), scan_str, font=fS, fill=1)

    return img


# ── NOTIFICATION screen ───────────────────────────────────────────────────────


def render_notification(state: dict) -> Image.Image:
    """
    Timed notification popup.

    Layout (128×64) — white-outlined box on black background
    ──────────────────────────────────────────────────────────
      Outer box: (6,10)→(121,53)  — 2px border for visibility
      Inner area: black, white text
        y=14   Level icon + label  e.g. "[!] WARN"  (9pt bold)
        y=26   ── inner separator ──
        y=30   Message text  (9pt, truncated to fit)

    State keys
    ──────────
    level   : str  "INFO" | "WARN" | "ERROR"  default "INFO"
    message : str  Short message text.         default ""
    """
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)

    fT = _font(9, bold=True)
    fM = _font(9)

    level = str(state.get("level", "INFO")).upper()
    message = str(state.get("message", ""))

    bx0, by0 = 6, 10
    bx1, by1 = W - 7, H - 11  # 121, 53

    # Double-line border for visual weight
    d.rectangle([bx0, by0, bx1, by1], outline=1, fill=0)
    d.rectangle([bx0 + 1, by0 + 1, bx1 - 1, by1 - 1], outline=1, fill=0)

    # Level label with icon prefix
    icons = {"INFO": "[i]", "WARN": "[!]", "ERROR": "[x]"}
    label = f"{icons.get(level, '[?]')} {level}"
    d.text((bx0 + 5, by0 + 4), label, font=fT, fill=1)

    # Inner separator
    sep_y = by0 + 17
    d.line([(bx0 + 4, sep_y), (bx1 - 4, sep_y)], fill=1, width=1)

    # Message — truncated to fit inside the box
    max_px = bx1 - bx0 - 10
    d.text((bx0 + 5, sep_y + 4), _truncate(message, fM, max_px), font=fM, fill=1)

    return img
