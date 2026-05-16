"""
oled_animations.oled_lottie
───────────────────────────
Core Lottie-to-OLED rendering and playback logic.
Import this from the ROS node or CLI — never run directly.

Dependencies (provided by the package-local venv):
    rlottie-python, luma.oled, Pillow
"""

from __future__ import annotations

import os
import time
from pathlib import Path
from typing import Optional, List, Tuple

# ── Pillow (in venv) ──────────────────────────────────────────────────────────
from PIL import Image, ImageOps

# ── rlottie (in venv) ─────────────────────────────────────────────────────────
from rlottie_python import LottieAnimation

# ── OLED ──────────────────────────────────────────────────────────────────────
try:
    from luma.core.interface.serial import i2c
    from luma.oled.device import ssd1306, sh1106

    _DRIVERS = {"ssd1306": ssd1306, "sh1106": sh1106}

    _serial = i2c(port=1, address=0x3C)
    device = ssd1306(_serial)
    W, H = device.width, device.height  # 128 × 64
    OLED_OK = True
except Exception as _e:
    import sys

    print(
        f"[oled_lottie] WARN: OLED unavailable ({_e}). Dry-run mode.", file=sys.stderr
    )
    OLED_OK = False
    W, H = 128, 64
    _DRIVERS = {}


def init_device(driver: str = "ssd1306", port: int = 1, address: int = 0x3C) -> None:
    """
    Reinitialise the module-level luma device.
    Call from oled_node after bootstrap() so the Lottie renderer uses
    the same driver (ssd1306 / sh1106) as the node's own device.
    """
    global device, W, H, OLED_OK
    if not _DRIVERS:
        return  # import failed earlier — stay in dry-run
    try:
        from luma.core.interface.serial import i2c as _luma_i2c
        drv_cls = _DRIVERS.get(driver, ssd1306)
        _ser    = _luma_i2c(port=port, address=address)
        device  = drv_cls(_ser)
        W, H    = device.width, device.height
        OLED_OK = True
    except Exception as exc:
        import sys
        print(f"[oled_lottie] init_device failed: {exc}", file=sys.stderr)
        OLED_OK = False


# ─────────────────────────────────────────────────────────────────────────────
# Icon discovery
# ─────────────────────────────────────────────────────────────────────────────


def find_icon(icon_id: str, icons_dir: Path) -> Optional[Path]:
    """
    Locate a Lottie JSON by icon id inside icons_dir.
    Resolution order:
      1. Exact:     <icons_dir>/<any_cat>/<icon_id>/<icon_id>.json
      2. Substring: any .json whose stem contains icon_id (case-insensitive)
    """
    # Exact
    for p in icons_dir.rglob(f"{icon_id}/{icon_id}.json"):
        return p
    # Substring fallback
    needle = icon_id.lower().replace("_", "-")
    for p in icons_dir.rglob("*.json"):
        if needle in p.stem.lower():
            return p
    return None


def list_icons(icons_dir: Path, filter_str: str = "") -> None:
    needle = filter_str.lower()
    total = 0
    for cat_dir in sorted(icons_dir.iterdir()):
        if not cat_dir.is_dir():
            continue
        if needle and needle not in cat_dir.name.lower():
            icons = [
                p.parent.name
                for p in cat_dir.rglob("*.json")
                if needle in p.parent.name.lower()
            ]
        else:
            icons = sorted(p.parent.name for p in cat_dir.rglob("*.json"))
        if not icons:
            continue
        print(f"\n  [{cat_dir.name}]  ({len(icons)})")
        cols = 4
        for i in range(0, len(icons), cols):
            print("    " + "  ".join(f"{n:<28}" for n in icons[i : i + cols]))
        total += len(icons)
    print(f"\n  {total} total")


# ─────────────────────────────────────────────────────────────────────────────
# Sequence parsing
# ─────────────────────────────────────────────────────────────────────────────


def parse_seq(seq_str: str) -> List[Tuple[str, Optional[float]]]:
    """
    "search:2, spinner-1:1.5, check"
    → [("search", 2.0), ("spinner-1", 1.5), ("check", None)]
    """
    entries = []
    for part in seq_str.split(","):
        part = part.strip()
        if not part:
            continue
        if ":" in part:
            icon_id, dur = part.split(":", 1)
            entries.append((icon_id.strip(), float(dur.strip())))
        else:
            entries.append((part.strip(), None))
    return entries


# ─────────────────────────────────────────────────────────────────────────────
# Rendering
# ─────────────────────────────────────────────────────────────────────────────


def _render_frame(
    anim,
    frame_no: int,
    size: int = 56,
    threshold: int = 110,
    invert: bool = False,
    dither: bool = False,
) -> Image.Image:
    rgba = anim.render_pillow_frame(frame_no, width=size, height=size)

    # Flatten alpha onto black
    bg = Image.new("RGBA", (size, size), (0, 0, 0, 255))
    bg.paste(rgba, mask=rgba.split()[3])
    grey = bg.convert("L")

    bw = (
        grey.convert("1")
        if dither
        else grey.point(lambda p: 255 if p >= threshold else 0, "1")
    )

    # Auto-invert if icon is invisible (< 5% white pixels = dark icon on black)
    import numpy as np

    arr = np.array(bw)
    white_ratio = arr.mean()  # 1-bit: mean = fraction of white pixels
    if white_ratio < 0.05:
        bw = ImageOps.invert(bw.convert("L")).convert("1")

    # Manual invert on top if requested
    if invert:
        bw = ImageOps.invert(bw.convert("L")).convert("1")

    canvas = Image.new("1", (W, H), 0)
    canvas.paste(bw, ((W - size) // 2, (H - size) // 2))
    return canvas


# ─────────────────────────────────────────────────────────────────────────────
# Playback
# ─────────────────────────────────────────────────────────────────────────────


def play(
    json_path: Path,
    loops: int = 1,
    fps: float = None,
    duration: float = None,
    threshold: int = 110,
    invert: bool = False,
    dither: bool = False,
    size: int = 56,
    stop_event=None,  # threading.Event — checked each frame
    verbose: bool = True,
) -> None:
    """
    Play one animation.

    stop_event  — pass a threading.Event to allow external cancellation
                  (e.g. from a ROS node that receives a new command).
    """
    anim = LottieAnimation.from_file(str(json_path))
    fc = anim.lottie_animation_get_totalframe()
    efps = fps if fps else anim.lottie_animation_get_framerate()
    spf = 1.0 / max(efps, 1.0)

    if verbose:
        mode = f"{duration:.1f}s" if duration else ("∞" if loops == 0 else f"{loops}×")
        print(f"  ▶  {json_path.parent.name:<28}  {fc}f @ {efps:.0f}fps  [{mode}]")

    deadline = (time.monotonic() + duration) if duration else None
    loop_count = 0

    while True:
        for f in range(fc):
            if stop_event and stop_event.is_set():
                return

            t0 = time.monotonic()
            frame = _render_frame(anim, f, size, threshold, invert, dither)
            if OLED_OK:
                device.display(frame)

            if deadline and time.monotonic() >= deadline:
                return

            sleep = max(0.0, spf - (time.monotonic() - t0))
            if sleep:
                time.sleep(sleep)

        loop_count += 1
        if not duration and loops != 0 and loop_count >= loops:
            break


def play_sequence(
    sequence: List[Tuple[str, Optional[float]]],
    icons_dir: Path,
    loops: int = 1,
    fps: float = None,
    threshold: int = 110,
    invert: bool = False,
    dither: bool = False,
    size: int = 56,
    stop_event=None,
) -> None:
    """Play a list of (icon_id, duration_or_None) entries."""
    # Resolve all paths upfront
    resolved = []
    for icon_id, dur in sequence:
        path = find_icon(icon_id, icons_dir)
        if path is None:
            raise FileNotFoundError(
                f"Icon not found: '{icon_id}' — run --list to see available icons"
            )
        resolved.append((path, dur))

    seq_count = 0
    while True:
        for path, dur in resolved:
            if stop_event and stop_event.is_set():
                return
            play(
                path,
                loops=0 if dur else 1,
                fps=fps,
                duration=dur,
                threshold=threshold,
                invert=invert,
                dither=dither,
                size=size,
                stop_event=stop_event,
            )

        seq_count += 1
        if loops != 0 and seq_count >= loops:
            break


def cleanup():
    if OLED_OK:
        try:
            device.cleanup()
        except Exception:
            pass
