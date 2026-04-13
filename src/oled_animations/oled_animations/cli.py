"""
oled_animations.cli
────────────────────
Argparse entry point for the oled_play CLI wrapper.
Run via:  oled_play [args]   (after sourcing the workspace)
"""

import argparse
import sys
from pathlib import Path

from venv_bootstrap import bootstrap

bootstrap("oled_animations")

from oled_lottie import play, play_sequence, parse_seq, find_icon, list_icons, cleanup


def _default_icons_dir() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("oled_animations")) / "icons"


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="oled_play",
        description="Play Lottie animations on an SSD1306 OLED.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  oled_play search
  oled_play spinner-1 --loops 5
  oled_play spinner-1 --loops 0         # loop forever
  oled_play sun-weather --duration 4
  oled_play --seq "search:2, spinner-1:1.5, check:1"
  oled_play --seq "spinner-1,check" --loops 3
  oled_play --list
  oled_play --list weather
""",
    )

    group = ap.add_mutually_exclusive_group()
    group.add_argument("icon", nargs="?", help="Icon id to play")
    group.add_argument("--seq", metavar="STR", help="Sequence: 'id:sec, id:sec, ...'")
    group.add_argument(
        "--list",
        nargs="?",
        const="",
        metavar="FILTER",
        help="List icons, optional category filter",
    )

    ap.add_argument(
        "--icons-dir",
        default=None,
        help="Path to wokwi_icons/  (default: ~/wokwi_icons)",
    )
    ap.add_argument(
        "--loops", type=int, default=1, help="Repeat count, 0=infinite  (default: 1)"
    )
    ap.add_argument(
        "--duration", type=float, default=None, help="Play for N seconds then stop"
    )
    ap.add_argument("--fps", type=float, default=None, help="Override FPS")
    ap.add_argument(
        "--threshold",
        type=int,
        default=110,
        help="1-bit threshold 0-255  (default: 110)",
    )
    ap.add_argument("--dither", action="store_true", help="Floyd-Steinberg dithering")
    ap.add_argument("--invert", action="store_true", help="Invert display colours")
    ap.add_argument(
        "--size",
        type=int,
        default=56,
        help="Render square side in pixels  (default: 56)",
    )
    return ap


def main():
    ap = build_parser()
    args = ap.parse_args()

    icons_dir = (
        Path(args.icons_dir).expanduser() if args.icons_dir else _default_icons_dir()
    )

    if args.list is not None:
        list_icons(icons_dir, args.list)
        return

    if not icons_dir.exists():
        sys.exit(
            f"icons_dir '{icons_dir}' not found.\n"
            "Run download_icons.py first, or pass --icons-dir <path>."
        )

    render_kw = dict(
        fps=args.fps,
        threshold=args.threshold,
        invert=args.invert,
        dither=args.dither,
        size=args.size,
    )

    try:
        if args.seq:
            sequence = parse_seq(args.seq)
            if not sequence:
                sys.exit("Empty sequence string.")
            print(
                f"Sequence: {len(sequence)} icon(s)  "
                f"[loops={'∞' if args.loops == 0 else args.loops}]"
            )
            play_sequence(sequence, icons_dir=icons_dir, loops=args.loops, **render_kw)

        elif args.icon:
            path = find_icon(args.icon, icons_dir)
            if path is None:
                sys.exit(f"Icon not found: '{args.icon}' — use --list to browse")
            loop_s = "∞" if args.loops == 0 else str(args.loops)
            print(f"Playing '{args.icon}'  [loops={loop_s}]")
            play(path, loops=args.loops, duration=args.duration, **render_kw)

        else:
            ap.print_help()

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        cleanup()


if __name__ == "__main__":
    main()
