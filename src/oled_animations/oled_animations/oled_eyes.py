"""
oled_eyes.py  —  Eye + mouth animation renderer for SSD1306 128×64 OLED.

Designed to be imported by oled_node; does NOT create hardware objects.
The caller owns the luma.oled device and passes it to EyesRenderer.

Sequence config
---------------
Pass a list of step dicts to EyesRenderer(device, sequence=...).
If omitted, DEFAULT_SEQUENCE is used.

Each dict must have a "step" key.  Optional keys per step type:

  blink
    mouth:      "smile" | "neutral"   (default "neutral")
    rest_after: float seconds          (default 0.0)

  look_right / look_left
    hold:       int frames to hold gaze (default 40)
    rest_after: float seconds           (default 0.3)

  happy
    rest_after: float seconds           (default 0.5)

  rest
    duration:   float seconds to hold neutral pose (default 0.6)

  sleep
    duration:   float seconds to hold sleep pose   (default 3.0)

  wakeup
    rest_after: float seconds           (default 0.4)

Usage
-----
    renderer = EyesRenderer(device)
    while running:
        renderer.tick()        # advances sequence, draws one frame
        time.sleep(0.016)      # ~60 fps ceiling; renderer self-throttles
"""

import time
from dataclasses import dataclass
from PIL import Image, ImageDraw


# ── Constants ─────────────────────────────────────────────────────────────────

_REF_EYE_HEIGHT = 40
_REF_EYE_WIDTH = 40
_REF_SPACE_BETWEEN = 10
_REF_CORNER_RADIUS = 10


# ── Default sequence (mirrors the original hardcoded behaviour) ───────────────

DEFAULT_SEQUENCE: list[dict] = [
    {"step": "blink", "mouth": "smile", "rest_after": 0.8},
    {"step": "rest", "duration": 0.6},
    {"step": "rest", "duration": 0.6},
    {"step": "look_right", "hold": 40, "rest_after": 0.3},
    {"step": "look_left", "hold": 40, "rest_after": 0.3},
    {"step": "rest", "duration": 0.6},
    {"step": "rest", "duration": 0.6},
    {"step": "sleep", "duration": 3.0},
    {"step": "wakeup", "rest_after": 0.4},
]


# ── Internal state ────────────────────────────────────────────────────────────


@dataclass
class _Eye:
    x: int = 0
    y: int = 0
    width: int = _REF_EYE_WIDTH
    height: int = _REF_EYE_HEIGHT


@dataclass
class _Mouth:
    style: str = "neutral"
    width: int = 28
    height: int = 4
    cx: int = 0
    cy: int = 0
    visible: bool = True


# ── Renderer ──────────────────────────────────────────────────────────────────


class EyesRenderer:
    """
    Drives the eye + mouth animations on a luma.oled device.

    Parameters
    ----------
    device : luma.oled device instance
        Already-initialised SSD1306 (or compatible) device.
    sequence : list[dict] | None
        Animation sequence.  Each dict describes one step (see module
        docstring).  Pass None to use DEFAULT_SEQUENCE.
    """

    def __init__(self, device, sequence: list[dict] | None = None):
        self._device = device
        self._W: int = device.width  # 128
        self._H: int = device.height  # 64

        self._mouth_cx: int = self._W // 2
        self._mouth_cy: int = self._H - 7  # 57

        self._left_eye = _Eye()
        self._right_eye = _Eye()
        self._mouth = _Mouth(cx=self._mouth_cx, cy=self._mouth_cy)
        self._corner_r: int = _REF_CORNER_RADIUS

        self._sequence: list[dict] = sequence if sequence else DEFAULT_SEQUENCE
        self._seq_index: int = 0
        self._step_gen = None
        self._rest_until: float = 0.0

        # Driven-mode smoothing state
        self._drv_ox: float = 0.0
        self._drv_oy: float = 0.0
        self._drv_mouth_w: float = 26.0
        self._drv_mouth_h: float = 3.0
        self._drv_mouth_style: str = "neutral"

        self._reset_pose(draw=False)

    # ── Public API ────────────────────────────────────────────────────────────

    def tick(self) -> None:
        """
        Advance the animation sequence by one step and draw the result.
        Call this from a loop at the desired frame rate.
        """
        if self._step_gen is not None:
            try:
                next(self._step_gen)
                return
            except StopIteration:
                self._step_gen = None
                self._seq_index = (self._seq_index + 1) % len(self._sequence)

        if time.monotonic() < self._rest_until:
            return

        cfg = self._sequence[self._seq_index]
        self._step_gen = self._run_step(cfg)

    def tick_driven(self, linear_x: float, linear_y: float, angular_z: float) -> None:
        """
        Animated frame driven by mecanum velocity.
        Eyes glide smoothly to target; mouth reacts with personality.
        """
        # ── Target pixel offsets ──────────────────────────────────────────────
        target_ox = max(-18, min(18, int(linear_y * 110) + int(angular_z * 80)))
        target_oy = max(-14, min(14, int(linear_x * 90)))

        # ── Asymmetric lerp: snappy chase, lazy return ────────────────────────
        lerp_ox = 0.65 if abs(target_ox) >= abs(self._drv_ox) else 0.35
        lerp_oy = 0.65 if abs(target_oy) >= abs(self._drv_oy) else 0.35
        self._drv_ox += (target_ox - self._drv_ox) * lerp_ox
        self._drv_oy += (target_oy - self._drv_oy) * lerp_oy

        ox = int(self._drv_ox)
        oy = int(self._drv_oy)

        # ── Apply offsets ─────────────────────────────────────────────────────
        self._reset_pose(draw=False)
        self._left_eye.x  += ox
        self._right_eye.x += ox
        self._left_eye.y  += oy
        self._right_eye.y += oy

        # ── Squash/stretch: inertia deforms eyes vertically ───────────────────
        if abs(oy) > 1:
            squeeze = min(16, abs(oy) + 3)
            self._left_eye.height  = max(8, _REF_EYE_HEIGHT - squeeze)
            self._right_eye.height = max(8, _REF_EYE_HEIGHT - squeeze)


        # ── Target mouth style & size ─────────────────────────────────────────
        fwd   = abs(linear_x)
        strafe = abs(linear_y)
        if fwd > 0.3:
            t_style, t_w, t_h = "smile",   42.0, 10.0  # big excited grin
        elif linear_x < -0.1:
            t_style, t_w, t_h = "nervous", 32.0,  6.0  # worried reversing
        elif abs(angular_z) > 0.3:
            t_style = "smirk_r" if angular_z < 0 else "smirk_l"
            t_w, t_h = 30.0, 6.0                        # cheeky on turns
        elif strafe > 0.05:
            t_style, t_w, t_h = "neutral", 34.0,  5.0  # mild surprise strafing
        else:
            t_style, t_w, t_h = "neutral", 26.0,  3.0  # calm idle

        # ── Smooth mouth size; style pops instantly for snappy expression ─────
        MLRP = 0.50
        self._drv_mouth_w += (t_w - self._drv_mouth_w) * MLRP
        self._drv_mouth_h += (t_h - self._drv_mouth_h) * MLRP
        self._drv_mouth_style = t_style

        self._set_mouth(
            self._drv_mouth_style,
            width=max(4,  int(self._drv_mouth_w)),
            height=max(1, int(self._drv_mouth_h)),
        )

        self._push_frame()

    def reload_sequence(self, sequence: list[dict]) -> None:
        """Hot-swap the sequence without restarting. Takes effect at next step."""
        self._sequence = sequence
        self._seq_index = 0
        self._step_gen = None

    def draw_now(self) -> None:
        """Force one frame to the display using current state."""
        self._push_frame()

    # ── Drawing helpers ───────────────────────────────────────────────────────

    @staticmethod
    def _arduino_map(value, from_lo, from_hi, to_lo, to_hi) -> int:
        return int((value - from_lo) * (to_hi - to_lo) / (from_hi - from_lo) + to_lo)

    @staticmethod
    def _safe_radius(r: int, w: int, h: int) -> int:
        if w < 2 * (r + 1):
            r = w // 2 - 1
        if h < 2 * (r + 1):
            r = h // 2 - 1
        return max(0, r)

    def _rounded_rect(self, draw, x, y, w, h, r, color) -> None:
        r = self._safe_radius(r, w, h)
        try:
            draw.rounded_rectangle([x, y, x + w - 1, y + h - 1], radius=r, fill=color)
        except AttributeError:
            draw.rectangle([x + r, y, x + w - 1 - r, y + h - 1], fill=color)
            draw.rectangle([x, y + r, x + w - 1, y + h - 1 - r], fill=color)
            for ecx, ecy in [
                (x + r, y + r),
                (x + w - 1 - r, y + r),
                (x + r, y + h - 1 - r),
                (x + w - 1 - r, y + h - 1 - r),
            ]:
                draw.ellipse([ecx - r, ecy - r, ecx + r, ecy + r], fill=color)

    def _draw_eyes(self, img: Image.Image) -> None:
        d = ImageDraw.Draw(img)
        for eye in (self._left_eye, self._right_eye):
            xl = eye.x - eye.width // 2
            yl = eye.y - eye.height // 2
            self._rounded_rect(d, xl, yl, eye.width, eye.height, self._corner_r, 1)

    def _draw_mouth(self, draw: ImageDraw.ImageDraw) -> None:
        m = self._mouth
        if not m.visible:
            return
        cx, cy = m.cx, m.cy
        w, h = m.width, m.height
        x0, x1 = cx - w // 2, cx + w // 2

        if m.style == "neutral":
            draw.line([(x0, cy), (x1, cy)], fill=1, width=2)
        elif m.style == "smile":
            draw.arc([x0, cy - h, x1, cy + h], start=0, end=180, fill=1, width=2)
        elif m.style in ("open", "yawn"):
            draw.ellipse([x0, cy - h // 2, x1, cy + h // 2], fill=1)
        elif m.style == "sleep":
            draw.line([(x0, cy), (x1, cy)], fill=1, width=1)
        elif m.style == "smirk_r":
            draw.line([(x0, cy + 2), (x1, cy - 2)], fill=1, width=2)
        elif m.style == "smirk_l":
            draw.line([(x0, cy - 2), (x1, cy + 2)], fill=1, width=2)
        elif m.style == "nervous":
            segs = 5
            step = (x1 - x0) // segs
            pts = [
                (x0 + i * step, cy + (2 if i % 2 == 0 else -2)) for i in range(segs + 1)
            ]
            for i in range(len(pts) - 1):
                draw.line([pts[i], pts[i + 1]], fill=1, width=1)

    def _push_frame(self, extra_draw_fn=None) -> None:
        img = Image.new("1", (self._W, self._H), 0)
        self._draw_eyes(img)
        d = ImageDraw.Draw(img)
        self._draw_mouth(d)
        if extra_draw_fn:
            extra_draw_fn(d)
        self._device.display(img)

    # ── Pose helpers ──────────────────────────────────────────────────────────

    def _reset_pose(self, draw: bool = True) -> None:
        self._left_eye.width = _REF_EYE_WIDTH
        self._left_eye.height = _REF_EYE_HEIGHT
        self._right_eye.width = _REF_EYE_WIDTH
        self._right_eye.height = _REF_EYE_HEIGHT

        cx = self._W // 2
        cy = self._H // 2
        self._left_eye.x = cx - _REF_EYE_WIDTH // 2 - _REF_SPACE_BETWEEN // 2
        self._left_eye.y = cy
        self._right_eye.x = cx + _REF_EYE_WIDTH // 2 + _REF_SPACE_BETWEEN // 2
        self._right_eye.y = cy

        self._corner_r = _REF_CORNER_RADIUS
        self._set_mouth("neutral", width=28, height=3)

        if draw:
            self._push_frame()

    def _set_mouth(
        self,
        style: str,
        width: int = 28,
        height: int = 4,
        cx: int = None,
        cy: int = None,
    ) -> None:
        self._mouth.style = style
        self._mouth.width = width
        self._mouth.height = height
        self._mouth.cx = cx if cx is not None else self._mouth_cx
        self._mouth.cy = cy if cy is not None else self._mouth_cy
        self._mouth.visible = True

    # ── Step dispatcher ───────────────────────────────────────────────────────

    def _run_step(self, cfg: dict):
        """Dispatch to the correct generator for cfg['step']."""
        name = cfg.get("step", "rest")

        if name == "blink":
            yield from self._gen_blink(mouth_style=cfg.get("mouth", "neutral"))
            self._rest_until = time.monotonic() + cfg.get("rest_after", 0.0)

        elif name == "look_right":
            yield from self._gen_look(direction=+1, hold_frames=cfg.get("hold", 40))
            self._rest_until = time.monotonic() + cfg.get("rest_after", 0.3)

        elif name == "look_left":
            yield from self._gen_look(direction=-1, hold_frames=cfg.get("hold", 40))
            self._rest_until = time.monotonic() + cfg.get("rest_after", 0.3)

        elif name == "happy":
            yield from self._gen_happy()
            self._rest_until = time.monotonic() + cfg.get("rest_after", 0.5)

        elif name == "rest":
            self._reset_pose(draw=True)
            self._rest_until = time.monotonic() + cfg.get("duration", 0.6)

        elif name == "sleep":
            yield from self._gen_sleep_pose()
            self._rest_until = time.monotonic() + cfg.get("duration", 3.0)

        elif name == "wakeup":
            yield from self._gen_wakeup()
            self._rest_until = time.monotonic() + cfg.get("rest_after", 0.4)

        else:
            # Unknown step — skip silently with a short rest
            self._reset_pose(draw=True)
            self._rest_until = time.monotonic() + cfg.get("duration", 0.6)

    # ── Animation generators ──────────────────────────────────────────────────

    def _gen_blink(self, speed: int = 12, mouth_style: str = "neutral"):
        self._reset_pose(draw=False)
        if mouth_style == "smile":
            self._set_mouth("smile", width=28, height=5)
        else:
            self._set_mouth("neutral", width=26, height=3)

        for _ in range(3):
            self._left_eye.height -= speed
            self._right_eye.height -= speed
            h = self._left_eye.height
            mapped = self._arduino_map(h, 4, _REF_EYE_HEIGHT, 1, _REF_CORNER_RADIUS)
            self._corner_r = min(mapped, h // 2)
            self._left_eye.width += 3
            self._right_eye.width += 3
            self._push_frame()
            yield

        for _ in range(3):
            self._left_eye.height += speed
            self._right_eye.height += speed
            h = self._left_eye.height
            mapped = self._arduino_map(h, 4, _REF_EYE_HEIGHT, 1, _REF_CORNER_RADIUS)
            self._corner_r = min(mapped, h // 2)
            self._left_eye.width -= 3
            self._right_eye.width -= 3
            self._push_frame()
            yield

        self._reset_pose(draw=True)
        yield

    def _gen_look(self, direction: int, hold_frames: int = 40):
        self._reset_pose(draw=False)
        smirk = "smirk_r" if direction > 0 else "smirk_l"
        target = self._right_eye if direction > 0 else self._left_eye
        AMP, BLINK, OVER = 2, 5, 1

        for i in range(3):
            self._left_eye.x += AMP * direction
            self._right_eye.x += AMP * direction
            self._left_eye.height -= BLINK
            self._right_eye.height -= BLINK
            target.height += OVER
            target.width += OVER
            self._set_mouth(smirk, width=20 + i * 4, height=3)
            self._push_frame()
            yield

        for _ in range(3):
            self._left_eye.x += AMP * direction
            self._right_eye.x += AMP * direction
            self._left_eye.height += BLINK
            self._right_eye.height += BLINK
            target.height += OVER
            target.width += OVER
            self._set_mouth(smirk, width=28, height=3)
            self._push_frame()
            yield

        for _ in range(hold_frames):
            yield

        for _ in range(3):
            self._left_eye.x -= AMP * direction
            self._right_eye.x -= AMP * direction
            self._left_eye.height -= BLINK
            self._right_eye.height -= BLINK
            target.height -= OVER
            target.width -= OVER
            self._push_frame()
            yield

        for _ in range(3):
            self._left_eye.x -= AMP * direction
            self._right_eye.x -= AMP * direction
            self._left_eye.height += BLINK
            self._right_eye.height += BLINK
            target.height -= OVER
            target.width -= OVER
            self._push_frame()
            yield

        self._reset_pose(draw=True)
        yield

    def _gen_happy(self):
        self._reset_pose(draw=True)
        self._set_mouth("smile", width=38, height=6)
        offset = _REF_EYE_HEIGHT // 2

        for _ in range(10):
            img = Image.new("1", (self._W, self._H), 0)
            self._draw_eyes(img)
            d = ImageDraw.Draw(img)
            d.polygon(
                [
                    (
                        self._left_eye.x - self._left_eye.width // 2 - 1,
                        self._left_eye.y + offset,
                    ),
                    (
                        self._left_eye.x + self._left_eye.width // 2 + 1,
                        self._left_eye.y + 5 + offset,
                    ),
                    (
                        self._left_eye.x - self._left_eye.width // 2 - 1,
                        self._left_eye.y + self._left_eye.height + offset,
                    ),
                ],
                fill=0,
            )
            d.polygon(
                [
                    (
                        self._right_eye.x + self._right_eye.width // 2 + 1,
                        self._right_eye.y + offset,
                    ),
                    (
                        self._right_eye.x - self._right_eye.width // 2 - 2,
                        self._right_eye.y + 5 + offset,
                    ),
                    (
                        self._right_eye.x + self._right_eye.width // 2 + 1,
                        self._right_eye.y + self._right_eye.height + offset,
                    ),
                ],
                fill=0,
            )
            offset -= 2
            self._draw_mouth(d)
            self._device.display(img)
            yield

        for _ in range(30):
            yield

        self._reset_pose(draw=True)
        yield

    def _gen_sleep_pose(self):
        self._reset_pose(draw=False)
        self._left_eye.height = 2
        self._right_eye.height = 2
        self._corner_r = 0
        self._set_mouth("sleep", width=18, height=1)
        self._push_frame()
        yield

    def _gen_wakeup(self):
        self._reset_pose(draw=False)
        self._left_eye.height = 2
        self._right_eye.height = 2
        self._corner_r = 0

        for h in range(2, _REF_EYE_HEIGHT + 1, 2):
            self._left_eye.height = h
            self._right_eye.height = h
            mapped = self._arduino_map(h, 2, _REF_EYE_HEIGHT, 1, _REF_CORNER_RADIUS)
            self._corner_r = min(mapped, h // 2)
            progress = h / _REF_EYE_HEIGHT
            self._set_mouth(
                "yawn",
                width=max(4, int(progress * 24)),
                height=max(2, int(progress * 10)),
            )
            self._push_frame()
            yield

        for _ in range(30):
            yield

        self._set_mouth("neutral", width=28, height=3)
        self._push_frame()
        yield
        self._reset_pose(draw=True)
        yield
