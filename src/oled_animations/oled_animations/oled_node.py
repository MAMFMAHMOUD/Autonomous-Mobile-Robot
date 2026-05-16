#!/usr/bin/env python3
"""
oled_node — unified OLED display node
──────────────────────────────────────────────────────────────────────────────
Single process that owns the SSD1306 display and drives all rendering.

Modes
─────
  EYES         Idle eye animation sequence (default on boot).
  ANIMATION    Lottie icon playing — temporary, restores previous mode.
  STATUS       System info: IP, CPU, RAM, uptime.
  NAVIGATING   Nav2 goal tracking: distance, progress, velocity.
               Auto-entered when a Nav2 goal becomes active.
               Auto-exits (with notification) when goal completes.
  MAPPING      SLAM mapping status: cell count, velocity.
  NOTIFICATION Timed popup overlay — any mode can trigger one.
               Auto-dismisses after the requested duration.

Topics (manual control)
───────────────────────
  /oled/screen   (std_msgs/String)
      Switch display mode manually.
      Valid values: "eyes" | "status" | "navigating" | "mapping"

  /oled/notify   (std_msgs/String)
      Show a timed notification popup.
      Format: "LEVEL|message text|duration_seconds"
        e.g.  "WARN|Path blocked|5.0"
              "INFO|Goal reached|3"
              "ERROR|Localization lost|0"   (0 = persistent until /oled/dismiss)

  /oled/dismiss  (std_msgs/Empty)
      Dismiss a persistent notification.

  /oled/play   (std_msgs/String)   Lottie icon / sequence playback.
  /oled/stop   (std_msgs/Empty)    Cancel Lottie animation.

Topics (auto-subscribed for state)
───────────────────────────────────
  /navigate_to_pose/_action/status    Auto-switch to NAVIGATING / back.
  /navigate_to_pose/_action/feedback  Distance remaining updates.
  /cmd_vel  (geometry_msgs/Twist)     Velocity display in all modes.
  /map      (nav_msgs/OccupancyGrid)  Known-cell count for MAPPING screen.

Services
────────
  /oled/play_srv  (oled_animations_msgs/srv/PlayAnim)   Blocking Lottie play.
      Request:  string payload  (same format as /oled/play)
      Response: bool success, string message

Parameters
──────────
  icons_dir           (string)  Path to Lottie icons directory.
  default_fps         (double)  Override Lottie FPS  (0 = native).
  threshold           (int)     1-bit brightness threshold 0-255. default 110
  size                (int)     Lottie render square side px.     default 56
  invert              (bool)    Invert pixel colours.             default false
  dither              (bool)    Floyd-Steinberg dithering.        default false
  i2c_port            (int)     I2C bus number.                   default 1
  i2c_address         (int)     OLED I2C address (decimal).       default 60
  eyes_sequence_file  (string)  Path to YAML eyes sequence config.
"""

# ── stdlib — always first ─────────────────────────────────────────────────────
import os
import socket
import threading
import time
from enum import Enum, auto
from pathlib import Path

# ── ROS 2 — must come before bootstrap() rewrites sys.path ───────────────────
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Empty
from oled_animations_msgs.srv import PlayAnim

try:
    from geometry_msgs.msg import Twist
    _GEO = True
except ImportError:
    _GEO = False

try:
    from action_msgs.msg import GoalStatusArray
    from nav2_msgs.action import NavigateToPose
    _NAV2 = True
except ImportError:
    _NAV2 = False

try:
    from nav_msgs.msg import OccupancyGrid
    _MAP = True
except ImportError:
    _MAP = False

# ── Bootstrap package-local venv ──────────────────────────────────────────────
from venv_bootstrap import bootstrap
bootstrap("oled_animations")

# ── Venv deps ─────────────────────────────────────────────────────────────────
import yaml
from luma.core.interface.serial import i2c as luma_i2c
from luma.oled.device import ssd1306, sh1106
from oled_lottie  import play, play_sequence, parse_seq, find_icon, cleanup, init_device
from oled_eyes    import EyesRenderer
from oled_screens import (
    render_status,
    render_navigating,
    render_mapping,
    render_notification,
    render_driving,
)

try:
    import psutil as _psutil
    _PSUTIL = True
except ImportError:
    _PSUTIL = False


# ── Mode enum ─────────────────────────────────────────────────────────────────

class Mode(Enum):
    EYES         = auto()   # idle eye animation (default)
    ANIMATION    = auto()   # Lottie playing — render loop stands down
    STATUS       = auto()   # system info screen
    NAVIGATING   = auto()   # Nav2 goal tracking
    MAPPING      = auto()   # SLAM mapping status
    NOTIFICATION = auto()   # timed popup — restores previous mode on dismiss
    DRIVING      = auto()   # split: inertial face + directional arrow
    EYES_DRIVE   = auto()   # full-face eyes driven by velocity inertia


# Label shown on the STATUS screen's mode_name field
_MODE_LABEL = {
    Mode.EYES:      "IDLE",
    Mode.STATUS:    "STATUS",
    Mode.NAVIGATING:"NAVIGATING",
    Mode.MAPPING:   "MAPPING",
    Mode.DRIVING:   "DRIVING",
    Mode.EYES_DRIVE:"EYES_DRIVE",
}

# /oled/screen payload → Mode
_SCREEN_MAP = {
    "eyes":       Mode.EYES,
    "status":     Mode.STATUS,
    "navigating": Mode.NAVIGATING,
    "mapping":    Mode.MAPPING,
    "drive":      Mode.DRIVING,
    "eyes_drive": Mode.EYES_DRIVE,
}

# Nav2 GoalStatus constants (action_msgs/msg/GoalStatus)
_NAV_EXECUTING = 2
_NAV_SUCCEEDED = 4
_NAV_CANCELED  = 5
_NAV_ABORTED   = 6


# ── Node ──────────────────────────────────────────────────────────────────────

class OledNode(Node):

    FRAME_RATE = 30   # Hz — render loop target

    def __init__(self):
        super().__init__("oled_node")

        # ── Parameters ────────────────────────────────────────────────────
        from ament_index_python.packages import get_package_share_directory
        _share = get_package_share_directory("oled_animations")

        self.declare_parameter("icons_dir",
                               os.path.join(_share, "icons"))
        self.declare_parameter("default_fps",        0.0)
        self.declare_parameter("threshold",          110)
        self.declare_parameter("size",               56)
        self.declare_parameter("invert",             False)
        self.declare_parameter("dither",             False)
        self.declare_parameter("i2c_port",           1)
        self.declare_parameter("i2c_address",        60)   # 0x3C
        self.declare_parameter("oled_driver",        "ssd1306")  # or "sh1106" for 1.3"
        self.declare_parameter("eyes_sequence_file",
                               os.path.join(_share, "config", "eyes_sequence.yaml"))

        icons_raw = self.get_parameter("icons_dir").get_parameter_value().string_value
        self._icons_dir = Path(icons_raw).expanduser()
        if not self._icons_dir.exists():
            self.get_logger().warn(
                f"icons_dir '{self._icons_dir}' does not exist — "
                "Lottie animations will fail."
            )

        # ── Hardware ──────────────────────────────────────────────────────
        port    = self.get_parameter("i2c_port").get_parameter_value().integer_value
        address = self.get_parameter("i2c_address").get_parameter_value().integer_value
        driver  = self.get_parameter("oled_driver").get_parameter_value().string_value

        _drv_map = {"ssd1306": ssd1306, "sh1106": sh1106}
        drv_cls  = _drv_map.get(driver, ssd1306)
        self._device = drv_cls(luma_i2c(port=port, address=address))

        # Sync the lottie module's own device to the same driver / address
        init_device(driver=driver, port=port, address=address)

        self.get_logger().info(
            f"OLED driver: {driver}  I2C: bus={port} addr=0x{address:02X}"
        )

        # ── Renderers ─────────────────────────────────────────────────────
        seq_path = self.get_parameter(
            "eyes_sequence_file"
        ).get_parameter_value().string_value
        self._eyes = EyesRenderer(self._device, sequence=self._load_sequence(seq_path))

        # ── Mode state ────────────────────────────────────────────────────
        # _prev_mode     — restored when ANIMATION finishes
        # _notif_restore — restored when NOTIFICATION dismisses
        self._mode          = Mode.EYES
        self._prev_mode     = Mode.EYES
        self._notif_restore = Mode.EYES
        self._mode_lock     = threading.Lock()

        # ── Screen state dicts ────────────────────────────────────────────
        self._status_state: dict = {
            "mode_name": "IDLE",
            "ip":        "—",
            "cpu_pct":   0.0,
            "ram_pct":   0.0,
            "uptime_s":  0.0,
        }
        self._nav_state: dict = {
            "distance_m":       0.0,
            "start_distance_m": 0.0,
            "progress":         0.0,
            "linear_vel":       0.0,
            "eta_s":            None,
        }
        self._mapping_state: dict = {
            "linear_vel": 0.0,
            "map_nodes":  0,
        }
        self._driving_state: dict = {
            "linear_x":  0.0,
            "linear_y":  0.0,
            "angular_z": 0.0,
            "speed":     0.0,
        }
        self._notification: dict | None = None

        # ── Nav2 tracking ─────────────────────────────────────────────────
        self._nav_was_active = False

        # ── /proc CPU baseline (used when psutil is absent) ───────────────
        self._cpu_raw_prev: tuple | None = None

        # ── Render loop ───────────────────────────────────────────────────
        self._shutdown      = threading.Event()
        self._render_thread = threading.Thread(
            target=self._render_loop, daemon=True, name="oled-render"
        )
        self._render_thread.start()

        # ── Lottie animation state ─────────────────────────────────────────
        self._stop_event  = threading.Event()
        self._anim_thread: threading.Thread | None = None
        self._anim_lock   = threading.Lock()

        # Populate system info immediately (before first timer tick)
        self._update_system_info()

        # ── Subscriptions ─────────────────────────────────────────────────
        self.create_subscription(String, "/oled/play",    self._cb_play,    10)
        self.create_subscription(Empty,  "/oled/stop",    self._cb_stop,    10)
        self.create_subscription(String, "/oled/screen",  self._cb_screen,  10)
        self.create_subscription(String, "/oled/notify",  self._cb_notify,  10)
        self.create_subscription(Empty,  "/oled/dismiss", self._cb_dismiss, 10)

        if _GEO:
            self.create_subscription(Twist, "/cmd_vel", self._cb_cmd_vel, 10)

        if _NAV2:
            self.create_subscription(
                GoalStatusArray,
                "/navigate_to_pose/_action/status",
                self._cb_nav_status,
                10,
            )
            self.create_subscription(
                NavigateToPose.Impl.FeedbackMessage,
                "/navigate_to_pose/_action/feedback",
                self._cb_nav_feedback,
                10,
            )
        else:
            self.get_logger().warn(
                "nav2_msgs / action_msgs not importable — "
                "nav2 auto-detection disabled."
            )

        if _MAP:
            self.create_subscription(OccupancyGrid, "/map", self._cb_map, 10)

        # ── Services ──────────────────────────────────────────────────────
        self.create_service(PlayAnim, "/oled/play_srv", self._srv_play)

        # ── Timers ────────────────────────────────────────────────────────
        self.create_timer(2.0, self._update_system_info)

        self.get_logger().info(
            "oled_node ready"
            f"  |  icons: {self._icons_dir}"
            f"  |  nav2: {'OK' if _NAV2 else 'disabled'}"
            f"  |  psutil: {'OK' if _PSUTIL else '/proc fallback'}"
        )

    # ── Render loop ───────────────────────────────────────────────────────────

    def _render_loop(self) -> None:
        """
        Background thread — drives the active screen at FRAME_RATE Hz.

        In ANIMATION mode the loop does nothing; the Lottie thread writes
        directly to the display via its own device handle.
        """
        period = 1.0 / self.FRAME_RATE

        while not self._shutdown.is_set():
            t0 = time.monotonic()

            self._check_notification_expiry()

            with self._mode_lock:
                mode = self._mode

            if mode == Mode.EYES:
                self._eyes.tick()

            elif mode == Mode.ANIMATION:
                pass   # Lottie owns the display — do not write

            elif mode == Mode.STATUS:
                self._device.display(render_status(self._status_state))

            elif mode == Mode.NAVIGATING:
                self._device.display(render_navigating(self._nav_state))

            elif mode == Mode.MAPPING:
                self._device.display(render_mapping(self._mapping_state))

            elif mode == Mode.NOTIFICATION:
                if self._notification:
                    self._device.display(render_notification(self._notification))

            elif mode == Mode.DRIVING:
                self._device.display(render_driving(self._driving_state))

            elif mode == Mode.EYES_DRIVE:
                self._eyes.tick_driven(
                    self._driving_state["linear_x"],
                    self._driving_state["linear_y"],
                    self._driving_state["angular_z"],
                )

            elapsed = time.monotonic() - t0
            wait    = period - elapsed
            if wait > 0:
                time.sleep(wait)

    # ── Mode helpers ──────────────────────────────────────────────────────────

    def _set_mode(self, mode: Mode) -> None:
        """
        Switch to a new mode.

        Saves the current mode into _prev_mode so it can be restored after
        ANIMATION or NOTIFICATION finishes.  Does not overwrite _prev_mode
        when already in a temporary mode (prevents restore chains).
        """
        with self._mode_lock:
            current = self._mode
            if current not in (Mode.ANIMATION, Mode.NOTIFICATION):
                self._prev_mode = current
            self._mode = mode
        if mode in _MODE_LABEL:
            self._status_state["mode_name"] = _MODE_LABEL[mode]

    def _restore_mode(self) -> None:
        """Revert to the mode active before the last temporary switch."""
        with self._mode_lock:
            self._mode = self._prev_mode

    # ── Notification helpers ──────────────────────────────────────────────────

    def _show_notification(self, level: str, message: str, duration: float) -> None:
        """
        Enter NOTIFICATION mode.

        Parameters
        ----------
        level    "INFO" | "WARN" | "ERROR"
        message  Short text shown in the popup.
        duration Seconds until auto-dismiss.  0 = persistent until /oled/dismiss.
        """
        with self._mode_lock:
            current = self._mode
            if current == Mode.ANIMATION:
                self.get_logger().info(
                    f"[NOTIFY skipped — animation active] {level}: {message}"
                )
                return
            # If coming from NAVIGATING restore the mode before navigation
            # started (_prev_mode), not NAVIGATING itself.
            self._notif_restore = (
                self._prev_mode if current == Mode.NAVIGATING else current
            )
            self._mode = Mode.NOTIFICATION

        expires = time.monotonic() + duration if duration > 0 else float("inf")
        self._notification = {
            "level":      level,
            "message":    message,
            "expires_at": expires,
        }
        self.get_logger().info(
            f"[NOTIFY] {level}: {message}  "
            f"({'persistent' if duration == 0 else f'{duration:.0f}s'})"
        )

    def _dismiss_notification(self) -> None:
        """Dismiss the active notification and restore the previous mode."""
        self._notification = None
        with self._mode_lock:
            self._mode = self._notif_restore

    def _check_notification_expiry(self) -> None:
        """Auto-dismiss expired notifications. Called once per render frame."""
        with self._mode_lock:
            if self._mode != Mode.NOTIFICATION:
                return
        if (
            self._notification is not None
            and time.monotonic() >= self._notification["expires_at"]
        ):
            self._dismiss_notification()

    # ── System info ───────────────────────────────────────────────────────────

    def _update_system_info(self) -> None:
        """
        Refresh CPU %, RAM %, uptime, and IP address.
        Called once at startup and then every 2 s by a ROS timer.

        Uses psutil when available; falls back to /proc on Linux (always
        present on the Pi) so the STATUS screen works without extra packages.
        """
        if _PSUTIL:
            self._status_state["cpu_pct"]  = _psutil.cpu_percent(interval=None)
            self._status_state["ram_pct"]  = _psutil.virtual_memory().percent
            self._status_state["uptime_s"] = time.time() - _psutil.boot_time()
        else:
            # ── /proc fallback ────────────────────────────────────────────
            try:
                with open("/proc/uptime") as f:
                    self._status_state["uptime_s"] = float(f.read().split()[0])
            except Exception:
                pass

            # CPU requires two samples to compute a delta percentage
            try:
                with open("/proc/stat") as f:
                    vals = list(map(int, f.readline().split()[1:]))
                idle  = vals[3]
                total = sum(vals)
                if self._cpu_raw_prev is not None:
                    p_idle, p_total = self._cpu_raw_prev
                    diff_total = total - p_total
                    if diff_total:
                        self._status_state["cpu_pct"] = (
                            100.0 * (1.0 - (idle - p_idle) / diff_total)
                        )
                self._cpu_raw_prev = (idle, total)
            except Exception:
                pass

            try:
                mem: dict[str, int] = {}
                with open("/proc/meminfo") as f:
                    for line in f:
                        k, v = line.split(":")
                        mem[k.strip()] = int(v.split()[0])
                total_mem = mem.get("MemTotal", 1)
                avail_mem = mem.get("MemAvailable", total_mem)
                self._status_state["ram_pct"] = (
                    100.0 * (1.0 - avail_mem / total_mem)
                )
            except Exception:
                pass

        self._status_state["ip"] = self._get_ip()

    @staticmethod
    def _get_ip() -> str:
        """Return the machine's primary outbound IPv4 (UDP connect trick — no packets sent)."""
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
        except Exception:
            ip = "—"
        finally:
            try:
                s.close()
            except Exception:
                pass
        return ip

    # ── Lottie helpers ────────────────────────────────────────────────────────

    def _render_kwargs(self) -> dict:
        fps = self.get_parameter("default_fps").get_parameter_value().double_value
        return dict(
            fps       = fps if fps > 0 else None,
            threshold = self.get_parameter("threshold").get_parameter_value().integer_value,
            size      = self.get_parameter("size").get_parameter_value().integer_value,
            invert    = self.get_parameter("invert").get_parameter_value().bool_value,
            dither    = self.get_parameter("dither").get_parameter_value().bool_value,
        )

    def _stop_current(self) -> None:
        """Signal any running Lottie animation to stop and wait for it."""
        self._stop_event.set()
        if self._anim_thread and self._anim_thread.is_alive():
            self._anim_thread.join(timeout=2.0)
        self._stop_event.clear()

    def _parse_payload(self, payload: str):
        payload = payload.strip()
        if payload.startswith("seq:"):
            return "seq", parse_seq(payload[4:])
        parts = payload.rsplit(":", 1)
        if len(parts) == 2 and parts[1].lstrip("-").isdigit():
            return "single", (parts[0], int(parts[1]))
        return "single", (payload, 1)

    def _run_animation(self, payload: str, blocking: bool = False) -> None:
        """
        Run a Lottie animation, temporarily taking over the display.

        1. Switch to ANIMATION so the render loop stands down.
        2. Wait one frame to ensure no write collision.
        3. Run Lottie (manages its own device handle internally).
        4. Restore previous mode on completion or error.
        """
        kind, data = self._parse_payload(payload)
        kw         = self._render_kwargs()

        def _task():
            self._set_mode(Mode.ANIMATION)
            time.sleep(1.0 / self.FRAME_RATE + 0.01)
            try:
                if kind == "single":
                    icon_id, loops = data
                    path = find_icon(icon_id, self._icons_dir)
                    if path is None:
                        self.get_logger().error(
                            f"Icon not found: '{icon_id}' — run --list for available icons"
                        )
                        return
                    play(path, loops=loops, stop_event=self._stop_event, **kw)
                elif kind == "seq":
                    play_sequence(
                        data,
                        icons_dir=self._icons_dir,
                        stop_event=self._stop_event,
                        **kw,
                    )
            except Exception as exc:
                self.get_logger().error(f"Animation error: {exc}")
            finally:
                self._restore_mode()

        with self._anim_lock:
            self._stop_current()
            if blocking:
                _task()
            else:
                self._anim_thread = threading.Thread(
                    target=_task, daemon=True, name="oled-lottie"
                )
                self._anim_thread.start()

    # ── YAML loader ───────────────────────────────────────────────────────────

    def _load_sequence(self, path: str) -> list[dict] | None:
        try:
            with open(path) as f:
                data = yaml.safe_load(f)
            seq = data.get("sequence", [])
            self.get_logger().info(f"Eyes sequence: {len(seq)} steps from {path}")
            return seq or None
        except Exception as exc:
            self.get_logger().warn(
                f"Could not load '{path}': {exc} — using built-in default"
            )
            return None

    # ── Topic callbacks ───────────────────────────────────────────────────────

    def _cb_play(self, msg: String) -> None:
        self.get_logger().info(f"/oled/play ← '{msg.data}'")
        self._run_animation(msg.data, blocking=False)

    def _cb_stop(self, _msg: Empty) -> None:
        self.get_logger().info("/oled/stop received")
        with self._anim_lock:
            self._stop_current()
        self._restore_mode()

    def _cb_screen(self, msg: String) -> None:
        name = msg.data.strip().lower()
        mode = _SCREEN_MAP.get(name)
        if mode is None:
            self.get_logger().warn(
                f"/oled/screen: unknown mode '{msg.data}'  "
                f"valid: {list(_SCREEN_MAP.keys())}"
            )
            return
        with self._mode_lock:
            if self._mode == Mode.ANIMATION:
                self.get_logger().info(
                    f"/oled/screen: animation active — '{name}' queued"
                )
                self._prev_mode = mode
                return
        self.get_logger().info(f"/oled/screen ← '{name}'")
        self._set_mode(mode)

    def _cb_notify(self, msg: String) -> None:
        """
        Parse /oled/notify and show a notification.

        Format: "LEVEL|message|duration_seconds"
        Level must be INFO, WARN, or ERROR (case-insensitive).
        Duration 0 = persistent until /oled/dismiss.
        Falls back gracefully if the payload cannot be fully parsed.
        """
        try:
            parts    = msg.data.split("|", 2)
            level    = parts[0].strip().upper() if len(parts) > 0 else "INFO"
            message  = parts[1].strip()         if len(parts) > 1 else msg.data
            duration = float(parts[2].strip())  if len(parts) > 2 else 4.0
            if level not in ("INFO", "WARN", "ERROR"):
                level = "INFO"
        except Exception:
            level, message, duration = "INFO", msg.data, 4.0
        self._show_notification(level, message, duration)

    def _cb_dismiss(self, _msg: Empty) -> None:
        """Dismiss a persistent notification via /oled/dismiss."""
        with self._mode_lock:
            if self._mode != Mode.NOTIFICATION:
                return
        self._dismiss_notification()

    def _cb_cmd_vel(self, msg: "Twist") -> None:
        """Track robot velocity — NAVIGATING, MAPPING, and DRIVING screens."""
        vx  = float(msg.linear.x)
        vy  = float(msg.linear.y)   # strafe (mecanum)
        wz  = float(msg.angular.z)
        spd = (vx ** 2 + vy ** 2 + wz ** 2) ** 0.5
        self._nav_state["linear_vel"]     = vx
        self._mapping_state["linear_vel"] = vx
        self._driving_state["linear_x"]   = vx
        self._driving_state["angular_z"]  = wz
        self._driving_state["linear_y"]   = msg.linear.y
        self._driving_state["speed"]      = spd
        dist = self._nav_state.get("distance_m", 0.0)
        if vx > 0.05 and dist > 0:
            self._nav_state["eta_s"] = dist / vx
        else:
            self._nav_state["eta_s"] = None

    def _cb_nav_status(self, msg: "GoalStatusArray") -> None:
        """
        /navigate_to_pose/_action/status — auto-detect nav2 goal lifecycle.

        Active → switch display to NAVIGATING.
        Succeeded / aborted → show notification and restore mode.
        Cancelled → restore mode silently.
        """
        is_active = any(s.status == _NAV_EXECUTING for s in msg.status_list)

        with self._mode_lock:
            mode = self._mode

        if is_active and not self._nav_was_active:
            self._nav_was_active                = True
            self._nav_state["start_distance_m"] = self._nav_state["distance_m"]
            self._nav_state["progress"]         = 0.0
            if mode not in (Mode.ANIMATION,):
                self._set_mode(Mode.NAVIGATING)
                self.get_logger().info("Nav2: goal started → NAVIGATING")

        elif not is_active and self._nav_was_active:
            self._nav_was_active = False
            terminal = None
            for s in msg.status_list:
                if s.status in (_NAV_SUCCEEDED, _NAV_ABORTED):
                    terminal = s.status
                    break
            if terminal == _NAV_SUCCEEDED:
                self._nav_state["progress"] = 1.0
                self._show_notification("INFO", "Goal reached", 3.0)
                self.get_logger().info("Nav2: goal succeeded")
            elif terminal == _NAV_ABORTED:
                self._show_notification("WARN", "Navigation failed", 4.0)
                self.get_logger().warn("Nav2: goal aborted")
            else:
                with self._mode_lock:
                    if self._mode == Mode.NAVIGATING:
                        self._mode = self._prev_mode
                self.get_logger().info("Nav2: goal cancelled")

    def _cb_nav_feedback(self, msg) -> None:
        """/navigate_to_pose/_action/feedback — distance remaining updates."""
        try:
            dist = float(msg.feedback.distance_remaining)
        except AttributeError:
            return
        self._nav_state["distance_m"] = dist
        start = self._nav_state.get("start_distance_m", 0.0)
        if start > 0:
            self._nav_state["progress"] = max(0.0, min(1.0, 1.0 - dist / start))

    def _cb_map(self, msg: "OccupancyGrid") -> None:
        """/map — count known cells as a proxy for mapped area."""
        self._mapping_state["map_nodes"] = sum(1 for v in msg.data if v >= 0)

    # ── Service callbacks ─────────────────────────────────────────────────────

    def _srv_play(self, request: PlayAnim.Request, response: PlayAnim.Response):
        """
        Blocking Lottie animation service.

        ros2 service call /oled/play_srv oled_animations_msgs/srv/PlayAnim \
            "{payload: 'wifi:3'}"
        """
        if not request.payload.strip():
            response.success = False
            response.message = "Empty payload — provide an icon id, e.g. 'wifi:3'"
            return response
        self.get_logger().info(f"/oled/play_srv ← '{request.payload}' (blocking)")
        self._run_animation(request.payload, blocking=True)
        response.success = True
        response.message = "done"
        return response

    # ── Shutdown ──────────────────────────────────────────────────────────────

    def destroy_node(self):
        self._shutdown.set()
        self._render_thread.join(timeout=2.0)
        with self._anim_lock:
            self._stop_current()
        try:
            cleanup()
        except Exception:
            pass
        try:
            self._device.cleanup()
        except Exception:
            pass
        super().destroy_node()


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = OledNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
