"""Non-blocking 50 Hz multi-threaded single/dual-finger tactile acquisition manager."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable, Dict, Optional

import numpy as np

from .calibration import TactileCalibration
from .features import FeatureConfig, FeatureExtractor
from .sensor import MockSEN0705Sensor, SEN0705Sensor, TactileSensor
from .types import DualTactileReading, TactileFrame

logger = logging.getLogger(__name__)


class _FingerWorker:
    """Dedicated polling thread for one tactile sensor to sustain full 50 Hz per USB port."""

    def __init__(
        self,
        name: str,
        sensor: TactileSensor,
        target_hz: float,
        reconnect_after_errors: int = 10,
        gain: float = 1.0,
    ) -> None:
        self.name = name
        self.sensor = sensor
        self.target_hz = max(1.0, float(target_hz))
        self._reconnect_after_errors = max(0, int(reconnect_after_errors))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._new_frame = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._baseline = np.zeros(sensor.shape, dtype=np.float32)
        self._gain = float(gain) if float(gain) > 0.0 else 1.0
        self._latest: Optional[TactileFrame] = None
        self._seq = 0
        self._error_count = 0
        self._consecutive_errors = 0
        self._last_error: Optional[Exception] = None

    def start(self) -> None:
        if not self.sensor.is_connected:
            self.sensor.connect()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=f"tactile-{self.name}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self.sensor.disconnect()

    def _run(self) -> None:
        period = 1.0 / self.target_hz
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                raw = self.sensor.read_raw()
                with self._lock:
                    corrected = np.clip((raw - self._baseline) * self._gain, 0.0, None).astype(np.float32)
                    self._seq += 1
                    self._latest = TactileFrame(
                        raw=raw,
                        corrected=corrected,
                        timestamp=time.monotonic(),
                        seq=self._seq,
                    )
                    self._consecutive_errors = 0
                    self._last_error = None
                self._new_frame.set()
            except Exception as exc:  # pragma: no cover - hardware fault path
                with self._lock:
                    self._error_count += 1
                    self._consecutive_errors += 1
                    consec = self._consecutive_errors
                    self._last_error = exc
                logger.warning("Tactile read error on %s (%d): %s", self.name, consec, exc)
                if self._reconnect_after_errors > 0 and consec >= self._reconnect_after_errors:
                    try:
                        logger.info("Attempting reconnect on tactile %s...", self.name)
                        self.sensor.disconnect()
                        self.sensor.connect()
                        with self._lock:
                            self._consecutive_errors = 0
                    except Exception as reconn_exc:
                        logger.warning("Reconnect failed on tactile %s: %s", self.name, reconn_exc)
                time.sleep(0.02)

            dt = time.monotonic() - t0
            if dt < period:
                self._stop.wait(period - dt)

    def get_latest(self) -> Optional[TactileFrame]:
        with self._lock:
            return self._latest

    def wait_next(self, timeout: float = 1.0) -> Optional[TactileFrame]:
        self._new_frame.clear()
        if self._new_frame.wait(timeout=timeout):
            return self.get_latest()
        return None

    def set_baseline(self, baseline: np.ndarray) -> None:
        with self._lock:
            self._baseline = baseline.astype(np.float32).copy()

    def set_gain(self, gain: float) -> None:
        val = float(gain)
        if val <= 0.0:
            raise ValueError(f"Finger gain must be positive, got {val}")
        with self._lock:
            self._gain = val

    @property
    def gain(self) -> float:
        with self._lock:
            return self._gain

    @property
    def error_count(self) -> int:
        with self._lock:
            return self._error_count

    def health(self, max_stale_s: float = 0.5) -> Dict[str, Any]:
        with self._lock:
            latest = self._latest
            age_s = (time.monotonic() - latest.timestamp) if latest is not None else float("inf")
            return {
                "connected": self.sensor.is_connected,
                "seq": self._seq,
                "frame_age_s": age_s,
                "stale": age_s > max_stale_s,
                "error_count": self._error_count,
                "consecutive_errors": self._consecutive_errors,
                "last_error": str(self._last_error) if self._last_error is not None else None,
            }


class DualTactileReader:
    """High-level non-blocking reader managing 1 or 2 DFRobot SEN0705 finger sensors.

    Supports single-finger setups (`left=...` or `right=...`) and dual-finger setups
    (`left=..., right=...`) with per-finger background polling threads, baseline tare,
    and automatic physical feature extraction.
    """

    def __init__(
        self,
        left: Optional[TactileSensor] = None,
        right: Optional[TactileSensor] = None,
        sample_rate_hz: float = 50.0,
        feature_config: Optional[FeatureConfig] = None,
        on_reading: Optional[Callable[[DualTactileReading], None]] = None,
        reconnect_after_errors: int = 10,
        left_gain: float = 1.0,
        right_gain: float = 1.0,
        calibration: Optional[TactileCalibration] = None,
    ) -> None:
        if left is None and right is None:
            raise ValueError("At least one of `left` or `right` sensor must be provided.")
        if calibration is not None:
            if left_gain == 1.0 and calibration.left_gain != 1.0:
                left_gain = calibration.left_gain
            if right_gain == 1.0 and calibration.right_gain != 1.0:
                right_gain = calibration.right_gain
        self._calibration = calibration or TactileCalibration(left_gain=left_gain, right_gain=right_gain)
        self._calibration.left_gain = float(left_gain)
        self._calibration.right_gain = float(right_gain)

        self._left_worker = (
            _FingerWorker(
                "left",
                left,
                sample_rate_hz,
                reconnect_after_errors=reconnect_after_errors,
                gain=self._calibration.left_gain,
            )
            if left is not None
            else None
        )
        self._right_worker = (
            _FingerWorker(
                "right",
                right,
                sample_rate_hz,
                reconnect_after_errors=reconnect_after_errors,
                gain=self._calibration.right_gain,
            )
            if right is not None
            else None
        )
        self.extractor = FeatureExtractor(feature_config)
        self._on_reading = on_reading
        self._cb_stop = threading.Event()
        self._cb_thread: Optional[threading.Thread] = None
        self._sample_rate_hz = sample_rate_hz
        self._running = False

    @classmethod
    def from_ports(
        cls,
        left_port: Optional[str] = None,
        right_port: Optional[str] = None,
        *,
        left_addr: int = 1,
        right_addr: int = 1,
        baudrate: int = 115200,
        sample_rate_hz: int = 50,
        threshold: Optional[int] = 20,
        left_flip_length: bool = False,
        left_flip_width: bool = False,
        right_flip_length: bool = False,
        right_flip_width: bool = False,
        left_gain: float = 1.0,
        right_gain: float = 1.0,
        calibration: Optional[TactileCalibration] = None,
        mock: bool = False,
        feature_config: Optional[FeatureConfig] = None,
        on_reading: Optional[Callable[[DualTactileReading], None]] = None,
    ) -> "DualTactileReader":
        """Convenience factory for creating a hardware or mock reader directly from port paths."""
        if mock:
            left_s: Optional[TactileSensor] = MockSEN0705Sensor("left") if (left_port or not right_port) else None
            right_s: Optional[TactileSensor] = MockSEN0705Sensor("right") if right_port else None
        else:
            left_s = (
                SEN0705Sensor(
                    port=left_port,
                    addr=left_addr,
                    baudrate=baudrate,
                    sample_rate_hz=sample_rate_hz,
                    threshold=threshold,
                    flip_length=left_flip_length,
                    flip_width=left_flip_width,
                )
                if left_port
                else None
            )
            right_s = (
                SEN0705Sensor(
                    port=right_port,
                    addr=right_addr,
                    baudrate=baudrate,
                    sample_rate_hz=sample_rate_hz,
                    threshold=threshold,
                    flip_length=right_flip_length,
                    flip_width=right_flip_width,
                )
                if right_port
                else None
            )
        return cls(
            left=left_s,
            right=right_s,
            sample_rate_hz=float(sample_rate_hz),
            feature_config=feature_config,
            on_reading=on_reading,
            left_gain=left_gain,
            right_gain=right_gain,
            calibration=calibration,
        )

    @property
    def is_running(self) -> bool:
        return self._running

    @property
    def has_left(self) -> bool:
        return self._left_worker is not None

    @property
    def has_right(self) -> bool:
        return self._right_worker is not None

    def health(self, max_stale_s: float = 0.5) -> Dict[str, Any]:
        """Return live per-finger connection, staleness, and error diagnostics."""
        left_h = self._left_worker.health(max_stale_s) if self._left_worker is not None else None
        right_h = self._right_worker.health(max_stale_s) if self._right_worker is not None else None
        active = [h for h in (left_h, right_h) if h is not None]
        ok = self._running and bool(active) and all(h["connected"] and not h["stale"] for h in active)
        return {
            "running": self._running,
            "healthy": ok,
            "left": left_h,
            "right": right_h,
        }

    def is_healthy(self, max_stale_s: float = 0.5) -> bool:
        """Return True iff the reader is running and every configured finger has fresh frames."""
        return bool(self.health(max_stale_s=max_stale_s)["healthy"])

    def start(self, wait_first_frame_s: float = 2.0) -> None:
        """Connect sensor(s) and start background 50 Hz polling threads."""
        if self._running:
            return
        if self._left_worker is not None:
            self._left_worker.start()
        if self._right_worker is not None:
            self._right_worker.start()

        deadline = time.monotonic() + wait_first_frame_s
        while time.monotonic() < deadline:
            l_ok = self._left_worker is None or self._left_worker.get_latest() is not None
            r_ok = self._right_worker is None or self._right_worker.get_latest() is not None
            if l_ok and r_ok:
                break
            time.sleep(0.005)

        self._running = True
        if self._on_reading is not None:
            self._cb_stop.clear()
            self._cb_thread = threading.Thread(
                target=self._callback_loop, name="tactile-callback", daemon=True
            )
            self._cb_thread.start()

    def stop(self) -> None:
        """Stop polling threads and close serial connections cleanly."""
        self._running = False
        self._cb_stop.set()
        if self._cb_thread is not None:
            self._cb_thread.join(timeout=1.0)
            self._cb_thread = None
        if self._left_worker is not None:
            self._left_worker.stop()
        if self._right_worker is not None:
            self._right_worker.stop()

    def _callback_loop(self) -> None:
        period = 1.0 / max(1.0, self._sample_rate_hz)
        while not self._cb_stop.is_set():
            reading = self.read_latest()
            if self._on_reading is not None and (reading.left is not None or reading.right is not None):
                try:
                    self._on_reading(reading)
                except Exception as exc:  # pragma: no cover
                    logger.warning("Tactile callback raised: %s", exc)
            self._cb_stop.wait(period)

    def tare(self, samples: int = 10, timeout: float = 2.0) -> None:
        """Capture unloaded baseline frames and zero out static pre-load / sensor drift.

        Call this while the gripper is open and unloaded (e.g. before every grasp).
        """
        if not self._running:
            raise RuntimeError("Call reader.start() before tare().")
        samples = max(1, int(samples))

        for worker in (self._left_worker, self._right_worker):
            if worker is None:
                continue
            buf = []
            deadline = time.monotonic() + timeout
            while len(buf) < samples and time.monotonic() < deadline:
                fr = worker.wait_next(timeout=0.3)
                if fr is not None:
                    buf.append(fr.raw)
            if not buf:
                latest = worker.get_latest()
                if latest is not None:
                    buf.append(latest.raw)
            if buf:
                worker.set_baseline(np.mean(buf, axis=0))

        # Wait one cycle so latest corrected frames reflect the updated baseline
        for worker in (self._left_worker, self._right_worker):
            if worker is not None:
                worker.wait_next(timeout=0.3)

    @property
    def calibration(self) -> TactileCalibration:
        return self._calibration

    def set_gains(self, left_gain: Optional[float] = None, right_gain: Optional[float] = None) -> None:
        """Update per-finger calibration gain multipliers at runtime."""
        if left_gain is not None:
            self._calibration.left_gain = float(left_gain)
            if self._left_worker is not None:
                self._left_worker.set_gain(self._calibration.left_gain)
        if right_gain is not None:
            self._calibration.right_gain = float(right_gain)
            if self._right_worker is not None:
                self._right_worker.set_gain(self._calibration.right_gain)

    def read_latest(self) -> DualTactileReading:
        """Return the latest synchronized snapshot (non-blocking, O(1))."""
        lf = self._left_worker.get_latest() if self._left_worker is not None else None
        rf = self._right_worker.get_latest() if self._right_worker is not None else None
        l_feat = self.extractor.extract(lf) if lf is not None else None
        r_feat = self.extractor.extract(rf) if rf is not None else None
        ts = max(
            [f.timestamp for f in (lf, rf) if f is not None] or [time.monotonic()]
        )
        total_n = (
            self._calibration.estimate_total_newtons(
                left_adc_sum=l_feat.total_force if l_feat is not None else None,
                right_adc_sum=r_feat.total_force if r_feat is not None else None,
            )
            if self._calibration.has_force_curves
            else None
        )
        return DualTactileReading(
            left=lf,
            right=rf,
            left_features=l_feat,
            right_features=r_feat,
            timestamp=ts,
            total_force_n=total_n,
        )

    def wait_next(self, timeout: float = 0.5) -> DualTactileReading:
        """Wait for a fresh frame from all active sensor(s) and return the snapshot."""
        deadline = time.monotonic() + max(0.0, float(timeout))
        for worker in (self._left_worker, self._right_worker):
            if worker is not None:
                rem = max(0.01, deadline - time.monotonic())
                worker.wait_next(timeout=rem)
        return self.read_latest()

    def __enter__(self) -> "DualTactileReader":
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()
