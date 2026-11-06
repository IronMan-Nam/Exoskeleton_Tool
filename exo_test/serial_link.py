"""USB-CDC link to the module: open the COM port only (no baud / line config).

Two background threads:
- reader: re-assembles frames from the byte stream
- poller: sends the polling frames round robin at a fixed interval. It does not run in the GUI thread,
  so drawing charts cannot delay it (a late QTimer is not caught up, the poll rate would drop).
  The GUI only updates the frame list (set_poll_frames) every few ms.
"""
import threading
import time

import serial
from serial.tools import list_ports
from PyQt5.QtCore import QObject, pyqtSignal

from .protocol import FrameParser


def available_ports() -> list:
    """[(device, description)] of the COM ports present now."""
    return [(p.device, p.description) for p in sorted(list_ports.comports(), key=lambda p: p.device)]


class SerialLink(QObject):
    frame_received = pyqtSignal(object)  # protocol.Frame
    raw_rx = pyqtSignal(bytes)
    raw_tx = pyqtSignal(bytes)
    closed = pyqtSignal(str)  # reason, "" when closed by the user
    lost = pyqtSignal(str)  # read error in the reader thread, GUI must call close()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._ser = None
        self._thread = None
        self._stop = threading.Event()
        self._parser = FrameParser()
        self._tx_lock = threading.Lock()  # GUI and poller write to the same port
        # polling
        self._poll_lock = threading.Lock()
        self._poll_frames = []  # regular frames, sent round robin
        self._poll_once = {}  # frame id -> frame sent once instead of the regular frame of that id
        self._poll_interval = 0.01
        self._poll_thread = None
        self._poll_stop = threading.Event()

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def open(self, port: str):
        """Raise serial.SerialException when the port cannot be opened."""
        self.close()
        # CDC ignores baud rate / line settings: only the port is opened
        self._ser = serial.Serial(port, timeout=0.05)
        self._parser.reset()
        self._stop.clear()
        self._thread = threading.Thread(target=self._read_loop, name="cdc-rx", daemon=True)
        self._thread.start()

    def close(self, reason: str = ""):
        if self._ser is None:
            return
        self.stop_poll()
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=0.5)
        self._thread = None
        try:
            self._ser.close()
        except serial.SerialException:
            pass
        self._ser = None
        self.closed.emit(reason)

    def write(self, frame: bytes) -> bool:
        """One frame = one write: the firmware handles one USB packet as one frame."""
        if not self.is_open:
            return False
        try:
            self._send(frame)
        except serial.SerialException as e:
            self.close(str(e))
            return False
        return True

    def _send(self, frame: bytes):
        """Write from any thread, raise serial.SerialException."""
        with self._tx_lock:
            self._ser.write(frame)
        self.raw_tx.emit(frame)

    # ---- polling (background thread) ---------------------------------------
    def set_poll_frames(self, frames: list):
        with self._poll_lock:
            self._poll_frames = list(frames)

    def send_once(self, frame: bytes):
        """Send frame at the next poll slot of its ID, instead of the regular frame (e.g. motor set zero)."""
        with self._poll_lock:
            self._poll_once[frame[0]] = frame

    def start_poll(self, interval_ms: int):
        self._poll_interval = interval_ms / 1000
        if self._poll_thread is not None and self._poll_thread.is_alive():
            return
        self._poll_stop.clear()
        self._poll_thread = threading.Thread(target=self._poll_loop, name="cdc-poll", daemon=True)
        self._poll_thread.start()

    def stop_poll(self):
        self._poll_stop.set()
        if self._poll_thread is not None and self._poll_thread is not threading.current_thread():
            self._poll_thread.join(timeout=0.5)
        self._poll_thread = None

    def _poll_loop(self):
        index = 0
        deadline = time.perf_counter()
        while not self._poll_stop.is_set():
            frame = None
            with self._poll_lock:
                if self._poll_frames:
                    index %= len(self._poll_frames)
                    frame = self._poll_frames[index]
                    index += 1
                    frame = self._poll_once.pop(frame[0], frame)
            if frame is not None and self._ser is not None:
                try:
                    self._send(frame)
                except (serial.SerialException, OSError) as e:
                    self.lost.emit(f"Mất kết nối: {e}")
                    return
            deadline += self._poll_interval
            now = time.perf_counter()
            if deadline < now - self._poll_interval:
                # far behind (e.g. PC busy): restart the schedule instead of sending a burst
                deadline = now
            # time.sleep is high resolution on Windows (Python >= 3.11); short steps keep stop_poll responsive
            while not self._poll_stop.is_set() and (delay := deadline - time.perf_counter()) > 0:
                time.sleep(min(delay, 0.05))

    def _read_loop(self):
        ser = self._ser
        while not self._stop.is_set():
            try:
                chunk = ser.read(ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError) as e:
                if not self._stop.is_set():
                    self.lost.emit(f"Mất kết nối: {e}")
                return
            if not chunk:
                continue
            self.raw_rx.emit(chunk)
            for frame in self._parser.feed(chunk):
                self.frame_received.emit(frame)
