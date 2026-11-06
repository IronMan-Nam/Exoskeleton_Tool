"""Write USB communication (TX / RX frames) and app messages to a .log file."""
from datetime import datetime


class FileLog:
    """One line per frame: time, direction, hex bytes, decoded text.

    The file is buffered; flush() is called periodically by the GUI so data is on disk within a short time.
    """

    def __init__(self):
        self._file = None
        self.path = ""
        self.lines = 0

    @property
    def is_open(self) -> bool:
        return self._file is not None

    def open(self, path: str, header: str = ""):
        """Raise OSError when the file cannot be created."""
        self.close()
        self._file = open(path, "w", encoding="utf-8", buffering=1 << 16)
        self.path = path
        self.lines = 0
        self._file.write(f"# Exoskeleton USB-CAN log, bắt đầu {datetime.now():%Y-%m-%d %H:%M:%S}\n")
        if header:
            self._file.write(f"# {header}\n")
        self._file.write("# thời gian | chiều | byte (hex) | giải mã\n")

    def close(self):
        if self._file is None:
            return
        self._file.write(f"# kết thúc {datetime.now():%Y-%m-%d %H:%M:%S}, {self.lines} dòng\n")
        self._file.close()
        self._file = None

    def write(self, direction: str, data: bytes = b"", text: str = ""):
        """direction: TX / RX / INFO."""
        if self._file is None:
            return
        stamp = f"{datetime.now():%Y-%m-%d %H:%M:%S.%f}"[:-3]
        self._file.write(f"{stamp} | {direction:<4} | {data.hex(' ').upper()} | {text}\n")
        self.lines += 1

    def flush(self):
        if self._file is not None:
            self._file.flush()
