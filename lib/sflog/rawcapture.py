"""
lib/sflog/rawcapture.py - Append-only raw packet file of a live capture
(`<output>.sflog.zip.partial`, kept as `<name>.sfraw`).
ライブ取得の生パケット追記ファイル（`<出力名>.sflog.zip.partial`、残す場合は `<名前>.sfraw`）。

Why this exists / 目的:
    `sf log wifi` used to keep every sample in memory and convert it to a
    bundle only after the requested duration, so a capture process killed
    midway lost everything (2026-11-22: 100.8 s of a 120 s capture, about
    295,000 samples). Every received UDP datagram is now appended to this
    file the moment it arrives; the bundle can be rebuilt from it at any
    time (`sf log recover`).
    以前の `sf log wifi` は全標本をメモリにためて指定時間の後に一式へ変換して
    いたため、途中で止められると全てを失った（2026-11-22: 120 秒のうち 100.8
    秒で停止、約 29.5 万標本）。今は受信した UDP データグラムを届いた瞬間に
    このファイルへ追記し、いつでも一式を作り直せる（`sf log recover`）。

File layout (all integers/floats little-endian) / ファイル構造（リトルエンディアン）:

    magic        8 bytes   b"SFRAW001"  (the trailing digits are the format version)
    header_len   uint32
    header       header_len bytes of UTF-8 JSON: the capture conditions
    record*      float64 recv_time_unix_s, uint16 length, `length` payload bytes

A record is the datagram exactly as received (no parsing, no filtering), so
converting it is the capture tool's own parser -- the same code in a live
capture and in recovery. A file cut anywhere (process killed, power loss)
ends in at most one incomplete record, which the reader drops and reports.
記録は受信したままのデータグラム（解釈も選別もしない）。変換は取得ツール自身の
パーサを通すので、ライブ取得でも復元でも同じコードになる。どこで切れても（プロセス
停止・電源断）末尾の不完全な 1 記録だけが残り、読み取り側はそれを捨てて報告する。

Durability / 耐久性:
    Each record is written with one unbuffered write() call, so it is in the
    operating system's page cache when write() returns: a killed process
    (SIGKILL included) loses nothing already written. A background thread
    fsync()s every `FSYNC_INTERVAL_S` seconds so that a power loss or an OS
    crash loses at most about that much. fsync runs in the thread, never in
    the receive loop, because it can stall for tens of milliseconds on slow
    disks or USB sticks and the receive loop must not.
    各記録は書き込みバッファ無しの write() 1 回で書くので、write() が返った時点で
    OS のページキャッシュに入っている: プロセスが（SIGKILL でも）止められても書いた
    分は失わない。背景スレッドが `FSYNC_INTERVAL_S` 秒ごとに fsync() するので、電源断・
    OS 異常で失うのはその程度まで。fsync は受信ループではなくスレッドで行う（遅い
    ディスクや USB メモリでは数十ミリ秒止まることがあり、受信を止められないため）。
"""

import json
import os
import struct
import threading
from pathlib import Path
from typing import Iterator, Optional, Tuple

MAGIC = b"SFRAW001"
FORMAT_VERSION = 1
FSYNC_INTERVAL_S = 2.0
_HEADER_LEN = struct.Struct("<I")
_RECORD_HEAD = struct.Struct("<dH")
# No telemetry datagram is anywhere near this size (the capture reads at most 2048 bytes); a larger
# length means the record head itself is damaged.
# テレメトリのデータグラムはこの大きさに全く届かない（取得は最大 2048 バイトを読む）。これより大きい
# 長さは記録の先頭部分そのものが壊れていることを意味する。
MAX_PAYLOAD_BYTES = 4096
MAX_HEADER_BYTES = 1 << 20

PARTIAL_SUFFIX = ".partial"
KEPT_SUFFIX = ".sfraw"


class RawFormatError(ValueError):
    """The file is not a raw capture file, or its header is unreadable.
    生取得ファイルではない、またはヘッダが読めない。
    """


class RawWriter:
    """Append received datagrams to a new raw file (see the module docstring).
    受信したデータグラムを新しい生ファイルへ追記する（モジュールの説明参照）。

    A write error (disk full, permission, unplugged disk) never raises out of write(): the writer marks
    itself `failed` (with `error`) and ignores further records, so the capture goes on in memory.
    書き込みエラー（容量不足・権限・ディスク取り外し）は write() から例外を出さない: 書き手は自分を
    `failed`（`error` 付き）にして以後の記録を無視し、取得はメモリだけで続く。
    """

    def __init__(self, path, header: dict, fsync_interval_s: float = FSYNC_INTERVAL_S):
        self.path = Path(path)
        self.failed = False
        self.error: Optional[str] = None
        self.records = 0
        self._lock = threading.Lock()
        self._dirty = False
        self._stop = threading.Event()
        self._fsync_interval_s = fsync_interval_s

        header_bytes = json.dumps(
            dict(header, format="sfraw", version=FORMAT_VERSION), ensure_ascii=False
        ).encode("utf-8")
        # "xb": fails if the file exists, so a leftover raw file is never overwritten.
        # "xb": 既存なら失敗する。残っている生ファイルを上書きしない。
        self._file = open(self.path, "xb", buffering=0)
        try:
            self._file.write(MAGIC + _HEADER_LEN.pack(len(header_bytes)) + header_bytes)
            os.fsync(self._file.fileno())
        except BaseException:
            self._file.close()
            raise
        self._thread = threading.Thread(target=self._fsync_loop, name="rawcapture-fsync", daemon=True)
        self._thread.start()

    def write(self, recv_time_s: float, datagram: bytes) -> None:
        """Append one datagram with its PC receive time (unix seconds).
        データグラム 1 個を PC の受信時刻（unix 秒）付きで追記する。
        """
        if self.failed:
            return
        record = _RECORD_HEAD.pack(recv_time_s, len(datagram)) + datagram
        try:
            with self._lock:
                self._file.write(record)
                self._dirty = True
            self.records += 1
        except (OSError, ValueError) as exc:
            self.failed = True
            self.error = str(exc)

    def _fsync_loop(self) -> None:
        while not self._stop.wait(self._fsync_interval_s):
            self._sync()

    def _sync(self) -> None:
        if self.failed or not self._dirty:
            return
        try:
            with self._lock:
                self._dirty = False
                os.fsync(self._file.fileno())
        except (OSError, ValueError) as exc:
            self.failed = True
            self.error = str(exc)

    def close(self) -> None:
        """Final fsync and close. Safe to call twice.
        最後の fsync と close。2 回呼んでもよい。
        """
        self._stop.set()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=5.0)
        self._dirty = True
        self._sync()
        try:
            self._file.close()
        except OSError:
            pass


class RawReader:
    """Read a raw file: `header`, then iterate `(recv_time_s, datagram)`.
    生ファイルを読む: `header`、続けて `(受信時刻, データグラム)` を反復する。

    After the iteration `truncated` says whether the file ended inside a record (or at a damaged
    record head), `truncated_bytes` how many trailing bytes were dropped, and `records` how many
    complete records were read.
    反復の後、`truncated` はファイルが記録の途中（または壊れた記録の先頭）で終わっていたか、
    `truncated_bytes` は捨てた末尾のバイト数、`records` は読めた完全な記録の数を表す。
    """

    def __init__(self, path):
        self.path = Path(path)
        self.truncated = False
        self.truncated_bytes = 0
        self.records = 0
        self.first_time_s: Optional[float] = None
        self.last_time_s: Optional[float] = None
        with open(self.path, "rb") as f:
            head = f.read(len(MAGIC) + _HEADER_LEN.size)
            if len(head) < len(MAGIC) + _HEADER_LEN.size or head[:len(MAGIC)] != MAGIC:
                raise RawFormatError(f"{self.path.name}: not a raw capture file (bad magic)")
            (header_len,) = _HEADER_LEN.unpack(head[len(MAGIC):])
            if header_len > MAX_HEADER_BYTES:
                raise RawFormatError(f"{self.path.name}: damaged header length {header_len}")
            header_bytes = f.read(header_len)
            if len(header_bytes) < header_len:
                raise RawFormatError(f"{self.path.name}: header is incomplete")
            try:
                self.header = json.loads(header_bytes.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise RawFormatError(f"{self.path.name}: header is not valid JSON ({exc})") from exc
            self._records_offset = len(head) + header_len

    def __iter__(self) -> Iterator[Tuple[float, bytes]]:
        self.truncated = False
        self.truncated_bytes = 0
        self.records = 0
        with open(self.path, "rb") as f:
            f.seek(self._records_offset)
            while True:
                head = f.read(_RECORD_HEAD.size)
                if not head:
                    return
                if len(head) < _RECORD_HEAD.size:
                    self._mark_truncated(len(head))
                    return
                recv_time_s, length = _RECORD_HEAD.unpack(head)
                payload = f.read(length) if length <= MAX_PAYLOAD_BYTES else b""
                if length > MAX_PAYLOAD_BYTES or len(payload) < length:
                    rest = len(head) + len(payload) + len(f.read())
                    self._mark_truncated(rest)
                    return
                self.records += 1
                if self.first_time_s is None:
                    self.first_time_s = recv_time_s
                self.last_time_s = recv_time_s
                yield recv_time_s, payload

    def _mark_truncated(self, dropped_bytes: int) -> None:
        self.truncated = True
        self.truncated_bytes = dropped_bytes
