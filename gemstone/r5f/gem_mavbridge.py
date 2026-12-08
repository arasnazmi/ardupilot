#!/usr/bin/env python3
"""
Board-native MAVLink bridge for serial0 of the ArduPilot firmware on the MCU R5F.

serial0 of AP_HAL_ChibiOS_K3 is not a UART but a pair of byte rings in shared
memory. The wire contract is libraries/AP_HAL_ChibiOS_K3/hwdef/boot/ipc_ring.h
("gem-mavbridge" in that file's comments); the constants below mirror it and
must change together with it.

This daemon carries the stream between those rings and UDP the way
"--serial0 udp:192.168.7.255:14550:bcast" does for ArduPilot on Linux in
t3-gem-ardupilot:

- MAVLink goes to GEM_MAVBRIDGE_DEST (default 192.168.7.255:14550: broadcast
  on the USB-C network, where QGroundControl listens by default) until a
  ground station sends something back;
- from then on it goes to whoever last sent MAVLink to this daemon's UDP port
  GEM_MAVBRIDGE_PORT (default 14555), so a ground station on another network
  connects by sending to <board>:14555; after PEER_TIMEOUT_S without a
  datagram it goes back to GEM_MAVBRIDGE_DEST.

Datagrams carry whole MAVLink frames. One ground station at a time.

It also keeps the flight log. The firmware has nowhere to write one and logs
over MAVLink (AP_Logger_MAVLink, LOG_BACKEND_TYPE=2): this daemon starts that
stream, writes its REMOTE_LOG_DATA_BLOCKs to numbered .BIN files in
GEM_MAVBRIDGE_LOG_DIR (default /var/log/ardupilot) and acknowledges each block
once it is written. The log stream does not go to the ground station, and
REMOTE_LOG_BLOCK_STATUS from the ground station does not reach the firmware.
With GEM_MAVBRIDGE_LOG_DIR empty, both pass through and the firmware logs to
whatever acknowledges them, if anything.

Installed by the t3-gem-ardupilot-r5f package as gem-mavbridge.service.

AP_FLAKE8_CLEAN
"""
import ctypes
import mmap
import os
import select
import signal
import socket
import struct
import sys
import time

IPC_RING_BASE = 0xA1120000
IPC_RING_MAGIC = 0x474D4156  # 'GMAV'
IPC_RING_VERSION = 1
IPC_RING_HDR_SIZE = 256
IPC_RING_DATA_SIZE = 8192
IPC_RING_DATA_MASK = IPC_RING_DATA_SIZE - 1
IPC_RING_TX_OFFSET = 0x1000  # R5F -> Linux
IPC_RING_RX_OFFSET = 0x3000  # Linux -> R5F
# The header and both rings. The storage block after them is gem-storaged's.
MAP_LEN = 0x5000

U32 = 0xFFFFFFFF

MAVLINK_STX_V1 = 0xFE
MAVLINK_STX_V2 = 0xFD
MAVLINK_IFLAG_SIGNED = 0x01
# Room for several frames per datagram, under a 1500-byte MTU.
MAX_DATAGRAM = 1400

MSG_HEARTBEAT = 0
MSG_REMOTE_LOG_DATA_BLOCK = 184
MSG_REMOTE_LOG_BLOCK_STATUS = 185
CRC_EXTRA_REMOTE_LOG_DATA_BLOCK = 159
CRC_EXTRA_REMOTE_LOG_BLOCK_STATUS = 186
MAV_COMP_ID_AUTOPILOT1 = 1
MAV_MODE_FLAG_SAFETY_ARMED = 0x80
MAV_COMP_ID_LOG = 155
# MAV_REMOTE_LOG_DATA_BLOCK_COMMANDS, sent as the seqno of an ACK.
LOG_BLOCK_STOP = 2147483645
LOG_BLOCK_START = 2147483646
LOG_BLOCK_ACK = 1
LOG_BLOCK_LEN = 200
# seqno u32, target_system, target_component, data[200]
LOG_DATA_BLOCK_PAYLOAD = 4 + 2 + LOG_BLOCK_LEN

DEFAULT_DEST = "192.168.7.255:14550"
DEFAULT_PORT = 14555
DEFAULT_LOG_DIR = "/var/log/ardupilot"
DEFAULT_LOG_MIN_FREE_MB = 500
# Ground stations send a HEARTBEAT every second.
PEER_TIMEOUT_S = 10.0
POLL_S = 0.01


class RingHeader(ctypes.LittleEndianStructure):
    """ipc_ring_hdr_t, accessed one aligned 32-bit field at a time.

    Every field this daemon writes shares an 8-byte word with a field the R5F
    writes, so an 8-byte read-modify-write would put back a stale copy of the
    R5F's field."""

    _fields_ = [(name, ctypes.c_uint32) for name in (
        "magic", "version", "hdr_size", "epoch",
        "tx_offset", "tx_size", "rx_offset", "rx_size",
        "tx_head", "tx_tail", "rx_head", "rx_tail",
        "tx_refused", "rx_refused", "r5f_alive", "host_alive",
    )]


class Ring:
    """The host side of the two rings: consumer of tx, producer of rx.

    /dev/mem maps the window as Device memory, where a misaligned access is a
    bus error, and memcpy (bytes(mm[a:b]), mm[a:b] = data) picks access sizes
    of its own: 16-byte loads that fault at an address only 8-byte aligned.
    So nothing here copies through the mmap; the header is read and written
    field by field and the payload in aligned 64-bit words, through ctypes."""

    def __init__(self, mm):
        self.hdr = RingHeader.from_buffer(mm)
        self.words = (ctypes.c_uint64 * (MAP_LEN // 8)).from_buffer(mm)
        self.epoch = 0
        self.alive_seen = 0
        self.tx_tail = 0
        self.rx_head = 0
        self.rx_refused = 0

    def _load(self, start, length):
        """Bytes start..start+length of the window."""
        w0 = start // 8
        w1 = (start + length + 7) // 8
        raw = struct.pack(f"<{w1 - w0}Q", *self.words[w0:w1])
        off = start - w0 * 8
        return raw[off:off + length]

    def _store(self, start, data):
        """Write data at start, keeping the other bytes of its first and last word.

        Only for the payload of the Linux -> R5F ring, which no one else writes."""
        w0 = start // 8
        w1 = (start + len(data) + 7) // 8
        buf = bytearray((w1 - w0) * 8)
        off = start - w0 * 8
        if off:
            buf[:8] = struct.pack("<Q", self.words[w0])
        if (start + len(data)) % 8:
            buf[-8:] = struct.pack("<Q", self.words[w1 - 1])
        buf[off:off + len(data)] = data
        self.words[w0:w1] = struct.unpack(f"<{w1 - w0}Q", buf)

    def valid(self):
        h = self.hdr
        return (h.magic == IPC_RING_MAGIC and h.version == IPC_RING_VERSION and
                h.hdr_size == IPC_RING_HDR_SIZE and
                h.tx_offset == IPC_RING_TX_OFFSET and h.tx_size == IPC_RING_DATA_SIZE and
                h.rx_offset == IPC_RING_RX_OFFSET and h.rx_size == IPC_RING_DATA_SIZE)

    def attach(self):
        """Take over the host side of a valid ring.

        What the firmware queued while nothing read it is dropped, as a serial
        port with nothing on the other end would have dropped it: up to 8 KiB
        of HEARTBEATs minutes old."""
        h = self.hdr
        self.epoch = h.epoch
        self.alive_seen = h.r5f_alive
        self.tx_tail = h.tx_head
        h.tx_tail = self.tx_tail
        rx_tail = h.rx_tail
        self.rx_head = h.rx_head
        if (self.rx_head - rx_tail) & U32 > IPC_RING_DATA_SIZE:
            self.rx_head = rx_tail
            h.rx_head = self.rx_head
        self.rx_refused = h.rx_refused

    def lost(self):
        """True if the firmware set the ring up again since attach() and this
        daemon never saw it invalid in between."""
        h = self.hdr
        if h.epoch != self.epoch:
            return True
        alive = h.r5f_alive
        if alive < self.alive_seen:
            return True
        self.alive_seen = alive
        return ((h.tx_head - self.tx_tail) & U32 > IPC_RING_DATA_SIZE or
                (self.rx_head - h.rx_tail) & U32 > IPC_RING_DATA_SIZE)

    def read(self):
        """Everything the firmware has queued since the last call."""
        h = self.hdr
        head = h.tx_head
        n = (head - self.tx_tail) & U32
        if n == 0:
            return b""
        start = self.tx_tail & IPC_RING_DATA_MASK
        first = min(n, IPC_RING_DATA_SIZE - start)
        data = self._load(IPC_RING_TX_OFFSET + start, first)
        if first < n:
            data += self._load(IPC_RING_TX_OFFSET, n - first)
        self.tx_tail = head
        h.tx_tail = head
        return data

    def write(self, data):
        """Queue a datagram for the firmware, whole or not at all."""
        h = self.hdr
        n = len(data)
        space = IPC_RING_DATA_SIZE - ((self.rx_head - h.rx_tail) & U32)
        if n > space:
            self.rx_refused = (self.rx_refused + n) & U32
            h.rx_refused = self.rx_refused
            return False
        start = self.rx_head & IPC_RING_DATA_MASK
        first = min(n, IPC_RING_DATA_SIZE - start)
        self._store(IPC_RING_RX_OFFSET + start, data[:first])
        if first < n:
            self._store(IPC_RING_RX_OFFSET, data[first:])
        self.rx_head = (self.rx_head + n) & U32
        h.rx_head = self.rx_head
        return True


class Framer:
    """Cuts the byte stream from the ring into MAVLink frames.

    Bytes outside a frame are dropped, as a ground station would drop them.
    Frames are cut by their length field only; the ground station checks the CRC."""

    def __init__(self):
        self.buf = bytearray()

    def reset(self):
        self.buf.clear()

    def _next_stx(self, i):
        found = [p for p in (self.buf.find(MAVLINK_STX_V2, i), self.buf.find(MAVLINK_STX_V1, i)) if p >= 0]
        return min(found) if found else len(self.buf)

    def feed(self, data):
        """The whole frames now buffered; a frame cut by the ring waits for the rest."""
        buf = self.buf
        buf += data
        frames = []
        i = 0
        while True:
            i = self._next_stx(i)
            n = frame_len(buf, i)
            if n is None or len(buf) - i < n:
                break
            frames.append(bytes(buf[i:i + n]))
            i += n
        del buf[:i]
        return frames


def frame_len(buf, i):
    """Length of the frame starting with the STX at buf[i], once its header is in."""
    if len(buf) - i < 3:
        return None
    if buf[i] == MAVLINK_STX_V2:
        return 12 + buf[i + 1] + (13 if buf[i + 2] & MAVLINK_IFLAG_SIGNED else 0)
    return 8 + buf[i + 1]


def frame_msgid(frame):
    if frame[0] == MAVLINK_STX_V2:
        return frame[7] | frame[8] << 8 | frame[9] << 16
    return frame[5]


def pack(frames):
    """Frames into as few datagrams as fit."""
    datagrams = []
    out = bytearray()
    for f in frames:
        if out and len(out) + len(f) > MAX_DATAGRAM:
            datagrams.append(bytes(out))
            out = bytearray()
        out += f
    if out:
        datagrams.append(bytes(out))
    return datagrams


def without_msgid(datagram, msgid):
    """The datagram without its frames of msgid; as it is if it is not made of whole frames."""
    out = bytearray()
    i = 0
    while i < len(datagram):
        if datagram[i] not in (MAVLINK_STX_V1, MAVLINK_STX_V2):
            return datagram
        n = frame_len(datagram, i)
        if n is None or i + n > len(datagram):
            return datagram
        if frame_msgid(datagram[i:i + n]) != msgid:
            out += datagram[i:i + n]
        i += n
    return bytes(out)


def _x25_table():
    table = []
    for b in range(256):
        tmp = (b ^ (b << 4)) & 0xFF
        table.append(((tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF)
    return table


X25_TABLE = _x25_table()


def x25(data, crc=0xFFFF):
    """The MAVLink checksum (CRC-16/MCRF4XX)."""
    table = X25_TABLE
    for b in data:
        crc = (crc >> 8) ^ table[(crc ^ b) & 0xFF]
    return crc


def crc_ok(frame, crc_extra):
    hdr = 10 if frame[0] == MAVLINK_STX_V2 else 6
    end = hdr + frame[1]
    return x25(bytes((crc_extra,)), x25(frame[1:end])) == frame[end] | frame[end + 1] << 8


class FlightLog:
    """The firmware's MAVLink log stream (AP_Logger_MAVLink) into .BIN files.

    The firmware starts a stream when it gets REMOTE_LOG_BLOCK_STATUS with
    seqno START, and only when it is not streaming already: the stream begins
    with seqno 0 and the log's format messages. It sends every 200 bytes of log
    as a REMOTE_LOG_DATA_BLOCK, sends it again every 100 ms until it is
    acknowledged, and drops the stream after 10 s of sending without an
    acknowledgement, which is also when it starts to report "Logging failed".

    There is one stream per firmware boot, so one file: the firmware does not
    start a new log when it arms. Disarmed, it writes nothing unless
    LOG_DISARMED is set, so the stream and the file begin at the first arming.
    This daemon restarts the stream when it attaches, as it cannot tell a
    stream it wrote before it restarted from one of an earlier boot.

    Block n goes at offset 200 n. A block is acknowledged once it is written,
    and only then, so that the firmware reports the log as failed when it
    cannot be written."""

    START_AGAIN_S = 5.0   # without a block, in case the firmware dropped the stream
    ORPHAN_S = 1.0        # blocks of a stream this daemon did not start, after STOP and START
    SYNC_S = 1.0          # a crash loses at most about this much of the log
    RETRY_S = 30.0        # after a write error
    NO_STREAM_S = 10.0    # armed without a log, before saying the firmware does not log

    def __init__(self, directory, min_free_mb):
        self.dir = directory
        self.min_free = min_free_mb << 20
        self.vehicle = None
        self.seq = 0
        self.file = None
        self.acks = []
        self.restart = False
        self.awaiting_zero = False
        self.start_sent = -1e9
        self.block_seen = -1e9
        self.failed_until = -1e9
        self.armed = False
        self.armed_without_log = None
        self.warned = False

    def attach(self):
        """A ring set up by the firmware: whatever it streamed before is not this daemon's."""
        self.close()
        self.vehicle = None   # MAV_SYSID may have changed with the reboot
        self.restart = True
        self.armed = False
        self.warned = False

    def close(self):
        if self.file is not None:
            f = self.file
            self.file = None
            try:
                f.close()
            except OSError as e:
                log(f"{f.path}: {e.strerror}")
            missing = f"{f.missing()} blocks missing" if f.missing() else "none missing"
            log(f"closed {f.path}: {f.blocks()} blocks, {f.blocks() * LOG_BLOCK_LEN >> 10} KiB, {missing}")

    def take(self, frame, now):
        """True if the frame is the log's, not the ground station's."""
        msgid = frame_msgid(frame)
        if msgid == MSG_HEARTBEAT:
            if frame_compid(frame) == MAV_COMP_ID_AUTOPILOT1:
                self.vehicle = frame_sysid(frame)
                self.armed = bool(frame_payload(frame).ljust(9, b"\0")[6] & MAV_MODE_FLAG_SAFETY_ARMED)
            return False
        if msgid != MSG_REMOTE_LOG_DATA_BLOCK:
            return False
        # A frame cut wrongly by a lost byte must not land somewhere in the
        # file. The firmware sends a block it gets no ACK for again.
        if crc_ok(frame, CRC_EXTRA_REMOTE_LOG_DATA_BLOCK):
            self.vehicle = frame_sysid(frame)
            payload = frame_payload(frame).ljust(LOG_DATA_BLOCK_PAYLOAD, b"\0")
            self._block(struct.unpack_from("<I", payload)[0], payload[6:], now)
        return True

    def _block(self, seqno, data, now):
        self.block_seen = now
        if now < self.failed_until:
            return
        if seqno == 0 and self.awaiting_zero:
            self.close()
            self.awaiting_zero = False
            if not self._open(now):
                return
        if self.file is None:
            # Queued before the STOP sent at attach, by a daemon before this
            # one. If they keep coming, the STOP was lost.
            if now - self.start_sent > self.ORPHAN_S:
                self.restart = True
            return
        if seqno:
            # The firmware was streaming already and ignored the START.
            self.awaiting_zero = False
        if not self.file.near(seqno):
            return
        try:
            self.file.write(seqno, data)
        except OSError as e:
            self._fail(f"{self.file.path}: {e.strerror}", now)
            return
        self.acks.append(seqno)

    def _status(self, seqno):
        payload = struct.pack("<IBBB", seqno, self.vehicle, MAV_COMP_ID_AUTOPILOT1, LOG_BLOCK_ACK)
        hdr = bytes((len(payload), 0, 0, self.seq, self.vehicle, MAV_COMP_ID_LOG,
                     MSG_REMOTE_LOG_BLOCK_STATUS, 0, 0))
        self.seq = (self.seq + 1) & 0xFF
        crc = x25(bytes((CRC_EXTRA_REMOTE_LOG_BLOCK_STATUS,)), x25(hdr + payload))
        return bytes((MAVLINK_STX_V2,)) + hdr + payload + struct.pack("<H", crc)

    def service(self, now):
        """Frames for the firmware: ACKs of the blocks written, STOP and START."""
        out = bytearray()
        if self.vehicle is None:
            self.acks.clear()
            return out
        if self.file is not None and now - self.file.synced >= self.SYNC_S:
            try:
                self.file.sync(now)
                free = self._free()
            except OSError as e:
                self._fail(f"{self.file.path}: {e.strerror}", now)
            else:
                if free < self.min_free // 4:
                    self._fail(f"{self.file.path}: {free >> 20} MiB free in {self.dir}", now)
        if now >= self.failed_until:
            if self.restart:
                out += self._status(LOG_BLOCK_STOP)
                self.restart = False
                self._start(out, now)
            elif now - max(self.block_seen, self.start_sent) >= self.START_AGAIN_S:
                self._start(out, now)
            # Disarmed, the firmware logs nothing unless LOG_DISARMED is set,
            # not even the start of the log.
            if not self.armed or self.file is not None:
                self.armed_without_log = None
            elif self.armed_without_log is None:
                self.armed_without_log = now
            elif now - self.armed_without_log >= self.NO_STREAM_S and not self.warned:
                log("armed, but the firmware sends no flight log: "
                    "LOG_BACKEND_TYPE has to include MAVLink (2)")
                self.warned = True
        for seqno in self.acks:
            out += self._status(seqno)
        self.acks.clear()
        return out

    def _start(self, out, now):
        out += self._status(LOG_BLOCK_START)
        self.awaiting_zero = True
        self.start_sent = now

    def _fail(self, why, now):
        log(f"{why}; flight log stopped, trying again in {self.RETRY_S:.0f} s")
        self.close()
        self.failed_until = now + self.RETRY_S
        self.restart = True
        self.armed_without_log = None

    def _free(self):
        st = os.statvfs(self.dir)
        return st.f_bavail * st.f_frsize

    def _path(self, number):
        return os.path.join(self.dir, f"{number:08d}.BIN")

    def _numbers(self):
        out = []
        for name in os.listdir(self.dir):
            stem, ext = os.path.splitext(name)
            if ext == ".BIN" and len(stem) == 8 and stem.isdigit():
                out.append(int(stem))
        return sorted(out)

    def _open(self, now):
        try:
            os.makedirs(self.dir, exist_ok=True)
            numbers = self._numbers()
            # Room first, at the cost of the oldest logs, as ArduPilot's
            # LOG_FILE_MB_FREE does; none of them if that would not be enough.
            free = self._free()
            ours = sum(os.path.getsize(self._path(n)) for n in numbers)
            if free + ours < self.min_free:
                self._fail(f"only {free >> 20} MiB free in {self.dir}", now)
                return False
            while free < self.min_free:
                old = self._path(numbers.pop(0))
                os.unlink(old)
                log(f"removed {old} to keep {self.min_free >> 20} MiB free")
                free = self._free()
            try:
                with open(os.path.join(self.dir, "LASTLOG.TXT")) as f:
                    last = int(f.read().strip() or 0)
            except (OSError, ValueError):
                last = 0
            number = max(numbers[-1] if numbers else 0, last) + 1
            self.file = LogFile(self._path(number), now)
            with open(os.path.join(self.dir, "LASTLOG.TXT"), "w") as f:
                f.write(f"{number}\r\n")
        except OSError as e:
            self._fail(f"{e.filename or self.dir}: {e.strerror}", now)
            return False
        log(f"logging to {self.file.path}")
        return True


def frame_sysid(frame):
    return frame[5] if frame[0] == MAVLINK_STX_V2 else frame[3]


def frame_compid(frame):
    return frame[6] if frame[0] == MAVLINK_STX_V2 else frame[4]


def frame_payload(frame):
    hdr = 10 if frame[0] == MAVLINK_STX_V2 else 6
    return frame[hdr:hdr + frame[1]]


class LogFile:
    """One .BIN file, written block by block at the offset of its seqno."""

    # The firmware's blocks in flight are taken from LOG_MAV_BUFSIZE
    # (at most 255 KiB, about 1200 blocks), and it keeps the oldest one this
    # file is missing until it is acknowledged; a block further on is not
    # from this stream.
    MAX_AHEAD = 2048

    def __init__(self, path, now):
        self.path = path
        self.fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self.contiguous = 0   # blocks 0..contiguous-1 are written
        self.ahead = set()    # blocks written after a missing one
        self.synced = now

    def near(self, seqno):
        return seqno < self.contiguous + self.MAX_AHEAD

    def write(self, seqno, data):
        if seqno < self.contiguous or seqno in self.ahead:
            return
        os.pwrite(self.fd, data, seqno * LOG_BLOCK_LEN)
        if seqno == self.contiguous:
            self.contiguous += 1
            while self.contiguous in self.ahead:
                self.ahead.remove(self.contiguous)
                self.contiguous += 1
        else:
            self.ahead.add(seqno)

    def blocks(self):
        return max(self.ahead) + 1 if self.ahead else self.contiguous

    def missing(self):
        return self.blocks() - self.contiguous - len(self.ahead)

    def sync(self, now):
        os.fdatasync(self.fd)
        self.synced = now

    def close(self):
        fd = self.fd
        self.fd = -1
        try:
            os.fdatasync(fd)
        finally:
            os.close(fd)


def log(msg):
    print(f"[mavbridge] {msg}", file=sys.stderr, flush=True)


def fmt(addr):
    return f"{addr[0]}:{addr[1]}"


def parse_hostport(text):
    host, sep, port = text.strip().rpartition(":")
    if not sep or not host:
        raise ValueError(f"expected host:port, got {text!r}")
    return host, int(port)


class Link:
    """The UDP side: where datagrams go, and which ground station sent last."""

    def __init__(self, dest, port):
        self.dest = dest
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)
        self.peer = None
        self.peer_seen = 0.0
        self.send_errno = None

    def target(self, now):
        if self.peer is not None and now - self.peer_seen > PEER_TIMEOUT_S:
            log(f"nothing from {fmt(self.peer)} for {PEER_TIMEOUT_S:.0f} s, sending to {fmt(self.dest)}")
            self.peer = None
        return self.peer or self.dest

    def send(self, datagrams, now):
        target = self.target(now)
        for d in datagrams:
            try:
                self.sock.sendto(d, target)
            except OSError as e:
                # Typically the USB-C network is not up (yet). Dropped, as
                # Linux drops a datagram it has no route for.
                if e.errno != self.send_errno:
                    log(f"cannot send to {fmt(target)}: {e.strerror}")
                    self.send_errno = e.errno
                return
        if self.send_errno is not None:
            log(f"sending to {fmt(target)}")
            self.send_errno = None

    def receive(self, now):
        """MAVLink datagrams waiting on the socket, about a ring's worth at most."""
        out = []
        total = 0
        while total < IPC_RING_DATA_SIZE:
            try:
                data, addr = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except OSError as e:
                log(f"receive: {e.strerror}")
                break
            # Anything else on the port neither reaches the firmware nor takes
            # the stream away from the ground station.
            if not data or data[0] not in (MAVLINK_STX_V1, MAVLINK_STX_V2):
                continue
            if addr != self.peer:
                log(f"ground station at {fmt(addr)}")
            self.peer = addr
            self.peer_seen = now
            out.append(data)
            total += len(data)
        return out


def main():
    try:
        dest = parse_hostport(os.environ.get("GEM_MAVBRIDGE_DEST", DEFAULT_DEST))
        port = int(os.environ.get("GEM_MAVBRIDGE_PORT", DEFAULT_PORT))
        log_dir = os.environ.get("GEM_MAVBRIDGE_LOG_DIR", DEFAULT_LOG_DIR).strip()
        min_free_mb = int(os.environ.get("GEM_MAVBRIDGE_LOG_MIN_FREE_MB", DEFAULT_LOG_MIN_FREE_MB))
    except ValueError as e:
        log(f"bad configuration: {e}")
        sys.exit(2)
    link = Link(dest, port)
    flightlog = FlightLog(log_dir, min_free_mb) if log_dir else None
    # systemctl stop: close the log, so that its summary reaches the journal.
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(0))

    # O_SYNC: never a cacheable mapping, the R5F does not see the A53 caches.
    fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
    mm = mmap.mmap(fd, MAP_LEN, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=IPC_RING_BASE)
    os.close(fd)
    ring = Ring(mm)
    framer = Framer()
    log(f"sending to {fmt(dest)}; ground stations can also send to port {port}")
    if flightlog:
        log(f"flight logs go to {log_dir}")
    try:
        run(ring, framer, link, flightlog)
    finally:
        if flightlog:
            flightlog.close()


def run(ring, framer, link, flightlog):
    attached = False
    waiting_logged = False
    alive = 0
    while True:
        if not ring.valid():
            # Firmware not running, restarting, or of another ring version.
            if not waiting_logged:
                h = ring.hdr
                log(f"waiting for the firmware (magic={h.magic:#x} version={h.version}, "
                    f"want version {IPC_RING_VERSION})")
                waiting_logged = True
                if flightlog:
                    flightlog.close()
            attached = False
            # What ground stations send meanwhile has nowhere to go.
            select.select([link.sock], [], [], 0.3)
            link.receive(time.monotonic())
            continue
        waiting_logged = False

        if not attached or ring.lost():
            ring.attach()
            framer.reset()
            attached = True
            log(f"attached to the firmware's ring (epoch {ring.epoch})")
            if flightlog:
                flightlog.attach()

        now = time.monotonic()
        frames = framer.feed(ring.read())
        if flightlog:
            frames = [f for f in frames if not flightlog.take(f, now)]
        if frames:
            link.send(pack(frames), now)

        ready, _, _ = select.select([link.sock], [], [], POLL_S)
        if ready:
            for d in link.receive(time.monotonic()):
                if flightlog:
                    d = without_msgid(d, MSG_REMOTE_LOG_BLOCK_STATUS)
                if d:
                    ring.write(d)

        if flightlog:
            # Lost if the ring is full: the firmware sends the blocks again
            # and START is repeated.
            out = flightlog.service(time.monotonic())
            if out:
                ring.write(out)

        alive = (alive + 1) & U32
        ring.hdr.host_alive = alive


if __name__ == "__main__":
    main()
