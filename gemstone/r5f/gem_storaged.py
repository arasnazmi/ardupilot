#!/usr/bin/env python3
"""
Board-native daemon for AP_HAL_ChibiOS_K3's parameter storage IPC.

The wire contract is libraries/AP_HAL_ChibiOS_K3/hwdef/boot/ipc_storage.h
("gem-storaged" in that file's comments); the constants below mirror it and
must change together with it.

Based on deploy/board/gem_storaged.py of HaruunGNY/T3-Gemstone-O1-Chibos,
the repository AP_HAL_ChibiOS_K3 came from. Protocol version 2: the R5F
clears host_ready at init and this daemon publishes the image again whenever
it finds host_ready at 0, instead of only once at its own start.

Runs on the board as a systemd service (gem-storaged.service), not over SSH:
an SSH-launched version once raced the firmware's 60 s storage wait after a
reboot and persisted a blank image over a real calibration.

Persists to /var/lib/gem-storaged/gem_storage.bin, the service's
StateDirectory; installed by the t3-gem-ardupilot-r5f package. Bulk sync: the
R5F bumps dirty_seq after any change to the shared 16 KiB image; this daemon
reads the whole image back, writes it to disk, then publishes saved_seq =
that dirty_seq.

AP_FLAKE8_CLEAN
"""
import mmap
import os
import struct
import sys
import time

IPC_RING_BASE = 0xA1120000
IPC_STORAGE_CTRL_OFFSET = 0x5000
IPC_STORAGE_DATA_OFFSET = 0x6000
IPC_STORAGE_MAGIC = 0x47535452  # 'GSTR'
IPC_STORAGE_VERSION = 2
IPC_STORAGE_SIZE = 16384
MAP_LEN = 0x10000  # whole 64 KiB ipc window, storage lives inside it

# MAVLink ring header at the start of the same window (ipc_ring.h): only its
# liveness counter is read here, to tell a running firmware from a stale block.
IPC_RING_MAGIC = 0x474D4156  # 'GMAV'
RING_OFF_MAGIC = 0x00
RING_OFF_R5F_ALIVE = 0x38

STORAGE_FILE = "/var/lib/gem-storaged/gem_storage.bin"

# Control block field offsets from IPC_STORAGE_CTRL_OFFSET (all uint32 LE)
OFF_MAGIC = 0
OFF_VERSION = 4
OFF_SIZE = 8
OFF_HOST_READY = 12
OFF_LOAD_SEQ = 16
OFF_DIRTY_SEQ = 20
OFF_SAVED_SEQ = 24
OFF_HOST_ALIVE = 28
OFF_WRITE_ERRS = 32


def read_aligned(mm, start, length):
    """Read through /dev/mem in 8-byte aligned accesses."""
    if length == 0:
        return b""
    aligned_start = (start // 8) * 8
    front_pad = start - aligned_start
    aligned_end = ((start + length + 7) // 8) * 8
    raw = bytes(mm[aligned_start:aligned_end])
    return raw[front_pad:front_pad + length]


def write_aligned(mm, start, data):
    """Write through /dev/mem in 8-byte aligned accesses (read-modify-write at the edges)."""
    length = len(data)
    if length == 0:
        return
    aligned_start = (start // 8) * 8
    front_pad = start - aligned_start
    aligned_end = ((start + length + 7) // 8) * 8
    if front_pad == 0 and (aligned_end - aligned_start) == length:
        mm[start:start + length] = data
        return
    buf = bytearray(read_aligned(mm, aligned_start, aligned_end - aligned_start))
    buf[front_pad:front_pad + length] = data
    mm[aligned_start:aligned_end] = bytes(buf)


def read_u32(mm, off):
    return struct.unpack_from("<I", read_aligned(mm, off, 4), 0)[0]


def write_u32(mm, off, value):
    write_aligned(mm, off, struct.pack("<I", value & 0xFFFFFFFF))


def ctrl(off):
    return IPC_STORAGE_CTRL_OFFSET + off


def load_or_init_image():
    if os.path.exists(STORAGE_FILE):
        with open(STORAGE_FILE, "rb") as f:
            data = f.read()
        if len(data) == IPC_STORAGE_SIZE:
            return data
        sys.stderr.write(f"gem_storage.bin wrong size ({len(data)}), reinitializing\n")
    # Fresh/erased EEPROM convention is 0xFF, not 0x00 -- matches what a
    # real never-written EEPROM reads back as, which is what AP_Param's
    # used-bitmap logic expects to see the first time.
    data = bytes([0xFF]) * IPC_STORAGE_SIZE
    save_image(data)
    return data


def save_image(data):
    """Replace the file atomically and durably: a vehicle loses power by having its battery pulled,
    so a write cut short must leave the previous file, never a truncated one (which
    load_or_init_image would turn into a blank image)."""
    tmp = STORAGE_FILE + ".tmp"
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, STORAGE_FILE)
    dir_fd = os.open(os.path.dirname(STORAGE_FILE), os.O_RDONLY)
    try:
        os.fsync(dir_fd)
    finally:
        os.close(dir_fd)


def publish(mm):
    """Load the file into the shared image and tell the R5F it is there."""
    image = load_or_init_image()
    write_aligned(mm, IPC_STORAGE_DATA_OFFSET, image)
    write_u32(mm, ctrl(OFF_LOAD_SEQ), read_u32(mm, ctrl(OFF_LOAD_SEQ)) + 1)
    # The image now matches the file, so whatever the R5F has counted as
    # written so far is on disk.
    dirty_seq = read_u32(mm, ctrl(OFF_DIRTY_SEQ))
    write_u32(mm, ctrl(OFF_SAVED_SEQ), dirty_seq)
    # Last: the R5F starts reading the image the moment it sees this.
    write_u32(mm, ctrl(OFF_HOST_READY), 1)
    return dirty_seq


def r5f_alive(mm):
    """The firmware's liveness counter, bumped every 5 s once its main loop runs; None without a ring."""
    if read_u32(mm, RING_OFF_MAGIC) != IPC_RING_MAGIC:
        return None
    return read_u32(mm, RING_OFF_R5F_ALIVE)


def block_valid(mm):
    return (read_u32(mm, ctrl(OFF_MAGIC)) == IPC_STORAGE_MAGIC and
            read_u32(mm, ctrl(OFF_VERSION)) == IPC_STORAGE_VERSION)


def main():
    fd = os.open("/dev/mem", os.O_RDWR)
    mm = mmap.mmap(fd, MAP_LEN, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=IPC_RING_BASE)
    os.close(fd)

    # True once this daemon has published the image, or adopted a live one;
    # only then is the window saved to the file.
    synced = False
    alive_first = None
    last_saved_seq = -1
    waiting_logged = False
    alive = 0
    write_errs = 0
    while True:
        if not block_valid(mm):
            # Firmware not running, restarting, or of another protocol
            # version. Nothing in the window is ours to touch.
            if not waiting_logged:
                magic = read_u32(mm, ctrl(OFF_MAGIC))
                version = read_u32(mm, ctrl(OFF_VERSION))
                print(f"[storaged] waiting for the firmware (magic={magic:#x} version={version}, "
                      f"want version {IPC_STORAGE_VERSION})", file=sys.stderr)
                waiting_logged = True
            synced = False
            alive_first = None
            time.sleep(0.3)
            continue
        waiting_logged = False

        if read_u32(mm, ctrl(OFF_HOST_READY)) == 0:
            # The firmware (re)started and is waiting for the image.
            last_saved_seq = publish(mm)
            synced = True
            alive_first = None
            print(f"[storaged] published {IPC_STORAGE_SIZE} bytes from {STORAGE_FILE} "
                  f"(load_seq={read_u32(mm, ctrl(OFF_LOAD_SEQ))})", file=sys.stderr)
        elif not synced:
            # host_ready was already set when this daemon found the block. If
            # the firmware is running, that image is the live one and may be
            # newer than the file, so it is adopted and saved. If not -- Linux
            # rebooted under a dead R5F -- it is whatever was left in DDR, and
            # saving it could put a stale or damaged image over the file. Only
            # a liveness counter that moves tells the two apart.
            now = r5f_alive(mm)
            if alive_first is None:
                alive_first = now
                print("[storaged] image already published; adopting it once the firmware shows it is alive",
                      file=sys.stderr)
            elif now is not None and now != alive_first:
                synced = True
                last_saved_seq = -1
                print("[storaged] firmware alive, adopting its image", file=sys.stderr)

        if not synced:
            alive += 1
            write_u32(mm, ctrl(OFF_HOST_ALIVE), alive)
            time.sleep(0.3)
            continue

        # Snapshot dirty_seq before reading the image (see ipc_storage.h).
        dirty_seq = read_u32(mm, ctrl(OFF_DIRTY_SEQ))
        if dirty_seq != last_saved_seq:
            data = read_aligned(mm, IPC_STORAGE_DATA_OFFSET, IPC_STORAGE_SIZE)
            try:
                save_image(data)
                last_saved_seq = dirty_seq
                write_u32(mm, ctrl(OFF_SAVED_SEQ), dirty_seq)
                print(f"[storaged] synced dirty_seq={dirty_seq}", file=sys.stderr)
            except OSError as e:
                write_errs += 1
                write_u32(mm, ctrl(OFF_WRITE_ERRS), write_errs)
                sys.stderr.write(f"write failed: {e}\n")

        alive += 1
        write_u32(mm, ctrl(OFF_HOST_ALIVE), alive)
        time.sleep(0.3)


if __name__ == "__main__":
    main()
