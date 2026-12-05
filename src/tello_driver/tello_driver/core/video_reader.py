"""Low-latency reader for the Tello H.264 video (replaces djitellopy's BackgroundFrameRead).

djitellopy lets FFmpeg receive the video: the images wait in FFmpeg's UDP buffer (5 MB) and are ALL decoded, in order.
When the PC decodes fewer than the 30 images/s the Tello sends, the delay grows without limit (Dec 3: 5 to 10 s).

Here one thread reads the UDP socket itself and decodes:
  * the age of every image is known: the Linux kernel stamps each UDP packet when it ARRIVES, so the time spent
    waiting on this PC is measured (not the time inside the drone and on the Wi-Fi);
  * an image older than MAX_AGE (+ the time to decode it) is never shown. When this PC is late, the images are still
    decoded, not shown, until it has caught up (decoding is 10 times faster than the video: 0.4 s of images takes
    ~40 ms). When this cannot work (decoding slower than FAST s per image, late for CATCH_UP s, or MAX_LAG s late),
    packets are skipped, without decoding, up to a key frame;
  * "this PC is late" is measured on the packet just read. Counted from the start of the image (Dec 3), a 0.3 s pause
    of the Wi-Fi looked like a slow PC: up to 1 s of good images was thrown away;
  * nothing is shown without a key frame: after a skip the decoder would rebuild old parts of the picture. With no
    key frame, no image: the driver's camera failsafe (hover, then land) does its job;
  * all the times are on the clock that never jumps (time.monotonic): WSL's date clock steps back 1 to 2 s (Dec 3);
  * starting in the middle of the stream works. The first version asked FFmpeg to recognise the stream from its first
    32 kB: in the middle of the stream these hold no key frame, hence InvalidDataError in a loop (Nov 13);
  * a lost packet does not reopen the stream. FFmpeg then shows a damaged picture up to the next key frame (the same
    as djitellopy): "damaged" below counts only a part of them;
  * the RGB conversion is only done for the image the consumer reads (not for every decoded one).
Same interface as djitellopy's reader: .frame (RGB numpy array), .stop(). Extra: .age() and .stats().

Ground check on the real drone (motors off; sends only 'command', 'temp?', 'streamon', 'streamoff'; ROS stopped):
    python3 src/tello_driver/tello_driver/core/video_reader.py 90
"""
import collections
import re
import socket
import struct
import threading
import time

import av
import numpy as np

PORT = 11111
MAX_AGE = 0.3            # s: an older image (counted from its arrival on this PC) is not shown
MAX_LAG = 1.0            # s: later than that, skip to the next key frame
CATCH_UP = 0.2           # s: time allowed to catch up by decoding without showing, then skip to the next key frame
FAST = 0.015             # s per image (the video: 0.033): above, decoding cannot catch up
RCVBUF = 1 << 20         # kernel buffer: the stamps see what waits in it, so it cannot hide a delay
SO_TIMESTAMPNS = 35      # Linux: arrival time of each packet (not in Python's socket module)
NAL = re.compile(rb"\x00\x00\x01(.)", re.DOTALL)
SPS, IDR = 7, 5          # H.264 unit types: stream parameters, key frame


class LowLatencyReader:
    def __init__(self, port=PORT, log=None, max_age=MAX_AGE):
        self.port, self.max_age = port, max_age
        self._log = log or (lambda msg: None)
        self._offset = self._old_offset = time.time() - time.monotonic()   # date clock -> steady clock
        self._lock = threading.Lock()
        self._frame = np.zeros((300, 400, 3), np.uint8)  # same placeholder as djitellopy (skipped by the driver)
        self._av_frame = None   # newest decoded frame, converted to RGB only when read
        self.frame_time = 0.0   # when the newest image arrived on this PC (time.monotonic)
        self.stopped = False
        self.n_packets = 0      # UDP packets received
        self.n_frames = 0       # images decoded
        self.skipped = 0        # images not decoded (late, or before the first key frame)
        self.hidden = 0         # images decoded but too old to be shown
        self.catch_ups = 0      # times the reader was late
        self.errors = 0         # damaged packets or images
        self.key_interval = 0.0  # s between the last two key frames
        self.decode_s = 0.0
        self.last_decodes = collections.deque(maxlen=15)   # s, the median is not changed by one freeze of the PC
        self.worker = threading.Thread(target=self._run, daemon=True)
        self.worker.start()

    @property
    def frame(self):
        """Newest image (RGB). The same array object until a newer image is decoded (the driver relies on it)."""
        with self._lock:
            f, self._av_frame = self._av_frame, None
        if f is not None:
            img = f.to_ndarray(format="rgb24")
            with self._lock:
                self._frame = img
        with self._lock:
            return self._frame

    def log(self, msg):
        try:
            self._log(msg)
        except Exception:  # noqa: BLE001  (a failing log must not stop the video)
            pass

    def age(self):
        """Seconds since the newest image arrived on this PC (inf before the first one)."""
        return time.monotonic() - self.frame_time if self.frame_time else float("inf")

    def stats(self):
        return {"frames": self.n_frames, "decode_ms": 1000 * self.decode_s / max(self.n_frames, 1),
                "skipped": self.skipped, "hidden": self.hidden, "catch_ups": self.catch_ups, "errors": self.errors,
                "key_interval": self.key_interval}

    def stop(self, wait=2.0):
        self.stopped = True
        if wait and threading.current_thread() is not self.worker:
            self.worker.join(wait)

    # ---------------------------------------------------------------- reading thread
    def _open(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, RCVBUF)
            try:
                s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            except OSError:
                pass
            s.bind(("0.0.0.0", self.port))
            s.settimeout(0.5)
        except OSError:
            s.close()
            raise
        return s

    def _receive(self, s):
        """(data, arrival time on the steady clock). The kernel stamps with the date clock, which can step."""
        data, anc, _, _ = s.recvmsg(65536, 64)
        now = time.monotonic()
        offset = time.time() - now
        if abs(offset - self._offset) > 0.02:   # the date clock was stepped
            self._old_offset = self._offset
        self._offset = offset
        for level, kind, v in anc:
            if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(v) >= 16:
                sec, ns = struct.unpack("qq", v[:16])
                t = sec + ns * 1e-9 - offset
                if t > now + 0.01:   # stamped before a step back
                    t = sec + ns * 1e-9 - self._old_offset
                return data, min(t, now)
        return data, now

    def _decode(self, packet):
        return self.ctx.decode(packet)

    def _new_decoder(self):
        self.ctx = av.CodecContext.create("h264", "r")
        self.ctx.thread_type = "SLICE"   # never FRAME: it holds images back (+260 ms measured)
        self.ctx.flags |= av.codec.context.Flags.low_delay

    def _run(self):
        while not self.stopped:
            try:
                s = self._open()
            except OSError as e:
                self.log(f"video: UDP port {self.port} not available ({e}): another driver still running?")
                time.sleep(1.0)
                continue
            try:
                self._read(s)
            except Exception as e:  # noqa: BLE001  (the thread must never die: no image = the drone lands)
                self.log(f"video: {e.__class__.__name__} ({e}), starting the reader again")
                time.sleep(0.3)
            finally:
                s.close()

    def _read(self, s):
        self._new_decoder()
        self.waiting_key, self.sps_seen, self.t_key = True, False, None
        self.late_since = None   # since when this PC has been late
        t_image = None      # arrival of the first packet of the image being received
        while not self.stopped:
            try:
                data, t = self._receive(s)
            except socket.timeout:
                continue
            if not data:   # empty packet: for the parser it means "end of the stream"
                continue
            self.n_packets += 1
            try:
                packets = self.ctx.parse(data)   # cuts the byte stream into images
            except av.error.FFmpegError:
                self.errors += 1
                continue
            for p in packets:
                self._image(p, t_image if t_image is not None else t, t)
                t_image = None
            if t_image is None:
                t_image = t

    def _image(self, packet, t, t_read):
        """t: arrival of the image's first packet (its age). t_read: arrival of the packet just read (how late this PC
        is: the packets behind it are still waiting)."""
        units = {m[0] & 0x1F for m in NAL.findall(bytes(packet))}
        self.sps_seen |= SPS in units
        key = IDR in units and self.sps_seen
        if key:
            if self.t_key is not None:
                self.key_interval = t - self.t_key
            self.t_key = t
        now = time.monotonic()
        lag = now - t_read
        decode_s = sorted(self.last_decodes)[len(self.last_decodes) // 2] if self.last_decodes else 0.0
        if lag <= self.max_age:
            self.late_since = None
        elif not self.waiting_key:
            if self.late_since is None:
                self.late_since = now
                self.catch_ups += 1
            if decode_s > FAST or lag > MAX_LAG or now - self.late_since > CATCH_UP:
                self.waiting_key, self.late_since = True, None
                self.log(f"video: {lag:.1f} s late, dropping images up to the next key frame")
        if self.waiting_key:
            if not key or lag > self.max_age:
                self.skipped += 1
                return
            self._restart_decoder()
        t0 = time.perf_counter()
        try:
            frames = self._decode(packet)
        except av.error.FFmpegError:
            self.errors += 1
            return
        self.last_decodes.append(time.perf_counter() - t0)
        self.decode_s += self.last_decodes[-1]
        for f in frames:
            self.n_frames += 1
            self.errors += bool(getattr(f, "is_corrupt", False))
            if time.monotonic() - t > self.max_age + 0.033 + 2 * decode_s:   # 0.033: the parser waits for the next image
                self.hidden += 1
                continue
            with self._lock:
                self._av_frame, self.frame_time = f, t

    def _restart_decoder(self):
        """Forget the images decoded before a skip; the parameters (SPS / PPS) are kept."""
        self.waiting_key = False
        self.ctx.flush_buffers()


def ground_check(seconds, host="192.168.10.1", port=8889):
    """Real drone on the floor, motors OFF: images/s and delay on this PC, every 5 s. A growing delay = the bug."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("", 8889 if port == 8889 else 0))

    def ask(cmd, wait=2.0):
        """The drone's answer, or None. Late answers to older commands are thrown away first."""
        s.settimeout(0.0)
        try:
            while True:
                s.recvfrom(1024)
        except OSError:
            pass
        s.settimeout(wait)
        try:
            s.sendto(cmd.encode(), (host, port))
            return s.recvfrom(1024)[0].decode(errors="replace").strip()
        except OSError:
            return None

    print("Waiting for the drone (60 s at most)...")
    t0 = time.monotonic()
    while ask("command") != "ok":
        if time.monotonic() - t0 > 60.0:
            print("THE DRONE DOES NOT ANSWER: is it on, and is this PC on its Wi-Fi (TELLO-...)?")
            return
        time.sleep(0.5)
    print("The drone answers.")
    r = LowLatencyReader(log=print)   # listens BEFORE the video starts
    n_pk, last, n, worst = 0, None, 0, 0.0
    print(f"streamon: {ask('streamon', 5.0) or 'no answer'}")
    t0 = time.monotonic()
    nxt = t0 + 5.0
    while time.monotonic() - t0 < seconds:
        img = r.frame
        if img is not last and img.shape[:2] != (300, 400):
            last, n, worst = img, n + 1, max(worst, r.age())
        if time.monotonic() > nxt:
            st, new = r.stats(), r.n_packets - n_pk
            n_pk = r.n_packets
            temp = ask("temp?", 0.5) if not new else None   # in the way of nothing: there is no video
            if not new:
                print(f"{time.monotonic() - t0:4.0f} s: NO VIDEO arrives (drone: {temp or 'does not answer, Wi-Fi lost?'}); "
                      f"streamon again: {ask('streamon') or 'no answer'}")
            else:
                print(f"{time.monotonic() - t0:4.0f} s: {n / 5:4.1f} images/s, oldest image shown {1000 * worst:4.0f} ms, "
                      f"key frame every {st['key_interval']:.1f} s, {st['skipped']} skipped, {st['hidden']} too old, "
                      f"{st['errors']}+ damaged, "
                      f"{new} packets")
                s.sendto(b"command", (host, port))   # keeps the link alive
            n, worst, nxt = 0, 0.0, time.monotonic() + 5.0
        time.sleep(0.005)
    r.stop()
    print(f"temperature {ask('temp?') or '?'}; streamoff: {ask('streamoff') or 'no answer'}")


if __name__ == "__main__":
    import sys
    ground_check(float(sys.argv[1]) if len(sys.argv) > 1 else 90.0)
