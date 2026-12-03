#!/usr/bin/env python3
"""
Minimal FM receiver demo for an SDRplay RSP1B, talking to the SDRplay API
(libsdrplay_api) directly through ctypes. No SoapySDR, no SDR++.

Purpose: run ~5 minutes and report USB/streaming health once per second
(sample rate, dropped samples, stalls, API events) so you can compare against
what SDR++ shows.

Install:   pip3 install numpy sounddevice scipy  (scipy optional for broadcast FM, required for --nfm)
Run:       python3 rsp1b_fm_demo.py --freq 98.1e6 --seconds 300
GMRS/NFM:  python3 rsp1b_fm_demo.py --nfm --freq 462.5625e6 --lna 2   (GMRS channel 1)
No audio:  python3 rsp1b_fm_demo.py --no-audio
API debug: python3 rsp1b_fm_demo.py --debug
"""
import argparse
import collections
import ctypes as C
import os
import queue
import subprocess
import sys
import threading
import time

import numpy as np

try:
    import sounddevice as sd
except Exception:
    sd = None
try:
    from scipy.signal import lfilter
except Exception:
    lfilter = None

DEFAULT_LIB = "/Library/SDRplayAPI/3.15.1/lib/libsdrplay_api.so.3.15"

# ----- enums (sdrplay_api 3.x) -----
TUNER_A = 1
BW_0_200 = 200
IF_ZERO = 0
LO_AUTO = 1
EVENT_NAMES = {0: "GainChange", 1: "PowerOverloadChange", 2: "DeviceRemoved",
               3: "RspDuoModeChange", 4: "DeviceFailure"}


# ----- structs (only as much as we touch; the API owns the rest) -----
class DeviceT(C.Structure):
    _fields_ = [("SerNo", C.c_char * 64), ("hwVer", C.c_ubyte), ("tuner", C.c_int),
                ("rspDuoMode", C.c_int), ("valid", C.c_ubyte),
                ("rspDuoSampleFreq", C.c_double), ("dev", C.c_void_p)]


class FsFreqT(C.Structure):
    _fields_ = [("fsHz", C.c_double), ("syncUpdate", C.c_ubyte), ("reCal", C.c_ubyte)]


class SyncUpdateT(C.Structure):
    _fields_ = [("sampleNum", C.c_uint), ("period", C.c_uint)]


class ResetFlagsT(C.Structure):
    _fields_ = [("resetGainUpdate", C.c_ubyte), ("resetRfUpdate", C.c_ubyte),
                ("resetFsUpdate", C.c_ubyte)]


class DevParamsT(C.Structure):
    _fields_ = [("ppm", C.c_double), ("fsFreq", FsFreqT), ("syncUpdate", SyncUpdateT),
                ("resetFlags", ResetFlagsT), ("mode", C.c_int), ("samplesPerPkt", C.c_uint)]


class GainValuesT(C.Structure):
    _fields_ = [("curr", C.c_float), ("max", C.c_float), ("min", C.c_float)]


class GainT(C.Structure):
    _fields_ = [("gRdB", C.c_int), ("LNAstate", C.c_ubyte), ("syncUpdate", C.c_ubyte),
                ("minGr", C.c_int), ("gainVals", GainValuesT)]


class RfFreqT(C.Structure):
    _fields_ = [("rfHz", C.c_double), ("syncUpdate", C.c_ubyte)]


class DcOffsetTunerT(C.Structure):
    _fields_ = [("dcCal", C.c_ubyte), ("speedUp", C.c_ubyte), ("trackTime", C.c_int)]


class TunerParamsT(C.Structure):
    _fields_ = [("bwType", C.c_int), ("ifType", C.c_int), ("loMode", C.c_int),
                ("gain", GainT), ("rfFreq", RfFreqT), ("dcOffsetTuner", DcOffsetTunerT)]


class RxChannelParamsT(C.Structure):
    _fields_ = [("tunerParams", TunerParamsT)]  # ctrlParams etc. follow; unused


class DeviceParamsT(C.Structure):
    _fields_ = [("devParams", C.POINTER(DevParamsT)),
                ("rxChannelA", C.POINTER(RxChannelParamsT)),
                ("rxChannelB", C.POINTER(RxChannelParamsT))]


class StreamCbParamsT(C.Structure):
    _fields_ = [("firstSampleNum", C.c_uint), ("grChanged", C.c_int), ("rfChanged", C.c_int),
                ("fsChanged", C.c_int), ("numSamples", C.c_uint)]


StreamCbT = C.CFUNCTYPE(None, C.POINTER(C.c_short), C.POINTER(C.c_short),
                        C.POINTER(StreamCbParamsT), C.c_uint, C.c_uint, C.c_void_p)
EventCbT = C.CFUNCTYPE(None, C.c_int, C.c_int, C.c_void_p, C.c_void_p)


class CallbackFnsT(C.Structure):
    _fields_ = [("StreamACbFn", StreamCbT), ("StreamBCbFn", StreamCbT), ("EventCbFn", EventCbT)]


# ----- shared state touched by API callbacks -----
class Stats:
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = 0
        self.callbacks = 0
        self.gaps = 0              # discontinuities in firstSampleNum
        self.lost_samples = 0
        self.resets = 0            # 'reset' flag passed to stream callback
        self.events = []           # (time, text)
        self.last_cb = time.time()
        self.next_expected = None
        self.fatal = False
        self.gap_rows = []         # (time, lost_samples, grChanged, rfChanged, fsChanged) per gap
        self.q_drops = 0           # chunks dropped because the Python consumer fell behind
        self.last_ovf_report = 0.0
        self.hung = False          # set if an API call stops responding during the probe
        self.closing = False       # set during shutdown so teardown callbacks are ignored


stats = Stats()
MINIMAL = False  # --minimal: callback only counts samples (no numpy, no queue)
iq_queue = queue.Queue(maxsize=400)


def stream_cb(xi, xq, params, num, reset, ctx):
    if stats.closing:
        return
    p = params.contents
    now = time.time()
    with stats.lock:
        stats.callbacks += 1
        stats.samples += num
        stats.last_cb = now
        if reset:
            stats.resets += 1
        if stats.next_expected is not None and p.firstSampleNum != stats.next_expected:
            lost_now = (p.firstSampleNum - stats.next_expected) & 0xFFFFFFFF
            stats.gaps += 1
            stats.lost_samples += lost_now
            stats.gap_rows.append((now, lost_now, p.grChanged, p.rfChanged, p.fsChanged))
        stats.next_expected = (p.firstSampleNum + num) & 0xFFFFFFFF
    if MINIMAL:
        return
    i = np.ctypeslib.as_array(xi, shape=(num,)).astype(np.float32)
    q = np.ctypeslib.as_array(xq, shape=(num,)).astype(np.float32)
    try:
        iq_queue.put_nowait((i + 1j * q).astype(np.complex64))
    except queue.Full:
        with stats.lock:
            stats.q_drops += 1
            if now - stats.last_ovf_report > 1.0:       # report at most once per second
                stats.last_ovf_report = now
                stats.events.append((now, "python-side queue overflow (host too slow)"))


def event_cb(event_id, tuner, params, ctx):
    name = EVENT_NAMES.get(event_id, f"event {event_id}")
    with stats.lock:
        stats.events.append((time.time(), name))
        if event_id in (2, 4):
            stats.fatal = True


# keep references so ctypes callbacks are never garbage collected
STREAM_CB = StreamCbT(stream_cb)
EVENT_CB = EventCbT(event_cb)
NULL_STREAM = C.cast(None, StreamCbT)


# ----- FM demod -----
class FmDemod:
    def __init__(self, fs, d1=8, d2=5):
        self.d1, self.d2 = d1, d2
        self.audio_rate = int(fs / d1 / d2)
        self.buf = np.zeros(0, np.complex64)
        self.prev = np.complex64(0)
        self.zi = np.zeros(1)
        tau = 75e-6  # US de-emphasis; use 50e-6 in Europe
        a = np.exp(-1.0 / (self.audio_rate * tau))
        self.b, self.a = [1 - a], [1, -a]

    def process(self, iq):
        self.buf = np.concatenate([self.buf, iq])
        n = (len(self.buf) // (self.d1 * self.d2)) * (self.d1 * self.d2)
        if n == 0:
            return np.zeros(0, np.float32)
        x, self.buf = self.buf[:n], self.buf[n:]
        x = x.reshape(-1, self.d1).mean(axis=1)                 # crude LPF + decimate
        y = np.concatenate([[self.prev], x])
        self.prev = x[-1]
        d = np.angle(y[1:] * np.conj(y[:-1])) / np.pi           # FM discriminator
        d = d.reshape(-1, self.d2).mean(axis=1)                 # to audio rate
        if lfilter is not None:
            d, self.zi = lfilter(self.b, self.a, d, zi=self.zi * 1.0)
        return (d * 3.0).astype(np.float32)


class NfmDemod:
    """Narrowband FM (GMRS/FRS/ham/public safety): offset tuning, ~15 kHz channel filter,
    voice band-pass (300-3000 Hz, also removes CTCSS/DCS tones) and a simple adaptive squelch."""

    def __init__(self, fs, offset_hz=100e3, deviation=3e3, margin_db=8.0, d1=8, d2=5):
        from scipy.signal import firwin
        self.fs, self.offset, self.d1, self.d2 = fs, offset_hz, d1, d2
        fs1 = fs / d1                                   # 250 kS/s at fs = 2 MS/s
        self.audio_rate = int(fs1 / d2)                 # 50 kS/s
        self.chan = firwin(255, 7.5e3, fs=fs1)          # ~15 kHz wide channel filter
        self.voice = firwin(129, [300, 3000], pass_zero=False, fs=self.audio_rate)
        self.zc = np.zeros(len(self.chan) - 1, np.complex64)
        self.za = np.zeros(len(self.voice) - 1)
        self.k = self.audio_rate / (2 * np.pi * deviation)  # rad/sample -> +-1 at full deviation
        self.margin = margin_db
        self.n0, self.prev = 0, np.complex64(1)
        self.buf = np.zeros(0, np.complex64)
        self.p = self.floor = None
        self.warm = int(0.6 * fs)      # first 0.6 s: silent, calibrates the noise floor
        self.skip = int(0.1 * fs)      # ignore the filter start-up transient
        self.is_open = False

    def process(self, iq):
        self.buf = np.concatenate([self.buf, iq])
        step = self.d1 * self.d2
        n = (len(self.buf) // step) * step
        if n == 0:
            return np.zeros(0, np.float32)
        x, self.buf = self.buf[:n], self.buf[n:]
        ph = ((self.n0 + np.arange(n)) * (self.offset / self.fs)) % 1.0
        x = x * np.exp(-2j * np.pi * ph).astype(np.complex64)   # move channel to 0 Hz
        self.n0 += n
        x = x.reshape(-1, self.d1).mean(axis=1)                 # decimate to 250 kS/s
        x, self.zc = lfilter(self.chan, [1.0], x, zi=self.zc)   # channel filter
        x = x[::self.d2]                                        # decimate to 50 kS/s
        p = 10 * np.log10(np.mean(np.abs(x) ** 2) + 1e-9)       # channel power for squelch
        if self.n0 > self.skip:
            self.p = p if self.p is None else 0.98 * self.p + 0.02 * p
            if self.n0 <= self.warm:                            # calibrate noise floor
                self.floor = self.p if self.floor is None else min(self.floor, self.p)
            else:
                self.is_open = self.p > self.floor + self.margin
                if not self.is_open:                            # track noise only while closed
                    self.floor += 0.001 * (self.p - self.floor)
        y = np.concatenate([[self.prev], x])
        self.prev = x[-1]
        d = np.angle(y[1:] * np.conj(y[:-1])) * self.k          # FM discriminator
        d, self.za = lfilter(self.voice, [1.0], d, zi=self.za)  # voice band
        if not self.is_open:                                    # squelch closed
            d = d * 0
        return d.astype(np.float32)


def run_diag():
    """Runs once, on the first stall: is the RSP1B still on the USB bus, and what do the logs say?"""
    out = [f"=== stall diagnostics {time.strftime('%Y-%m-%d %H:%M:%S')} ==="]

    def sh(cmd, timeout=60):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
            return r.stdout + r.stderr
        except Exception as e:
            return f"(failed: {e})"

    io = sh(["ioreg", "-p", "IOUSB", "-l", "-w0"]).splitlines()
    hits = [k for k, l in enumerate(io)
            if "rsp" in l.lower() or "sdrplay" in l.lower() or '"idVendor" = 7671' in l]
    if hits:
        out.append("RSP1B is still ENUMERATED on the USB bus (ioreg):")
        shown = set()
        for k in hits:
            for j in range(max(0, k - 3), min(len(io), k + 13)):
                if j not in shown:
                    shown.add(j)
                    out.append(io[j])
    else:
        out.append("RSP1B NOT FOUND on the USB bus (ioreg) -> device reset or dropped off")

    for title, pred in (("kernel USB log, last 3 min (tail)",
                         'process == "kernel" AND eventMessage CONTAINS[c] "usb"'),
                        ("sdrplay process log, last 3 min (tail)",
                         'process CONTAINS[c] "sdrplay"')):
        out.append(f"--- {title} ---")
        lines = sh(["log", "show", "--last", "3m", "--info", "--predicate", pred]).splitlines()
        out += lines[-40:] if lines else ["(no entries; try the same `log show` with sudo)"]

    text = "\n".join(out)
    path = "rsp1b_stall_diag.txt"
    with open(path, "w") as f:
        f.write(text + "\n")
    print(text)
    print(f"\n[diagnostics saved to {os.path.abspath(path)}]")


def run_probe(api, dev, fns):
    """After a stall (and after diagnostics are saved): Uninit -> Init without releasing the device.
    Samples resume  -> the stream/transfer pipeline was stuck, device and service are alive.
    Calls hang      -> the service/API itself is wedged.
    Init ok, no data -> the device (or its USB endpoint) is not producing data."""
    def log(msg):
        print("          PROBE: " + msg)
        with open("rsp1b_stall_diag.txt", "a") as f:
            f.write("PROBE: " + msg + "\n")

    def timed(fn, secs):
        res = {}

        def work():
            res["v"] = fn()

        t0 = time.time()
        t = threading.Thread(target=work, daemon=True)
        t.start()
        t.join(secs)
        return ("v" in res), res.get("v"), time.time() - t0

    def err_text(e):
        return api.sdrplay_api_GetErrorString(e).decode(errors="replace")

    limit = 20
    log("stream stalled; trying Uninit -> Init without releasing the device")
    stats.closing = True            # ignore teardown callbacks
    done, err, dt = timed(lambda: api.sdrplay_api_Uninit(dev.dev), limit)
    if not done:
        stats.hung = True
        log(f"Uninit did NOT return within {limit} s -> the service/API is hung, "
            "not just the stream. Ctrl-C will force-exit.")
        return
    log(f"Uninit returned {err} ({err_text(err)}) after {dt:.1f} s")
    time.sleep(1.0)
    with stats.lock:
        stats.next_expected = None
        before = stats.samples
    stats.closing = False
    done, err, dt = timed(lambda: api.sdrplay_api_Init(dev.dev, C.byref(fns), None), limit)
    if not done:
        stats.hung = True
        log(f"Init did NOT return within {limit} s -> the service/API is hung. "
            "Ctrl-C will force-exit.")
        return
    log(f"Init returned {err} ({err_text(err)}) after {dt:.1f} s")
    if err != 0:
        log("RESTART FAILED: Init refused to restart the stream")
        return
    time.sleep(5.0)
    with stats.lock:
        got = stats.samples - before
    if got > 0:
        log(f"RECOVERED: {got/5/1e6:.2f} MS/s flowing again -> stream pipeline was stuck; "
            "device and service are alive")
    else:
        log("NOT RECOVERED: Init succeeded but no samples arrive -> the device (or its USB "
            "endpoint) is not producing data")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=98.1e6, help="FM station in Hz")
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--fs", type=float, default=2.0e6, help="IQ sample rate (2e6..10e6)")
    ap.add_argument("--lna", type=int, default=4, help="LNA state (higher = less gain)")
    ap.add_argument("--gr", type=int, default=40, help="IF gain reduction dB (20..59)")
    ap.add_argument("--no-audio", action="store_true")
    ap.add_argument("--gap-log", metavar="FILE",
                    help="write every sample gap and API event to this CSV (kind,time_s,value,...)")
    ap.add_argument("--nfm", action="store_true",
                    help="narrowband FM demod (GMRS etc.) instead of broadcast FM; needs scipy")
    ap.add_argument("--offset", type=float, default=100e3,
                    help="--nfm only: tune hardware this many Hz below --freq to dodge the "
                         "zero-IF DC spike (default 100e3)")
    ap.add_argument("--bulk", action="store_true",
                    help="use USB bulk transfers instead of the default isochronous")
    ap.add_argument("--minimal", action="store_true",
                    help="callback only counts samples: no numpy, no demod, no audio")
    ap.add_argument("--no-probe", action="store_true",
                    help="on a stall, collect diagnostics only; skip the Uninit/Init recovery probe")
    ap.add_argument("--debug", action="store_true", help="enable SDRplay API debug output")
    ap.add_argument("--lib", default=os.environ.get("SDRPLAY_LIB", DEFAULT_LIB))
    args = ap.parse_args()
    global MINIMAL
    MINIMAL = args.minimal
    if args.nfm and lfilter is None:
        print("--nfm needs scipy: pip3 install scipy")
        return 1

    api = C.CDLL(args.lib)
    # Declare every signature: without argtypes ctypes passes the 64-bit device
    # handle as a 32-bit int, which truncates the pointer and segfaults.
    vp = C.c_void_p
    sigs = {
        "Open": [], "Close": [], "LockDeviceApi": [], "UnlockDeviceApi": [],
        "ApiVersion": [vp],
        "GetDevices": [vp, vp, C.c_uint],
        "SelectDevice": [vp],
        "ReleaseDevice": [vp],
        "GetDeviceParams": [vp, vp],
        "Init": [vp, vp, vp],
        "Uninit": [vp],
        "DebugEnable": [vp, C.c_int],
        "GetErrorString": [C.c_int],
    }
    for name, argtypes in sigs.items():
        fn = getattr(api, "sdrplay_api_" + name)
        fn.argtypes = argtypes
        fn.restype = C.c_char_p if name == "GetErrorString" else C.c_int

    def check(err, what):
        if err != 0:
            msg = api.sdrplay_api_GetErrorString(err).decode(errors="replace")
            print(f"[FAIL] {what}: {msg} (code {err})")
            raise RuntimeError(what)
        print(f"[ ok ] {what}")

    opened = locked = selected = initialised = False
    dev = DeviceT()
    try:
        check(api.sdrplay_api_Open(), "sdrplay_api_Open (talks to sdrplay_apiService)")
        opened = True
        ver = C.c_float()
        api.sdrplay_api_ApiVersion(C.byref(ver))
        print(f"API version reported: {ver.value:.2f}")

        check(api.sdrplay_api_LockDeviceApi(), "LockDeviceApi")
        locked = True
        devs = (DeviceT * 6)()
        n = C.c_uint(0)
        check(api.sdrplay_api_GetDevices(devs, C.byref(n), 6), "GetDevices")
        print(f"devices found: {n.value}")
        if n.value == 0:
            print("No SDRplay device found. (Check USB / sdrplay_apiService.)")
            return 1
        dev = devs[0]
        print(f"using serial {dev.SerNo.decode()}  hwVer={dev.hwVer} (6 = RSP1B)")
        check(api.sdrplay_api_SelectDevice(C.byref(dev)), "SelectDevice")
        selected = True
        api.sdrplay_api_UnlockDeviceApi()
        locked = False

        if args.debug:
            api.sdrplay_api_DebugEnable(dev.dev, 1)

        dp = C.POINTER(DeviceParamsT)()
        check(api.sdrplay_api_GetDeviceParams(dev.dev, C.byref(dp)), "GetDeviceParams")
        params = dp.contents
        params.devParams.contents.fsFreq.fsHz = args.fs
        params.devParams.contents.mode = 1 if args.bulk else 0  # 0=ISOCH, 1=BULK
        ch = params.rxChannelA.contents.tunerParams
        ch.rfFreq.rfHz = args.freq - (args.offset if args.nfm else 0.0)  # NFM: offset tuning
        ch.bwType = BW_0_200
        ch.ifType = IF_ZERO
        ch.loMode = LO_AUTO
        ch.gain.gRdB = args.gr
        ch.gain.LNAstate = args.lna

        fns = CallbackFnsT(STREAM_CB, NULL_STREAM, EVENT_CB)
        check(api.sdrplay_api_Init(dev.dev, C.byref(fns), None), "Init (starts USB streaming)")
        initialised = True

        def stall_sequence():
            run_diag()                       # snapshot first, before the probe changes state
            if not args.no_probe:
                run_probe(api, dev, fns)

        demod = NfmDemod(args.fs, args.offset) if args.nfm else FmDemod(args.fs)
        abuf = collections.deque()
        astream = None
        if sd is not None and not args.no_audio and not args.minimal:
            def audio_cb(out, frames, t, status):
                need = frames
                out[:] = 0
                pos = 0
                while need > 0 and abuf:
                    chunk = abuf[0]
                    take = min(need, len(chunk))
                    out[pos:pos + take, 0] = chunk[:take]
                    pos += take
                    need -= take
                    if take == len(chunk):
                        abuf.popleft()
                    else:
                        abuf[0] = chunk[take:]
            astream = sd.OutputStream(samplerate=demod.audio_rate, channels=1,
                                      dtype="float32", callback=audio_cb)
            astream.start()
        else:
            print("(audio disabled - install sounddevice or drop --no-audio to hear it)")

        print(f"\nTuned {args.freq/1e6:.3f} MHz, fs={args.fs/1e6:.2f} MS/s, "
              f"running {args.seconds:.0f} s. Ctrl-C to stop.\n")
        # Streaming starts at Init, before demod/audio setup finishes, so the queue can fill
        # during startup. Drop that backlog and its overflow events; they say nothing about USB.
        while True:
            try:
                iq_queue.get_nowait()
            except queue.Empty:
                break
        with stats.lock:
            stats.events = [e for e in stats.events if "queue overflow" not in e[1]]
            stats.gap_rows = []
            stats.q_drops = 0
        print(f"Demod: {'NFM (offset %.0f kHz)' % (args.offset / 1e3) if args.nfm else 'broadcast FM'}")
        print(f"USB transfer mode: {'BULK' if args.bulk else 'ISOCH (default)'}   "
              f"minimal callback: {args.minimal}\n")
        diag_started = False
        gaplog = None
        if args.gap_log:
            gaplog = open(args.gap_log, "w", buffering=1)
            gaplog.write("kind,time_s,value,grChanged,rfChanged,fsChanged\n")
        t0 = last = time.time()
        last_samples = 0
        shown_events = 0
        while time.time() - t0 < args.seconds:
            try:
                iq = iq_queue.get(timeout=0.25)
                a = demod.process(iq)
                if astream is not None and len(abuf) < 200:
                    abuf.append(a)
            except queue.Empty:
                pass
            now = time.time()
            if now - last >= 1.0:
                with stats.lock:
                    s, g, lost = stats.samples, stats.gaps, stats.lost_samples
                    rs, since = stats.resets, now - stats.last_cb
                    new_events = stats.events[shown_events:]
                    shown_events = len(stats.events)
                    fatal = stats.fatal
                    qd = stats.q_drops
                    gap_rows, stats.gap_rows = stats.gap_rows, []
                rate = (s - last_samples) / (now - last) / 1e6
                flag = "  <-- STALL" if since > 1.0 else ""
                print(f"t={now-t0:6.1f}s  rate={rate:5.2f} MS/s  gaps={g}  "
                      f"lost={lost}  qdrops={qd}  resets={rs}  last_cb={since:4.1f}s ago{flag}")
                for ts, text in new_events:
                    print(f"          EVENT @ {ts-t0:6.1f}s: {text}")
                if gaplog:
                    for ts, n_lost, gr, rf, fs_ in gap_rows:
                        gaplog.write(f"gap,{ts-t0:.3f},{n_lost},{gr},{rf},{fs_}\n")
                    for ts, text in new_events:
                        gaplog.write(f"event,{ts-t0:.3f},{text},,,\n")
                if since > 3.0 and not diag_started:
                    diag_started = True
                    print("          >>> stall detected; collecting USB diagnostics in background "
                          "(device still on bus? kernel/service logs), then an Uninit/Init probe ...")
                    threading.Thread(target=stall_sequence, daemon=True).start()
                last, last_samples = now, s
                if fatal:
                    print("Device removed / failed - stopping.")
                    break
        if astream is not None:
            astream.stop()
            astream.close()
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except RuntimeError:
        return 1
    finally:
        stats.closing = True
        if stats.hung:
            print("API call is hung; skipping clean shutdown and force-exiting.")
            sys.stdout.flush()
            os._exit(1)
        if initialised:
            api.sdrplay_api_Uninit(dev.dev)
        if locked:
            api.sdrplay_api_UnlockDeviceApi()
        if selected:
            api.sdrplay_api_ReleaseDevice(C.byref(dev))
        if opened:
            api.sdrplay_api_Close()
    with stats.lock:
        print(f"\nSummary: {stats.samples/1e6:.1f} M samples, {stats.callbacks} callbacks, "
              f"{stats.gaps} gaps ({stats.lost_samples} samples lost), {stats.resets} resets, "
              f"{len(stats.events)} events, {stats.q_drops} python-side queue drops")
    return 0


if __name__ == "__main__":
    sys.exit(main())