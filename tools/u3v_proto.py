#!/usr/bin/env python3
# U3V libusb prototype: replay SDK startup writes, own EP0x83 bulk-IN,
# recover with CLEAR_FEATURE only (no SET_FEATURE) to test fast-recovery.
import sys, time, argparse
import usb.core, usb.util
from usb.core import USBError

sys.path.insert(0, "/home/ztl")
from u3v_startup import WRITES

START_WRITES = 198  # ids 0x00..0xc5 = bringup+start; 198..202 are stop
ACQ_START = WRITES[195]  # addr 0x00062004, value=1 -> AcquisitionStart

EP_CTRL_OUT = 0x01
EP_CTRL_IN  = 0x81
EP_DATA_IN  = 0x83

def claim(dev):
    for i in (0, 2):
        try:
            if dev.is_kernel_driver_active(i):
                dev.detach_kernel_driver(i)
        except (USBError, NotImplementedError):
            pass
        try:
            usb.util.claim_interface(dev, i)
        except USBError as e:
            print("claim IF%d fail: %s" % (i, e), file=sys.stderr)

def release(dev):
    for i in (0, 2):
        try:
            usb.util.release_interface(dev, i)
        except Exception:
            pass
    usb.util.dispose_resources(dev)

def startup(dev):
    for idx in range(START_WRITES):
        w = bytes.fromhex(WRITES[idx])
        dev.write(EP_CTRL_OUT, w, timeout=1000)
        try:
            ack = dev.read(EP_CTRL_IN, 1024, timeout=1000)
            if bytes(ack[:4]) != b"U3VC":
                print("warn: write %d ack magic %s" % (idx, bytes(ack[:4]).hex()), file=sys.stderr)
        except USBError as e:
            print("warn: write %d ack read err %s" % (idx, e), file=sys.stderr)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("duration", type=float, nargs="?", default=30.0)
    ap.add_argument("out", default="/home/ztl/u3v_proto.csv")
    ap.add_argument("--buf", type=int, default=1310720)
    ap.add_argument("--timeout", type=int, default=250)
    args = ap.parse_args()

    dev = usb.core.find(idVendor=0x2bdf, idProduct=0x0001)
    if dev is None:
        print("camera not found", file=sys.stderr); return 1
    try:
        dev.open()
    except AttributeError:
        pass
    claim(dev)
    print("startup: replaying %d writes..." % START_WRITES, file=sys.stderr)
    t_start = time.monotonic()
    startup(dev)
    print("startup done in %.3fs" % (time.monotonic() - t_start), file=sys.stderr)

    events = []  # (ts_ns, nbytes, status)
    t_end = time.monotonic() + args.duration
    err = 0
    ok = 0
    consec = 0  # consecutive failures since last success
    while time.monotonic() < t_end:
        try:
            data = dev.read(EP_DATA_IN, args.buf, timeout=args.timeout)
            ok += 1
            consec = 0
            events.append((time.monotonic_ns(), len(data), "ok"))
        except USBError as e:
            err += 1
            consec += 1
            events.append((time.monotonic_ns(), 0, "err%d" % (e.errno if e.errno else -1)))
            # Un-halt the data endpoint (resets toggle both sides) then re-arm
            # acquisition. EPIPE recovers in ~10ms; EIO/timeout need the clear
            # too (the endpoint is stuck), costing the slow clear_halt control
            # transfer (~500ms) but always reviving the stream.
            try:
                dev.clear_halt(EP_DATA_IN)
            except USBError as ce:
                events.append((time.monotonic_ns(), 0, "clearfail%d" % (ce.errno if ce.errno else -1)))
            try:
                dev.write(EP_CTRL_OUT, bytes.fromhex(ACQ_START), timeout=500)
                dev.read(EP_CTRL_IN, 1024, timeout=500)
                events.append((time.monotonic_ns(), 0, "restart"))
            except USBError as re_:
                events.append((time.monotonic_ns(), 0, "restartfail%d" % (re_.errno if re_.errno else -1)))
            # last resort: if the stream is still not back after several tries,
            # re-run the full bringup writes (avoids any error spiral)
            if consec >= 4:
                try:
                    startup(dev)
                    events.append((time.monotonic_ns(), 0, "reinit"))
                    consec = 0
                except USBError as ie:
                    events.append((time.monotonic_ns(), 0, "reinitfail%d" % (ie.errno if ie.errno else -1)))

    with open(args.out, "w") as f:
        f.write("ts_ns,nbytes,status\n")
        for ts, n, s in events:
            f.write("%d,%d,%s\n" % (ts, n, s))
    print("done ok=%d err=%d -> %s" % (ok, err, args.out), file=sys.stderr)
    release(dev)
    try:
        dev.close()
    except Exception:
        pass
    return 0

if __name__ == "__main__":
    sys.exit(main())
