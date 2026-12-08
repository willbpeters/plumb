"""Run the tap test (parent spec 5.5) on the board and report the ringdown.

    uv run python -m tools.tap_test --port COM4 --label blade-1
    uv run python -m tools.tap_test --file ../data/tap/<saved>.txt   # re-analyse

One strike per run. The board records ~4 s, prints every raw sample, and
reboots into the stroke configuration. The raw dump is saved verbatim under
data/tap/ before anything is computed from it (raw samples, never derived
metrics: CLAUDE.md).
"""

import argparse
import datetime as dt
import pathlib
import sys
import time

from plumb.tap import analyse, parse_dump

DATA = pathlib.Path(__file__).resolve().parents[2] / "data" / "tap"
DUMP_TIMEOUT_S = 30.0


def report(text: str, source: str) -> None:
    d = parse_dump(text)
    if not d.ended:
        print("# WARNING: no end line -- the dump is truncated", file=sys.stderr)
    if d.end_n is not None and d.end_n != len(d.counter):
        print(f"# WARNING: board printed {d.end_n} rows, {len(d.counter)} parsed",
              file=sys.stderr)
    if d.lines_rejected:
        print(f"# WARNING: {d.lines_rejected} malformed lines dropped", file=sys.stderr)
    h = d.header
    print(f"# {source}")
    print(f"# board: mode={h.get('mode')} read_errors={h.get('read_errors')} "
          f"drdy_timeouts={h.get('drdy_timeouts')} read_us_max={h.get('read_us_max')}")
    r = analyse(d)
    a = r.accounting
    print(f"# samples: {a['received']} received of {a['produced']} produced, "
          f"lost {a['lost']}, duplicated {a['duplicated']}, late {a['late']}, "
          f"rate {r.rate_hz:.2f} Hz (Nyquist {r.rate_hz / 2:.0f} Hz)")
    if r.impact_index is not None:
        print(f"# strike at sample {r.impact_index} ({r.impact_index / r.rate_hz:.2f} s), "
              f"window {1e3 * r.window_s:.0f} ms, clipped {r.clipped}, "
              f"lost in window {r.lost_in_window}")
        for i, p in enumerate(r.peaks, 1):
            print(f"#   peak {i}: {p.hz:7.1f} Hz   power {p.relative_power:5.3f}")
    print(f"\n{r.verdict}\n")
    if r.clipped:
        print("# note: the accelerometer hit +-16 g; the ringdown after clipping is "
              "still usable, but strike softer if peaks look odd")
    if a["lost"] or a["late"] or r.lost_in_window:
        print("# note: lost or late samples -- the spectrum assumes uniform sampling; "
              "repeat the run")


def run_board(port_name: str, label: str) -> None:
    import serial

    from tools import board

    port = serial.Serial()
    port.port = port_name
    port.baudrate = 921600
    port.timeout = 0.1
    port.dtr = False
    port.rts = False
    port.open()
    try:
        time.sleep(board.BOOT_SECONDS)
        board.settle_stopped(port)
        port.reset_input_buffer()
        input("Hold the putter as you would at address, mallet ready. "
              "Press Enter, then strike the head ONCE when told... ")
        port.write(b"T")
        text = ""
        start = time.monotonic()
        told = False
        while "# tap: end" not in text and time.monotonic() - start < DUMP_TIMEOUT_S:
            text += port.read(65536).decode("utf-8", "replace")
            if not told and "# tap: recording" in text:
                print(">>> STRIKE NOW (one firm tap on the head), then hold still <<<")
                told = True
            if "FAILED" in text or "IMU not running" in text:
                break
        time.sleep(0.3)
        text += port.read(65536).decode("utf-8", "replace")
    finally:
        port.close()

    begin = text.find("# tap: recording")
    if begin < 0:
        print(text[-2000:])
        sys.exit("# the board never started recording; is this the tap-test firmware?")
    # Stop at the end line: after it the board reboots, and the boot ROM's
    # 115200-baud banner arrives as garbage at 921600.
    end = text.find("# tap: end")
    if end >= 0:
        stop = text.find("\n", end)
        text = text[: stop + 1 if stop >= 0 else len(text)]
    DATA.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    path = DATA / f"{stamp}-{label}.txt"
    path.write_text(text[begin:], encoding="utf-8")
    report(text[begin:], f"saved {path}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port")
    ap.add_argument("--label", default="tap", help="putter / setup, goes in the filename")
    ap.add_argument("--file", help="re-analyse a saved dump instead of running the board")
    args = ap.parse_args()
    if args.file:
        report(pathlib.Path(args.file).read_text(encoding="utf-8"), args.file)
    elif args.port:
        run_board(args.port, args.label)
    else:
        ap.error("--port or --file")


if __name__ == "__main__":
    main()
