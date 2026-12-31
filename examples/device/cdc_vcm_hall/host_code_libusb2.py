# -*- coding: utf-8 -*-
import threading
import libusb_package
import usb.core
import usb.util
import numpy as np
import matplotlib.pyplot as plt
from scipy import fft
from time import perf_counter

# --- Acquisition & Scope Parameters ---
USB_READ_SIZE = 16384             # Read 32x 512B packets per libusb call to prevent stalls
N_chunks = 1024
initial_buf_size = 512 * N_chunks

ADC_clk = 60e6
ovs = 16
T_conv = 15
fs = ADC_clk / T_conv / ovs       # 250 kSps

# Live Scope Settings
WINDOW_SAMPLES = 2048
TRIGGER_LEVEL_V = 1.65
TRIGGER_PRE_SAMPLES = 256
PLOT_FPS = 30

trigger_level_adc = int((TRIGGER_LEVEL_V / 3.3) * 4096)
plot_interval = 1.0 / PLOT_FPS

# --- Thread-Safe Dynamic Buffer ---
buf_lock = threading.Lock()
read_buf = np.zeros(initial_buf_size, dtype=np.uint8)
read_bytes = 0
stop_event = threading.Event()

def usb_reader_worker(ep_in):
    """Continuously drains USB IN endpoint without blocking on GUI redraws."""
    global read_buf, read_bytes
    while not stop_event.is_set():
        try:
            raw = ep_in.read(USB_READ_SIZE, timeout=500)
            n = len(raw)
            if n == 0:
                continue
            with buf_lock:
                if read_bytes + n > len(read_buf):
                    new_cap = max(len(read_buf) * 2, read_bytes + n)
                    new_buf = np.zeros(new_cap, dtype=np.uint8)
                    new_buf[:read_bytes] = read_buf[:read_bytes]
                    read_buf = new_buf
                read_buf[read_bytes:read_bytes + n] = raw
                read_bytes += n
        except usb.core.USBTimeoutError:
            continue
        except usb.core.USBError:
            if not stop_event.is_set():
                raise
            break

def find_triggered_window(samples, level, window_len, pre_samples):
    if len(samples) < window_len:
        return None
    search_start = max(pre_samples, len(samples) - window_len * 2)
    search_end = len(samples) - (window_len - pre_samples)
    if search_end <= search_start:
        return samples[-window_len:]

    region = samples[search_start:search_end]
    crossings = np.where((region[:-1] < level) & (region[1:] >= level))[0]
    if len(crossings) > 0:
        trig_idx = search_start + crossings[-1] + 1
        return samples[trig_idx - pre_samples : trig_idx - pre_samples + window_len]
    return samples[-window_len:]

# --- USB Setup ---
backend = libusb_package.get_libusb1_backend()
dev = usb.core.find(idVendor=0xCAFE, idProduct=0x133F, backend=backend)
if dev is None:
    raise RuntimeError("Device not found")

intf = dev[0][(2, 0)]
ep_out = intf[0]
ep_in  = intf[1]

# --- Live Plot Setup ---
plt.ion()
fig_live, ax_live = plt.subplots(figsize=(9, 4))
t_win_ms = (np.arange(WINDOW_SAMPLES) - TRIGGER_PRE_SAMPLES) / fs * 1e3
line_live, = ax_live.plot(t_win_ms, np.zeros(WINDOW_SAMPLES), lw=1.2)
ax_live.axhline(TRIGGER_LEVEL_V, color="r", linestyle="--", lw=0.8, label=f"Trigger ({TRIGGER_LEVEL_V:.2f} V)")
ax_live.axvline(0.0, color="gray", linestyle=":", lw=0.8)
ax_live.set_ylim(-0.1, 3.4)
ax_live.set_xlim(t_win_ms[0], t_win_ms[-1])
ax_live.set_xlabel("Time relative to trigger (ms)")
ax_live.set_ylabel("Voltage (V)")
ax_live.set_title("Live Scope (Close window or press Ctrl+C to stop)")
ax_live.legend(loc="upper right")
ax_live.grid(True, alpha=0.3)
fig_live.canvas.draw()
fig_live.canvas.flush_events()

reader_thread = threading.Thread(target=usb_reader_worker, args=(ep_in,), daemon=True)

try:
    ep_out.write(np.array([0x55AA55AA], dtype="<u4").tobytes())  # START
    t0 = perf_counter()
    reader_thread.start()
    print("START acquisition (close live plot window to stop)...")

    while plt.fignum_exists(fig_live.number):
        with buf_lock:
            valid_bytes = read_bytes - (read_bytes % 2)
            # Copy only the small tail needed for triggering/display
            tail_bytes = min(valid_bytes, WINDOW_SAMPLES * 4 * 2)
            if tail_bytes >= WINDOW_SAMPLES * 2:
                recent_samples = read_buf[valid_bytes - tail_bytes : valid_bytes].view(np.uint16).copy()
            else:
                recent_samples = None

        if recent_samples is not None:
            win = find_triggered_window(recent_samples, trigger_level_adc, WINDOW_SAMPLES, TRIGGER_PRE_SAMPLES)
            if win is not None:
                line_live.set_ydata(win.astype(np.float64) / 4096.0 * 3.3)
                fig_live.canvas.draw_idle()
                fig_live.canvas.flush_events()

        plt.pause(plot_interval)

except KeyboardInterrupt:
    print("Interrupted by user.")

finally:
    stop_event.set()
    t1 = perf_counter()
    try:
        ep_out.write(np.array([0x00FF00FF], dtype="<u4").tobytes())  # STOP
        print("STOP acquisition")
    except usb.core.USBError:
        pass
    reader_thread.join(timeout=1.0)
    usb.util.dispose_resources(dev)
    print("Connection closed.")

    valid_bytes = read_bytes - (read_bytes % 2)
    read_buf = read_buf[:valid_bytes]
    delta_t = t1 - t0
    t_expd = valid_bytes / 2 / fs
    t_ratio = 100.0 * (delta_t - t_expd) / t_expd if t_expd > 0 else 0.0
    print(f"Captured {valid_bytes // 2} samples in {delta_t:.2f}s (expected {t_expd:.2f}s / {t_ratio:+01.1f}%)")

# --- Final Full-Buffer Time & FFT Plot ---
plt.ioff()
if len(read_buf) >= 2:
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    read_data = read_buf.view(np.uint16)
    y_arr = read_data.astype(np.float64) / 4096.0 * 3.3
    dt = 1.0 / fs
    t_arr = np.arange(len(read_data)) * dt
    ax[0].plot(t_arr, y_arr)
    ax[0].set_xlabel("Time (s)")
    ax[0].set_ylabel("Voltage (V)")
    ax[0].set_title("Full Captured Buffer")

    f_arr = fft.rfftfreq(len(t_arr), d=dt) * 1e-3
    Y_arr = fft.rfft(y_arr)
    ax[1].plot(f_arr, np.abs(Y_arr))
    ax[1].set_xlabel("f (kHz)")
    ax[1].set_xlim(9.5, 14.5)
    ax[1].set_ylim(0, 700)
    ax[1].set_title("FFT Spectrum")
    plt.tight_layout()
    plt.show()
