"""Stepped-Frequency Continuous Wave (SFCW) radar engine.

Orchestrates the bladeRF to sweep through discrete frequency steps,
capture IQ at each, and compute range profiles via IFFT.

Uses dual-channel reference: TX1+RX1 for antenna signal, TX2+RX2 as
phase reference (short cable loopback). Dividing signal by reference
eliminates random PLL phase offsets between TX and RX synthesizers.
"""

import threading
import time
import numpy as np

from bladerf_driver import BladeRFDriver
from bladerf._bladerf import ffi, libbladeRF
import bladerf

SPEED_OF_LIGHT = 299_792_458


class SFCWEngine:
    def __init__(self, driver: BladeRFDriver):
        self.driver = driver
        self.start_freq = 2_000_000_000
        self.stop_freq = 5_000_000_000
        self.step_size = 20_000_000
        self.settle_time = 0.003
        self.num_buffers = 1
        self.tx1_gain = 30
        self.rx1_gain = 30
        self.tx2_gain = 30
        self.rx2_gain = 20
        self.rx_gain_min = 5
        self.rx_gain_max = 38
        self.range_offset = 0.5
        self.bscan_avg_count = 1
        self.bscan_primer = False
        self.running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._callback = None
        self._lock = threading.Lock()
        self._background = None
        self._capture_background = False
        self._capture_bscan = False
        self._capture_bscan_bg = False
        self._bg_subtract_mode = 'complex'  # 'complex' or 'magnitude'
        self._last_h_cal = None
        self._fpga_tuning = False
        self._gains_dirty = False
        self._warm = False
        self._sweep_lock = threading.Lock()
        self._qt_profiles_rx = None
        self._qt_profiles_tx = None
        self._qt_params = None
        self._use_quick_tune = True
        self._last_rx_timing = None

    @property
    def num_steps(self):
        return int((self.stop_freq - self.start_freq) / self.step_size) + 1

    @property
    def bandwidth(self):
        return self.stop_freq - self.start_freq

    @property
    def range_resolution(self):
        if self.bandwidth == 0:
            return float('inf')
        return SPEED_OF_LIGHT / (2 * self.bandwidth)

    @property
    def max_range(self):
        if self.step_size == 0:
            return float('inf')
        return SPEED_OF_LIGHT / (2 * self.step_size)

    def set_params(self, **kwargs):
        with self._lock:
            if 'start_freq' in kwargs:
                self.start_freq = int(kwargs['start_freq'])
            if 'stop_freq' in kwargs:
                self.stop_freq = int(kwargs['stop_freq'])
            if 'step_size' in kwargs:
                self.step_size = int(kwargs['step_size'])
            if 'settle_time' in kwargs:
                self.settle_time = float(kwargs['settle_time'])
            if 'num_buffers' in kwargs:
                self.num_buffers = max(1, int(kwargs['num_buffers']))
            if 'tx1_gain' in kwargs:
                self.tx1_gain = int(kwargs['tx1_gain'])
                self._gains_dirty = True
            if 'rx1_gain' in kwargs:
                self.rx1_gain = int(kwargs['rx1_gain'])
                self._gains_dirty = True
            if 'tx2_gain' in kwargs:
                self.tx2_gain = int(kwargs['tx2_gain'])
                self._gains_dirty = True
            if 'rx2_gain' in kwargs:
                self.rx2_gain = int(kwargs['rx2_gain'])
                self._gains_dirty = True
            if 'rx_gain_min' in kwargs:
                self.rx_gain_min = int(kwargs['rx_gain_min'])
            if 'rx_gain_max' in kwargs:
                self.rx_gain_max = int(kwargs['rx_gain_max'])
            if 'range_offset' in kwargs:
                self.range_offset = float(kwargs['range_offset'])
            if 'bscan_avg_count' in kwargs:
                self.bscan_avg_count = max(1, int(kwargs['bscan_avg_count']))
            if 'bscan_primer' in kwargs:
                self.bscan_primer = bool(kwargs['bscan_primer'])

    def get_params(self):
        return {
            'start_freq': self.start_freq,
            'stop_freq': self.stop_freq,
            'step_size': self.step_size,
            'settle_time': self.settle_time,
            'num_buffers': self.num_buffers,
            'tx1_gain': self.tx1_gain,
            'rx1_gain': self.rx1_gain,
            'tx2_gain': self.tx2_gain,
            'rx2_gain': self.rx2_gain,
            'rx_gain_min': self.rx_gain_min,
            'rx_gain_max': self.rx_gain_max,
            'range_offset': self.range_offset,
            'num_steps': self.num_steps,
            'bandwidth': self.bandwidth,
            'range_resolution': self.range_resolution,
            'max_range': self.max_range,
            'bscan_avg_count': self.bscan_avg_count,
            'bscan_primer': self.bscan_primer,
            'background_active': self._background is not None,
            'bg_subtract_mode': self._bg_subtract_mode,
        }

    def capture_background(self):
        self._capture_background = True

    def capture_bscan(self):
        self._capture_bscan = True

    def capture_bscan_bg(self):
        self._capture_bscan_bg = True

    def clear_background(self):
        self._background = None
        self._capture_background = False

    def set_bg_subtract_mode(self, mode):
        if mode in ('complex', 'magnitude'):
            self._bg_subtract_mode = mode
            if self._last_h_cal is not None and self._background is not None:
                result = self._process_h_cal(self._last_h_cal.copy())
                if self._callback and result:
                    self._callback(result)

    def run_coherence_test(self, callback=None):
        """Run 3 consecutive sweeps and compute repeatability + correlation metrics.

        Runs in a new thread. Results sent via callback as a dict with type='coherence_result'.
        """
        if self.running:
            return
        self.running = True
        self._stop_event.clear()
        t = threading.Thread(target=self._coherence_test_worker, args=(callback,), daemon=True)
        t.start()

    def _coherence_test_worker(self, callback):
        try:
            self._configure_hardware()
            self._start_tx_rx()
            time.sleep(0.1)

            sweeps = []
            for i in range(3):
                if self._stop_event.is_set():
                    return
                if callback:
                    callback({'type': 'progress', 'step': i, 'total': 3, 'freq_mhz': 0})
                result = self._perform_sweep()
                if result and result.get('type') == 'range_profile':
                    h_cal = np.array(result['h_cal_real']) + 1j * np.array(result['h_cal_imag'])
                    sweeps.append(h_cal)

            if len(sweeps) < 2:
                if callback:
                    callback({'error': 'Not enough sweeps completed'})
                return

            reps = []
            corrs = []
            for i in range(len(sweeps) - 1):
                a_raw = sweeps[i]
                b_raw = sweeps[i + 1]
                residual = b_raw - a_raw
                rep = 1.0 - (np.std(residual) / np.std(a_raw))
                reps.append(float(rep))
                a = a_raw - np.mean(a_raw)
                b = b_raw - np.mean(b_raw)
                corr = np.abs(np.sum(a * np.conj(b))) / (
                    np.sqrt(np.sum(np.abs(a) ** 2)) * np.sqrt(np.sum(np.abs(b) ** 2))
                )
                corrs.append(float(corr))

            if callback:
                callback({
                    'type': 'coherence_result',
                    'repeatability': reps,
                    'correlation': corrs,
                    'avg_repeatability': float(np.mean(reps)),
                    'avg_correlation': float(np.mean(corrs)),
                    'num_sweeps': len(sweeps),
                })
        except Exception as e:
            if callback:
                callback({'error': str(e)})
        finally:
            self._stop_tx_rx()
            self.running = False

    def run_single(self, callback):
        """Run a single sweep and stop. Used for B-scan position captures."""
        if self._warm:
            self._callback = callback
            t = threading.Thread(target=self._warm_sweep_worker, args=(callback,), daemon=True)
            t.start()
            return
        if self.running:
            return
        self._callback = callback
        self._stop_event.clear()
        self.running = True
        self._thread = threading.Thread(target=self._single_sweep_worker, daemon=True)
        self._thread.start()

    def _warm_sweep_worker(self, callback):
        """Perform averaged sweeps with hardware already running (warm B-scan mode)."""
        with self._sweep_lock:
            try:
                if self.bscan_primer:
                    self._perform_sweep_raw()

                avg_count = self.bscan_avg_count
                if avg_count <= 1:
                    result = self._perform_sweep()
                else:
                    h_cal_accum = None
                    completed = 0
                    for i in range(avg_count):
                        raw = self._perform_sweep_raw()
                        if raw is None:
                            continue
                        if h_cal_accum is None:
                            h_cal_accum = raw.copy()
                        else:
                            h_cal_accum += raw
                        completed += 1
                    if completed == 0:
                        result = None
                    else:
                        h_cal_avg = h_cal_accum / completed
                        self._last_h_cal = h_cal_avg.copy()
                        result = self._process_h_cal(h_cal_avg)
                if result is not None and callback:
                    callback(result)
            except Exception as e:
                print(f"[sfcw] Warm sweep error: {e}")
                if callback:
                    callback({'error': str(e)})

    def _single_sweep_worker(self):
        try:
            self._configure_hardware()
            self._start_tx_rx()
            time.sleep(0.1)
            result = self._perform_sweep()
            if result is not None and self._callback:
                print(f"\n[SEND RESULT TO GROUNDSTATION]")
                t_send = time.perf_counter()
                self._callback(result)
                t_send_done = time.perf_counter()
                print(f"  → Sent complete sweep result to groundstation")
                print(f"  → Callback time: {(t_send_done - t_send)*1e6:8.2f} µs")
        except Exception as e:
            print(f"[sfcw] Single sweep error: {e}")
            if self._callback:
                self._callback({'error': str(e)})
        finally:
            self._stop_tx_rx()
            self.running = False

    def warm_up(self):
        """Start hardware and keep it running for multiple on-demand sweeps (B-scan mode)."""
        if self._warm or self.running:
            return
        self._stop_event.clear()
        self._background = None
        self._capture_background = False
        self._configure_hardware()
        self._start_tx_rx()
        time.sleep(0.1)
        self._perform_sweep_raw()
        self._warm = True
        self.running = True

    def cool_down(self):
        """Stop hardware after warm B-scan session."""
        if not self._warm:
            return
        self._stop_tx_rx()
        self._warm = False
        self.running = False

    def start(self, callback):
        if self.running:
            return
        self._callback = callback
        self._stop_event.clear()
        self.running = True
        self._thread = threading.Thread(target=self._sweep_loop, daemon=True)
        self._thread.start()

    def stop(self):
        if not self.running:
            return
        if self._warm:
            self.cool_down()
            return
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=5)
            self._thread = None
        self.running = False

    def _sweep_loop(self):
        try:
            self._configure_hardware()
            self._start_tx_rx()

            while not self._stop_event.is_set():
                if not self.driver.tx_running or not self.driver.rx_running:
                    print("[sfcw] ERROR: TX/RX stream died unexpectedly")
                    if self._callback:
                        self._callback({'error': 'USB stream died — restart sweep'})
                    break
                if self._gains_dirty:
                    self._apply_gains()
                range_profile = self._perform_sweep()
                if range_profile is not None and self._callback:
                    self._callback(range_profile)

        except Exception as e:
            print(f"[sfcw] Sweep error: {e}")
            if self._callback:
                self._callback({'error': str(e)})
        finally:
            self._stop_tx_rx()
            self.running = False

    def _generate_quick_tune_profiles(self):
        """Generate and cache quick_tune profiles for all sweep frequencies.

        Must be called before streaming starts (set_frequency does full VCO cal).
        Profiles are reused across sweeps until parameters change.
        """
        with self._lock:
            start = self.start_freq
            stop = self.stop_freq
            step = self.step_size

        params_key = (start, stop, step)
        if self._qt_params == params_key and self._qt_profiles_rx is not None:
            print(f"  → Quick-tune profiles already cached (reusing)")
            return

        print(f"  → Generating quick-tune profiles...")
        t_qt_start = time.perf_counter()

        num_steps = int((stop - start) / step) + 1
        freqs = np.linspace(start, stop, num_steps).astype(np.int64)
        dev_ptr = self.driver.device.dev[0]

        qt_rx = []
        qt_tx = []
        for f in freqs:
            f_int = int(f)
            libbladeRF.bladerf_set_frequency(dev_ptr, bladerf.CHANNEL_RX(0), f_int)
            libbladeRF.bladerf_set_frequency(dev_ptr, bladerf.CHANNEL_TX(0), f_int)
            qr = ffi.new('struct bladerf_quick_tune *')
            qt_val = ffi.new('struct bladerf_quick_tune *')
            libbladeRF.bladerf_get_quick_tune(dev_ptr, bladerf.CHANNEL_RX(0), qr)
            libbladeRF.bladerf_get_quick_tune(dev_ptr, bladerf.CHANNEL_TX(0), qt_val)
            qt_rx.append(qr)
            qt_tx.append(qt_val)

        self._qt_profiles_rx = qt_rx
        self._qt_profiles_tx = qt_tx
        self._qt_params = params_key

        t_qt_total = time.perf_counter() - t_qt_start
        print(f"     Generated {num_steps} quick-tune profiles")
        print(f"     Time: {t_qt_total*1e3:7.2f} ms ({t_qt_total/num_steps*1e3:5.2f} ms/profile avg)")

    def _configure_hardware(self):
        print("\n[HARDWARE CONFIG] Configuring bladeRF...")
        t_config_start = time.perf_counter()

        t0 = time.perf_counter()
        self.driver.tx_gain = self.tx1_gain
        self.driver.rx_gain = self.rx1_gain
        self.driver.tx2_gain = self.tx2_gain
        self.driver.rx2_gain = self.rx2_gain
        t_gains = time.perf_counter() - t0

        t0 = time.perf_counter()
        self.driver.sample_rate = 10_000_000
        self.driver.bandwidth = 8_000_000
        t_sampling = time.perf_counter() - t0

        t0 = time.perf_counter()
        self.driver.set_waveform('cw', offset=100_000, amplitude=0.9)
        t_waveform = time.perf_counter() - t0

        if self._use_quick_tune:
            self._generate_quick_tune_profiles()

        t0 = time.perf_counter()
        self.driver._configure_channels_dual()
        self.driver.set_tuning_mode_fpga()
        self._fpga_tuning = True
        t_channels = time.perf_counter() - t0

        t_config_total = time.perf_counter() - t_config_start
        print(f"  → Set TX/RX gains (TX1={self.tx1_gain}, RX1={self.rx1_gain}, TX2={self.tx2_gain}, RX2={self.rx2_gain})")
        print(f"     Time: {t_gains*1e6:7.1f} µs")
        print(f"  → Set sample rate (10 MHz) & bandwidth (8 MHz)")
        print(f"     Time: {t_sampling*1e6:7.1f} µs")
        print(f"  → Generate TX waveform (CW @ 100 kHz, amp=0.9)")
        print(f"     Time: {t_waveform*1e6:7.1f} µs")
        print(f"  → Configure dual-channel mode & FPGA tuning mode")
        print(f"     Time: {t_channels*1e6:7.1f} µs")
        print(f"  → Total config time: {t_config_total*1e3:7.2f} ms")

    def _start_tx_rx(self):
        print("\n[START STREAMING] Starting TX/RX streams...")
        t_stream_start = time.perf_counter()

        t0 = time.perf_counter()
        self._rx_cond = threading.Condition()
        self._rx_latest = None
        self._rx_seq = 0
        t_init = time.perf_counter() - t0

        t0 = time.perf_counter()
        n = 4096
        t = np.arange(n, dtype=np.float64) / self.driver.sample_rate
        self._ref_tone = np.exp(-1j * 2 * np.pi * self.driver.cw_offset * t)
        self._ref_tone_scaled = self._ref_tone / 2047.0
        t_ref_tone = time.perf_counter() - t0

        t0 = time.perf_counter()
        self.driver.start_tx_dual()
        self.driver.start_rx_dual(self._rx_capture, num_samples=n)
        time.sleep(0.05)
        t_start_streams = time.perf_counter() - t0

        # Apply gains AFTER modules are enabled (enable_module resets gain state)
        t0 = time.perf_counter()
        dev_ptr = self.driver.device.dev[0]
        libbladeRF.bladerf_set_gain_mode(dev_ptr, bladerf.CHANNEL_RX(0), libbladeRF.BLADERF_GAIN_MGC)
        libbladeRF.bladerf_set_gain_mode(dev_ptr, bladerf.CHANNEL_RX(1), libbladeRF.BLADERF_GAIN_MGC)
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_RX(0), int(self.rx1_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_RX(1), int(self.rx2_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_TX(0), int(self.tx1_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_TX(1), int(self.tx2_gain))
        t_apply_gains = time.perf_counter() - t0

        t_stream_total = time.perf_counter() - t_stream_start
        print(f"  → Initialize RX condition variable & sequence counter")
        print(f"     Time: {t_init*1e6:7.1f} µs")
        print(f"  → Generate reference tone (100 kHz, {n} samples)")
        print(f"     Time: {t_ref_tone*1e6:7.1f} µs")
        print(f"  → Start TX/RX dual-channel streaming + 50ms settle")
        print(f"     Time: {t_start_streams*1e3:7.2f} ms")
        print(f"  → Apply gains after module enable (MGC mode)")
        print(f"     Time: {t_apply_gains*1e6:7.1f} µs")
        print(f"  → Total streaming start time: {t_stream_total*1e3:7.2f} ms")

    def _apply_gains(self):
        dev_ptr = self.driver.device.dev[0]
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_TX(0), int(self.tx1_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_TX(1), int(self.tx2_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_RX(0), int(self.rx1_gain))
        libbladeRF.bladerf_set_gain(dev_ptr, bladerf.CHANNEL_RX(1), int(self.rx2_gain))
        self._gains_dirty = False

    def _stop_tx_rx(self):
        self.driver.stop_rx_dual()
        self.driver.stop_tx_dual()
        # Restore single-channel config so calib panel works after SFCW
        self.driver._configure_channels()



    def _rx_capture(self, rx1_iq, rx2_iq):
        """Called by bladeRF driver when new samples arrive from USB.

        This runs in the RX stream thread (not main thread).
        Timing here would measure: USB transfer complete → Python callback entry.
        """
        t_callback_entry = time.perf_counter()
        with self._rx_cond:
            t_lock_acquired = time.perf_counter()
            self._rx_latest = (rx1_iq, rx2_iq)
            self._rx_seq += 1
            t_stored = time.perf_counter()
            self._rx_cond.notify_all()
            t_notified = time.perf_counter()
        # Store timing for potential inspection (not printed to avoid spam)
        self._last_rx_timing = {
            'lock_wait': t_lock_acquired - t_callback_entry,
            'store_data': t_stored - t_lock_acquired,
            'notify': t_notified - t_stored,
            'total': t_notified - t_callback_entry,
        }

    def _perform_sweep(self):
        t_sweep_start = time.perf_counter()
        print("\n" + "="*80)
        print("[SWEEP START] Performing SFCW frequency sweep")
        print("="*80)

        # Track data flow rates
        usb_bytes_total = 0
        usb_transfer_times = []

        t0 = time.perf_counter()
        with self._lock:
            start = self.start_freq
            stop = self.stop_freq
            step = self.step_size
            settle = self.settle_time
            num_buffers = self.num_buffers
        t_lock = time.perf_counter() - t0

        t0 = time.perf_counter()
        num_steps = int((stop - start) / step) + 1
        freqs = np.linspace(start, stop, num_steps).astype(np.int64)
        h_signal = np.zeros(num_steps, dtype=np.complex128)
        h_reference = np.zeros(num_steps, dtype=np.complex128)
        t_init = time.perf_counter() - t0

        dev_ptr = self.driver.device.dev[0]
        tx_ch = bladerf.CHANNEL_TX(0)
        rx_ch = bladerf.CHANNEL_RX(0)
        rx_ch1 = bladerf.CHANNEL_RX(1)

        use_qt = (self._use_quick_tune and self._qt_profiles_rx is not None
                  and len(self._qt_profiles_rx) == num_steps)
        settle_count = 10 if use_qt else 2

        print(f"\n[INIT] Sweep initialization")
        print(f"  → Lock parameters & allocate arrays")
        print(f"     Time: {(t_lock + t_init)*1e6:8.1f} µs")
        print(f"  → Frequency range: {start/1e9:.2f} - {stop/1e9:.2f} GHz")
        print(f"  → Steps: {num_steps}, Step size: {step/1e6:.1f} MHz")
        print(f"  → Quick-tune: {'ENABLED' if use_qt else 'DISABLED'}, Settle buffers: {settle_count}")
        print(f"  → Buffers per step: {num_buffers}")

        dropped_steps = 0

        # Per-step timing accumulators
        t_retune_total = 0
        t_settle_total = 0
        t_capture_total = 0
        t_demod_total = 0
        t_callback_total = 0

        print(f"\n[FREQUENCY STEPS] Sweeping {num_steps} frequencies...")
        for i in range(num_steps):
            if self._stop_event.is_set():
                return None

            t_step = time.perf_counter()
            f = int(freqs[i])

            # 1. Retune TX/RX PLLs
            t0 = time.perf_counter()
            if use_qt:
                libbladeRF.bladerf_schedule_retune(dev_ptr, rx_ch, 0, f, self._qt_profiles_rx[i])
                libbladeRF.bladerf_schedule_retune(dev_ptr, tx_ch, 0, f, self._qt_profiles_tx[i])
            else:
                libbladeRF.bladerf_set_frequency(dev_ptr, tx_ch, f)
                libbladeRF.bladerf_set_frequency(dev_ptr, rx_ch, f)
            t_retune = time.perf_counter() - t0
            t_retune_total += t_retune

            # 2. Wait for PLL settle after retune (discard settle_count buffers)
            settle_times = []
            t_settle_start = time.perf_counter()
            with self._rx_cond:
                target_seq = self._rx_seq + settle_count
                start_seq = self._rx_seq
                while self._rx_seq < target_seq:
                    t_wait = time.perf_counter()
                    if not self._rx_cond.wait(timeout=1.0):
                        break
                    t_wait_done = time.perf_counter()
                    settle_times.append((self._rx_seq, t_wait_done - t_wait))
            t_settle = time.perf_counter() - t_settle_start
            t_settle_total += t_settle

            # 3. Capture num_buffers fresh samples
            capture_times = []
            t_capture_start = time.perf_counter()
            rx1_bufs = []
            rx2_bufs = []
            with self._rx_cond:
                last_seq = self._rx_seq

            for buf_idx in range(num_buffers):
                t_buf_wait = time.perf_counter()
                with self._rx_cond:
                    while self._rx_seq <= last_seq:
                        if not self._rx_cond.wait(timeout=1.0):
                            break
                    if self._rx_seq > last_seq:
                        t_buf_received = time.perf_counter()
                        rx1_bufs.append(self._rx_latest[0])
                        rx2_bufs.append(self._rx_latest[1])
                        t_buf_stored = time.perf_counter()

                        # Track USB data transfer
                        buf_bytes = len(self._rx_latest[0]) * 2 * 2  # int16 × 2 channels
                        transfer_time = t_buf_received - t_buf_wait
                        usb_bytes_total += buf_bytes
                        usb_transfer_times.append(transfer_time)

                        capture_times.append({
                            'buf_idx': buf_idx,
                            'seq': self._rx_seq,
                            'wait_time': transfer_time,
                            'store_time': t_buf_stored - t_buf_received,
                            'usb_rate_mbps': (buf_bytes / transfer_time / 1e6 * 8) if transfer_time > 0 else 0,
                        })
                        last_seq = self._rx_seq
            t_capture = time.perf_counter() - t_capture_start
            t_capture_total += t_capture

            # 4. IQ demodulation (deinterleave + complex conversion + correlation)
            demod_times = {}
            t_demod_start = time.perf_counter()
            captured = len(rx1_bufs)
            if captured > 0:
                t0 = time.perf_counter()
                sig_arr = np.array(rx1_bufs, dtype=np.float64)
                ref_arr = np.array(rx2_bufs, dtype=np.float64)
                input_size = captured * len(rx1_bufs[0])
                demod_times['array_convert'] = time.perf_counter() - t0
                demod_times['input_size'] = input_size
                if i < 3:
                    demod_times['raw_example'] = f"int16 list[{len(rx1_bufs[0])}], sample[0]=[{rx1_bufs[0][0]}, {rx1_bufs[0][1]}]"

                t0 = time.perf_counter()
                sig_cplx = (sig_arr[:, 0::2] + 1j * sig_arr[:, 1::2]) * self._ref_tone_scaled
                ref_cplx = (ref_arr[:, 0::2] + 1j * ref_arr[:, 1::2]) * self._ref_tone_scaled
                intermediate_size = sig_cplx.size
                demod_times['iq_demod'] = time.perf_counter() - t0
                demod_times['intermediate_size'] = intermediate_size
                if i < 3:
                    demod_times['cplx_example'] = f"complex128[{sig_cplx.shape}], [0]={sig_cplx[0,0]:.3f}"

                t0 = time.perf_counter()
                h_signal[i] = sig_cplx.mean()
                h_reference[i] = ref_cplx.mean()
                output_size = 2
                demod_times['mean_compute'] = time.perf_counter() - t0
                demod_times['output_size'] = output_size
                if i < 3:
                    demod_times['mean_example'] = f"h_signal={h_signal[i]:.3f}, h_ref={h_reference[i]:.3f}"
            else:
                dropped_steps += 1
            t_demod = time.perf_counter() - t_demod_start
            t_demod_total += t_demod

            # 5. Progress callback (sends to groundstation every 10 steps)
            t_callback_start = time.perf_counter()
            if self._callback and i % 10 == 0:
                t_json = time.perf_counter()
                msg = {
                    'type': 'progress',
                    'step': i,
                    'total': num_steps,
                    'freq_mhz': freqs[i] / 1e6,
                }
                t_json_done = time.perf_counter()
                self._callback(msg)
                t_send_done = time.perf_counter()
                callback_detail = {
                    'build_json': t_json_done - t_json,
                    'send_to_groundstation': t_send_done - t_json_done,
                }
            else:
                callback_detail = None
            t_callback = time.perf_counter() - t_callback_start
            t_callback_total += t_callback

            # Print detailed timing for first 3 steps, last step, and every 50 steps
            if i < 3 or i == num_steps - 1 or i % 50 == 0:
                t_step_total = time.perf_counter() - t_step
                print(f"\n  ══ [Step {i:3d}] Frequency: {f/1e6:7.1f} MHz ══")
                print(f"     1. Retune TX/RX PLLs")
                print(f"        └─ Send {'quick-tune' if use_qt else 'full'} retune command to bladeRF")
                print(f"        └─ Time: {t_retune*1e6:8.2f} µs")

                print(f"     2. Settle wait (discard {settle_count} buffers from bladeRF)")
                for seq, wait_t in settle_times[:3]:  # Show first 3
                    print(f"        └─ Buffer seq={seq} received from bladeRF: {wait_t*1e6:7.2f} µs")
                if len(settle_times) > 3:
                    print(f"        └─ ... ({len(settle_times)-3} more buffers)")
                print(f"        └─ Total settle time: {t_settle*1e6:8.2f} µs")

                print(f"     3. Capture {num_buffers} fresh buffer(s)")
                for ct in capture_times:
                    print(f"        └─ Buffer {ct['buf_idx']} seq={ct['seq']}:")
                    print(f"           • USB transfer from bladeRF:   {ct['wait_time']*1e6:7.2f} µs ({ct['usb_rate_mbps']:.1f} Mbps)")
                    print(f"           • Store buffer in memory:      {ct['store_time']*1e6:7.2f} µs")
                print(f"        └─ Total capture time: {t_capture*1e6:8.2f} µs")

                if captured > 0:
                    print(f"     4. IQ Demodulation (process {captured} buffer(s))")
                    print(f"        └─ Convert to numpy arrays:      {demod_times['array_convert']*1e6:7.2f} µs")
                    print(f"           IN: {demod_times['input_size']} values | OUT: float64[{captured}, {demod_times['input_size']//captured}]")
                    if 'raw_example' in demod_times:
                        print(f"           Data: {demod_times['raw_example']}")
                    print(f"        └─ Deinterleave I/Q + multiply:  {demod_times['iq_demod']*1e6:7.2f} µs")
                    print(f"           IN: {demod_times['input_size']} real | OUT: {demod_times['intermediate_size']} complex")
                    if 'cplx_example' in demod_times:
                        print(f"           Data: {demod_times['cplx_example']}")
                    print(f"        └─ Compute mean (h_signal/ref):  {demod_times['mean_compute']*1e6:7.2f} µs")
                    print(f"           IN: {demod_times['intermediate_size']} complex | OUT: {demod_times['output_size']} scalars")
                    if 'mean_example' in demod_times:
                        print(f"           Data: {demod_times['mean_example']}")
                    print(f"        └─ Total demod time: {t_demod*1e6:8.2f} µs")

                if callback_detail:
                    print(f"     5. Progress callback → groundstation")
                    print(f"        └─ Build JSON packet:            {callback_detail['build_json']*1e6:7.2f} µs")
                    print(f"        └─ Send to groundstation:        {callback_detail['send_to_groundstation']*1e6:7.2f} µs")
                    print(f"        └─ Total callback time: {t_callback*1e6:8.2f} µs")

                if self._last_rx_timing and i < 3:
                    print(f"     [RX Callback Timing] (last sample arrival from bladeRF)")
                    rt = self._last_rx_timing
                    print(f"        └─ Lock acquisition:             {rt['lock_wait']*1e6:7.2f} µs")
                    print(f"        └─ Store RX1/RX2 buffers:        {rt['store_data']*1e6:7.2f} µs")
                    print(f"        └─ Notify waiting threads:       {rt['notify']*1e6:7.2f} µs")
                    print(f"        └─ Total callback overhead:      {rt['total']*1e6:7.2f} µs")

                print(f"     ► Total step time: {t_step_total*1e6:8.2f} µs")

        print(f"\n[STEP TIMING SUMMARY]")
        print(f"  → Total retune time:    {t_retune_total*1e6:10.1f} µs  ({t_retune_total/num_steps*1e6:6.2f} µs/step avg)")
        print(f"  → Total settle time:    {t_settle_total*1e6:10.1f} µs  ({t_settle_total/num_steps*1e6:6.2f} µs/step avg)")
        print(f"  → Total capture time:   {t_capture_total*1e6:10.1f} µs  ({t_capture_total/num_steps*1e6:6.2f} µs/step avg)")
        print(f"  → Total demod time:     {t_demod_total*1e6:10.1f} µs  ({t_demod_total/num_steps*1e6:6.2f} µs/step avg)")
        if t_callback_total > 0:
            print(f"  → Total callback time:  {t_callback_total*1e6:10.1f} µs")

        if dropped_steps > 0:
            print(f"\n[WARNING] {dropped_steps}/{num_steps} steps had incomplete captures")

        # Phase-reference division: cancels TX and RX PLL phase offsets
        print(f"\n[POST-PROCESSING] Processing captured data...")
        t0 = time.perf_counter()
        ref_mag = np.abs(h_reference)
        valid = ref_mag > 1e-10
        h_cal = np.zeros(num_steps, dtype=np.complex128)
        h_cal[valid] = h_signal[valid] / h_reference[valid]
        t_phase_cal = time.perf_counter() - t0
        print(f"  1. Phase calibration (h_signal / h_reference)")
        print(f"     Time: {t_phase_cal*1e6:8.1f} µs")

        # Background subtraction: removes TX->RX coupling and static clutter
        t0 = time.perf_counter()
        if self._capture_background:
            self._background = h_cal.copy()
            self._capture_background = False
        t_bg = time.perf_counter() - t0
        if self._capture_background or self._background is not None:
            print(f"  2. Background {'capture' if self._capture_background else 'ready'}")
            print(f"     Time: {t_bg*1e6:8.1f} µs")

        self._last_h_cal = h_cal.copy()

        t0 = time.perf_counter()
        result = self._process_h_cal(h_cal)
        t_process = time.perf_counter() - t0
        print(f"  3. Range profile processing (windowing + IFFT)")
        print(f"     Time: {t_process*1e6:8.1f} µs")

        t_sweep_total = time.perf_counter() - t_sweep_start

        # Calculate data flow rates
        usb_avg_rate = (usb_bytes_total / sum(usb_transfer_times) / 1e6) if usb_transfer_times else 0
        samples_captured = num_steps * num_buffers * 4096  # Total IQ samples
        sample_rate_actual = samples_captured / t_sweep_total / 1e6
        result_bytes = len(str(result))  # Approximate JSON size

        print(f"\n[DATA FLOW SUMMARY]")
        print(f"  USB Transfer (bladeRF → Pi):")
        print(f"    → Total data:     {usb_bytes_total/1024:.1f} KB ({usb_bytes_total/1024/1024:.2f} MB)")
        print(f"    → Transfer rate:  {usb_avg_rate:.1f} MB/s ({usb_avg_rate*8:.1f} Mbps)")
        print(f"    → Samples:        {samples_captured} IQ samples")
        print(f"    → Sample rate:    {sample_rate_actual:.2f} MS/s effective")
        print(f"  Processing (Pi):")
        print(f"    → Input:          {usb_bytes_total/1024:.1f} KB raw")
        print(f"    → Output:         {result_bytes/1024:.1f} KB JSON")
        print(f"    → Compression:    {usb_bytes_total/result_bytes:.0f}× reduction")
        print(f"  To Groundstation:")
        print(f"    → Payload size:   {result_bytes/1024:.1f} KB")
        print(f"    → Rate:           {result_bytes/t_sweep_total/1024:.1f} KB/s")

        print(f"\n[SWEEP COMPLETE]")
        print(f"  → Total sweep time: {t_sweep_total*1e3:8.2f} ms")
        print(f"  → Time per step:    {t_sweep_total/num_steps*1e6:8.2f} µs")
        print("="*80 + "\n")

        return result

    def _perform_sweep_raw(self):
        """Like _perform_sweep but returns raw h_cal array for averaging."""
        with self._lock:
            start = self.start_freq
            stop = self.stop_freq
            step = self.step_size
            settle = self.settle_time
            num_buffers = self.num_buffers

        num_steps = int((stop - start) / step) + 1
        freqs = np.linspace(start, stop, num_steps).astype(np.int64)
        h_signal = np.zeros(num_steps, dtype=np.complex128)
        h_reference = np.zeros(num_steps, dtype=np.complex128)

        dev_ptr = self.driver.device.dev[0]
        tx_ch = bladerf.CHANNEL_TX(0)
        rx_ch = bladerf.CHANNEL_RX(0)

        use_qt = (self._use_quick_tune and self._qt_profiles_rx is not None
                  and len(self._qt_profiles_rx) == num_steps)
        settle_count = 10 if use_qt else 2

        dropped_steps = 0

        for i in range(num_steps):
            if self._stop_event.is_set():
                return None

            f = int(freqs[i])
            if use_qt:
                libbladeRF.bladerf_schedule_retune(dev_ptr, rx_ch, 0, f, self._qt_profiles_rx[i])
                libbladeRF.bladerf_schedule_retune(dev_ptr, tx_ch, 0, f, self._qt_profiles_tx[i])
            else:
                libbladeRF.bladerf_set_frequency(dev_ptr, tx_ch, f)
                libbladeRF.bladerf_set_frequency(dev_ptr, rx_ch, f)

            with self._rx_cond:
                target_seq = self._rx_seq + settle_count
                while self._rx_seq < target_seq:
                    if not self._rx_cond.wait(timeout=1.0):
                        break

            rx1_bufs = []
            rx2_bufs = []
            with self._rx_cond:
                last_seq = self._rx_seq

            for _ in range(num_buffers):
                with self._rx_cond:
                    while self._rx_seq <= last_seq:
                        if not self._rx_cond.wait(timeout=1.0):
                            break
                    if self._rx_seq > last_seq:
                        rx1_bufs.append(self._rx_latest[0])
                        rx2_bufs.append(self._rx_latest[1])
                        last_seq = self._rx_seq

            captured = len(rx1_bufs)
            if captured > 0:
                sig_arr = np.array(rx1_bufs, dtype=np.float64)
                ref_arr = np.array(rx2_bufs, dtype=np.float64)
                sig_cplx = (sig_arr[:, 0::2] + 1j * sig_arr[:, 1::2]) * self._ref_tone_scaled
                ref_cplx = (ref_arr[:, 0::2] + 1j * ref_arr[:, 1::2]) * self._ref_tone_scaled
                h_signal[i] = sig_cplx.mean()
                h_reference[i] = ref_cplx.mean()
            else:
                dropped_steps += 1

        ref_mag = np.abs(h_reference)
        valid = ref_mag > 1e-10
        h_cal = np.zeros(num_steps, dtype=np.complex128)
        h_cal[valid] = h_signal[valid] / h_reference[valid]

        return h_cal

    def _process_h_cal(self, h_cal):
        num_steps = len(h_cal)
        start = self.start_freq
        stop = self.stop_freq
        step = self.step_size

        # Background subtraction
        t0 = time.perf_counter()
        if self._background is not None and len(self._background) == num_steps:
            if self._bg_subtract_mode == 'magnitude':
                mag_diff = np.abs(h_cal) - np.abs(self._background)
                h_cal = mag_diff * np.exp(1j * np.angle(h_cal))
            else:
                h_cal = h_cal - self._background
        t_bg_subtract = time.perf_counter() - t0

        # Phase unwrapping and coherence analysis
        t0 = time.perf_counter()
        phase_raw = np.angle(h_cal)
        phase_unwrapped = np.unwrap(phase_raw)
        coeffs = np.polyfit(np.arange(num_steps), phase_unwrapped, 1)
        residuals = phase_unwrapped - np.polyval(coeffs, np.arange(num_steps))
        phase_std = float(np.std(residuals))
        t_phase_unwrap = time.perf_counter() - t0

        # Windowing
        t0 = time.perf_counter()
        window = np.hanning(num_steps)
        h_windowed = h_cal * window
        t_window = time.perf_counter() - t0

        # IFFT (frequency → range domain)
        t0 = time.perf_counter()
        nfft = num_steps * 4
        input_size_ifft = num_steps  # Input complex values
        t_ifft_compute = time.perf_counter()
        range_profile = np.fft.ifft(h_windowed, n=nfft)
        t_ifft_done = time.perf_counter()
        output_size_ifft = nfft  # Output complex values (4x upsampled)
        t_magnitude = time.perf_counter()
        magnitude_db = 20 * np.log10(np.abs(range_profile) + 1e-12)
        t_magnitude_done = time.perf_counter()
        t_ifft = time.perf_counter() - t0

        # Range axis generation and trimming
        t0 = time.perf_counter()
        max_range = SPEED_OF_LIGHT / (2 * step)
        distances = np.linspace(0, max_range, nfft) - self.range_offset
        t_range_gen = time.perf_counter()

        # Trim to first half (aliasing filter)
        half = nfft // 2
        magnitude_db = magnitude_db[:half]
        distances = distances[:half]
        t_half_trim = time.perf_counter()

        # Filter negative distances
        valid = distances >= 0
        distances = distances[valid]
        magnitude_db = magnitude_db[valid]
        valid_count = len(distances)
        t_valid_filter = time.perf_counter()

        # Convert to Python lists for JSON serialization
        h_cal_real = h_cal.real.tolist()
        h_cal_imag = h_cal.imag.tolist()
        t_json_prep = time.perf_counter()
        t_finalize = time.perf_counter() - t0

        bscan_flag = self._capture_bscan
        if bscan_flag:
            self._capture_bscan = False
        bscan_bg_flag = self._capture_bscan_bg
        if bscan_bg_flag:
            self._capture_bscan_bg = False

        # Print detailed processing breakdown with data size transformations
        print(f"\n  [_process_h_cal] Detailed timing breakdown:")
        if self._background is not None:
            print(f"     ▸ Background subtraction: {t_bg_subtract*1e6:7.2f} µs")
            print(f"       IN/OUT: complex128[{num_steps}], example: h_cal[0]={h_cal[0]:.3f}")
        print(f"     ▸ Phase unwrap & coherence: {t_phase_unwrap*1e6:7.2f} µs")
        print(f"       IN: complex128[{num_steps}] | OUT: float64 phase_std={phase_std:.4f} rad")
        print(f"     ▸ Windowing: {t_window*1e6:7.2f} µs")
        print(f"       IN: complex128[{num_steps}] | OUT: complex128[{num_steps}], example: h_windowed[0]={h_windowed[0]:.3f}")
        print(f"     ▸ IFFT transformation: {t_ifft*1e6:7.2f} µs")
        print(f"       ├─ IFFT: IN: complex128[{input_size_ifft}] → OUT: complex128[{output_size_ifft}]")
        print(f"          Time: {(t_ifft_done - t_ifft_compute)*1e6:7.2f} µs, example: range_profile[0]={range_profile[0]:.3f}")
        print(f"       └─ Magnitude: IN: complex128[{output_size_ifft}] → OUT: float64[{output_size_ifft}] dB")
        print(f"          Time: {(t_magnitude_done - t_magnitude)*1e6:7.2f} µs, example: mag_db[0]={magnitude_db[0]:.2f} dB")
        print(f"     ▸ Range axis & trimming: {t_finalize*1e6:7.2f} µs")
        print(f"       ├─ Generate axis: OUT: float64[{nfft}], time: {(t_range_gen - t0)*1e6:7.2f} µs")
        print(f"       ├─ Trim half: [{nfft}] → [{half}], time: {(t_half_trim - t_range_gen)*1e6:7.2f} µs")
        print(f"       ├─ Filter negative: [{half}] → [{valid_count}], time: {(t_valid_filter - t_half_trim)*1e6:7.2f} µs")
        print(f"       └─ To Python list: ndarray → list[{valid_count}], time: {(t_json_prep - t_valid_filter)*1e6:7.2f} µs")

        return {
            'type': 'range_profile',
            'distances': distances.tolist(),
            'magnitudes': magnitude_db.tolist(),
            'h_cal_real': [round(v, 8) for v in h_cal_real],
            'h_cal_imag': [round(v, 8) for v in h_cal_imag],
            'range_resolution': SPEED_OF_LIGHT / (2 * (stop - start)),
            'max_range': max_range / 2,
            'num_steps': num_steps,
            'step_size': step,
            'range_offset': self.range_offset,
            'timestamp': time.time(),
            'bscan_capture': bscan_flag,
            'bscan_bg_capture': bscan_bg_flag,
            'phase_coherence': {
                'phase_std_rad': phase_std,
                'phase_std_deg': float(np.degrees(phase_std)),
                'coherent': phase_std < 0.3,
                'slope_rad_per_step': float(coeffs[0]),
            },
        }
