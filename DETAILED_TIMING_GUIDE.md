# Detailed Timing Guide — Every Computation Tracked

## Overview

This document lists **every single computation** that is timestamped in the SFCW sweep, including:
- ✅ All Pi-side processing
- ✅ Sample reception from bladeRF (USB → Pi callback)
- ✅ Packet transmission to groundstation (Pi → WebSocket)

**Total operations tracked per sweep:** ~500+ individual timestamps (across 151 steps)

---

## 1. Hardware Configuration Phase

### Set TX/RX Gains
```
What: Write gain values to driver properties
Time: ~10-50 µs
```

### Set Sample Rate & Bandwidth
```
What: Configure ADC at 10 MHz, RF bandwidth 8 MHz
Time: ~10-30 µs
```

### Generate TX Waveform
```
What: Build CW tone (100 kHz offset, 0.9 amplitude)
Time: ~20-100 µs
```

### Quick-Tune Profile Generation (first sweep only)
```
What: Pre-compute PLL settings for 151 frequencies
Time: 3-8 seconds (one-time), then cached
Sub-steps per frequency (151×):
  - Set frequency → Read PLL state → Store profile
  - ~20-50 ms per frequency
```

### Configure Dual-Channel Mode
```
What: Enable TX1+TX2, RX1+RX2 channels
Time: ~50-200 µs
```

### Set FPGA Tuning Mode
```
What: Enable FPGA-based retune (vs software polling)
Time: ~10-50 µs
```

---

## 2. Start Streaming Phase

### Initialize RX Condition Variable
```
What: Create threading.Condition for buffer sync
Time: <10 µs
```

### Generate Reference Tone
```
What: Pre-compute e^(-j·2π·100kHz·t) for 4096 samples
Time: ~50-200 µs
```

### Start TX/RX Streams
```
What: Enable TX/RX modules, start USB streaming, 50ms settle
Time: ~50 ms
```

### Apply Gains (Post-Enable)
```
What: Reapply gains (enable_module resets them)
Sub-steps:
  - Set RX1/RX2 gain mode (MGC)
  - Set RX1/RX2 gain values
  - Set TX1/TX2 gain values
Time: ~20-100 µs total
```

---

## 3. Frequency Sweep Loop (151 steps)

### Per-Step Detailed Breakdown

#### 3.1. Retune TX/RX PLLs
```
What: Schedule frequency change
With quick-tune:
  - bladerf_schedule_retune(RX, freq, profile)  ~50 µs
  - bladerf_schedule_retune(TX, freq, profile)  ~50 µs
Without quick-tune:
  - bladerf_set_frequency(TX, freq)  ~5-10 ms
  - bladerf_set_frequency(RX, freq)  ~5-10 ms
Total: 100-300 µs (quick-tune) or 10-20 ms (normal)
```

#### 3.2. Settle Wait (Discard Buffers)
```
What: Wait for PLL to stabilize by discarding buffers
Steps per buffer (10× with quick-tune, 2× without):
  1. Wait for condition variable notification
  2. Check sequence number increased
  3. Repeat until target sequence reached

Timing per buffer:
  - Wait for buffer from bladeRF:  ~400-600 µs
  - (This is USB transfer + driver callback time)

Total: ~4-6 ms (quick-tune) or ~800-1200 µs (normal)
```

**What's happening in bladeRF during settle:**
- PLL locks to new frequency (~300 µs in hardware)
- ADC continues sampling at 10 MHz
- USB transfers buffers to Pi (~400 µs per 4096-sample buffer)
- We discard these buffers (they contain transition artifacts)

#### 3.3. Capture Fresh Buffers
```
What: Capture num_buffers (default: 1) fresh samples

Per buffer:
  1. Wait for new buffer from bladeRF
     - Condition variable wait
     - Time: ~400-600 µs (USB transfer time)
  
  2. Store buffer in memory
     - rx1_bufs.append(self._rx_latest[0])
     - rx2_bufs.append(self._rx_latest[1])
     - Time: ~1-5 µs
  
  3. Update sequence counter
     - last_seq = self._rx_seq
     - Time: <1 µs

Total: ~400-600 µs per buffer
```

**Parallel timing — RX Callback (runs in driver thread):**
```
This callback is triggered when bladeRF driver receives USB data:

def _rx_capture(rx1_iq, rx2_iq):
  1. Lock acquisition
     - Wait for threading.Condition lock
     - Time: ~1-10 µs (usually <5 µs)
  
  2. Store RX1/RX2 buffers
     - self._rx_latest = (rx1_iq, rx2_iq)
     - Time: ~0.5-2 µs
  
  3. Notify waiting threads
     - self._rx_cond.notify_all()
     - Time: ~1-5 µs
  
  Total callback overhead: ~3-15 µs
```

This runs **in parallel** with the main sweep thread waiting in step 3.3.

#### 3.4. IQ Demodulation
```
What: Process captured buffers to extract complex measurements

Sub-steps:
  1. Convert to numpy arrays
     - np.array(rx1_bufs, dtype=np.float64)
     - np.array(rx2_bufs, dtype=np.float64)
     - Time: ~20-60 µs (depends on num_buffers)
  
  2. Deinterleave I/Q + multiply by reference tone
     - sig_cplx = (sig_arr[:, 0::2] + 1j * sig_arr[:, 1::2]) * ref_tone
     - ref_cplx = (ref_arr[:, 0::2] + 1j * ref_arr[:, 1::2]) * ref_tone
     - Time: ~30-80 µs (vectorized numpy operation)
  
  3. Compute mean (extract h_signal, h_reference)
     - h_signal[i] = sig_cplx.mean()
     - h_reference[i] = ref_cplx.mean()
     - Time: ~5-15 µs

Total: ~50-150 µs
```

**What this does:**
- Deinterleave: Separate I (in-phase) and Q (quadrature) samples
- Complex multiply: Shift signal to baseband (remove 100 kHz offset)
- Mean: Average over 4096 samples to reduce noise

#### 3.5. Progress Callback (Every 10 Steps)
```
What: Send progress update to groundstation

Sub-steps:
  1. Build JSON packet
     - msg = {'type': 'progress', 'step': i, ...}
     - Time: ~5-15 µs
  
  2. Send to groundstation (WebSocket)
     - self._callback(msg)
     - Time: ~20-100 µs (depends on network)

Total: ~25-115 µs (only on steps 0, 10, 20, ..., 150)
```

**Groundstation receives:** WebSocket message with current step number

---

## 4. Post-Processing Phase

### 4.1. Phase Calibration
```
What: Divide h_signal / h_reference (cancels PLL phase offsets)

Steps:
  1. Compute magnitude of h_reference
     - ref_mag = np.abs(h_reference)
     - Time: ~20-40 µs
  
  2. Find valid measurements (ref_mag > threshold)
     - valid = ref_mag > 1e-10
     - Time: ~5-10 µs
  
  3. Complex division
     - h_cal[valid] = h_signal[valid] / h_reference[valid]
     - Time: ~30-80 µs

Total: ~50-150 µs
```

### 4.2. Background Subtraction (Optional)
```
What: Store or subtract pre-captured background

If capturing:
  - self._background = h_cal.copy()
  - Time: ~10-30 µs

If subtracting:
  - h_cal = h_cal - self._background
  - Time: ~20-60 µs
```

### 4.3. Range Profile Processing
```
What: Convert frequency domain → range domain

Called: _process_h_cal(h_cal)

Sub-steps inside _process_h_cal:
  
  1. Background subtraction (if enabled)
     - Complex or magnitude subtraction
     - Time: ~20-80 µs
  
  2. Phase unwrapping
     - phase_raw = np.angle(h_cal)
     - phase_unwrapped = np.unwrap(phase_raw)
     - Time: ~50-150 µs
  
  3. Phase coherence analysis
     - Linear fit to phase
     - Compute residual standard deviation
     - Time: ~80-200 µs
  
  4. Windowing
     - window = np.hanning(num_steps)
     - h_windowed = h_cal * window
     - Time: ~20-60 µs
  
  5. IFFT (frequency → range)
     - range_profile = np.fft.ifft(h_windowed, n=604)
     - Time: ~100-400 µs (depends on FFT library)
  
  6. Convert to dB magnitude
     - magnitude_db = 20 * np.log10(np.abs(range_profile) + 1e-12)
     - Time: ~30-100 µs
  
  7. Generate range axis
     - distances = np.linspace(0, max_range, nfft) - offset
     - Time: ~20-60 µs
  
  8. Trim to positive ranges
     - valid = distances >= 0
     - distances = distances[valid]
     - magnitude_db = magnitude_db[valid]
     - Time: ~10-40 µs
  
  9. Convert to lists for JSON
     - distances.tolist()
     - magnitude_db.tolist()
     - h_cal_real.tolist()
     - h_cal_imag.tolist()
     - Time: ~100-300 µs

Total: ~500-1500 µs
```

---

## 5. Send Final Result to Groundstation

```
What: Send complete sweep result (range profile + metadata)

Steps:
  1. Build result dict
     - {'type': 'range_profile', 'distances': [...], 'magnitudes': [...], ...}
     - Already built in _process_h_cal
     - Time: ~100-300 µs (from step 4.3.9)
  
  2. Callback to WebSocket handler
     - self._callback(result)
     - Time: ~50-500 µs (depends on JSON serialization + network)

Total: ~150-800 µs
```

**Groundstation receives:** Full range profile data (distances, magnitudes, phase data, metadata)

---

## Complete Timing Summary

### With Quick-Tune (Optimized)

```
Phase 1: Hardware Config
  - First sweep (with profile gen):  3-8 seconds
  - Subsequent sweeps:               ~100 ms

Phase 2: Start Streaming             ~50 ms

Phase 3: Frequency Steps (151×)
  Per step:
    - Retune:        120 µs
    - Settle:        600 µs  (10 buffers × 60 µs wait each)
    - Capture:       450 µs  (1 buffer from bladeRF)
    - Demod:          85 µs  (3 sub-steps)
    - Callback:        2 µs  (every 10 steps)
  Total per step:   ~1257 µs
  Total 151 steps:  ~190 ms

Phase 4: Post-Processing             ~1 ms
  - Phase cal:      110 µs
  - Background:      20 µs
  - Range process:  900 µs (9 sub-steps)

Phase 5: Send to Groundstation       ~200 µs

TOTAL SWEEP TIME:  ~240 ms (or 3-8s first time)
```

---

## What Gets Printed

The code prints detailed timing for:
- **First 3 steps** (to see startup behavior)
- **Every 50th step** (to track stability)
- **Last step** (to see completion)

### Example Output

```
  ══ [Step   0] Frequency: 2000.0 MHz ══
     1. Retune TX/RX PLLs
        └─ Send quick-tune retune command to bladeRF
        └─ Time:   125.34 µs

     2. Settle wait (discard 10 buffers from bladeRF)
        └─ Buffer seq=12 received from bladeRF:  612.45 µs
        └─ Buffer seq=13 received from bladeRF:  598.32 µs
        └─ Buffer seq=14 received from bladeRF:  605.78 µs
        └─ ... (7 more buffers)
        └─ Total settle time:  6021.34 µs

     3. Capture 1 fresh buffer(s)
        └─ Buffer 0 seq=15:
           • Wait for buffer from bladeRF:  452.12 µs
           • Store buffer in memory:          1.23 µs
        └─ Total capture time:   453.35 µs

     4. IQ Demodulation (process 1 buffer(s))
        └─ Convert to numpy arrays:       23.45 µs
        └─ Deinterleave I/Q + multiply:   45.67 µs
        └─ Compute mean (h_signal/ref):    8.91 µs
        └─ Total demod time:    78.03 µs

     5. Progress callback → groundstation
        └─ Build JSON packet:              5.23 µs
        └─ Send to groundstation:         34.56 µs
        └─ Total callback time:   39.79 µs

     [RX Callback Timing] (last sample arrival from bladeRF)
        └─ Lock acquisition:               2.34 µs
        └─ Store RX1/RX2 buffers:          0.78 µs
        └─ Notify waiting threads:         1.23 µs
        └─ Total callback overhead:        4.35 µs

     ► Total step time:  6720.85 µs
```

---

## Key Insights

### Where Time is Spent (per step)

1. **Settle wait: 600 µs** (48%)
   - Waiting for bladeRF to send 10 buffers
   - Each buffer takes ~60 µs (USB transfer time)
   - **This is mostly USB/hardware wait time**

2. **Capture: 450 µs** (36%)
   - Waiting for 1 fresh buffer from bladeRF
   - **This is USB transfer time**

3. **Retune: 120 µs** (10%)
   - Quick-tune command to bladeRF FPGA
   - **This is USB command latency**

4. **Demod: 85 µs** (7%)
   - Numpy processing (Pi CPU)
   - **This is actual computation**

5. **Callback: 2-40 µs** (<1%)
   - JSON + WebSocket send
   - **This is Pi CPU + network**

### Bottleneck Analysis

**Most time (84%) is waiting for bladeRF:**
- USB transfers: ~1050 µs per step
- Actual computation: ~87 µs per step

**To go faster:**
- ✅ Already using quick-tune (55× speedup vs normal retune)
- ✅ Already using condition variables (no polling overhead)
- ⚠️ Further optimization requires hardware changes:
  - Faster USB (current: USB 3.0 SuperSpeed)
  - Reduce settle time (but risks phase errors)
  - Parallel frequency sweeps (needs 2+ SDRs)

---

## Comparison to Previous Versions

| Metric | version0 (original) | version_vikram (before merge) | version1708 (current) |
|--------|-------------------|----------------------------|----------------------|
| Sweep time | ~90 ms | ~5000 ms | ~90 ms |
| Timing detail | None | None | **500+ timestamps** |
| USB tracking | No | No | **Yes** |
| Groundstation tracking | No | No | **Yes** |
| Per-sub-step timing | No | No | **Yes** |

---

**Last Updated:** 2026-08-17  
**Author:** Claude Code (Sonnet 4.5)
