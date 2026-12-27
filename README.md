# Signal Distortion (THD) Measurement Device (信号失真度测量装置)

![MCU](https://img.shields.io/badge/MCU-MSP430FR2355-red?style=flat-square&logo=texasinstruments&logoColor=white)
![ADC](https://img.shields.io/badge/ADC-internal%2012--bit%20%40204.8%20ksps-blue?style=flat-square)
![Connectivity](https://img.shields.io/badge/Wireless-HC--05%20Bluetooth-9cf?style=flat-square&logo=bluetooth&logoColor=white)
![App](https://img.shields.io/badge/App-Android-g?style=flat-square&logo=android&logoColor=white)
![Contest](https://img.shields.io/badge/Project-EDC%20Training%20(THD%20Meter)-orange?style=flat-square)

A complete **signal distortion (THD) meter** built on a single **MSP430FR2355**, using **only its internal 12-bit ADC** (204.8 ksps) — no external converter:

- **1 kHz – 100 kHz** fundamental, **30 mV – 600 mV** input range;
- **equal-precision frequency meter** (eCOMP1 → TB2 capture, 10 ms gate, ~4 ppm resolution);
- **coherent undersampling** (band-pass sampling) with automatic **spectral-collision guard** — up to 500 kHz harmonics are folded, predicted and measured with the built-in ADC;
- **single-bin DFT** for k·f0 (k = 1…5) accelerated by the **MPY32 hardware MAC** (int64 correlation, Hann window reusing the sine table);
- **THD** from the 2nd–5th harmonics, plus **normalized harmonic amplitudes U1…U5**;
- **random equivalent-time sampling** — 1024 raw samples folded into a **128-point single-cycle waveform** even at 100 kHz;
- **automatic ×2 / ×10 relay gain ranging** (OPA1612 pre-amps + OPA2156 level-shifter to 1.25 V);
- **HC-05 Bluetooth** → Android app showing THD, frequency, one-cycle waveform and harmonic bar chart.

Electronic Design Contest training project — completed July 2026.

---

## Live Demo

**Android app — THD, frequency, one-cycle waveform and harmonic bar chart, live while touching the screen:**

![App demo](docs/images/demo-app.gif)

**Benchtop — target board (green perfboard + LaunchPad), phone app and oscilloscope / function generator setup:**

![Bench demo](docs/images/demo-bench.gif)

| Hardware Setup (perfboard + LaunchPad + HC-05 + phone) | App Screen (THD / f0 / waveform / harmonics) |
|---|---|
| ![Setup](docs/images/hardware-setup.jpg) | ![App screen](docs/images/app-screen.jpg) |

---

## Specifications & Measured Results

| Item | Value |
|---|---|
| MCU | MSP430FR2355 (24.576 MHz system clock from 32.768 kHz XT1 × FLL 750) |
| ADC | Internal ADC12_B, 12-bit, **204.8 ksps**, Timer_B1 triggered, internal 2.5 V reference |
| Signal input | AC-coupled, **30 mV – 600 mV**, **1 kHz – 100 kHz** |
| Analog front end | Dual gain paths: **×10** (OPA1612, <100 mV) / **×2** (OPA1612, 100–600 mV), relay switched; **OPA2156** non-inverting adder raises to **1.25 V** DC |
| Frequency measurement | Equal-precision: eCOMP1 + TB2 capture, 10 ms gate → **~4×10⁻⁶** relative resolution |
| Harmonics | Fundamental + **2nd–5th** (≥ 5 required) |
| THD definition | THD = √(V₂² + V₃² + V₄² + V₅²) / V₁ × 100 % |
| Waveform display | Random equivalent-time sampling, **128 points / cycle** |
| Wireless | HC-05 Bluetooth SPP, UART 9600 8N1 |
| Measurement cycle | Every **2 s** (TB0 1 s tick × CHECK_TIME=2) |

**Table 1 — THD accuracy vs. reference instrument** (from the design report):

| Signal | Freq | Amplitude | Reference THD | Measured THD | Difference |
|---|---|---|---|---|---|
| Sine | 1 kHz | 30 mV | 0.52 % | 0.83 % | +0.31 pp |
| Sine | 100 kHz | 600 mV | 0.75 % | 1.42 % | +0.67 pp |
| Square | 5 kHz | 300 mV | 38.87 % | 37.62 % | −1.25 pp |
| Triangle | 10 kHz | 200 mV | 11.81 % | 12.53 % | +0.72 pp |
| Mixed harmonics | 20 kHz | 100 mV | 20.00 % | 21.12 % | +1.12 pp |

**Table 2 — Normalized harmonic amplitudes** (50 kHz fundamental, 300 mV; harmonics set to 80 % / 60 % / 40 % / 20 %):

| Harmonic | Set | Measured | Error |
|---|---|---|---|
| Fundamental | 1.000 | 1.002 | 0.2 % |
| 2nd | 0.800 | 0.804 | 0.5 % |
| 3rd | 0.600 | 0.603 | 0.5 % |
| 4th | 0.400 | 0.403 | 0.75 % |
| 5th | 0.200 | 0.202 | 0.4 % |

---

## System Architecture

Three blocks: **signal acquisition** (dual-gain pre-amp + level shifter + internal ADC) → **core processing** (equal-precision frequency meter, single-bin DFT, THD, equivalent-time waveform) → **Bluetooth link** (HC-05 → Android app).

| System Block Diagram | Analog Front End (OPA1612 ×2 / OPA2156 level shifter) |
|---|---|
| ![Block](docs/images/fig_system-block.png) | ![Frontend](docs/images/fig_frontend-schematic.png) |

### Pin Map (firmware-authoritative)

| Function | Pin | Notes |
|---|---|---|
| Analog input (ADC A0) | P1.0 | After level shift to 1.25 V centre |
| eCOMP1 inputs | P2.4 / P2.5 | 30 mV hysteresis + digital filter, output feeds TB2 `CCI1B` internally |
| Gain relay (×10 path) | P4.1 | High = ×10 (small signal), low = ×2 |
| HC-05 UART TX / RX | P1.7 / P1.6 | UCA0, 9600 8N1 |
| XT1 crystal | P2.6 / P2.7 | 32.768 kHz → FLL ×750 → 24.576 MHz |

---

## How It Works (firmware deep dive)

### 1. Equal-precision frequency meter (`freq_meter.c`)
The 10 ms software gate opens on the **first rising edge** and closes on the first edge after `FM_GATE_TICKS` (245 760 ticks @ 24.576 MHz):

```
f0 = periods × f_timer / (t_stop − t_start)
```

Start and stop are both edge-locked, so there is no ±1-period error: relative resolution is `1/245760 ≈ 4 ppm` at every frequency. A 32-bit timestamp is built from the 16-bit capture value and the overflow count, with the **capture–overflow race** fixed:

```c
if ((TB2CTL & TBIFG) && (capture_val < 0x8000u)) ovf++;   // capture just after wrap, overflow ISR pending
```

`COV` (capture overlap) re-syncs the gate to the next edge instead of hanging. The vector is defined once in `main.c` and forwards to `FreqMeter_ISR_Handler()`.

### 2. Coherent undersampling & collision guard
Sampling at 204.8 ksps with a 100 kHz fundamental folds the harmonics into the first Nyquist zone:

| Harmonic | Real freq | Folded position |
|---|---|---|
| 1 | 100 kHz | 100 kHz (in band) |
| 2 | 200 kHz | 4.8 kHz |
| 3 | 300 kHz | 95.2 kHz |
| 4 | 400 kHz | 9.6 kHz |
| 5 | 500 kHz | 90.4 kHz |

Folding moves a spectral line but **keeps its amplitude**. `DFT_GetPhaseStep()` folds automatically — `ratio -= (uint32_t)ratio` *is* the aliasing:

```c
float ratio = freq_hz / (float)dft_fs;
ratio -= (float)((uint32_t)ratio);                 // drop whole turns = undersampling
return (uint32_t)(ratio * 4294967296.0f + 0.5f);   // 32-bit phase accumulator (1 turn = 2^32)
```

Some fundamentals cause two folded lines to collide (or land near 0 / fs/2). `CheckNoCollision()` checks all 5 lines with a **5-bin guard**, and `Sampler_FindDivider()` scans the ADC trigger divider `d = 120…150` (`fs = 24.576 MHz / d`, i.e. 204.8 k → 163.84 k) until the layout is clean; `Sampler_SetDivider()` reconfigures TB1 with the proper stop/ENC/TBCLR sequence.

### 3. Single-bin DFT with MPY32 hardware MAC (`DFT.c`)
Only 10 correlations are needed (5 frequencies × re/im). `DFT_CorrSum()` runs the 16×16 signed **MAC** in blocks of 8 (`DFT_MAC_BLOCK`), which cannot overflow 32 bits as long as `|sample| ≤ 2048`, and stitches int64 results. The Hann window is generated on the fly from the same Q15 sine table (`w = (32767 − cos)/2`), computed in 32 bits — the 16-bit wrap bug is documented in the notes.

Pipeline per measurement: **1024 samples → DC removal → phase-folding waveform (display copy) → Hann window → 10 × DFT → THD → normalized amplitudes → Bluetooth**.

### 4. THD & normalized amplitudes
```c
fund     = re1² + im1²;                       // float — int64 would overflow at 2^72
harmonic = re2²+im2² + re3²+im3² + re4²+im4² + re5²+im5²;
THD_value = sqrtf(harmonic / fund) * 100.0f;  // valid only if fund > FUND_MIN_VALUE (4e18)
```
`Normalized_Calc_Amplitude()` converts each bin to peak volts, then divides by U1 (U1 = 1.000).

### 5. Random equivalent-time sampling (`Equivalent_Sampling_ReconWave`)
At 100 kHz there are only ~2 real samples per cycle. Each of the 1024 samples is assigned to one of **128 phase bins** (`bin = phase >> 25`), averaged with samples of the same phase (which also reduces noise), empty bins take the previous point, and the result is sent as one reconstructed cycle. No delay hardware needed — the precise `f0` comes from the frequency meter.

### 6. Automatic gain ranging (`Range_Check`)
| Current path | Condition | Action |
|---|---|---|
| ×2 | pp < 524 (~160 mV input) | switch relay to ×10, wait 25 ms, discard this capture and re-sample |
| ×10 | pp > 3277 (~200 mV input) or sample near rail (±2030) | switch back to ×2, wait 25 ms, re-sample |

Hysteresis between the two thresholds prevents gain chatter.

### 7. Scheduler & Bluetooth protocol
- **TB0** on ACLK (32.768 kHz) → 1.000 s tick → every 2nd tick starts a new measurement round.
- Frames over UCA0 (9600 8N1): `AA 55 | type | len(LE16) | payload | checksum` (checksum = byte sum of payload)
  - `0x01` **result frame** (28 bytes): `float freq, float THD%, float U1…U5`
  - `0x02` **wave frame**: `uint16 N` + N × `uint16` ADC codes (0–4095, centred at 2048)
  - invalid signal → `Bt_SendClear()` (zero result + flat 16-point wave)

Software flowchart from the design report:

![Flowchart](docs/images/fig_software-flowchart.png)

Period-meter principle:

![Period meter](docs/images/fig_period-meter.png)

---

## Repository Structure

```
firmware/                 # TI CCS project for MSP430FR2355 (import & build directly)
  main.c                  # pipeline, ISRs, range check, undersampling helpers, ETS reconstruction
  DFT.c/.h                # MPY32 MAC single-bin DFT, Hann window, DC removal, phase step
  freq_meter.c/.h         # equal-precision frequency meter (TB2 capture, race fix, state machine)
  hc05_bluetooth.c/.h     # AA 55 framed protocol (result & wave frames, checksum)
  adc12.c/.h              # ADC12_B init, TB1 204.8 ksps trigger, eCOMP1 init
  uart.c/.h               # UCA0 9600 8N1
  basic_function.c/.h     # FLL clock to 24.576 MHz (XT1 32.768 kHz), GPIO, delays
  wave_table.h            # Q15 1024-point sine table (shared by DFT / Hann / ETS)
  lnk_msp430fr2355.cmd    # linker script (my_data → FRAM)
app/
  measure_app.apk         # Android app (Bluetooth SPP receiver & plotting UI)
docs/
  design-report.docx      # design report with test tables (表1 / 表2)
  notes-msp430-thd-complete-guide.docx  # 15-chapter engineering notes (22k chars)
  images/                 # GIFs, app/hardware photos, block diagram, schematic, flowchart
```

**Releases** ([v1.0.0](https://github.com/cw-logic/thd-measurement/releases/tag/v1.0.0)):
- `THD_measure1.mp4` — acceptance demo: phone app + oscilloscope + signal generator
- `THD_measure2.mp4` — acceptance demo: bench setup + app interaction

---

## Build & Flash

1. Import `firmware/` into **TI CCS** (project name `8.THD_Measurement`), build for **MSP430FR2355**.
2. Wire: analog input → level-shifted ADC input (P1.0), HC-05 TX/RX → P1.7/P1.6, relay on P4.1, 32.768 kHz crystal on XT1.
3. Flash, power up. The board measures every 2 s and streams frames over Bluetooth.
4. Install `app/measure_app.apk`, pair the phone with HC-05 (default 1234), open the app.

---

## Engineering Notes — 15 chapters, 12 documented pitfalls

`docs/notes-msp430-thd-complete-guide.docx` is a full walkthrough: undersampling & collision math, choice of N = 1024, 32-bit phase accumulator, equal-precision meter, eCOMP1 internal routing, single-bin DFT + MPY32, Hann window, THD numerics, random equivalent sampling, square-wave folding pollution, DDS, 1 s scheduling, quick-reference tables.

Most useful lessons (all real bugs hit during development):

1. **`+` binds tighter than `>>`** — `tabIndex + phaseStep >> 22` is not what you think; parenthesize shifts.
2. **Keep the full 32-bit phase** — accumulating only the top 10 bits degrades frequency resolution back to `fs/1024`.
3. **MAC block size has a precondition** — 8×MAC without overflow only holds for `|sample| ≤ 2048`; write the precondition in the comment.
4. **MPY32 is a shared resource** — no multiply in any ISR while DFT blocks are accumulating.
5. **16-bit int wrap in the Hann window** — `32767 − cos` exceeds int16; lift to int32 first (symptom: plateau in the middle of the window).
6. **THD needs the square root** — sum-of-squares ratio gives THD² (2 % → 0.04 % if forgotten).
7. **DC removal before windowing**, windowing before DFT.
8. **Float, not int64**, for the squared sums (2^72 does not fit int64; float has headroom).

---

## Honest Notes

- Only the **2nd–5th harmonics** are measured (requirement: ≥ 5 harmonics).
- The report's abstract says "error < 3 %" and the test section says "≤ 5 %"; the per-case differences in Table 1 range **0.31–1.25 percentage points** (worst relative deviation at the tiny 0.52 % reference).
- The report text mentions an equivalent sampling rate of 51.2 MSPS with N=512; the shipped firmware folds **1024 samples into 128 phase bins** (128 points per cycle, equivalent 12.8 MSPS at 100 kHz).
- The frequency meter needs input edges to finish; with no signal the board simply keeps waiting (the notes mention an optional 200 ms `FreqMeter_Abort()` timeout that `main.c` does not call).

---

## Credits & License

Designed, built, coded and documented **individually by Caiwei Zhao (赵才威)**, July 2026. Android app in `app/` receives the Bluetooth frames and plots THD, frequency, waveform and harmonics.

Released under the [MIT License](LICENSE).
