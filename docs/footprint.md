# BL702 firmware footprint

## BL702S high-rate build

These application images use the exact VQF arithmetic, the
[BL702S 400/100 Hz request](../firmware/tracker/README.md#sampling-and-idle-power)
and the [receiver link profiles](../firmware/receiver/README.md#direct-link-settings).
Both have RAM OTA enabled and diagnostics off. The BL702S uses shallow
idle sleep. The flash budget excludes boot2 and the updater.

| Application | Flash bytes | Free app bytes | Static RAM bytes | RAM before dynamic allocation |
| --- | ---: | ---: | ---: | ---: |
| BL702S tracker | 266,080 | 94,368 | 86,000 | 28,688 |
| PCB2 receiver | 176,576 | 183,872 | 63,984 | 50,704 |

The host replay matches the [bundled VQF baseline](../firmware/tests/reference/vqf/)
byte for byte over 192,000
IMU samples and 3,000 scalar inputs, including four gyro observations
per accelerometer observation. The rotation test peaks at 0.000775° in
6D and the observer, and 0.000770° in 9D. The older measurements below
use a different gyro rate and filter implementation. Their benchmark
times apply to those builds only.

## Earlier DangoFBT release measurements

The revision IDs below identify local builds from before publication.
The baseline is `ec842f69fb`. The tested tracker uses `6bd122ebc2` and the
receiver uses `ad95152626`. The two later firmware commits changed only the
receiver console and its tests. All builds use the [pinned SDKs](sources.md)
and RISC-V GCC 14.3.0. All four app builds include
the normal console and updater. Diagnostics and the benchmark are off.

| App | Flash bytes before → after | Flash saved | Static RAM bytes before → after | RAM saved |
| --- | ---: | ---: | ---: | ---: |
| BL702S tracker | 264,096 → 262,976 | 1,120 B | 87,480 → 81,104 | 6,376 B (7.3%) |
| PCB2 receiver | 176,048 → 175,232 | 816 B | 68,808 → 63,736 | 5,072 B (7.4%) |
| M0sense tracker | 227,888 → 226,960 | 928 B | 90,456 → 80,120 | 10,336 B (11.4%) |
| M0sense receiver | 173,600 → 172,496 | 1,104 B | 65,816 → 60,728 | 5,088 B (7.7%) |

Flash counts the padded app binary including its header, out of 360,448 bytes.
RAM counts the linker's `ram_memory` bank, including instruction RAM and static
task stacks. For the apps, subtract `0x42014000` from the ELF's `__HeapBase` to
reproduce the figure. The bank holds 114,688 bytes. Dynamic allocations and
retention banks are separate. Boot2 runs before the application and has its
own memory budget.

Both apps handle USB setup and serial-port transitions on the existing CDC
task. Each LED task now reads the current fault state directly. The tracker
starts sensor discovery from the calibration worker and shares one sample
queue between mutually exclusive accelerometer and magnetometer sessions.
Gyro sampling stays independent. The receiver handles HID maintenance on
the radio statistics worker and stores less redundant data per tracker.
These changes preserve the configured sensor rates, calibration history,
16-tracker limit and radio packet format.

## VQF precision and timing

The tracker retains single-precision pose math and double-precision filter
coefficients and history. The optimized core reuses symmetric Butterworth
products and skips multiplication by identity matrices during rest updates.
The RV32 filter multiplies normal binary64 significands using four widening
32-bit products and rounds once to nearest, ties to even. Exceptional operands
and products outside the normal range use the compiler's software multiply.
The linker keeps the hot functions and their compiler-generated variants in
instruction RAM.

Run these checks from the repository root after setup.

```sh
uv run --no-project --python 3.12 gmake test
uv run --no-project --python 3.12 gmake test-vqf
uv run --no-project --python 3.12 gmake test-ota
uv run --no-project --python 3.12 gmake m0sense
```

- The native multiplication test covers every pair of binary64 exponents,
  three million additional products and explicit rounding and boundary cases.
- On 96,000 synthetic IMU samples and 3,000 scalar inputs, the replay matched
  `ec842f69fb` byte for byte. It compares 6D, observer and 9D quaternions, gyro
  bias, covariance, rest and magnetic disturbance flags, plus periodic snapshots
  of filter state. It covers 200, 237.2, 240 and 1,000 Hz, irregular timestamps,
  rest transitions, magnetic disturbances and coefficient changes.
- A separate test rotates ideal gravity and magnetic field vectors through
  a full turn and back about three axes. Both versions had peak errors of
  0.000369° for 6D and the output observer and 0.000342° for 9D on the host.
  Real sensor noise, drift and mounting error are outside this test.

### BL702S benchmark

The [optional benchmark](../firmware/tracker/README.md#measuring-vqf-on-the-bl702s)
ran on the same tracker with the original core (`5239ff8`) and the optimized
core from `618e85f`. Each result is the median of five `vqfbench 1200` p50
readings. Each frame contains two gyro updates, one accelerometer update and
one observer update. Alternate frames also include magnetic input. The
synthetic rates are 240, 120 and 60 Hz. The live tracker continues running.

| Input | Original | Optimized | Time saved | Output hash in every run |
| --- | ---: | ---: | ---: | --- |
| Still | 632 µs | 336 µs | 46.8% | `878fa325` |
| Moving | 768 µs | 360 µs | 53.1% | `2223810d` |

The 8 µs timing bins include preemption. Hashes cover the observer and 9D
quaternions and bias estimate. VQF detected rest on all 1,200 still frames and
none of the moving frames in each run. While six trackers were set to report at
100 Hz, another five runs measured 344 and 368 µs with the same hashes.

With the benchmark stopped and the tracker stationary, the sensor task's
median CPU share fell from 32.7% to 23.8% across three ten-second diagnostic
windows per build. Gyro and accelerometer rates stayed at about 237 and 119 Hz.
These are diagnostic measurements. Battery life and accuracy against an
external physical motion reference remain unmeasured.

## Release hardware checks

The updater verified the application CRC32 on six BL702S trackers
(`9049F5F8`) and one PCB2 receiver (`3AE31E67`). The boards rebooted with the
expected sizes and DangoFBT build IDs. All six kept their original pairings.
Boot2 and the installed RAM updater regions were left in place. The M0sense
profiles were build-tested only. The work-in-progress magnetic calibration
engine was exercised on the host. The six trackers kept their magnetometers
disabled throughout.

With the latest apps and the console detached, a three-minute radio test
requested 100 motion records per second from each tracker. The host received
64,325 HID reports, all 64 bytes. All six addresses matched the pre-update
roster. The maximum absolute quaternion norm error after Q15 decoding was
0.0000587. Forced reporting exercises the transport even while the devices
are still.

| Tracker ID | Motion records/s | Longest observed gap |
| --- | ---: | ---: |
| 0 | 98.96 | 33.4 ms |
| 1 | 98.99 | 30.0 ms |
| 2 | 99.01 | 30.0 ms |
| 3 | 88.72 | 69.0 ms |
| 4 | 99.21 | 34.2 ms |
| 5 | 99.04 | 29.3 ms |

Tracker 3 had seven gaps longer than 50 ms. During a separate two-minute
normal-mode test its mean reported signal was approximately −61 dBm, compared
with −25 to −34 dBm on the other five. It also delivered fewer records in the
pre-update capture. An earlier three-minute run had one 279 ms gap on tracker
1. It did not recur in either of two subsequent three-minute tests. The cause
of that gap remains unknown.

All six trackers reported test mode disabled after the run. The receiver
returned to its normal HID and dual serial configuration. The two-minute
normal-mode test included 6,733 complete HID reports during console use.
[Radio test mode pauses console replies](../firmware/receiver/README.md#serial-ports-and-updater-mode).

### Recovery of lost console fragments

The receiver spends 576 bytes on a shared 512-byte reply window and a bitmap.
Previously a missing fragment caused the receiver to discard the rest of a
burst. The new receiver stores fragments after the gap and acknowledges only
the contiguous prefix staged for USB. The line buffer, echo and replies use
zero-initialized RAM, so the larger buffer needs no copy in the flash image.
The RAM totals above include the window.

On the weakest link, three reads of `info` with the previous receiver took
18.9 s, 19.9 s and over 20 s (incomplete). The new receiver returned all three
complete replies in 6.0 s, 5.4 s and 13.1 s. All five other trackers also
returned complete replies. The timer started when the command was sent and
stopped at the final battery field. Radio conditions vary. These are short
bench measurements.

The [host test](../firmware/tests/attached_console_test.py) covers holes,
duplicates, overlapping retries, offset wrap, USB backpressure and session
changes. In a separate simulation of 1,000 replies of 819 bytes each, with
15% simulated fragment loss, the median number of transmission rounds fell
from 15 with the earlier receiver to 4 with the window. The simulation used
reliable acknowledgments. One round ends when the tracker receives the next acknowledgment.

## Historical measurements

The sections below describe earlier revisions. Their figures and checksums
apply only to those builds. Commit `96c289e` belongs to the original local
history. For a comparison available in this repository, run `gmake test-vqf`.

The first comparison used local main at `96c289e`, the same SDK, board profiles and RISC-V GCC 14.3.0. This was before the [magnetometer revision](#bl702s-magnetometer-revision).

| Target | Flash bytes before → after | Saved | Static RAM bytes before → after | Saved |
| --- | ---: | ---: | ---: | ---: |
| BL702S Tracker | 352,704 → 289,568 | 17.9% | 99,944 → 90,344 | 9.6% |
| PCB2 Receiver | 216,480 → 176,304 | 18.6% | 84,428 → 68,896 | 18.4% |
| M0sense Tracker | 302,960 → 245,600 | 18.9% | 100,656 → 91,256 | 9.3% |
| M0sense Receiver | 216,368 → 173,600 | 19.8% | 81,344 → 65,896 | 19.0% |
| BL702S boot2 | 47,248 → 43,200 | 8.6% | 86,964 → 75,440 | 13.3% |
| PCB2 boot2 | 47,184 → 43,280 | 8.3% | 86,964 → 75,440 | 13.3% |
| M0sense boot2 | 46,800 → 46,688 | 0.2% | 86,940 → 75,672 | 13.0% |

Flash is the application or boot2 `.bin` including padding and header. UF2 transport overhead and the SDK's unused compressed package are excluded. The SDK reports a zero-sized staging partition for that package. The RAM updater uses the canonical image inside the UF2 file. Partition sizes, the installed RAM engines and persistent storage are unchanged.

RAM is the linker’s `ram_memory` usage, including ITCM, data, BSS, statically allocated task stacks and reserved sections in that bank. For the apps this equals `__HeapBase - 0x42014000`. Heap allocations, separate retention banks and measured stack high-water marks are outside this figure. Boot2 and the app run at different times. Their RAM figures cannot be added.

### Available space

| App | Free in 360,448-byte app slot | Unreserved in 114,688-byte RAM bank |
| --- | ---: | ---: |
| BL702S Tracker | 70,880 B | 24,344 B |
| PCB2 Receiver | 184,144 B | 45,792 B |
| M0sense Tracker | 114,848 B | 23,432 B |
| M0sense Receiver | 186,848 B | 48,792 B |

A Receiver reserves another 8,448 bytes plus allocator overhead only in `ramota on` mode. The previous relay window used 8,704 static bytes. The new window still holds 128 packets and is allocated before USB disconnect. An active or pending upload prevents release. On PCB2, static RAM plus this window is 77,344 bytes before other heap allocations. Normal mode uses two CDC ports and SlimeVR Compatible HID.

To reach a 40% cut from this baseline, BL702S would still need to release 77,946 flash bytes and 30,378 static RAM bytes. PCB2 would need 46,416 flash bytes and 18,240 static RAM bytes. Lowering sensor rates, changing VQF precision, shrinking calibration history or cutting task stack margins without runtime evidence would put tracking or reliability at risk.

### What changed

- Both apps reuse the startup task for command dispatch and run USB setup and control sequentially. Only the joinable sensor task reserves a completion semaphore. Normal builds omit profiling, core dumps, backtraces and verbose sensor diagnostics. Calibration guidance stays enabled.
- The Tracker shares one line buffer and output ring between wired recovery and an attached session. The Receiver handles line editing, command encoding, flow control and loss recovery. Motion data and events have priority. See [serial ports and updater mode](../firmware/receiver/README.md#serial-ports-and-updater-mode) for the commands and limitations.
- Receiver event notification metadata is stored only on rest records. The firmware applies link-time optimization to the ported Receiver code. The SDK stays outside that optimization to preserve the PCB2 UART pin wrapper and RAM-resident flash operations.
- Boot2 shares its arena between exclusive phases. Boards without a wired bootloader UART omit the software loader. M0sense retains it. Duplicate USB driver snapshots and a duplicate event protocol header were removed.
- The review covers the firmware built for the supported BL702 boards. The upstream reference snapshot, alternate board drivers, recovery tools and vendor SDKs remain available. Code excluded by the current profiles is not counted as savings.

### Checks

All four app profiles, all three boot2 profiles and the primary two apps with `ZC_DIAGNOSTICS=1` built. Build-time checks enforce the image slot, interrupt wrapper, PCB2 UART guard and placement of flash erase/write and VQF gyro/accel functions in instruction RAM. The sensor, VQF and optimization switches on the two VQF compilation units matched the baseline on both boards.

Host tests covered the actual USB descriptor layouts, command retry and duplicate handling, input and output wrap, backpressure, timeouts, pose and TDMA scheduling, PCB2 FEM, watchdogs, boot2 UF2 and RAM OTA. The flash model exercised 111 interrupted mutations. The updater tests used simulated devices and the actual host updater. The VQF core replay compared 24,000 synthetic samples with `96c289e`. The 6D observer and 9D quaternions and the gyro bias matched byte for byte on the host.

Run the current checks with the same SDK path as a firmware build. The
bundled reference contains the same VQF sources used in this comparison.

```sh
uv run --offline --no-project --python 3.12 python -I firmware/tests/attached_console_test.py
uv run --offline --no-project --python 3.12 python -I firmware/tests/vqf_replay.py
```

### PCB2 and BL702S bench run, 2026-12-12

The RAM updater verified the application CRC32 on one PCB2 Receiver (`1F4E442C`) and six BL702S Trackers (`1D9A4465`). Each rebooted and reported the expected board and image size. All six IDs and device addresses matched the pre-update list on channel 84. This run left boot2 and the installed RAM engines untouched.

- USB reconnected with one CDC port for RAM OTA and returned to two CDC ports plus HID in normal mode. Each `attach <id>` returned the expected Tracker address, Receiver address and VQF status through the second port. Switching targets with the port open, editing input and detaching from either port also worked. During 76 seconds of console use at rest, all six continued reporting and all 4,448 HID reports were 64 bytes.
- With the console detached, a 30-second radio test requested 100 motion records per second per Tracker. The host received 99.05–99.55 per second per Tracker, with a longest observed gap of 34.1 ms. All 11,375 HID reports were 64 bytes. The 17,868 type-1 quaternions had a maximum absolute norm error below 0.00006 after Q15 decoding. After disabling test mode, all six returned to idle reporting and both serial ports remained available.

These checks cover USB, radio transport and packet contents. The forced reporting rate does not simulate physical motion. Accuracy against a motion reference, calibration performance, simultaneous console use during sustained motion, long-run radio reliability and live stack margins remain unmeasured.

### BL702S magnetometer revision

The BL702S image from this earlier revision had CRC32 `5610E859`. The starting point for this pass was the deployed `1D9A4465` image. The Receiver is unchanged.

| Measurement | Before | After | Reduction |
| --- | ---: | ---: | ---: |
| Shared ellipsoid solver and robust fit instructions | 25,630 B | 4,440 B | 82.7% |
| Capture, validation and lifecycle instructions | 11,800 B | 10,522 B | 10.8% |
| MMC5603 driver and frame handling instructions | 1,506 B | 1,506 B | 0% |
| **Dedicated instruction total** | **38,936 B** | **16,468 B** | **57.7%** |
| Shared calibration sample pool | 4,096 B | 2,048 B | 50% |
| Complete Tracker image | 289,568 B | 264,096 B | 8.8% |
| Main static RAM | 90,344 B | 87,512 B | 3.1% |

The updated application leaves 96,352 bytes in the flash slot and 27,176 bytes for the heap before runtime allocations. Relative to `96c289e`, total Tracker flash fell 25.1% and static RAM fell 12.4%.

The dedicated total counts linked instructions by source line in the magnetic driver, calibration and solver files. This includes shared accelerometer fit code in those files. Constants, library routines and magnetic branches in shared IMU, sensor, VQF, console and radio files fall outside that measure. Link-time optimization can change line attribution.

As a broader estimate, a local size experiment disabled the magnetic features on BL702S and replaced the shared solver with opaque stubs to keep the accelerometer callers linked. This yielded a 228,704-byte reference image. The difference from this common reference fell from 60,864 to 35,392 bytes, about 41.9%. This includes integration and linker effects. The reference image is for accounting only and cannot calibrate a device.

### Calibration changes

- A fixed trace eliminates the undetermined scale of the ellipsoid. The fitter accumulates nine parameters in double precision, solves with Cholesky and computes the symmetric correction with a 3×3 Jacobi decomposition. The symmetric square root preserves sensor axes. The solver uses no heap.
- Automatic and manual calibration share one 256-entry ring. Each entry stores three signed readings at 8,192 counts per gauss and a 16-bit remaining lifetime. A 32-bit clock advances the lifetime. Expired samples cannot reappear on a 16-bit wrap. Readings outside ±32,767 counts are excluded from training. Live fusion and independent validation still receive full-precision readings.
- Six passes refine a 0.5 G target. The solver normalizes by the RMS spread of the readings. A cold start uses a broad band around the mean radius. Geman–McClure weights suppress large residuals from the first fit onward. Later passes limit the influence of sparse directions and allow for greater relative noise in weak fields.
- Each fit requires a Cholesky pivot spread of at most 80. Final scoring includes all training samples, even those given zero weight. At least 85% must fall within 6% of the target, covering at least 10 of 24 directional cells. The RMS radial error must stay within 8% after clipping individual errors at 18%.
- Manual collection now requires a magnetic change of at least 0.04 G. Rotation around the field alone adds no new information. Manual calibration waits for all 256 readings and retries after every 64 replacements. Automatic calibration may propose a model at 192 readings and retains independent validation, probation and rollback. Both paths reject matrices that would fail the stored-model check.
- Full accelerometer calibration uses the same solver with its original mean-radius target. Six to eight complete poses on timeout constrain cross-axis terms to zero because there are fewer than nine independent orientations. Singular data leaves the previous calibration intact. The calibration task retains its original stack reservation pending hardware measurements.

### Reproduction

Run from the repository root with the RISC-V tools on PATH. The replay
exercises the current solver. For a comparison, pass a local Git revision
containing the previous solver as the replay's first argument.

```sh
uv run --offline --no-project --python 3.12 python -I firmware/tests/mag_replay.py
gmake -C firmware/tracker CHIP=bl702 BOARD=bl702dk ZC_BOARD=bl702s BUILD_DIR=build_mag_bl702s
uv run --offline --no-project --python 3.12 python -I firmware/tests/mag_footprint.py \
  firmware/tracker/build_mag_bl702s/build_out/dangofbt_tracker_bl702.elf
```

Each row averages angular RMS error across 32 synthetic rotations with 256 training samples and 511 independent evaluation directions per rotation. Every fit succeeded. The comparison uses float history for the previous solver and packed history for the replacement.

| Input | Previous | Replacement |
| --- | ---: | ---: |
| Ideal ellipsoid | <0.00001° | 0.00104° |
| 0.002 G sinusoidal noise | 0.01495° | 0.00725° |
| Noise and 16 disturbed readings | 0.21252° | 0.01940° |
| Same disturbances with a larger hard-iron bias | 0.21252° | 0.01967° |

### Noise and interference

The time-ordered replay varies tumbling speed and orientation density across 64 seeds per scenario. Each axis includes Gaussian noise (σ = 0.006 G by default) and correlated drift (0.94 times the previous drift plus Gaussian noise with σ = 0.001 G). Both solvers see the same input quantized to 1/16,384 G before storage. The baseline stores floats and the replacement uses Q13. These stress levels are synthetic. There was no recorded raw sensor trace available for this comparison.

The table uses a full 256-sample window. The errors below are the mean and worst angular RMS over **accepted fits only**, measured on 511 independent clean directions per fit. The default field strength is 0.5 G. The burst offsets 20 consecutive readings by (0.29, −0.22, 0.21) G. The field step adds (0.19, −0.14, 0.09) G halfway through collection.

| Scenario | Previous accepted | Previous mean / worst | New accepted | New mean / worst |
| --- | ---: | ---: | ---: | ---: |
| Noise and drift | 64/64 | 0.3284° / 0.5694° | 64/64 | 0.3079° / 0.5223° |
| Interference burst | 57/64 | 1.2290° / 10.1058° | 64/64 | 0.3278° / 0.6140° |
| Higher noise (σ = 0.012 G) | 64/64 | 0.5047° / 1.0490° | 64/64 | 0.4880° / 1.0318° |
| Weak field (0.24 G) | 64/64 | 0.6861° / 1.1613° | 64/64 | 0.6406° / 1.0908° |
| Field step | 1/64 | 12.8843° / 12.8843° | 0/64 | — |
| Shallow arc | 0/64 | — | 0/64 | — |
| Stationary | 0/64 | — | 0/64 | — |
| Severe noise (σ = 0.055 G) | 0/64 | — | 0/64 | — |

Shorter captures warrant caution. At 192 samples the mean error fell for the four useful scenarios, but the worst ordinary noise run rose from 0.6305° to 0.6640° and the worst higher-noise run rose from 1.1306° to 1.3757°. With a 20-sample burst, 64/64 new fits succeeded with mean error 0.4140°, compared with 49/64 previous fits averaging 3.3531°.

The extended burst test repeats 1,024 additional trajectories with the same first 192 readings in each pair. The early solver accepted 1,023 proposals, including 13 above 2° and a worst error of 5.5714°. With another 64 readings, all 1,024 fits succeeded and the worst error was 0.9816°. This is why manual calibration now waits for a full window.

These acceptance counts are for the solver. Automatic calibration also checks fresh readings before saving. A separate host exercise of the online state machine restored the previous model in 20/20 trials with sustained 1 G interference during probation, with no persistent writes. In one trial the first disturbed reading had plausible magnitude and rollback took a second sample.

The host checks also cover cancellation, singular data, unchanged output on failure, sample expiry and accelerometer captures. Production and diagnostics builds passed. The simulated RAM OTA test matched the UF2 payload to the binary, and the 24,000-sample VQF core replay remained byte-identical. These synthetic results measure calibrated field direction. Physical heading error, fitting time on the BL702S and live stack margin remain unmeasured for this revision.
