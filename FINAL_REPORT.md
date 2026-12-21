# ADS-B Signal Recovery and Aircraft Tracking

**IE 421, Fall 2026 — Group 09**

University of Illinois Urbana-Champaign, advised by Prof. David Lariviere

## Abstract

Aircraft broadcast their position, velocity and identity over radio using [Automatic Dependent Surveillance–Broadcast (ADS-B)](https://www.faa.gov/air_traffic/technology/equipadsb/capabilities/ins_outs). A missed message can leave a track without a fresh position. How much information can a receiver recover from the original radio samples, and how can it tell whether a recovered message is correct?

The project combines a C++20 receiver, a multi-aircraft waveform generator and a dashboard for live and recorded traffic. The receiver can repair uncertain bits. Offline tools subtract decoded signals to expose weaker ones and combine samples from two antennas.

In a 12-second simulation, subtracting decoded signals raised recovery from 277 to 351 of 1,080 overlapping ADS-B messages (**25.6% to 32.5%**). Each match required the transmitted bits and arrival time to agree. In a two-helicopter replay, combining antenna signals added 27 position reports beyond the separate C++ decodes. A separate replay of the tracking engine resolved all 27 into position fixes. The 27 reports split 20 of 303 gaps between reports. The longest gap on each track stayed the same.

## 1. Introduction

The Fall 2025 [flight tracker](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/FALL2025_README.md) read decoded text reports, stored them in PostgreSQL and polled the database to update a map. The map could show the last reported position. Without the radio samples, we could not examine the signal behind a missed report.

The new receiver starts with the waveform. Replaying the same samples through two decoders makes it possible to trace a disagreement back to the pulses that carried the message and test a change before using it on live traffic.

Aircraft trackers and market data systems both maintain state from a stream of updates. A new bid tells us little about the age of the last ask. Similarly, a velocity report can arrive while the last aircraft position is already stale. In both systems, checking the time of each field helps prevent a late update from replacing a newer observation. The receiver tests therefore measured processing delay, checked how tracks handled out-of-order reports and counted the gaps between successive position reports.

## 2. System design

### 2.1 Radio and sample format

The [project setup notes](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/SETUP.md#L54-L64) list a [HamGeek Pluto+](https://github.com/ryan-air/IE421-G19-ADSB/pull/53) software-defined radio for the [1090 MHz ADS-B recordings](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/README.md#L757-L765). The listed configuration pairs an **AD936x** transceiver with a Zynq-7020 system on a chip (XC7Z020). The notes do not specify the exact AD936x model.

The [**XC7Z020**](https://docs.amd.com/api/khub/documents/juMnxca71Tf2gfjmNyjM8A/content#page=2) integrates two Arm Cortex-A9 cores and [programmable logic](https://docs.amd.com/api/khub/documents/juMnxca71Tf2gfjmNyjM8A/content#page=3) on one chip. The project’s decoder and beamforming tools ran on host computers using the [capture files](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#L748-L762) supplied by the project advisor. In those files, each complex sample has an [in-phase component (I) and a quadrature component (Q)](https://www.analog.com/en/products/ad9361.html). Together they represent the amplitude and phase of the received signal.

The [December 14 recording](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#L1-L24) contains two channels from the Pluto+, RX1 and RX2, and a third stream from a separate RTL-SDR. The files came without format metadata. The [sample values and receiver conventions](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/include/adsb/demod/demod.hpp#L60-L73) supported reading each Pluto+ stream as signed 12-bit I and Q values in 16-bit words (SC16Q11) and the RTL-SDR stream as unsigned 8-bit I and Q values (CU8). Shared messages supported a nominal rate of 2.4 million complex samples per second per stream.

RX1 and RX2 [shared a sample clock](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#L1007-L1012). Matching [7,110 messages](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#L20-L26) on both channels gave a median delay of zero samples. Coherent combining still required a phase estimate. The RTL-SDR ran on its own clock, so comparisons also accounted for its offset and drift.

### 2.2 From a radio pulse to a track update

The study focuses on [1090 MHz extended squitter messages in downlink format 17](https://mode-s.org/1090mhz/content/ads-b/1-basics.html) (DF17). Each starts with an 8 µs preamble followed by 112 one-microsecond bits. In [pulse-position modulation](https://mode-s.org/1090mhz/content/introduction.html), a pulse in the first half of a bit represents one, and a pulse in the second half represents zero. At 2.4 million samples per second, a half-bit spans just **1.2 samples**. The [demodulator](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/src/demod/demod.cpp) checks for the four preamble pulses before trying five fractional start times. It weights each sample by its overlap with the two halves of a bit. If those decisions fail the frame check, a two-state Viterbi detector considers adjacent bits together because a single sample can straddle a bit boundary.

The aircraft address identifies the track. The message type tells the [decoder](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/src/modes/decoder.cpp) whether to read identification, position or velocity. Airborne positions use [Compact Position Reporting](https://mode-s.org/1090mhz/content/ads-b/3-airborne-position.html) (CPR). The [track engine](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/include/adsb/state/track_engine.hpp) resolves a position from one recent even report and one recent odd report, or from one report and a nearby reference position. The engine checks [timestamps separately](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/include/adsb/state/track_engine.hpp#L564-L603) for position, ground speed, direction and vertical rate. A delayed report can supply a missing speed without replacing a more recent direction.

The C++20 pipeline accepts complex samples or timestamped frames in Beast format. Sample input passes through the demodulator first. Both paths feed the same decoder and track engine. The publisher sends [sequenced User Datagram Protocol (UDP) updates](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/protocol/feed_spec.md). If a sequence number is missing, a subscriber can request a retransmission or reload a snapshot of current tracks.

A [Node.js gateway](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/gateway/README.md) forwards updates over WebSockets to the [Cesium dashboard](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/group05/README.md). Replay follows recorded event times and can run at different speeds. The map hides an airborne marker once more than [15 seconds of feed event time](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/gateway/README.md#L45-L47) have passed since its last fix. A fresh fix restores the marker. Ground tracks remain eligible. In the helicopter replay, viewers can compare the reports received on either antenna with those recovered by combining the two signals. The dashboard displays results computed offline.

![Receiver and dashboard data flow](final-report-figures/figure-1.png)

*Figure 1. From samples to the dashboard. Live or replayed IQ passes through the demodulator. Recorded frames enter at the decoder. Both paths update the same track state and publish changes through the gateway.*

[Group 24](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_24#credits)’s close-approach monitor uses Group 09’s decoder and reader for Beast, a binary format for timestamped aircraft messages. In a [ten-second replay of 20 simulated aircraft](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#replay-and-iq-into-group-24-postgresql), all 772 recorded frames survived export to Beast in order. The converter rejected five checksum failures and five replies with unconfirmed addresses. The remaining 762 retained their payloads, order and receiver ticks through the PostgreSQL load. The converter derived event times from a supplied start time and Beast timestamps expressed in 12 million ticks per second. PostgreSQL retained those times to microsecond precision.

### 2.3 Message recovery

Each recovery method ran on the same samples as its baseline. Table 1 describes what changed and how the output was checked.

*Table 1. Recovery methods and validation checks.*

| Method | Approach | Validation check |
| :---- | :---- | :---- |
| [Weak-bit repair](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/include/adsb/demod/bit_posterior.hpp) | Try one flip among the eight least certain bits. A recent clean callsign can change their ranking. For airborne positions, a clean track can justify testing one or two flips among the 16 least certain bits. | A repaired DF17 must pass the cyclic redundancy check (CRC) and match a known aircraft. Repairs cannot refresh the reference used to justify later repairs. |
| [Successive interference cancellation](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/tools/adsb_sic.cpp) (SIC) | Offline, estimate each eligible reply’s carrier frequency, rebuild its pulse train and fit a five-tap complex filter. Subtract successful fits, decode the residual and discard duplicates. | Compare with the same decoder on the original samples. Verify each additional payload and arrival time against simulation truth or look for a matching observation on another channel. |
| [Two-channel beamforming](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/scripts/coherent_iq.py) | Normalize each channel by its noise level, rotate RX2 to align its phase with RX1 and add the samples. Try equal weights and 4:1 or 16:1 in either direction. | Retain both channels’ separate decodes. Count each added transmission once across weights using its payload and arrival time. Compare with magnitude combining, which discards phase. |

![Independent decoding and two-channel beamforming](final-report-figures/figure-2.png)

*Figure 2. Two ways to use RX1 and RX2. Merging the separate decodes gives the baseline. The offline beam aligns and combines the complex samples before decoding. Only additional messages survive the duplicate check against the baseline.*

### 2.4 Multi-aircraft signal generator

The C++ tool [adsb-iqsynth](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#synthetic-iq-generator) and a separate [MATLAB waveform generator](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/matlab/WAVEFORM_GENERATOR.md) synthesize complex in-phase and quadrature (IQ) samples for 1090 MHz ADS-B signals. Both accept a seeded fleet or an explicit transmission schedule. The controls set aircraft positions, altitudes and velocities and allow messages to overlap. Each generator converts the message bits to pulses and sums the complex waveforms arriving at the receiver.

The propagation model accounts for path loss, Doppler shifts from aircraft motion, ground and fixed reflections, terrain and the radio horizon. Adjustable transmitter frequency offset and drift, receiver noise, clock error, DC offset and IQ imbalance make it possible to test weak or distorted signals.

The [IQ Workbench](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/iq-gui/USER_GUIDE.md) runs either generator. Each writes a [Signal Metadata Format (SigMF)](https://github.com/sigmf/SigMF) recording with the expected payload, arrival time, signal strength and overlap flag for each rendered transmission. A shared schedule makes the inputs comparable even though the generators build different random fleets from a seed. In a [nine-message test](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/iq-gui/GENERATOR_COMPARISON.md#fixed-schedule) with four aircraft, the generators agreed on which messages overlapped. The C++ decoder matched six DF17 messages from each recording with no unmatched DF17 output.

![IQ Workbench waveform and ground truth](final-report-figures/figure-3.png)

*Figure 3. The IQ Workbench sends the simulated waveform to the receiver and the SigMF annotations for rendered transmissions to the scorer. The scorer checks decoded bits and arrival times against the messages rendered in the waveform.*

## 3. Experimental design and validation

For each transmission [rendered in the simulated waveform](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/src/sim/iq.cpp#L710-L747), the generator records the payload and expected arrival time. A radio recording contains only the signal that reached the receiver. That difference determines what each comparison can establish.

**Simulation.** Each run started with empty receiver state and the same samples. A DF17 message counted as overlapping if its waveform shared time with another rendered transmission of any format. A match required all 112 bits to agree within four samples (±1.67 µs) of the expected arrival. Each transmission could match once. The scorer counted unmatched outputs and any baseline matches lost. The [first pass of cancellation](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#what-changed-between-runs) reproduced the default decoder’s output byte for byte.

**Recorded traffic.** The C++ receiver, readsb and the MATLAB decoder can disagree on the same samples. Agreement checks how two implementations interpret a waveform. A clean decode on the separate RTL-SDR provides a second observation. For the December 14 comparisons, matching shared payloads estimated clock offset and drift. The test used other shared payloads to check the alignment and allowed ±10 µs for an RTL-SDR match. An unmatched candidate remains unresolved.

To isolate decoding from signal detection, we also supplied [437 recorded RX1 frames](https://github.com/ryan-air/IE421-G19-ADSB/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/crosscheck/README.md) to the C++ decoder and pyModeS 3.7.0. They agreed on every field both returned. Both assigned positions to 175 airborne frames. pyModeS assigned positions to three more.

**Counting rule.** A clean decode uses no bit repair. The helicopter baseline includes every clean C++ DF17 message from either Pluto+ channel. [Identical payloads](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/DEMO_EVIDENCE.md#L104-L116) within 20 Beast timestamp ticks (1.67 µs) count once. A beam candidate must be absent from both channel streams and all earlier additions within ±200 µs. The wider interval rejects duplicates whose estimated arrival times shifted during combining. Section 4.1 gives the additional MATLAB checks.

**Reproducibility.** At revision a4e4bbc, follow the [setup guide](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/SETUP.md) and build the three Release tools listed in the [decoder comparison](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#reproduction). Run python3 core/bench/recovery\_comparison.py core/build/recovery/tools --synthetic from the project root. The [dashboard](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/group05/README.md#launch) and [IQ Workbench](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/iq-gui/README.md) run without a radio. The saved helicopter counts can be checked from the public files. Repeating the [recorded experiments](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md) from samples requires the original files and the [checksums](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#input-checksums) in the capture notes.

## 4. Results

### 4.1 What the second antenna contributed

The three experiments in Table 2 use different recordings and baselines. The first measures agreement with readsb. The next two ask what a second antenna contributes when the receiver merges decoded messages or combines the samples before decoding.

*Table 2. Receiver agreement and two ways of using a second antenna.*

| Experiment | Baseline | Result |
| :---- | :---- | :---- |
| [Nov 30 — One channel](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#november-30-real-iq-results) | readsb decoded 78,113 DF17 messages in 13.5 minutes. | C++ matched **76,877 (98.42%)** by exact payload within four samples after clock alignment. Across all Mode S formats the match rate was 95.82%. This measures agreement with readsb. |
| [Dec 9 — Two channels decoded separately](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC09_BATCH.md#what-each-receiver-contributed) | RX1 decoded 482,471 clean DF17 messages in 43 min 24 s. | RX2 contributed 127,890 more after removing duplicates. Together they yielded **610,361 (+26.5%)** from 544 aircraft addresses. |
| [Dec 14 — Two channels combined before decoding](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#geometry-steering-in-the-69-skipped-helicopter-windows) | Decoding each channel separately and merging duplicates yielded 745 distinct DF17 messages from two helicopters during seconds 24–288. | The dashboard shows 807 messages (+8.3%). Its 62 additions include 27 position, 28 velocity and 7 other messages. Applying the same single-channel exclusion at both stages gives 806 (+8.2%). |

On November 30, disabling weak-bit repair reduced the C++ matches from 76,877 to 75,750 of readsb’s 78,113 DF17 messages. Both decoders read the same samples. With the default C++ settings, 321,722 frames matched across all Mode S formats, [39,632](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#november-30-real-iq-results) appeared only in the C++ output and 14,046 only in readsb. These counts measure agreement with readsb. Because either decoder can miss a transmission, we could not classify the unmatched frames as errors from this comparison alone.

On December 9 the receiver started afresh on each of 25 consecutive file pairs from one session. RX1 supplied 482,471 clean messages and RX2 supplied 324,357. Removing 196,467 shared messages left 610,361 distinct DF17 messages. The net gain over RX1 was 127,890 (26.5%). Section 4.3 counts both copies when testing each channel for lost messages.

Each helicopter contributed 44 six-second windows on December 14. [Earlier replies](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/track_phase.py) supported phase estimates in 19 of the 88 windows. An equally weighted beam added 15 messages but missed 64 that the channels had decoded separately. Trying unequal weights recovered those 64 and added five more. The receiver retained the original channel decodes throughout.

In the remaining 69 windows, the [December 9 antenna fit](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/RECORDINGS.md#which-lab-antenna-was-rx1) and recent positions [predicted the phase difference](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/recover_geometry.py) for 145 of 414 aircraft-seconds. [Steering covered](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#L163-L172) all of 17 windows, part of 13 and none of 39. It added 42 messages across 19 windows.

The [dashboard replay](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/group05/README.md#helicopter-demo-script) combines two counting rules. In the 19 windows with earlier phase evidence, MATLAB reproduced all 20 additions on the beam and also decoded one on RX2 alone. The geometry search found 51 candidates. MATLAB reproduced 49 on the beam, then excluded seven it could also decode on a single channel. The dashboard therefore shows 20 + 42 \= 62 additions, bringing 745 messages to 807. Applying the single-channel exclusion to both stages leaves 19 + 42 \= **61 additions**, or **806 messages (+8.2%)**. The [saved counts](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/DEMO_EVIDENCE.md#how-the-helicopter-counts-were-checked) allow both totals to be checked.

### 4.2 Recovering overlapping transmissions

The [C++ generator](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/iq-gui/GENERATOR_COMPARISON.md) simulated 150 aircraft for 12 seconds using [seed 20261219](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#L28-L45), a 13 dB noise figure and 2.4 million complex samples per second. It stored each I and Q value as a signed 16-bit integer. Of 10,209 scheduled transmissions, 9,514 passed the [−15 dB cutoff](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/iq-gui/GENERATOR_COMPARISON.md#L24-L35) on the strongest path and entered the waveform. Of those, 6,815 were DF17 messages from 140 aircraft addresses. Two separate tests started from the default decoder. One widened the search for damaged position messages using a Kalman filter. The other applied successive interference cancellation (SIC).

*Table 3. Exact payload matches within ±1.67 µs of the expected arrival for 6,815 simulated DF17 messages. Kalman repair and SIC each start from the default decoder. No configuration lost a match from its comparison baseline.*

| Decoder configuration | Exact matches | Unmatched outputs |
| :---- | ----: | ----: |
| Clean | 4,463 | 0 |
| Bounded weak-bit search | 4,686 | 0 |
| Default, including clean-track position checks | 4,723 | 0 |
| Default plus experimental Kalman repair | 4,728 | 0 |
| Default plus SIC | **4,797** | **0** |

Kalman repair added five position messages. SIC added 74 matches and lost none of the default matches. Among the 1,080 overlapping messages, recovery rose from **277 to 351** (25.6% to 32.5%). Both the default and SIC runs recovered the same 4,446 of 5,735 isolated messages. Across all 6,815 DF17 messages, the gain was 1.09 percentage points, from 69.30% to 70.39%. Both runs detected the same 125 aircraft addresses. In this trial, cancellation filled gaps in the message stream for aircraft the receiver had already detected.

![Overlapping message recovery with and without SIC](final-report-figures/figure-4.png)

*Figure 4. [Default decoding and SIC](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#truth-scored-test) by simulated direct-path signal-to-noise ratio (SNR). Among overlapping DF17 messages below 15 dB, matches rose from 53 to 99 of 594 (+46). At or above 15 dB they rose from 224 to 252 of 486 (+28). Neither isolated group changed.*

In a separate [December 14 test](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#december-14-replay) from second 120 up to second 288, SIC raised the RX1 DF17 count from 19,567 to 19,689 and the RX2 count from 15,801 to 15,891. Both runs retained all default DF17 messages. Of the 122 RX1 additions, the other channel corroborated nine and the RTL-SDR alone corroborated one more. For the 90 RX2 additions, the corresponding counts were 11 and one. That leaves **112 and 78 unresolved**, respectively.

A separate calibration test compared three 30-second simulations with three December 9 excerpts. After [tuning the carrier offsets](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/README.md#transponder-frequency-study-readme_updatesmd-225), the [median decoded DF17 rate](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC09_BATCH.md#traffic-and-carrier-measurements) was 480 messages per second in simulation, compared with 196.3 on RX1 and 146.3 on RX2. The median decoded rate for short DF0 replies was zero in simulation and over 240 per second on each recorded channel. A different traffic mix changes which messages overlap, so the 12-second result cannot predict the gain on a new flight.

### 4.3 A repair that made the receiver miss messages

The repair search tries the least certain bits first. In a [unit test](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/DEMO_EVIDENCE.md#probabilistic-bit-estimation), example pulse values gave a 40.1% probability of a one. Treating the previous clean callsign bit as a one and assuming a 95% chance of repetition raised the estimate to 92.7%. That estimate changes the search order. The candidate still has to pass the checksum and address checks.

The callsign prior applies only when the receiver has a clean identification report from the same address and type code within the preceding 30 seconds.

On the December 9 recordings, the original bounded weak-bit search increased the total number of decodes but lost nine clean DF17 messages. In [one trace](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/results/dec09-batch/causes.csv), a second transmission began 33.667 µs into a 64 µs reply. After repairing the first reply, the decoder resumed searching at about 48 µs. It had skipped the start of the next message by 34 samples.

The revised search checks the last 32 µs of a weak-bit repair for another start, twice the previous interval. Only full checksum matches qualify in the extra interval. [Across all 50 channel files](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC09_BATCH.md#why-bounded-repair-skipped-nine-clean-replies), the revised bounded search recovered the nine missing messages and retained all 806,828 clean DF17 detections. A higher total could have concealed all nine losses. We therefore check whether the revised receiver retains each original clean detection as well as counting the additional messages it recovers.

### 4.4 Forecast accuracy and receiver processing time

* **Prediction.** For [1,350 forecasts](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/results/kalman-forecast-pilots/turn-default/README.md#accuracy-and-calibration) on November 30 and December 8, both predictors saw only reports preceding the cutoff. The reference was a decoded position within 0.25 s of the six-second target. A [filter for straight flight and left and right turns](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/gateway/src/turn_forecast.mjs) supplied 966 forecasts. The gateway’s constant-velocity predictor supplied the remaining 384. Compared with constant velocity alone, the 95th percentile of horizontal error fell from 90.95 m to 71.22 m. Across the 966 forecasts made by the turn-aware filter, its nominal 95% radius contained the reference position in 98.65% of cases. On December 8, however, the filter’s nominal 95% radius covered only 18 of 23 forecasts for which it ran during course changes of at least 0.8°/s. Both December receivers could observe the same flights, so some observations may be correlated. The dashboard uses a [separate adaptive model](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/group05/README.md#kalman-forecast-comparison).  
* **Camera check.** On December 14, three aircraft established the camera orientation. N4174L was excluded from that fit. Its projected position fell within ten pixels of a moving light in [100 of 104 eligible frames](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/SKYLINE.md#camera-fit-and-candidate-checks). With the camera orientation fixed, shifting the radio time by +0.789 s raised the median separation from 5.33 pixels to 28.21 pixels across 104 eligible frames. The light was selected during inspection of this clip. Its motion supports the association but cannot identify the aircraft or verify a payload.  
* **Latency.** The benchmark used an M2 laptop to replay the [first 120 seconds of the November 30 RX2 recording](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/REPRODUCING.md#iq-into-the-live-pipeline) in 4,096-sample blocks (1.71 ms), with UDP batching disabled. [For each forwarded frame](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/tools/adsb_live.cpp#L773-L791), timing began at the estimated arrival of its last sample and ended after track processing. When a frame triggered an update, this included submitting the UDP packet to the operating system. Across three runs, the median of the run medians was 1.09 ms and the median of the 99th percentiles was 1.98 ms. With larger input blocks, a frame can wait longer for the rest of its block to arrive. At 6.8 ms per block, the median delay rose to 4.56 ms and the 99th percentile to 8.40 ms. These measurements exclude radio acquisition, network delivery and browser rendering. One run stalled for 50 ms and dropped 24 of 70,313 input blocks. Separate [Linux tests](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/results/2026-12-20-xeon.md) measured throughput.

## 5. Discussion and limitations

### 5.1 Did the extra messages shorten the gaps between positions?

Combining the samples added 62 messages to the December 14 helicopter replay. Of those, 27 carried airborne positions, 28 carried velocity and seven carried other information. Position reports rose from 305 to 332, but the additions fell into just 20 of the 303 original gaps (6.6%). Several arrived close together.

For each helicopter, the analysis sorted position reports by their [radio timestamps](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/DEMO_EVIDENCE.md#how-the-helicopter-counts-were-checked). A gap ran from one original report to the next, excluding time before the first and after the last. One or more recovered reports inside that interval counted as one split. Applying the stricter rule in Section 4.1 leaves 26 extra reports in 19 gaps. **Neither rule shortened the longest gap on either track.**

*Table 4. Airborne position reports in the dashboard replay from second 24 up to, but excluding, second 288. A split counts once per original gap. The longest interval on each track was unchanged.*

| Helicopter | Original reports | With recovery | Gaps split | Longest gap |
| :---- | :---: | :---: | :---: | :---: |
| N4174L | 202 | 213 | 9 of 201 | 42.79 s |
| N145MC | 103 | 119 | 11 of 102 | 61.44 s |

A separate replay started the C++ track engine with empty state at second 24. The 305 original position reports yielded 303 fixes. With the recovered messages included, all 303 fixes stayed unchanged and each of the 27 additional position reports yielded a fix from an even and odd CPR pair. The total rose to 330 fixes. This 8.9% increase measures how often the tracker resolved a position. Without an independent reference for the helicopters’ locations, we could not measure the spatial error of those fixes.

During the longest position gaps, N4174L still supplied five velocity reports and N145MC supplied two. Updating the age of the entire track on each reply would have made an old position appear current. The tracker keeps separate timestamps for position and motion.

On N4174L, [two recovered reports](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#L169-L175) split a 1.336-second gap into three intervals. The longest lasted 0.482 seconds. On N145MC, four recovered reports arrived near the start of a 21.03-second gap. After the fourth, the wait for the next position was still 17.03 seconds.

![Four additional reports within a 21.03-second gap](final-report-figures/figure-5.png)

*Figure 5. A 21.03 s gap on N145MC. Circles mark the original position reports and diamonds mark the four additions. Steering stopped at second 177 because the last original fix was too old. The final diamond still precedes the next circle by 17.03 s.*

[Geometry steering](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#steering-and-checks) checked once per second for a fix from the original channels no more than five seconds old. Excluding recovered reports prevented a potentially incorrect recovery from steering the next search. At second 177, the search stopped even though a recovered report was less than two seconds old.

### 5.2 How much did the phase estimate help?

In the archived geometry experiment, [rotating RX2 by an additional 180°](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md#steering-and-checks) kept the same five weights and the same steering windows. The predicted phase added 42 messages and the reversed phase added 27. **Only one message appeared in both sets.**

N145MC accounted for the entire net gain. The predicted phase recovered 33 messages against 16 on that track. On N4174L the reversed phase did better, 11 to 9. Combining magnitudes without phase also recovered nine of the 42. The result depends on the aircraft and on which control is used. A stronger test would compare the prediction with several fixed angles while keeping the number of decoding passes equal.

We found a timing error in the archived [steering analysis](https://github.com/ryan-air/IE421-G19-ADSB/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/track_pass.py). The script added the time of the first message to timestamps that already included it, shifting the saved fixes about 6.28 ms late. The phase comparison above uses the archived estimates. The gap analysis uses the original radio timestamps and is unaffected by that offset.

Parts of the December 14 recording guided receiver development. A new recording with the settings fixed in advance would test how well the results carry over to other flights.

### 5.3 What can the recordings verify?

All 74 simulated DF17 additions from cancellation matched the scheduled bits and arrival times. They came from 52 aircraft already present in the default output. Of those messages, 34 carried position, 39 carried velocity and one carried identification.

For the December 14 cancellation trial, nine of the [122 RX1 additions](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/core/bench/RECOVERY_COMPARISON.md#december-14-replay) also appeared on RX2. Those matches support the RX1 decoding, but a feed merging both channels already had them. Only one further addition had support from the separate RTL-SDR. The other 112 could include both errors and genuine transmissions missed by the reference receivers.

For the helicopter replay, we excluded both helicopters when aligning the independent RTL-SDR clock with the Pluto+ clock. Of 1,024 other messages reserved to check alignment, 1,020 matched within 10 µs. The RTL-SDR corroborated [six of the 42 geometry additions](https://github.com/ryan-air/IE421-G19-ADSB/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/coherent/DEC14.md), including four position reports.

The lower forecast error in Section 4.4 came from changing the predictor on November 30 and December 8 recordings. The effect of message recovery on forecast accuracy remains open. Isolating it requires the same predictor and flights, with only the input reports changing.

## 6. Conclusions and future work

Interference cancellation recovered 74 additional simulated DF17 messages, all overlapping, without losing a baseline match. On December 9, merging two independently decoded channels added 26.5% more clean DF17 messages than RX1 alone. On December 14, combining the waveforms yielded helicopter messages absent from both single-channel C++ outputs. MATLAB also decoded one of the 62 additions on RX2 alone.

The helicopter replay shows why message counts alone are insufficient. Recovery shortened some intervals between positions, yet the longest gap on each track remained unchanged. The same issue arises in market data feeds. Frequent updates to one field can mask stale information in another.

For the next recording, we would freeze the decoder settings, antenna calibration and predictor in advance. We would replay each flight with RX1 alone, the two-channel union and the union with recovered messages. At fixed times we would measure position age and forecast availability for each feed, then score forecasts available from all three against the same withheld fixes six seconds later. We would also record the longest position gap, any lost baseline messages and which recoveries a separate radio could corroborate.

**Project credits.** The project builds on the [Fall 2025 tracker](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/FALL2025_README.md) by Saksham Gupta and Apoorv Sagar Pitta. The dashboard adapts the [Spring 2025 Group 05 renderer](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/group05/README.md#existing-work-reused). The [project repository](https://github.com/ryan-air/IE421-G19-ADSB) includes the [original report](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/PROJECT_REPORT.md), [baseline measurements](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/bench/results/legacy-baseline/README.md), [attribution notices](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/NOTICE) and [license](https://github.com/uiuc-ie421-hft-tech-fall-2026/group_09/blob/a4e4bbc6b7402c755a5b3cb268ff03b7702906b2/LICENSE).

## 7. Team contributions and contact

Aniket Shandilya connected the dashboard to recorded traffic, evaluated coherent diversity and developed the export used in the Group 24 tests. Daniel Siegal worked on track freshness, position references and comparisons of decoded aircraft state. Philip Westling developed the IQ Workbench interface and evaluated recorded signal recovery, antenna geometry and system performance. Ryan Santosh implemented offline interference cancellation and contributed to simulator calibration, tracking and gateway prediction.

| Team member | GitHub profile | Email |
| :---- | :---- | :---- |
| Aniket Shandilya | [S-Anikett](https://github.com/S-Anikett) |  |
| Daniel Siegal | [dsiegal11](https://github.com/dsiegal11) | dsiegal11@gmail.com |
| Philip Westling | [philipwestling](https://github.com/philipwestling) | philip@westling.biz |
| Ryan Santosh | [ryan-air](https://github.com/ryan-air) |  |
