# ADS-B Signal Recovery and Aircraft Tracking

**IE 421 · Fall 2026 · Group 09** · University of Illinois Urbana-Champaign

**[Final report](FINAL_REPORT.md)** · [Get started](#get-started) · [Demo script](DEMO.md) · [Setup and tests](SETUP.md) · [Reproduce the experiments](REPRODUCING.md)

Aircraft broadcast their identity, position and velocity using Automatic Dependent Surveillance–Broadcast (ADS-B). When a position is missing from a flight track, we can go back to the 1090 MHz radio samples and look for a weak signal or two transmissions that overlapped.

The **C++20 receiver** turns those samples into aircraft tracks. The **dashboard** shows live flights and lets you replay recorded passes. The **simulator** generates traffic from multiple aircraft so you can check exactly which broadcasts the receiver decoded.

## Get started

Both demos run on macOS or Linux without a radio, private recordings, MATLAB or a database. Install [CMake 3.24+ and a C++20 compiler](SETUP.md#2-install-prerequisites), Python 3.9+, Node.js 22+ with npm, `curl` and `lsof`. From the repository root, run

```sh
./start.sh
```

The first launch downloads the dashboard and its dependencies and builds the C++ tools. Once the services are ready, open either demo in your browser.

| Demo | What to try |
|---|---|
| [Chicago helicopter replay](http://127.0.0.1:8001/?demo=helicopters) | [Select N4174L at 173.079 s](bench/group05/README.md#helicopter-demo-script) to see how one recovered position split a 944 ms gap into intervals of 518 ms and 426 ms. |
| [IQ Workbench](http://127.0.0.1:8765/) | With **C++ generator** selected, choose **Scheduled collisions** and click **Run scenario**. [Switch to Radio horizon](bench/iq-gui/USER_GUIDE.md#first-experiment) to see the decoder go from 6 to 7 matches out of 9 broadcasts. |

Run `./stop.sh` when finished. The [launch guide](bench/group05/README.md#launch) covers logs and refreshing an existing installation.

## Measured results

- **Recorded flights.** Decoding two antenna channels separately, the C++ receiver found 745 distinct messages from two helicopters. Combining the signals brought the dashboard replay to 807 messages, [a gain of 62 (+8.3%)](DEMO_EVIDENCE.md#how-the-helicopter-counts-were-checked). The 27 extra position reports [split 20 of 303 gaps](FINAL_REPORT.md#51-did-the-extra-messages-shorten-the-gaps-between-positions). The longest gap on each track stayed the same.
- **Simulated traffic.** In a [150-aircraft experiment](core/bench/RECOVERY_COMPARISON.md#reproduction), subtracting decoded signals exposed 74 more broadcasts. Recovery rose from [277 to 351 of 1,080 overlapping messages](FINAL_REPORT.md#42-recovering-overlapping-transmissions). Each additional match agreed with the simulated bits and arrival time.

## Explore the project

![Recorded and simulated radio samples pass through the live receiver or offline replay tools. Both paths send track updates over UDP to a Node.js gateway and Cesium dashboard.](final-report-figures/figure-1.png)

| Area | Where to start |
|---|---|
| Receiver and tracking | [C++ tools](core/README.md) · [Demodulator](core/src/demod/demod.cpp) · [Message decoder](core/src/modes/decoder.cpp) · [Track engine](core/include/adsb/state/track_engine.hpp) |
| Simulation and recovery | [IQ Workbench](bench/iq-gui/README.md) · [Two-antenna experiments](bench/coherent/README.md) · [Interference cancellation](core/tools/adsb_sic.cpp) |
| Live and replayed tracks | [UDP feed](protocol/feed_spec.md) · [WebSocket gateway](gateway/README.md) · [Dashboard](bench/group05/README.md) |
| Validation | [Demo measurements](DEMO_EVIDENCE.md) · [MATLAB comparisons](bench/matlab/README.md) · [Decoder cross-checks](bench/crosscheck/README.md) |
| Development | [Repository layout](README_UPDATES.md#16-repository-layout) · [Engineering notes](REPORT.md) · [Contributing](TEAM.md#how-to-contribute) |

## Team and credits

[Aniket Shandilya, Daniel Siegal, Philip Westling and Ryan Santosh](FINAL_REPORT.md#7-team-contributions-and-contact) · Advised by Prof. David Lariviere

The project builds on the [Fall 2025 tracker](FALL2025_README.md) by Saksham Gupta and Apoorv Sagar Pitta and adapts the [Spring 2025 Group 05 dashboard](bench/group05/README.md#existing-work-reused). See the [Apache License 2.0](LICENSE) and [attribution and reuse exceptions](NOTICE).
