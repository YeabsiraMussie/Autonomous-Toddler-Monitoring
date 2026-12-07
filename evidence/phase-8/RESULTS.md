# Phase 8 development results

The [development criteria](PROTOCOL.md) preceded the held-out synthetic WAV evaluation. [Summary JSON](summary.json) links the run-level values to raw event data. [Attempt inventory](attempts.txt) includes the invalid and failed runs. [Build record](build.txt) and [environment](environment.txt) document ROS workspace and offline VM setup.

## Acceptance

| Check | Result | Assessment |
|---|---|---|
| Valid nonempty synthesizer output | All 9 started requests in the decision trial generated WAVs in 56–91 ms. There were 7 scheduled completions, one priority interruption, and one intentional cancellation. | Passed WAV validation. |
| Idle audio starts within 500 ms | Eight unqueued starts took 59–107 ms from request. A queued caregiver response waited 3.354 s during warning playback. | Passed for the clocked-file test. Audible output remains unverified. |
| Higher priority interrupts within 250 ms | Critical hazard interrupted the active rhyme in 8.5 ms in the software trial and 16.9 ms in the final Vosk virtual run. | Passed clocked playback tests. |
| Correct decisions and queue behavior | Ten decision assertions covered a file-based greeting, unknown input, stale and weak confidence rejection, quiet, Stop, Repeat, and speech gating. Three queue tests passed. A fresh hazard refresh retained its caregiver event with no duplicate warning. | Passed covered fixtures. Broader scenario coverage remains limited. |
| Caregiver reporting survives audio failure | First notifications from the direct decision fixture arrived in 0.5–3.1 ms. Missing synthesis and forced invalid ALSA returned separate outcomes after caregiver publication. | Passed local ROS publication. No caregiver delivery or acknowledgement test. |
| Clean synthetic command accuracy ≥80% | PocketSphinx 9/18 clean. Vosk 16/18 clean. Across all 24 clips, including altered-rate plus noise cases, PocketSphinx 9/24 and Vosk 21/24. | PocketSphinx missed the target. Vosk passed this small synthetic test. |
| Unrelated synthetic rejection ≥90% | Both rejected 16/16 in the primary set. The additional embedded-command set was rejected 24/24 by PocketSphinx and 23/24 by Vosk. Vosk accepted one unrelated phrase as Hello. Neither issued false Stop or Be quiet in these sets. | Passed sample thresholds. False activation remains possible. |
| Guard and motion isolation | No HRI graph edge authorized motion or controlled a gait. No sampled nonzero reference output at or beyond 650 ms after any of the four injected failures in the two HRI A/B pairs or the final Vosk run. | Passed isolated graph and timing checks. Physical stopping was outside scope. |
| Live microphone and audible output | ALSA found no sound card. The default player completed through PulseAudio's null sink. WAV files were checked for PCM format and nonzero signal. | Unverified on the VM. No adult or child recordings tested. |
| Jetson Nano compatibility | Ubuntu Bionic arm64 package endpoints and upstream Vosk arm64 support were checked. | Runtime and audio-device behavior on the target remain unverified. |

## Audio and recognition

The [matched synthesis WAVs and measurements](audio-examples/) give eSpeak NG generation times of 37–71 ms and Flite times of 118–130 ms over the same three messages. eSpeak NG used 16–17 ms of child-process CPU against 70–72 ms for Flite. Audible quality and intelligibility require listening tests. The [request-to-start plot](playback-start.svg) includes deliberate queue delays.

The primary set comprised four synthetic voice/rate/noise variants. PocketSphinx correctly recognized 4, 5, 0 and 0 of six commands per variant. Vosk recognized 6, 6, 5 and 4. The 12 dB noise was applied to one faster voice variant, so its result cannot isolate the effect of noise from voice and speaking rate. Warm clip-decoder median/P95 was 0.839/2.255 s for PocketSphinx and 0.054/0.084 s for Vosk. Across 40 clips their measured decode-process CPU totals were 38.47 and 1.90 s. Peak resident memory was 171,360 and 148,704 KiB respectively, with cold setup of 0.61 and 2.34 s. Vosk ROS file jobs decoded Hello in 0.96 and 1.24 s in two integration runs. These are job timings in the running ROS workload. [Decoder plot](asr-latency.svg) · [Primary clips and CSVs](synthetic-corpus/) · [Context negatives](context-negatives/) · [Full ROS Vosk trial](vosk-ros-retry/)

## Integration and resources

The status cadence measures ROS message interarrival, used as a proxy for following work. There is no independent instrumentation of decision execution time inside the Phase 7 node. CPU values use elapsed process CPU divided by wall time. Resident memory sums use per-process sample maxima and can overcount shared pages.

| Reference runs | Hazard goal cancel | Sensor-loss goal cancel | P95 status interarrival | HRI CPU and summed peak RSS |
|---|---:|---:|---:|---:|
| Two HRI-off runs | 1.1–28.5 ms | 414–493 ms | 64.7–66.7 ms | No HRI processes |
| Two HRI-on runs with PocketSphinx available | 3.0–38.9 ms | 416–427 ms | 69.5–74.2 ms | 2.0–2.2% of one CPU and 175–176 MiB |
| One HRI-on run with Vosk exercised | 6.2 ms | 417 ms | 68.9 ms | 2.25% of one CPU and 308 MiB |

The reference cases covered hazard inhibition during a goal, target loss and resumption, localization invalidation, sensor loss and combined speech/monitoring events. The Vosk reference run logged zero surveyed collision/near entries over 64 mm of virtual pose excursion. The [reference snapshot](demonstration/live-following.png) shows live RViz. The [ROS graph](integrated-vosk/ros-graph.json), [guard timings](integrated-vosk/guard-timing.csv) and [following state samples](integrated-vosk/states.csv) are from the final Vosk run. Navigation-failure and risky-action response rules are implemented and have no separately induced end-to-end failures in this capture.

Gazebo remained idle with no active source during stationary realistic-playroom samples of eight wall seconds after startup. Real-time factor was 0.879 HRI-off and 0.933 HRI-on. Each figure comes from one runtime sample, so these results cannot establish a general performance effect. A repeat of the comparison under sustained audio load is still needed. [HRI-off report](gazebo-baseline-retry/report.json) · [HRI-on report](gazebo-hri-retry/report.json)

## Incomplete and failed attempts

The first ALSA fixture had a launch-argument error. A repeat expected a failure, but ALSA completed through the null sink and the failure assertion timed out. A deliberately invalid ALSA device subsequently verified failure reporting. The initial Vosk ROS trial ran before the model was available and remained in engine outage. A verified cached model install allowed a successful repeat. Both initial Gazebo trials retained startup states in the full-window idle assertion. The corrected fixture waited for idle and then measured it over a separate window. All attempts remain in the archive.

## Phase 9 recommendation

Proceed with isolated software integration using Vosk and eSpeak NG, the recorded synthetic fixtures, and the caregiver mock. Before microphone-driven interaction, test authorized adult audio and household noise on working audio hardware, measure playback leakage and false activations, and measure speech and simulation resources under sustained load on the intended Jetson configuration. A caregiver application must independently validate receipt, deduplication and acknowledgement. Keep actual autonomous JetHexa motion disabled. Phase 3 remains incomplete, and Phase 6 blind zones and longer-route limitations still apply. No result here qualifies toddler speech recognition, physical stopping or real-world child safety.
