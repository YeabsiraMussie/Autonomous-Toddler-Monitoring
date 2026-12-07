# Phase 8 human–robot interaction

Phase 8 adds a local ROS 1 verbal interaction subsystem. The HRI nodes observe the existing following and synthetic inhibition topics. The navigation guard and following manager continue to process inhibition independently. Speech cannot grant movement authorization or manipulate a goal lease. Phase 3 motion qualification remains incomplete.

## Architecture

```mermaid
flowchart LR
    WAV[Local PCM WAV inbox] --> ASR[Offline recognizer]
    ASR --> Speech[/Recognized speech/]
    Speech --> Manager[Intent interpreter and HRI decision manager]
    Vision[Monitoring adapter or synthetic fixture] --> Manager
    Following[Phase 7 status] --> Manager
    Hazard[Synthetic inhibition] --> Manager
    Hazard --> Guard[Existing navigation guard]
    Manager --> TTS[Bounded priority queue and offline synthesis]
    TTS --> Player[Clocked WAV or ALSA player]
    TTS --> Manager
    TTS --> Log[Local JSONL recorder]
    Manager --> Events[Structured caregiver updates]
    Events --> Log
```

```mermaid
flowchart TD
    Input[Speech or monitoring input] --> Validate{Fresh valid and sufficiently confident}
    Validate -->|No| Record[Record rejection]
    Validate -->|Yes| Policy{Input category}
    Policy -->|Monitoring| Caregiver[Publish caregiver event]
    Policy -->|Speech| Intent[Match exact phrase and check conversation state]
    Caregiver --> Response{Audible response allowed}
    Intent --> Response
    Response -->|Yes| Queue[Enqueue predefined response]
    Response -->|No| Status[Publish decision or suppression]
    Queue --> Playback[Generate and play under queue policy]
    Playback --> Update[Update caregiver playback outcome when applicable]
```

## ROS interfaces

| Topic | Message | Contract |
|---|---|---|
| `/hri/audio_file` | `toddler_sim/SpeechFile` | ID, ROS observation stamp, inbox-relative WAV filename, synthetic flag. Mono signed 16-bit PCM at 16 kHz, 0.1–5 s. |
| `/hri/speech` | `toddler_sim/RecognizedSpeech` | Transcript, source, score, ID, original timestamp and synthetic flag. Accepts trusted local recognizer adapters. |
| `/hri/intent` | `toddler_sim/SpeechIntent` | Intent and decision status correlated with input ID. |
| `/hri/monitoring` | `toddler_sim/MonitoringEvent` | Unique event ID, ROS observation stamp, event type, hazard subtype, severity 1–3, confidence in [0,1] and synthetic flag. |
| `/phase7/status` | `std_msgs/String` | Existing structured following state observed by HRI. |
| `/phase6/synthetic/hazard_inhibit` | `std_msgs/Bool` | Existing synthetic inhibition observed independently by navigation and HRI. |
| `/hri/request` | `toddler_sim/InteractionRequest` | Internal predefined response, priority, lifespan, request ID and optional event ID. |
| `/hri/cancel_conversation` | `std_msgs/Time` | Internal cutoff for conversational requests. |
| `/hri/playback`, `/hri/playback_active` | `toddler_sim/SpeechPlayback`, `std_msgs/Bool` | Request lifecycle and activity gate. |
| `/hri/caregiver` | `toddler_sim/CaregiverEvent` | Correlate updates by event ID. Fields cover event and publication times, severity, confidence, monitoring context, response key, playback outcome and system status. The acknowledgement field remains false in the local mock. |
| `/hri/status`, `/hri/asr/status` | `std_msgs/String` | JSON diagnostic decision or decoder status. |

Monitoring types and response text are defined in [the manager](scripts/hri_manager.py) and [the response configuration](config/hri.yaml). Use a new ID for each observation, including persistent-hazard refreshes. Reuse the event ID when consuming correlated playback updates. Publish hazard inhibition through the existing guard interface where appropriate. The HRI monitoring topic only requests communication. Technical notices such as localization, sensor and navigation failures go to the caregiver stream. Publishing there shows that a local ROS event was emitted. Actual delivery and acknowledgement require a caregiver application.

The priority order is critical audible hazards, other audible hazards, caregiver requests, direct replies and recreational speech. Technical fault reporting takes the caregiver-only route. The queue holds eight pending tickets. It removes expired tickets, drops duplicates, favors higher priority at capacity and interrupts lower-priority speech. The manager uses ROS timestamps for input freshness and the adapter uses monotonic time for active playback and elapsed queue lifetime. Warnings share a four-second cooldown, with severity escalation eligible to interrupt. Persistent serious events with fresh IDs still publish caregiver updates. Stop and Be quiet cancel conversational playback and quiet social replies while allowing warnings. Repeat applies to completed conversational speech. Playback-aware gating rejects file submissions while audio is active and for a 300 ms tail. A live capture adapter would also have to honor that gate at capture time. Echo cancellation, simultaneous listening and speech, and authenticated ROS topic access were outside this local experiment.

## Offline engines

| Engine | Legacy platform evidence | Phase 8 decision |
|---|---|---|
| eSpeak NG 1.49.2 | Bionic amd64 binaries produced three matched WAVs. Bionic arm64 package endpoints were reachable. GPL-3.0-or-later project. | Selected for the small offline WAV adapter and configurable rate and amplitude. |
| Flite 2.1 | Bionic amd64 binaries produced the same three messages. Bionic arm64 package endpoints were reachable. CMU-style permissive core license. | Practical fallback. Measured synthesis was slower for these examples. |
| Festival 2.5.0 | Bionic package metadata was present. Engine and voices were not run. Voice terms depend on the selected voice. | Additional voice setup was unnecessary for the initial small response library. |
| PocketSphinx Bionic 5prealpha | Tested on Bionic amd64 and Bionic arm64 package endpoints were reachable. BSD-style engine. | Packaged baseline. Synthetic command accuracy missed the target. |
| Vosk API 0.3.45 and small English model 0.15 | Pinned amd64 library loaded in the Bionic VM with Python 3.6.9 through its C API. Upstream lists Linux arm64. Vosk API and selected model are Apache-2.0. | Preferred model for further isolated integration, subject to false-activation and live-audio qualification. |

The engine comparisons measured WAV generation and decoder behavior. Human intelligibility and Jetson Nano resource behavior remain to be measured. JetPack 4 uses the Jetson Linux R32 family on an Ubuntu 18.04 base. Availability of arm64 packages and wheels supports a deployment trial, while audio devices, throughput, memory and thermal behavior require testing on the target platform. [Jetson Linux R32 documentation](https://developer.nvidia.com/embedded/linux-tegra-r3276) · [Vosk platform support](https://alphacephei.com/vosk/install) · [Vosk model licenses](https://alphacephei.com/vosk/models) · [eSpeak NG source and license](https://github.com/espeak-ng/espeak-ng) · [Flite source and license](https://github.com/festvox/flite)

[Demonstration](PHASE8_DEMO.md) · [Development results](evidence/phase-8/RESULTS.md)
