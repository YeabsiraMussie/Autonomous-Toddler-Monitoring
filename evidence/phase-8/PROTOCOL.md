# Phase 8 development criteria

Use Bionic eSpeak NG and legacy PocketSphinx. The recognizer proposes an
open-language transcript and the interpreter admits only six exact command
phrases. Commissioning found that the six-phrase search forced unrelated
audio into command hypotheses. Freeze the exact vocabulary and 0.02
PocketSphinx posterior floor for the held-out set. The score is uncalibrated.
Use held-out synthetic voices or altered rates and controlled noise. Report
clean command accuracy against an 80% development target and unknown
rejection against 90%. Any false stop or quiet must be recorded separately.
Do not equate voice synthesis variants with human speakers.

Audio tests require readable nonempty WAV files for valid requests, idle
clocked-file playback start within 0.5 s of a request, and higher-priority
interruption within 0.25 s. Clocked WAV duration is a test mechanism,
separate from hardware playback. Confirm severity, cooldown, freshness,
duplicate, quiet, repeat and queue behavior. Report technical monitoring
events without requiring audio. A failed synthesis must preserve caregiver
publication. Use wall durations and include timeout and incomplete trials.

Compare reference runs under identical synthetic target, hazard, visibility,
localization and sensor changes with HRI on and off. Check action and
guard output latency directly. Require no new motion-authorizing topics
from HRI and no nonzero output after the existing Phase 7 fault window.
Report CPU, peak sampled resident memory and clock source. A wall-clock
reference run supplies no Gazebo physics RTF comparison.

An alternative Vosk comparison uses release 0.3.45 and model
vosk-model-small-en-us-0.15, the same six commands plus an explicit
unknown branch, and a fixed minimum per-word score of 0.65. This is a
separate decoder characterization on the same frozen WAV fixture set.
