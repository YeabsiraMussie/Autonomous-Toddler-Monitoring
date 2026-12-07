# Jetson Nano deployment readiness

This assessment inspected software artifacts on the Ubuntu 18.04 amd64
VM. Neither the robot nor a Jetson Nano was connected or modified. The
project's self-contained prototype uses ROS Melodic; Phase 9B and live
actuator authorization remain deferred.

NVIDIA Jetson Linux R32.7.6 documents a Bionic-based image for JetPack 4
and its end-of-life status. Confirm the actual Nano model, installed L4T
and available storage before planning an installation. Keep the legacy
experimental graph on a controlled network. [NVIDIA Jetson Linux](https://developer.nvidia.com/embedded/linux-tegra-r3276)

| Component | VM confirmation | ARM64 or physical follow-up |
|---|---|---|
| ROS base | Melodic, catkin and generated project messages. The VM successfully runs project Python 3 scripts against the known overlay and pure-Python ROS modules. | Reproduce that exact import and message-generation combination. Melodic C-extension bindings such as cv_bridge require an interpreter-compatible build or a separate typed ROS process. Do not copy amd64 overlays. |
| Python | 3.6, standard library HTTP/CSV/JSON/ctypes/subprocess/wave, NumPy, SciPy, PyYAML and Pillow. | Verify versions and determinism of available Bionic arm64 packages and third-party CV wheel availability. Do not assume desktop-only wheels exist for Nano. |
| Recognition | Vosk 0.3.45 C ABI and small English model 0.15, using mono signed PCM16 at 16 kHz. Replayed synthetic WAVs only. | Downloaded the published ARM64 wheel to temporary VM storage, verified digest and inspected an AArch64 ELF. Its recorded GLIBC requirement is 2.17 and dependencies include libatomic, libstdc++, libm, libgcc and libc. Execute a startup and controlled decode test on target before assuming usable throughput. |
| Synthesis and audio | eSpeak NG offline executable and data. Clocked-file playback in the VM, and distinct ALSA failure tests. Optional PocketSphinx remains a baseline. | Matching Bionic ARM64 packages exist in the previous endpoint audit. Verify target audio routing, PCM levels, comfort, microphone capture, playback leakage and ALSA device selection. The existing ASR adapter consumes WAV files, so live microphone capture needs a teammate or separately reviewed adapter. |
| Navigation/localization | map_server, AMCL, NavFn, DWA, costmaps and tf2; integration uses saved maps and reference pose. | Confirm ARM64 package builds and camera/LiDAR driver timing. Use saved maps for local development and keep motion disconnected. Actual long-route localization and operational odometry remain unqualified. |
| CV | Typed synthetic interface only. | Confirm camera model, USB/CSI/depth interface, formats, FPS, camera driver, intrinsics, calibrated extrinsics, depth registration and model memory. Test the actual teammate pipeline at representative resolution. |
| Caregiver/network | ROS Master and dashboard bound to the existing loopback setup. Offline speech has no runtime Internet dependency. | If a remote app is used, agree on local ROS routing, bidirectional transport, synchronized clocks and access boundaries, or a backend bridge. Do not expose raw ROS control or the mock HTTP controls publicly. Test application delivery and acknowledgement independently. |

The [ARM inspection](../../evidence/phase-9a1/deployment/arm-wheel.txt)
does not execute ARM code. The production image, microphones, sensors,
servos, power, thermals, throughput and simultaneous perception workload
all require target access. The model is Apache 2.0 according to the
official listing. [Vosk platform support](https://alphacephei.com/vosk/install) ·
[Vosk models](https://alphacephei.com/vosk/models)

## Storage and compute

The VM Vosk prefix occupies 93 MiB unpacked, including approximately
68 MiB for the model and 25 MiB for the amd64 library. The inspected
ARM64 library is approximately 7.1 MiB, so the common model and library
alone are about 75 MiB once unpacked. The model archive is approximately
40 MB. The VM's combined extracted speech prefix is 41 MiB including
optional baseline tools. These numbers exclude the OS, ROS, workspaces,
teammate models, logs, caches and duplication during model staging.
Reserve separate capacity for those items and measure the target image
after assembly. No whole-device disk-budget claim follows from the
engine-only inventory.

See the readiness report for measured VM per-node and combined RSS.
Summed RSS can count shared pages more than once. Budget model-load
peaks, camera/depth buffers, CV inference, scan processing, audio and
recording on the actual target before acceptance. Onboard ROS can
operate offline. Source/package and model acquisition require a
network connection or a verified offline cache. App transport,
availability and access policy remain teammate deliverables.

## Manifest

[Dependency inventory and deployment categories](deployment-manifest.yaml) ·
[Exact VM versions and native dependencies](../../evidence/phase-9a1/deployment/vm-inventory.txt) ·
[Published Vosk hashes](../../evidence/phase-9a1/deployment/vosk-distribution.txt)

Keep Gazebo Classic, manufacturer simulation meshes, reference model,
survey fixtures, synthetic publisher, RViz graphics and experiment tools
on the VM. A proposed physical build would require only the chosen
message/interface dependencies, real sensors, localization/navigation
components as applicable, audio and communication. It would still need
explicit motion qualification and permission before enabling suppliers'
actuator software.
