# X-Plane Airframe Validation

The [PX4 simulator support PR](https://github.com/PX4/PX4-Autopilot/pull/22493)
added these targets. This checkpoint records the X-Plane tests behind the
maintained defaults. It does not change the official PX4 quick start or imply
that the same settings are already upstream. See the
[PX4 airframe defaults draft](https://github.com/PX4/PX4-Autopilot/pull/30102)
for the proposed upstream changes.

| Airframe | What the logs show | What still needs a check |
| --- | --- | --- |
| [QuadTailsitter](QUADTAILSITTER_XPLANE12_TEST.md) | The matching compact model completed takeoff, both transitions and landing with firmware `ecff79850f`. The logged parameters matched the maintained profile used on that run. | The later 10 m quad-chute floor and the updated upstream base need a fresh run. The compact settings are not for the older model. |
| [Alia 250](ALIA_XPLANE12_TEST.md) | The reviewed settings on `95a0c23482` completed takeoff, both transitions, fixed-wing loiter and landing. | The run does not establish cruise power reserve or a full wind, speed or payload envelope. Two transition values exceed the current PX4 parameter metadata limits and need upstream review. |
| [EHang 184](EHANG184_XPLANE12_TEST.md) | The reviewed settings on `95a0c23482` covered hover, GoTo, Return and landing. | A full settled orbit and separate 50 m and 30 m holds were not confirmed. |
| [Cessna 172](CESSNA172_XPLANE12_TEST.md) | The pitch-limit and wheel-steering candidates were flown on `95a0c23482` with the old mapping. The corrected mapping and connection were checked on the ground. | Repeat the automatic landing with both elevator halves mapped before treating the tuning as final. |
| [TB2](TB2_XPLANE12_TEST.md) | The maintained profile is the baseline; test-only overrides were applied in isolated runs. | Automatic landing is not validated. The tail-travel and half-flap trials are not public defaults. |

These are simulator tests. Use the same model and mapping as the test card.
Reset saved SITL parameters only when testing defaults; keep the backup.
For each follow-up, record the PX4 revision, `SYS_AUTOSTART`, plugin version,
and which flight phases actually completed. See [launcher validation](guided-launcher.md)
for source and parameter selection.
