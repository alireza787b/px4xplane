# QuadTailsitter X-Plane 12 Test Card

## Setup

Use the matching 2 kg, 0.6 m-span, 6S model with four canted 10x8 rotors and
no aerodynamic control surfaces. The canonical profile is paired with this
model and its original CG, not the earlier 5 kg dynamics.

1. Load the matching model in X-Plane 12 and select **QuadTailsitter** in the
   plugin. The configuration section and saved `config_name` remain
   `QuadTailsitter`.
2. Start the beta/developer launcher:

   ```bash
   px4xplane --experimental --airframe xplane_qtailsitter
   ```

3. Select **Connect to SITL** when PX4 is waiting. Confirm QGC receives
   telemetry, the estimator is ready, and `SYS_AUTOSTART=5021`.

`--experimental` selects the draft airframe defaults. To adopt a change in
those defaults for a clean comparison, use:

```bash
px4xplane --experimental --airframe xplane_qtailsitter --reset-params
```

Ordinary launches preserve saved tuning. See the
[launcher reference](guided-launcher.md#saved-parameters) for state and backups.

## Parameter Reference

The canonical reference is
[`5021_xplane_qtailsitter`](../config/px4_params/5021_xplane_qtailsitter).
It contains **210 defaults**: the previous 209-value profile with an explicit
near-ground crawl threshold. Tilt-error detection uses `FD_TILT_ERROR=85`
and `FD_TILT_ERROR_T=1`.
The experimental profile includes the revised takeoff and high-descent settings
and a fixed-wing roll candidate. The Dec 3 review keeps the operator-tested
final descent and back-transition settings, adds a buffered slowdown band
and restores the normal multicopter arrival tolerance. The 10 m quad-chute floor remains in the profile.

Selected cross-checks, not a replacement for the complete profile:

| Parameter | Value |
| --- | ---: |
| MPC_THR_HOVER | 0.32 |
| MIS_TAKEOFF_ALT | 50 |
| MPC_TKO_SPEED | 2.0 |
| MPC_TKO_RAMP_T | 1.6 |
| MPC_Z_V_AUTO_DN | 3.0 |
| MC_ROLLRATE_P | 0.06 |
| MC_PITCHRATE_P | 0.16 |
| FW_R_TC | 1.0 |
| FW_RR_P | 0.40 |
| FW_RR_D | 0.03 |
| FW_RR_FF | 0.50 |
| FW_T_I_GAIN_PIT | 0.10 |
| FW_THR_TRIM | 0.18 |
| FW_AIRSPD_STALL | 17 |
| FW_AIRSPD_MIN | 21 |
| FW_AIRSPD_TRIM | 26 |
| FW_AIRSPD_MAX | 34 |
| VT_ARSP_TRANS | 25 |
| VT_B_TRANS_DUR | 5 |
| VT_B_DEC_MSS | 10 |
| MPC_LAND_ALT1 | 20 |
| MPC_LAND_ALT2 | 8 |
| MPC_LAND_ALT3 | 1 |
| MPC_LAND_CRWL | 0.36 |
| MPC_LAND_SPEED | 0.7 |
| MPC_LAND_RADIUS | -1 |
| MIS_YAW_TMT | 10 |
| NAV_ACC_RAD | 10 |
| VT_FW_MIN_ALT | 10 |
| FD_TILT_ERROR | 85 |
| FD_TILT_ERROR_T | 1 |

The Dec 3 profile incorporates the operator-tested X-Plane SITL export and
the subsequently reviewed landing approach corrections.
`MPC_LAND_ALT1` must exceed `MPC_LAND_ALT2`. `MPC_LAND_RADIUS=-1` is an
unlimited pilot-nudging radius in the experimental PX4 revision. It does not
limit horizontal arrival speed. `VT_B_DEC_MSS=10` is the metadata maximum
and changes the planned back-transition distance. For a tailsitter,
`VT_B_TRANS_DUR` also affects the commanded pitch rate during back-transition.
The profile keeps the operator-tested transition and final descent values.
The reviewed candidate uses a buffered 20 m / 8 m landing band so
3 m/s remains available above 20 m, blending to 0.7 m/s by 8 m. The 12 m
slowdown band provides room for braking and tracking error. The revised
thresholds need the next SITL flight check. With valid range data, crawl speed
is selected only below `MPC_LAND_ALT3=1`. The export's value of 8 would select
crawl throughout the final 8 m. `ALT1` also extends the existing 2 m/s initial
takeoff-speed region to 20 m. Height uses valid range data when available,
otherwise the home-relative or local-origin estimate.
`NAV_ACC_RAD=10` restores PX4's normal arrival tolerance for
the multicopter leg before descent. The previous 120 m value allowed descent
to start far from the landing point. This correction needs the next SITL
flight check. The back-transition trigger uses `v_ground² / (2 * VT_B_DEC_MSS)`
in this PX4 revision, independently of the ordinary waypoint radius.
At 26 m/s, changing the estimate from 1 to 10 reduces that distance from
338 m to about 34 m. This is a planned distance that needs checking against observed stopping performance.
[PX4 back-transition guide](https://docs.px4.io/main/en/config_vtol/vtol_back_transition_tuning)

Keep the complete rotor geometry, effectiveness, MC/FW gains and transition
settings together. The four motor channels address engine indices 0-3.
Airspeed remains `body_axis` with `pitotAxisBody=-Z`; actuator smoothing
remains zero.

PX4 executes its checkout's airframe under
`ROMFS/px4fmu_common/init.d-posix/airframes/`, not the packaged reference
inside the plugin directory.

## Flight Check

1. Confirm model loading, original CG, QGC telemetry and effective parameters.
2. Set the planned takeoff and transition heights in the mission. In QGC's Fly
   view, type the desired height in the Takeoff slider. It has its own initial
   value. The PX4 console's `commander takeoff` uses the 50 m airframe default,
   which is not a transition-clearance recommendation.
   The 10 m quad-chute floor is relative to PX4's local altitude origin,
   not Home or terrain, and is not a target or a recommended transition height.
3. Begin with hover, a modest movement/stop and a controlled Land after an
   installation change.
4. At the planned transition height, check front transition, settled
   fixed-wing flight, back-transition and return.
5. Judge body rates, quaternions and height as well as attitude; Euler roll
   alone is misleading near vertical. Stop for a growing departure.
6. Verify controlled descent, touchdown and automatic disarm. Wait 15 seconds,
   then enter `shutdown` in the PX4 console.

## Developer Checks

- The R16 handling reference used logging child `58794523a151` of upstream
  `649929706fb3`. Integration uses upstream base `0e0f3ce8a2`; the newer
  core and failure-detector migration still require flight validation.
- Upstream commits `7f83c28400` and `fa877566a4` replace the old roll/pitch
  failure thresholds with tilt-error settings. Do not restore the removed
  four parameters to obtain the historical count of 211.
- The accepted flight used mission takeoff at 50 m and about 25 seconds of
  fixed-wing flight before RTL. It did not validate the prescribed 180 m
  takeoff/60-second fixed-wing scenario or a payload/CG/wind/FPS envelope.
- The Dec 1 run on `9ef005942d` measured 3.4 s to 10 cm of climb and about
  3 m/s during high descent. Late roll edits reduced bank error but the highest
  derivative gain increased motor activity. The revised roll settings are a
  candidate, not an already-flown combination.
- Retain source/model identity, effective parameters and ULog results.
  TruthCapture is optional development evidence.
