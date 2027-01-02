# Understanding Settings

Speed/distance display and entry follow the device metric preference. See [units and cruise long-press behavior](speed-deceleration.md).

[한국어](../ko/settings.md)

Select an OBD dongle on the Bluetooth page in [Carrot Web](carrot-web.md). The device remembers the selected address. Turning off OBD or deleting the selected dongle clears the selection and stops the connection.

With **phone voice** in CarrotAssist 0.2.8, say “Find acceleration settings.” After granting setting access once on the device, say “Set acceleration setting zero to 240.” Direct commands work without ChatGPT or MCP registration. In the same voice session, you can follow a search with “Set the first one to 240”. [Phone voice instructions](carrot-assist.md)

Android [CarrotAssist](carrot-assist.md) uses ChatGPT to find, explain and open settings. Separate device and ChatGPT authorization enables live reads and changes. With relay0.7.3, a clear setting/value or adjustment command applies after bounds checks without another question. For example, “Set acceleration setting 0 to 240” produces a short result after verified storage. Ambiguous requests and AI-recommended values require clarification; out-of-range values are rejected. Supported driving settings follow the same procedure while driving. Only initial authorization requires stationary/disengaged state; each setting keeps its existing activation timing.

ChatGPT action approval is separate from device permission. Users who do not want repeated prompts can choose **ChatGPT Settings → Plugins → CarrotAssist → Permissions → Allow all actions** in their own account. This covers all actions authorized for this plugin; CarrotAssist cannot select it automatically. If old confirmation instructions remain, use **Refresh tools → new conversation**, not a fresh pairing code. To talk while touching the web, start background voice in the full ChatGPT app and return to CarrotAssist using the [documented steps](carrot-assist.md).

Experimental lane-change and cruise set-speed requests within the same voice conversation need separate **Allow voice lane-change and set-speed commands** permission on both sides. Setting access never expands automatically. Settings retain internal current-value/bounds checks and readback; driving commands follow separate execution conditions. See the [continuous voice guide and supported conditions](carrot-assist.md).

In CarrotAssist 0.2.4, drag the orange microphone to keep it in your preferred position. Tap to verify the current Carrot Web account link and online status, then open the default assistant overlay. If verification fails, choose **Check again** or **Open assistant only**. Invoking the assistant directly with the phone’s side key skips the app’s startup check. From 0.2.5 the greeting announces an available device Git update. With updated Carrot Web and Tools access, say “Open Naver Map” to launch the installed phone app. Version 0.2.6 supports direct turn-signal settings and left/right lane requests without ChatGPT registration on phones with on-device speech recognition.

Voice Tools operations require separate **Allow Tools panels and actions** permission. The [CarrotAssist guide](carrot-assist.md) covers backup/restore screens, confirmed GitPull/restart jobs, and separate first-installation and reconnection steps. Paste authorization codes into the device approval webpage, never a voice conversation.

> [!NOTE]
> This is the user guide for the ms-xy1.0 build (2022 EV6 HDA2 + C3X only). It is based on carrot-wip with the ms-xy vehicle, control and display behavior ported in; driver monitoring is off and other manufacturers are not supported. When user-visible behavior changes, update this document together with the related code and tests.

Use **Carrot Web** to view and change all carrotpilot-specific settings. The device settings screen remains useful for Wi-Fi, device information, standard openpilot toggles, and software updates. Parameters defined by `carrot_settings.json` belong in the **Settings** screen in Carrot Web.

> [!IMPORTANT]
> **Current support status**
>
> - Supported settings interface: **Carrot Web**
> - CarrotMan: not supported as a user app or external integration
> - CarrotLink: not supported
> - Older CarrotMan or CarrotLink connection instructions no longer describe the current workflow
>
> A `carrotMan` name may still appear inside code or messages. It does not mean that the former user app is supported.

## Connecting to Carrot Web

1. Connect the comma device and your phone or computer to the same network.
2. Open `http://DEVICE-IP:7000` in a browser.
3. Select **Settings** from the top menu.

For example, if the device IP is `192.168.0.25`, open:

    http://192.168.0.25:7000

See [Carrot Web](https://github.com/ajouatom/openpilot/wiki/Guide-Carrot-Web) for connection troubleshooting and an overview of the other screens.

### Web layout defaults

On a fresh install, `Tools > Web Settings > Layout` starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**. **Default** restores both orientations to Area 1 full screen with Carrot Vision in Area 1 and Carrot Navi in Area 2. See [Carrot Web layout](carrot-web.md#layout) for the per-screen details.

## Using the Settings screen

Carrot Web provides:

- **Category navigation** through category, group, and section
- **Search** by display title or parameter name
- **Favorites** by pressing and holding an item
- **Profiles** to save and restore named groups of values
- **Compare** to inspect a profile or backup before applying it
- **Reset** to restore the catalog defaults
- **File and QR backups** from the tools screen

A full reset or a backup from another vehicle can change many values at once. Save the current settings as both a profile and a file first.

### Per-setting detailed guides

Select the body of a setting, outside its value control, to open its detail screen. The information box below the existing setting box always shows **Description**, **Popular**, and **History** tabs, with **Description** selected by default. A tab remains available and shows an empty state when it has no data.

- **Description** first uses the setting guide for the current language from the validated GitHub published content.
- Content is shown only when both the published index and guide-page hashes match.
- If the request or validation fails, Carrot Web uses the last validated browser copy.
- If neither a validated remote version nor a validated browser copy exists, it shows an empty state instead of using an on-device document.
- **Popular** shows the collected value distribution as a reference, not as a recommendation.
- **History** shows the latest three changes first and offers the full history when more records exist.
- Network or documentation processing failures do not disable viewing or changing the setting.
- Korean and English Carrot Web sessions use their matching guide language.
- Until a Chinese guide exists, Chinese titles and short descriptions remain Chinese while the detailed panel explicitly falls back to English.
- In the GitHub Wiki sidebar, `User Guide > Understanding Settings > All Settings` follows
  Carrot Web's Korean menu hierarchy and order. The central settings catalog remains the
  multilingual Korean, English, and Chinese directory.

The information box stays vertically below the existing setting box in both portrait and landscape layouts. Multiplier and default actions keep their existing position and behavior inside the setting box.

Validated published guides are generated against the current setting code's defaults, ranges, and options. If a short catalog description and the detailed guide differ, diagnose the issue together with the current branch's setting code.

## Reading values and defaults

Each entry in `carrot_settings.json` contains:

| Field | Meaning |
|---|---|
| `name` | Unique name used by the code and Params |
| `title` | Title shown in Carrot Web |
| `descr` | Direction of adjustment, mode numbers, and cautions |
| `min` / `max` | Allowed range |
| `unit` | Step used by the `+` and `-` controls |
| `default` | Initial catalog value |

### The current value comes first

Persistent values stored on the device may remain after an update. Record the value currently shown by your device before relying on the JSON `default`, a number in a title, or another user's value.

A catalog default is not a recommended tune for every vehicle. Vehicle tuning, existing Params, and the branch from which the device was updated can all affect the starting value.

### Check the scale and unit

| Display example | Stored value | Effective value |
|---|---:|---:|
| `TFollowGap1 x0.01s` | `110` | 1.10 seconds |
| `SteerActuatorDelay` | `30` | 0.30 seconds |
| `LateralTorqueAccelFactor x0.001` | `2500` | 2.500 |
| `StopDistanceCarrot` | `600` | 6.00 m (600 cm) base value |
| Percentage `%` | `105` | 105% |

Ignoring `x0.01`, `x0.001`, `cm`, `km/h`, or `%` can make a value appear one hundred or one thousand times larger than it really is.

## Settings map

The ms-xy1.0 `carrot_settings.json` has **201 parameters**, all shown in the menu below; there are no search-only settings. The tables are generated from the settings file; see the detailed description in Carrot Web for what each value means.

| Category | Settings | Sections |
|---|---:|---|
| ATC · Auto Turn | 16 | General ATC, Stock Navi ATC |
| Driving | 109 | Start & Auto, Buttons & Presets, Steering, Speed & Decel, Stock Navi (vNAVI), Cruise & Gap |
| Vehicle & Hardware | 22 | Hyundai·Kia, Indicator Control, CANFD·HDA, Radar, Camera & Chimes, Vehicle Aux, Device Hardware |
| Display | 32 | On-screen Info, Path Display, Brightness & View, External HUD |
| System | 9 | Record & Power, Camera, Network & Map, Sound, Software |
| wip | 13 | Under test |

## ATC · Auto Turn

Open either card directly under **ATC · Auto Turn** at the top of the first settings screen. Existing saved values and defaults are preserved.

With **ATC Settings Source** off, stock navigation follows General ATC values; with it on, dedicated stock-navigation values apply. Ordinary lane-change torque, delay, lane-line and BSD settings remain under **Driving → Steering → Lane Change**. See [ATC behavior and limits](lane-change.md).

`AtcLaneCountGate` judges from the camera and the stock navigation lane count whether a lane exists on the side ATC wants to move to. The default `0` only logs. See [Judging the lane beside the car for ATC](lane-change.md).

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| General ATC | `AutoTurnControl` | ATC: AutoTurnControl | 0 | 0~3 (±1) |
|  | `AutoTurnControlSpeedTurn` | ATC: Turn Speed | 20 | 0~100 (±5) |
|  | `AutoTurnControlTurnEnd` | ATC: Speed Ctrl left Time | 6 | 0~30 (±1) |
|  | `AutoTurnMapChange` | ATC Helper Map display | 0 | 0~1 (±1) |
|  | `AutoTurnControlHighwayMode` | ATC: Freeway fork speed mode | 0 | 0~2 (±1) |
|  | `AutoTurnControlHighwaySpeed` | ATC: Freeway fixed fork speed | 0 | 0~120 (±5) |
|  | `AtcRouteGeometrySpeed` | ATC: Route-path turn angle & ramp curve speed | off | on/off |
|  | `AtcPreLaneChange` | ATC: Freeway pre-lane move before a fork | off | on/off |
|  | `AtcTurnBlinkerOff` | ATC: Turn signal and turn end after the turn | 0 | 0~1 (±1) |
|  | `AtcLaneCountGate` | ATC: Lane count check before a lane change | 0 | 0~1 (±1) |
| ATC Settings Source | `VehicleNaviAtcSeparateSettings` | Use vNAVI ATC settings | off | on/off |
| TBT & ATC | `VehicleNaviRouteDrive` | vNAVI Route Driving | off | on/off |
|  | `VehicleNaviAtcMode` | ATC mode | 0 | 0~3 (±1) |
|  | `VehicleNaviAtcTurnSpeed` | ATC turn speed | 20 | 0~100 (±5) |
|  | `VehicleNaviAtcTurnEnd` | ATC speed-control time distance | 6 | 0~30 (±1) |
|  | `VehicleNaviAtcMapChange` | ATC automatic map display | off | on/off |

## Driving

These 116 settings can affect driving behavior. Change one item at a time.

<a id="start-auto"></a>
### Start & Auto — 6 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| Engage | `AutoEngage` | Auto Engage on onroad | 0 | 0~2 (±1) |
|  | `DisableMinSteerSpeed` | DisableMinSteerSpeed | 0 | 0~1 (±1) |
| Auto Cruise | `AutoCruiseControl` | Auto Cruise control | 0 | 0~3 (±1) |
|  | `AutoGasTokSpeed` | Auto Cruise: Accelerator Tap Start Speed | 0 | 0~200 (±5) |
|  | `AutoGasSyncSpeed` | Auto update Cruise speed | 0 | 0~1 (±1) |
|  | `CruiseOnDist` | CruiseOnDist | 0 | 0~2500 (±50) |

- `AutoEngage`: `0` off, `1` lateral on, `2` lateral on with cruise ready.

- `AutoCruiseControl` covers Hyundai/Kia auto-cruise and soft-hold behavior.

- `DisableMinSteerSpeed` is vehicle-specific and relates to low-speed steering restrictions on SMDPS-equipped cars.

### Buttons & Presets — 15 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| [Button Modes](buttons-presets.md#button-modes) | `CruiseButtonMode` | Cruise Button Mode | 0 | 0~3 (±1) |
|  | `CancelButtonMode` | Cancel Button Mode | 0 | 0~1 (±1) |
|  | `LfaButtonMode` | LFA Button Mode | 0 | 0~2 (±1) |
|  | `PaddleMode` | PaddleShift Mode | 1 | 0~3 (±1) |
| [Speed Units](buttons-presets.md#speed-units) | `CruiseSpeedUnit` | Cruise Speed Unit Extra | 10 | 1~100 (±1) |
|  | `CruiseSpeedUnitBasic` | Cruise Speed Unit Baic | 10 | 1~100 (±1) |
|  | `CruiseButtonLongDelay` | Cruise Button Long Delay | 40 | 30~100 (±10) |
| [Button Test](buttons-presets.md#button-spam) | `CruiseButtonTest1` | Cruise Button spam1 | 0 | 1~20 (±1) |
|  | `CruiseButtonTest2` | Cruise Button spam2 | 0 | 1~200 (±1) |
|  | `CruiseButtonTest3` | Cruise Button spam3 | 0 | 1~20 (±1) |
| [Speed Presets](buttons-presets.md#speed-presets) | `CruiseSpeed1` | Cruise Speed1 | 10 | 0~160 (±10) |
|  | `CruiseSpeed2` | Cruise Speed2 | 10 | 1~160 (±10) |
|  | `CruiseSpeed3` | Cruise Speed3 | 10 | 1~160 (±10) |
|  | `CruiseSpeed4` | Cruise Speed4 | 10 | 1~160 (±10) |
|  | `CruiseSpeed5` | Cruise Speed5 | 10 | 1~160 (±10) |

Select a section title for the code-based state machine, units, and application conditions.

The result depends heavily on whether the car uses stock SCC and which button message the vehicle accepts. Diagnose unexpected behavior with the normal `CruiseButtonMode=0` behavior first.

<a id="vehicle-steering"></a>
### Steering — 36 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| ONNX Lane & BSD | `ShareData` | ONNX Lane and BSD Detection | off | on/off |
|  | `OnnxBsdEnabled` | ONNX Vision BSD | off | on/off |
|  | `OnnxLaneThreshold` | Lane Confidence Threshold | 25 | 0~100 (±1) |
|  | `OnnxLaneIntervalMs` | Lane Inference Interval | 400 | 50~2000 (±50) |
|  | `OnnxBsdThreshold` | BSD Confidence Threshold | 94 | 0~100 (±1) |
|  | `OnnxBsdSmoothingMs` | BSD Hold Time | 200 | 100~500 (±100) |
|  | `OnnxBsdIntervalMs` | BSD Inference Interval | 250 | 50~1000 (±50) |
| Centering | `CameraYawTrimDeg` | Camera YAW Correction | 0 | -200~200 (±1) |
| Steering Feel | `SteerActuatorDelay` | SteerActuatorDelay | 30 | 0~300 (±1) |
|  | `CenterToFrontRatio` | Center of gravity ratio | 0 | 0~69 (±1) |
|  | `LatSmoothSec` | LatSmoothSec | 13 | 1~30 (±1) |
|  | `LatSuspendAngleDeg` | AutoSteering Suspend Angle | 300 | 45~300 (±10) |
|  | `CustomSR` | CustomSteerRatiox0.1 | 0 | 0~300 (±1) |
|  | `CustomSRLocalHigh` | CustomSR_LocalHighx0.1 | 0 | 0~300 (±1) |
|  | `SteerRatioRate` | CustomSteerRatioRatex0.01 | 100 | 30~200 (±1) |
| [Lane Change](lane-change.md) | `LaneChangeNeedTorque` | LaneChange use steering torque | 0 | -1~1 (±1) |
|  | `LaneChangeDelay` | LaneChange delayx0.1s | 0 | 0~100 (±10) |
|  | `LaneChangeBsd` | LaneChange BSD | 0 | -1~1 (±1) |
|  | `LaneLineCheck` | LaneChange LineCheck | 0 | 0~2 (±1) |
|  | `HumanLikeLaneChanges` | Human-like Lane Change Speed | off | on/off |
| Auto Overtake | `AutoOvertake` | ATC: Auto overtake | 0 | 0~3 (±1) |
|  | `BusLaneSchedule` | ATC: Bus-only lane schedule | 0 | 0~1 (±1) |
| Torque Coefficients | `NNFF` | NNFF Torque Control | off | on/off |
|  | `NNFFLite` | NNFF-Lite Torque Control | off | on/off |
|  | `LateralTorqueCustom` | _LateralTorqueCustom | 1 | 0~1 (±1) |
|  | `LateralTorqueAccelFactor` | _LateralTorqueAccelFactor*0.001 | 2500 | 1000~6000 (±100) |
|  | `LateralTorqueFriction` | _LateralTorqueFriction*0.001 | 100 | 0~1000 (±10) |
|  | `LateralTorqueKpV` | _LateralTorqueKp*0.01 | 100 | 0~200 (±1) |
|  | `LateralTorqueKiV` | _LateralTorqueKi*0.01 | 10 | 0~200 (±1) |
|  | `LateralTorqueKf` | _LateralTorqueKf*0.001 | 100 | 0~200 (±1) |
|  | `LateralTorqueKd` | _LateralTorqueKd*0.01 | 0 | 0~10000 (±10) |
| Steering Limits | `CustomSteerMax` | _CustomSteerMax | 0 | 0~30000 (±1) |
|  | `CustomSteerDeltaUp` | _CustomSteerDeltaUp | 0 | 0~50 (±1) |
|  | `CustomSteerDeltaDown` | _CustomSteerDeltaDown | 0 | 0~50 (±1) |
|  | `CustomSteerDeltaUpLC` | _CustomSteerDeltaUpLC | 0 | 0~50 (±1) |
|  | `CustomSteerDeltaDownLC` | _CustomSteerDeltaDownLC | 0 | 0~50 (±1) |

`ONNX Lane and BSD Detection` (`ShareData`) runs lane-type classification on the device. Camera BSD is separately controlled by `OnnxBsdEnabled` in the detail screen and defaults to off. When enabled, BSD alternates across configured sides whose model-estimated lane width is at least 2 m; speed and lane-change direction do not gate evaluation. The three-class model distinguishes a blind-spot threat from no nearby vehicle and a distant/rear vehicle. When camera BSD is off, its ONNX network is unloaded while lane classification continues; the visual service and camera subscription remain for lane detection and snapshots. Vehicle-provided BSD is unaffected. The detail screen keeps the feature toggle at the top and shows the BSD detection-area editor in a separate card directly below it, with only side selection, image refresh, point undo/reset, and area save in the primary view. The basic rectangular point picker at the image's upper left uses `1(L)` and `1(R)` labels; tapping empty space adds a point whenever none is selected. Zoom, viewport panning, and whole-area dragging are omitted so only the selected point moves. Two equal-width buttons directly below the four editing actions open the road- and wide-camera images in pop-up dialogs. Runtime state, confidence, performance, diagnostics, and six detail settings open from the lower-right **Expand/Collapse advanced settings** text and are collapsed by default. The editor retains one last camera frame and shows a dim default road example when no frame is available. An area can be saved only after receiving a real camera image in the current session. BSD defaults to off, and saved settings survive a service restart. The update includes OpenCV, prepared automatically during normal startup. When `ShareData` is enabled, the service starts after onroad initialization and model/CAN/Panda readiness have settled for 0.5 seconds. Engaging cruise is not required. It stops offroad and waits again at the next onroad start. See [conditions and detailed values](lane-change.md#sharedata--onnx-lane-and-bsd-detection).

A larger `SteerActuatorDelay` compensates by commanding earlier. A larger `LatSmoothSec` is smoother but may respond more slowly. Changing both together makes diagnosis difficult.

The default `SteerRatioRate` of `100%` applies the learned steering ratio without scaling. It is used when `CustomSR=0`; a stored rate outside the allowed range (`30–200%`) safely falls back to `100%`.

`LateralTorqueCustom` and `CustomSteer*` are advanced settings that can affect the vehicle tune and safety limits. Do not alter them without a vehicle-specific validated baseline and a recovery path.

#### NNFF torque control

`NNFF` is a neural-network feedforward option that defaults to off. Enabling selects torque-controller tuning on vehicles without angle control and uses NNFF when a matching model is available. Vehicles supported by comma's own NNFF retain that path's precedence; angle-control vehicles are unaffected.

Disabling turns off this NNFF option without changing the separate `NNFFLite` value. Changes apply at the next onroad start or after a device reboot, rather than immediately during a drive. An absent startup notice alone does not establish whether NNFF is active.

### Speed & Decel — 20 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| [Speed Camera](speed-deceleration.md#speed-camera) | `AutoNaviSpeedCtrlMode` | NaviSpeedControlMode | 2 | 0~3 (±1) |
|  | `AutoNaviSpeedCtrlEnd` | NaviSpeedEndingPoint | 6 | 3~20 (±1) |
|  | `AutoNaviSpeedDecelRate` | NaviSpeedDecelRate 0.01m/s^2x | 120 | 50~300 (±10) |
|  | `AutoNaviSpeedSafetyFactor` | NaviSpeedLimitRatio(105)% | 105 | 80~120 (±1) |
|  | `AutoNaviCountDownMode` | NaviCountDownMode | 2 | 0~2 (±1) |
| [Speed Limit](speed-deceleration.md#road-speed-limit) | `AutoRoadSpeedLimitOffset` | RoadSpeedLimitOffset | -1 | -1~100 (±1) |
|  | `AutoRoadSpeedAdjust` | AutoRoadLimitSpeedAdjust (50)% | 0 | -1~100 (±10) |
|  | `AutoSpeedUptoRoadSpeedLimit` | AutoSpeedUpx:(100)% | 0 | 0~200 (±10) |
| [Speed Bump](speed-deceleration.md#speed-bump) | `AutoNaviSpeedBumpTime` | SpeedBumpEndingPoint | 1 | 1~50 (±1) |
|  | `AutoNaviSpeedBumpSpeed` | SpeedBumpSpeed | 35 | 10~100 (±5) |
| [Curve & Turn](speed-deceleration.md#curve-turn) | `AutoCurveSpeedFactor` | CurveSpeedFactor | 100 | 50~300 (±5) |
|  | `AutoCurveSpeedLowerLimit` | AutoCurveSpeed LowerLimit | 30 | 10~200 (±10) |
|  | `TurnSpeedControlMode` | TurnSpeedControlMode | 1 | 0~3 (±1) |
|  | `MapTurnSpeedFactor` | MapTurnSpeedFactor | 100 | 50~300 (±10) |
|  | `ModelTurnSpeedFactor` | Model Turn Speed Time(0)x0.1s | 0 | 0~80 (±10) |
|  | `ApplyModelSpeed` | Model Speed Apply Ratio | 0 | 0~120 (±1) |
| [Traffic Light](speed-deceleration.md#traffic-light) | `TrafficLightDetectMode` | TrafficLightDetectMode | 2 | 0~2 (±1) |
|  | `SignalAssistMode` | Signal Assistance Mode | 0 | 0~4 (±1) |
|  | `LeadBrakeLights` | Lead Brake Lamp Observation | 0 | 0~1 (±1) |
|  | `TrafficStopDistanceAdjust` | TrafficStopDistanceAdjust | 400 | -600~600 (±100) |

Stock-navigation (`vNAVI`) deceleration settings live in the [Stock Navi (vNAVI)](#vnavi) card below. Route and turn settings are in the ATC section at the top of the settings screen.

`AutoNaviSpeedCtrlMode` is `0` off, `1` fixed speed cameras, `2` cameras plus speed bumps, or `3` those events plus mobile-camera events.

Stock and external navigation cameras and bumps use the configured deceleration rate and completion margin directly, without a fixed two-second lead or 80% rate scaling.

`AutoNaviSpeedDecelRate` defaults to `120` (1.20 m/s²); a lower value begins slowing farther away. Updating the software does not change an existing saved value. `AutoNaviSpeedSafetyFactor` applies a percentage of the event limit as the target. Before tuning either value, confirm that the event type, limit, and remaining distance are being received correctly.

Navigation route turns adjust braking allowance to remaining distance and the current-to-target speed difference. `MapTurnSpeedFactor` scales the curve target; that factor and the minimum speed are applied before approach braking is calculated. Camera and bump calculations remain separate. A large speed gap adds up to two seconds of braking lead. The extra lead tapers near the turn to preserve the original length of the low-speed hold.

Compact sharp turns also use a shorter geometry window to avoid flattening them into broad curves. For route turns, holding the accelerator overrides the limit; releasing it resumes the current route ceiling. Road-limit, camera and bump pedal-override policies remain unchanged.

Route geometry checks small isolated kinks against a wider section and plans braking from the remaining distance. Once a curve is behind the vehicle, its old limit is released so the existing controller can accelerate on the straight if no other constraint applies.

`TrafficLightDetectMode` is `0` off, `1` stop detection, or `2` stop and go detection. This is model-based assistance; the driver must always verify the signal.

<a id="vnavi"></a>
### Stock Navi (vNAVI) — 1 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| Camera, Section & School Zone | `VehicleNaviCanControl` | Vehicle Navigation CAN Camera & Bump Control | 0 | 0~1 (±1) |

This card contains stock-navigation camera, section and curve deceleration settings. Open route-driving and turn-guidance settings through **Settings → ATC · Auto Turn → Stock Navi ATC**.

While external navigation is connected, deceleration, countdowns, and navigation speed displays use it exclusively. Stock navigation remains excluded even without an external guidance item and resumes according to its settings after disconnection or receive timeout is detected.

On cars without explicit TBT, `VehicleNaviRouteDrive` can also supply clear left/right turns on a compatible ADASIS selected guidance route to ATC. Unguided predicted paths are excluded; recalculation, route cancellation and expired reception discard candidates. See the [ATC guide](lane-change.md) for supported scope and turn-classification limits.

### Cruise & Gap — 31 settings

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| [Drive Mode](cruise-gap.md#driving-mode) | `MyDrivingMode` | DrivingMode:Init | 3 | 1~4 (±1) |
|  | `MyDrivingModeAuto` | DrivingMode: Auto | 0 | 0~2 (±1) |
| [Speed Accel Table](cruise-gap.md#acceleration-table) | `CruiseMaxVals0` | AccelSet0:0km/h | 160 | 1~250 (±5) |
|  | `CruiseMaxVals1` | AccelSet1:10km/h | 160 | 1~250 (±5) |
|  | `CruiseMaxVals2` | AccelSet2:40km/h | 120 | 1~250 (±5) |
|  | `CruiseMaxVals3` | AccelSet3:60km/h | 100 | 1~250 (±5) |
|  | `CruiseMaxVals4` | AccelSet4:80km/h | 80 | 1~250 (±5) |
|  | `CruiseMaxVals5` | AccelSet5:110km/h | 70 | 1~250 (±5) |
|  | `CruiseMaxVals6` | AccelSet6:140km/h | 60 | 1~250 (±5) |
| [Stop & Resume](cruise-gap.md#stop-resume) | `StopDistanceCarrot` | StopDistance(600)cm | 600 | 400~1000 (±10) |
|  | `StoppingAccel` | StoppingStartAccelx0.01 | 0 | -100~0 (±10) |
|  | `VEgoStopping` | VEgoStopping(50)x0.01 | 50 | 10~100 (±5) |
|  | `AChangeCostStarting` | AChangeCostStarting | 10 | 0~200 (±10) |
| [Accel/Brake Tuning](cruise-gap.md#longitudinal-tuning) | `LongTuningKpV` | Long KpV(100)x0.01 | 100 | 0~200 (±5) |
|  | `LongTuningKiV` | Long KiV(0)x0.001 | 0 | 0~2000 (±1) |
|  | `LongTuningKf` | Long Kf(100)x0.01 | 100 | 0~200 (±5) |
|  | `LongActuatorDelay` | LongActuatorDelay(20)x0.01 | 20 | 0~200 (±5) |
|  | `JLeadFactor3` | Jerk Lead Factor | 0 | 0~100 (±10) |
|  | `RadarReactionFactor` | Radar Reaction Factor | 100 | 0~200 (±1) |
| [Follow Gap](cruise-gap.md#following-gap) | `CruiseGapLevels` | Gap cycle levels | 3 | 2~4 (±1) |
|  | `TFollowGap1` | TF(1): TimeFollow1x0.01s | 110 | 40~300 (±5) |
|  | `TFollowGap2` | TF(2): TimeFollow2x0.01s | 120 | 40~300 (±5) |
|  | `TFollowGap3` | TF(3): TimeFollow3x0.01s | 140 | 40~300 (±5) |
|  | `TFollowGap4` | TF(4): TimeFollow4x0.01s | 160 | 40~300 (±5) |
|  | `DynamicTFollow` | Dynamic TFollow | 0 | 0~100 (±1) |
|  | `EnableSpeedTF` | Speed-based TFollow | 0 | -3~50 (±1) |
|  | `DynamicTFollowLC` | Lane Change Response | 100 | 20~100 (±5) |
|  | `TFollowDecelBoost` | Deceleration Gap Margin | 10 | 0~100 (±10) |
| [Carrot Cruise](cruise-gap.md#carrot-cruise) | `CruiseEcoControl` | CruiseEcoControl | 2 | 0~10 (±1) |
|  | `CarrotCruiseDecel` | CarrotCruiseDecel | -1 | -1~200 (±10) |
|  | `CarrotCruiseAtcDecel` | CarrotCruiseDecelATCx0.01 | -1 | -1~200 (±10) |

`MyDrivingMode` is `1` eco, `2` safe, `3` normal, or `4` high speed. High-speed mode ignores traffic-light control and increases acceleration tendency, so read its behavior before selecting it.

`CruiseGapLevels` (Gap cycle levels) sets the gaps the button cycles through; the default is 3. 2 uses TF1 and TF2; 3 uses TF2 through TF4 (TF1 through TF3 on three-level vehicles); 4 uses all. With 3 or 4 levels the device starts at gap 3. See [Gap cycle levels](cruise-gap.md#following-gap). It applies on the next gap-button press and preserves unused TF and following responsiveness values. Applies with openpilot longitudinal control.

`StoppingAccel`: default `0` (original behavior), range `-100 to 0`, step `10`. A negative value is multiplied by 0.01 and used as the acceleration; changes apply within about one second. See [Stopping and restarting](cruise-gap.md#stop-resume).

`VEgoStopping` has a range of `10–100` and a default of `50`; `10` means `0.10 m/s`. Previously stored values below `10` are automatically raised to `10`, and control enforces the same minimum during driving.

## Vehicle & Hardware

- `HyundaiCameraSCC`: `0` off, `1` openpilot longitudinal, `2` cruise-state sync, `3` stock cruise (CAN-FD longitudinal harness). Choose it to match the car and harness.

- `CanfdHDA2`: `0` HDA1, `1` HDA2. Choose it to match the car and harness, then restart.

These settings describe the car, harness, and device hardware configuration. Do not enable them merely as a display experiment.

See [Radar tracks and corner radar](radar.md) before changing radar modes.

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| Hyundai·Kia | `HyundaiCameraSCC` | HYUNDAI: CAMERA SCC | 0 | 0~3 (±1) |
|  | `IsLdwsCar` | HYUNDAI: LDWS ONLY CAR | 0 | 0~1 (±1) |
|  | `HapticFeedbackWhenSpeedCamera` | HapticFeedbackSpeedCamera | 0 | 0~3 (±1) |
| Automatic Indication | `AutoBlinkerControl` | Automatic turn signals | 0 | 0~2 (±1) |
| Output Device | `CanfdBlinkerKick` | Panda/SPAS Indicator Output | off | on/off |
|  | `CanfdBlinkerKickMode` | Panda/SPAS Send Mode | 1 | 0~2 (±1) |
|  | `CanfdBlinkerKickHoldMode` | SPAS Blinker Hold Mode | 0 | 0~1 (±1) |
|  | `CanfdBlinkerKickSpas2Only` | Send SPAS2 Only | on | on/off |
|  | `CanfdBlinkerKickTest` | SPAS Blinker Test | 0 | 0~2 (±1) |
| CANFD·HDA | `CanfdHDA2` | CANFD HDA2 | 0 | 0~1 (±1) |
|  | `CanfdDebug` | CANFD Debug | 0 | -1~128 (±1) |
|  | `HDPuse` | Use HDP | 0 | 0~2 (±1) |
|  | `CanErrorCruiseResume` | Cruise Recovery after CAN Error | on | on/off |
| Radar | `EnableRadarTracks` | Enable radar tracks | 0 | -2~3 (±1) |
|  | `EnableCornerRadar` | Enable Corner radar | 0 | 0~2 (±1) |
|  | `RadarLatFactor` | Cut-in Detection Sensitivity | 0 | 0~1000 (±10) |
| Camera & Chimes | `CarrotVisionEnabled` | Enable Carrot Vision | 0 | 0~1 (±1) |
|  | `MuteDoor` | MuteDoor | 0 | 0~1 (±1) |
|  | `MuteSeatbelt` | MuteSeatbelt | 0 | 0~1 (±1) |
| Vehicle Aux | `MaxAngleFrames` | MaxAngleFrames | 89 | 80~100 (±1) |
|  | `SpeedFromPCM` | Speed from PCM | 2 | 0~3 (±1) |
| Device Hardware | `HardwareC3xLite` | C3X Lite Hardware | off | on/off |

In modes `EnableRadarTracks=1`–`3`, a confirmed departing front lead can receive bounded future headway relief in ACC when outward radar motion and a visual switch to a farther vehicle agree. See [predicted CUT-OUT behavior](radar.md).

`HardwareC3xLite` must remain off on standard C3 and C3X hardware. Enable it only on a C3X Lite, then reboot the device. The setting skips the unavailable amplifier so startup is not delayed by I2C retries, uses the GPIO buzzer for alerts, disables `micd`, `soundd`, and `loggerd`, and turns off `RecordAudio`. Normal route logging is unavailable while this hardware mode is enabled.

### Indicator Control

Turn-signal output is enabled with **Panda/SPAS Indicator Output** (`CanfdBlinkerKick`). Turning it on applies from the next drive; turning it off stops at once. After updating the Panda firmware and restarting, check the real lamps first with `CanfdBlinkerKickTest` (1 left, 2 right, 5 s) while stopped in P or D with the car on and cruise off. `error:panda_rejected` in `CanfdBlinkerKickStatus` means the panda firmware is not updated.

`CanfdBlinkerKickMode` (default 1: ask the ECU first, piggyback after the stock signal if it refuses or does not answer), `CanfdBlinkerKickHoldMode` (default 0: send for the whole request), `CanfdBlinkerKickSpas2Only` (default 1: SPAS2 only) and `CanfdBlinkerKickTest` reset to their defaults at boot.

`AutoBlinkerControl` (Automatic Indication) is the carrot-wip Bluetooth-receiver setting. It stays in the menu, but the vehicle code of this build does not read it. ATC turn and lane-change signals and the lane-change and indicator buttons of a [Bluetooth remote](carrot-web.md) use the Panda/SPAS output above.

<a id="display"></a>
## Display

Display contains 32 settings. External-HUD settings control the layout and output of separate display hardware.

With `CarrotVisionEnabled` on, the external HUD and web camera view can be used together. Simultaneous video use may increase device load. See the [Carrot Web guide](carrot-web.md).

Onroad, the main UI uses CPU 6 and the external HUD uses CPU 7 with low-priority normal scheduling (nice 19). Offroad, both return to CPUs 0–3 so CPUs 4–7 can enter power save; always-on debug output follows the same rule. FPS selection, CPU selection, and realtime priority settings have been removed, and previously stored values are ignored. Actual refresh rates may fall below the output cap under load.

`ShowPlotMode` selects an on-road diagnostic graph; `0` turns it off. Modes `4` and `5` both use the primary lead vehicle (`radarState.leadOne`).

Negative relative speed means the gap is closing; positive relative speed means it is opening. Lead values display as zero when no lead is detected, and this setting changes only the diagnostic display, with no effect on vehicle control.

`ShowCameraWithCluster=0` keeps the existing default: while the external HUD is connected, the on-device camera is hidden. Set it to `1` to show the on-device camera video.

`ShowDeviceState` (Show Device Info) turns the CPU, DISK, MEM and VOLT column on the right of the driving screen on and off; a tap on that place does the same. A value turns red when the CPU temperature is above 80°C, the storage or memory use is above 85%, or the voltage stays below 11.8 V for 5 seconds. While the column is off, a value that turns red still comes up alone for its first 10 seconds. It comes up again only after the value has been normal for more than a minute.

`ShowRadarInfo` (Show Radar Info) 0 puts only a bar on the road under each driving car the radar sees, whether the front or a corner radar found it. Its colour follows the same rule as the speed number at 1: white, yellow for a car more than 9 km/h slower than yours, red for an oncoming car. The bar is as wide as the car on the screen, so it grows as the car gets closer. The car inside the lead box, standing cars and cars farther than 110 m have no bar. From 1 on, speeds are shown instead of the bars. It changes the display only, not the slowdown or lane changes.

`CarrotUiRenderer` (Driving Screen Style) selects how the driving screen is drawn. `0` is the current screen and `1` is the modern screen rebuilt in Rust. The default is `0`. A change **applies after a reboot**.

- The modern screen keeps the speed panel, guidance icons, traffic bar, signals and auto-overtake label nearly where the current screen has them. Only the boxes at the top and bottom left and the information at the right (steering wheel, device status, tire pressure) sit a little closer to the edge, and the signal assist icon and the bar at the top that moves with the steering angle are not shown. The light at the top shows the steering state and the light at the bottom the cruise state: orange while active, ivory while the driver takes over. Home, settings and the sidebar menu are unchanged.
- What differs: the road fills the whole screen without the navy border. While cruise is on, the path, the set speed, the gap squares, the steering wheel picture and the top and bottom edges turn orange. The path, the set speed, the gap squares and the light at the bottom stay orange while you take the steering wheel; they turn ivory only while you press the accelerator, or, when you turned cruise on standing still with the brake pressed, until you let the brake go. When the car slows down, red light spreads along the bottom from the middle towards both edges: the harder the car slows down, the further it reaches, and it shrinks back to the middle as the deceleration eases. The sides it has not reached keep their colour. At the hardest deceleration, close to an emergency stop (3.5 m/s² or more), the whole width is red and blinks fast. A vehicle beside or behind the car (BSD) is shown in red on that edge of the screen. A car that cuts in from the next lane gets yellow corners and ripples of light on the road, and the place where it comes into your path turns yellow. When only the camera expects a cut-in, only your path is marked. Alerts appear as a card at the bottom center and keep their size while shown. A very long alert moves slightly to the right so that it does not cover the speed panel.
- The box around the car ahead has a bright frame with a light that spreads around it. When the car is close and the box is large, the frame and the light grow a little with it, but the frame is never thicker than the line on the road that marks a vehicle beside or behind the car (BSD); only its bottom line is a little thicker. The inside of the box is slightly darkened. The meaning of the frame color is the same at any distance: orange is a car found by radar, blue by the camera alone, red by the vehicle radar (SCC).
- When a car cuts in, a yellow path grows from its lane and joins yours. It appears for about a second or longer for a car that the radar has confirmed as cutting in, or that the model expects to become the lead soon. It does not appear below 15 km/h, during your own lane change, or on the side of your turn signal. It is only a display; the slowdown is the same as before.
- The traffic light in the speed panel does not flicker when the judgement drops out or flips for a moment. Red lights up at once, green after it has lasted 0.4 s, and a lost signal keeps its last color for 2 s. It is only a display; stopping and starting are the same as before.
- If the modern screen cannot start, the current screen returns: for the rest of that boot after one failure, and until this setting is saved again after failures in three boots in a row.
- When turning it on for the first time, check the picture, alerts and touch **while parked**.

`ShowModelView` (Driving Screen Layout) is the carrot-wip comma 4 screen setting. It stays in the menu, but the C3/C3X screen of this build does not use it.

`ClusterHudBrightness=0` follows camera exposure automatically; values `1` through `100` select fixed brightness. `ClusterHudOrientation` supports only `0` (0 degrees) and `2` (180 degrees); values `1` and `3` are ignored. The running TURZX process checks both stored settings every 100 ms. Brightness applies live; a managed H.264 orientation change automatically restarts the HUD and applies it through the capture-compatible stream setup.

`ClusterHudPanelLayout=0` places the driving view selected by `ClusterHudCameraViewMode` on the left and the information panel selected by the screen, debug, and navigation state on the right. `1` swaps them, placing information on the left and the driving view on the right. The running HUD applies the setting within about one second without a restart. Modes without two side regions, such as the full-screen graph and full-screen navigation, are unchanged. `ClusterHudDebug` forces always-on output and optional debug UI or navigation input; any resulting debug or navigation information panel follows the selected layout.

While the external HUD is connected over USB, `ShowCameraWithCluster=0` switches the on-device driving view on C3/C3X hardware to a black background and skips camera-video and model-path rendering. Setting it to `1` removes that connection-specific suppression and uses the normal on-device camera and on-road rendering path. A live change takes effect within about five seconds. Speed, speed limit, driver state, alerts, and the driving-state border remain visible with either value, and the option has no display effect after the external HUD disconnects. With value `0`, `camerad` and model input continue running; only duplicate rendering on the device display is reduced.

The final `ClusterHudScreenMode` layout is:

- `-1` uses the full width only in 3D camera views `0` and `1`, with no information panel or world shift. Left-side HUD items retain their margins, right-side gauges and TPMS align to the physical right edge, and the clock, world, and turn signals use the full-display center axis. In road-camera view `2`, it behaves exactly like mode `0`, including automatic navigation/report selection and `ClusterHudPanelLayout`.

- `0` is the default screen. It shows navigation while live navigation is received and automatically shows the driving report otherwise.

- `1` is the general live-debug screen, grouping delay, torque, steering, and lateral-plan state into four 2×2 cards. In 3D camera views, the world and driving HUD use the same 1124 px driving region as mode `0`, while the four cards fill the opposite 792 px information region. The acceleration, steering, fuel, and DEF gauges plus TPMS remain inside the driving region's right edge.

- `2` is the fixed system-debug screen. Its detail card shows the network address, output resolution/frame rate, camera state, memory capacity, and per-core CPU use. Its system-health card adds 2×2 circular gauges for CPU load, temperature, memory, and disk use, plus the device pitch/yaw target and numeric angles. In 3D camera views, the world and driving HUD use the same 1124 px driving region as mode `0`, while both cards use the opposite 792 px information region. It remains fixed regardless of connected, live, disconnected, or debug navigation state and never switches automatically to navigation, `NAVI DISCONNECTED`, the route overlay, or the driving report.

- `3` disables the driving scene and shows the `ShowPlotMode` graph at large size.

- `4` fits the 3D world and driving HUD into the same 1124 px driving region as mode `0` and uses the complete opposite 792 px information region for the graph. The acceleration, steering, fuel, and DEF gauges plus TPMS remain inside the driving region's right edge. Swapping the panel layout exchanges the graph and driving regions together.

- `5` always shows the driving report.

- `6` shows external navigation fullscreen.

- `7` keeps the driving view on the left and the grayscale Nav model map on the right. It preserves the camera/3D view, speed, steering information and alerts while reusing the shared map image. Missing route, GPS, or map data produces a black image or waiting message. The display refreshes at most twice per second; this setting does not select the driving model.

`ClusterHudScreenMode=5` shows a live driving report in the information panel. In default screen mode (`0`), the same report is shown automatically while no live navigation is being received, and the navigation panel returns when reception starts. The report background, cards, outlines, primary text, secondary text, and unavailable-value colors follow the active `ClusterHudTheme`, including Auto, Dark, and Light modes. Its large card summarizes driving time, distance, average and maximum speed, the automated-driving ratio, maximum acceleration/deceleration, and hard acceleration/braking/corner counts. The small card presents CPU load, temperature, memory, and disk use as a 2×2 set of circular gauges. Its lower target plots the stored device pitch (P) vertically and yaw (Y) horizontally relative to the calibrated center while retaining the numeric angles. The driving area retains the branch, network address, and frame-rate status; the core-usage text is omitted when it would overlap the report. In road-camera view, detected vehicles are enclosed by transparent rounded frames whose border retains the existing detection color; ungrouped radar detections use smaller transparent rounded markers in their source color. Vehicle frames use one lightweight outline, and frames that would be partially projected at the screen edge or stretched by a noisy radar heading are omitted.

The external HUD follows the device `LanguageSetting` and updates driving-report, driving-mode, and navigation status labels live in Korean (`ko`) or English (`en`). Other language values, including Chinese, fall back to English. With `IsMetric` enabled, vehicle/cruise/limit speeds, navigation, radar labels, and the driving report use `km/h`, `m`, and `km`; with it disabled they are converted to `mph`, `ft`, and `mi`. Acceleration and temperature remain `m/s²` and `°C`. Both settings are polled about once per second and do not require a HUD restart.

The enlarged driving-mode text beside the speed display has no background or border and remains above the final speed digit. Its text is green for Efficiency, orange for Safety, white for Normal, and red for High Speed. The gear badge also has a transparent center, retaining only its letter and outline. The upper-left steering/LFA, Wi-Fi, and clock row keeps extra outer and inter-icon spacing, and the speed-limit sign is offset slightly left.

`ClusterHudTheme=1` (Dark) renders the normal HUD's empty background in the same pure black used behind maps and while navigation is disconnected. Auto (`0`) uses the same dark palette from 18:00 to 06:00. The road, gauges, and regular information panels retain distinct dark shades for separation and readability.

The normal external HUD also shows the current driving mode beside the traffic-state dot above vehicle speed. `MyDrivingMode` value `1` is a green Eco badge, `2` an orange Safe badge, `3` a white Normal badge, and `4` a red High badge. The badge is hidden for an unavailable, invalid, or stale `longitudinalPlan` and for values outside that range; full navigation omits it. The adjacent red or green dot is an independent model traffic-state indicator, not a driving-mode state.

The normal and road camera HUDs use the same fixed TPMS position below the acceleration, steering, fuel, and DEF gauges. The pressure font size is unchanged, with each value placed inside one of the enlarged tires of a simple toy-car diagram. The whole display is hidden only when all four pressure values are unavailable; an individually missing value shows `--`. Pressures below 31 psi are red, and no surrounding card or outline is drawn. When external navigation is active or its dashboard is connected, a green `NAV` appears below the Wi-Fi icon instead of the former lower-right `NAVI` label. The center clock, EV indicator, and fuel/DEF gauges remain unchanged.

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| On-screen Info | `ShowDebugUI` | Show Debug Info | 0 | 0~2 (±1) |
|  | `ShowTpms` | Show TPMS Info | 1 | 0~3 (±1) |
|  | `ShowPathEnd` | Show Path End | 1 | 0~1 (±1) |
|  | `ShowDeviceState` | Show Device Info | 1 | 0~1 (±1) |
|  | `ShowLaneInfo` | Show Lane Info | 1 | -1~2 (±1) |
|  | `ShowRadarInfo` | Show Radar Info | 0 | 0~3 (±1) |
|  | `ShowPlotMode` | Show Debug Plot | 0 | 0~8 (±1) |
| Path Display | `CarrotTireTrajectory` | Tire Trajectory | 0 | 0~1 (±1) |
|  | `ShowPathMode` | Show Path Mode | 9 | 0~15 (±1) |
|  | `ShowPathColor` | Show Path Color | 12 | 0~20 (±1) |
|  | `ShowPathColorCruiseOff` | Show Path Color:CruiseOFF | 1 | 0~19 (±1) |
| Brightness & View | `ShowCustomBrightness` | Onroad Screen Brightness | 100 | 0~100 (±5) |
|  | `CarrotUiRenderer` | Driving Screen Style | 0 | 0~1 (±1) |
|  | `ShowModelView` | Driving Screen Layout | 0 | 0~3 (±1) |
|  | `ShowCameraWithCluster` | On-device Camera with External HUD | 0 | 0~1 (±1) |
| Basic | `ClusterHud` | External HUD Display | 0 | 0~1 (±1) |
|  | `ClusterHudBrightness` | External HUD Brightness | 0 | 0~100 (±1) |
|  | `ClusterHudOrientation` | External HUD Screen Rotation | 0 | 0~3 (±1) |
|  | `ClusterHudMirror` | External HUD Mirror Mode | 0 | 0~1 (±1) |
|  | `ClusterHudTheme` | External HUD Theme | 0 | 0~2 (±1) |
|  | `ShowDateTime` | External HUD Clock | 1 | 0~1 (±1) |
|  | `ClusterNaviMapTheme` | Cluster Navi Map Theme | 1 | 0~2 (±1) |
|  | `ClusterNaviMapType` | Cluster Navi Map Type | 0 | 0~1 (±1) |
|  | `ClusterNaviMapFps` | Cluster Navi Map FPS | 1 | 0~3 (±1) |
| Screen & Camera | `ClusterHudEncoder` | External HUD Encoder | 0 | 0~3 (±1) |
|  | `ClusterHudScreenMode` | External HUD Screen Mode | 0 | -1~7 (±1) |
|  | `ClusterHudPanelLayout` | External HUD Panel Layout | 0 | 0~1 (±1) |
|  | `ClusterHudCameraViewMode` | External HUD Camera View Mode | 0 | 0~4 (±1) |
| Radar Display | `ClusterHudRadarInfo` | External HUD Radar Info | 4 | 0~4 (±1) |
|  | `ClusterHudRadarDisplay` | External HUD Radar Display | 0 | 0~1 (±1) |
|  | `ClusterHudRadarSourceColor` | External HUD Radar Source Colors | 0 | 0~1 (±1) |
| Performance & Debug | `ClusterHudDebug` | External HUD Debug | 0 | 0~3 (±1) |

### Carrot Vision AR

Carrot Vision provides separate **Show AR** and **AR debug** controls outside the `carrot_settings.json` catalog. **Show AR** overlays driving guidance on the Vision video and requests the additional real-time data only while it is enabled. **AR debug** adds a troubleshooting panel with sign, anchor, and draw counts, the current blocking reason, and copyable history.

The Replay event timeline also identifies Carrot Navi connection and route-session changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance. These entries are labels for reviewing transitions recorded in the replay.

<a id="system"></a>
## System

The 9 system settings cover recording, power, camera, network, maps, sound, and software menus.

Check storage use for recording and network use, heat, and privacy before enabling live streaming.

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| Record & Power | `RecordRoadCam` | Record RoadCam | 0 | 0~2 (±1) |
|  | `MaxTimeOffroadMin` | PowerOffTime | 60 | 0~3000 (±10) |
| Camera | `UseWideCamera` | Use Wide Road Camera | on | on/off |
| Network & Map | `HotspotOnBoot` | Enable HotSpot | 0 | 0~1 (±1) |
|  | `MapboxStyle` | MapboxStyle | 0 | 0~2 (±1) |
| Sound | `SoundLanguageSetting` | Sound Language | auto | - |
|  | `SoundVolumeAdjust` | Sound Volume adjust | 0 | 5~200 (±5) |
|  | `SoundVolumeAdjustEngage` | Sound Volume adjust,Engage | 0 | 5~200 (±5) |
| Software | `SoftwareMenu` | Enable Software menu | 0 | 0~1 (±1) |

## wip

Items in the wip menu are features under test. Their defaults are off or have no effect; enable them one at a time and verify them in a controlled setting.

| Section | Parameter | Title | Default | Range |
|---|---|---|---:|---|
| Under test | `ModelDecelRatio` | Model longitudinal deceleration ratio % | 0 | 0~200 (±1) |
|  | `VehicleNaviHighwayFork` | Stock navi highway exit/fork | 1 | 0~2 (±1) |
|  | `VehicleNaviRouteCurve` | Stock navi route curve slowdown | 1 | 0~3 (±1) |
|  | `VehicleNaviRouteCurveTime` | Stock navi curve arrival time | 2 | 0~10 (±1) |
|  | `VehicleNaviRouteCurveReserve` | Stock navi curve response reserve | 0 | 0~1 (±1) |
|  | `VehicleNaviAtcReserve` | Stock navi ATC response reserve | 0 | 0~1 (±1) |
|  | `AutoModeOption` | Auto mode option | 1 | 1~4 (±1) |
|  | `LowSpeedNoseIn` | Low-speed nose-in detection | 1 | 0~3 (±1) |
|  | `SlowObjectAhead` | Slow object in my lane | 1 | 0~2 (±1) |
|  | `FarLeadAccelSuppress` | Predictive acceleration limit | 0 | 0~3 (±1) |
|  | `LaneChangeStrength` | Lane Change Strength | 100 | 100~150 (±5) |
|  | `LanelessCentering` | Lane Centering | 0 | 0~200 (±10) |
|  | `LanelessCenteringAuto` | Lane Centering: Automatic Strength | 1 | 0~1 (±1) |

### `LowSpeedNoseIn` — low-speed nose-in detection

Notices a car beside us that pushes only its front into our lane in slow traffic earlier than the existing cut-in recognition. `0` is off, `1` only logs, `2` applies it and `3` also eases off early.

- With `2`, a car whose front is within 1.5 m of our centre line counts as the second lead: we slow down or stay stopped.
- With `3`, in addition, when a car keeps moving in so that it would cross our lane line within a second, we stop accelerating and, while the gap is short, slow down gently, by at most 0.5 m/s². When it does come in we slow down as with `2`; when it does not, this ends at once.
- The early easing of `3` works only at or below 20 km/h, and not while our blinker is on for that side or while you press the accelerator.
- It can also take a little speed off for a car that does not come in. Checked on logs and in simulation only, not on the car.

### `VehicleNaviAtcReserve` — stock navi ATC response reserve

When ATC slows down for a turn, exit or fork of the stock navigation, the slowdown starts earlier the larger the gap between the current speed and the ATC target speed is. The default `0` is off.

- It eases the late, hard braking just before the turn on a fast approach. A slow approach hardly changes.
- The ATC target speed, the point where it should be reached and the blinker and steering timing do not change.
- It helps little when the stock navigation first announces the turn close to it. The ATC slowdown of CarrotNavi and other navigation is not changed.
- Checked on logs and in simulation only, not on the car.

### `LanelessCentering` — lane centering

Adds a small correction to the model's steering that pulls the car toward the lane centre when the driving model holds to one side. The default `0` is off. Start with `100` on a quiet road. No restart is needed.

- On a straight the correction is at most 0.15 m/s² of lateral acceleration at `100`. `200` pulls up to twice as hard but also shakes the wheel more.
- It works above about 30 km/h. It lets go slowly as lines fade or a curve tightens, and quickly when a lane change, a blinker, an intersection turn, ATC or driver steering begins.
- While the radar sees a vehicle or an object standing or driving on the line of the side it pulls to, it lets go, and pulls again only 3 seconds after passing it. The median barrier on the left is recognised as a wall and does not count.
- It cannot know about objects the radar does not see, such as traffic cones, people or low objects. Where the model moves aside a little for one, the correction may pull back toward the centre: keep your hands on the wheel and watch.
- With `LanelessCenteringAuto` at `1` it measures the small wheel shake it causes while driving and sets its strength between 50 and 100 %. `LanelessCentering` is then the upper limit.
- It does nothing while `EnableCornerRadar` is `0`, because the lines cannot be watched then. Keep `CameraYawTrimDeg` at `0`.
- Checked on logs and in simulation only, not on the car yet.

## Signal Assistance Mode (Trial)

`SignalAssistMode` defaults to `0`.

- `0`: off.
- `1`: signal display and alerts, plus the red-light hold at a stop.
- `2`: mode 1 plus gradual slowing for red lights while moving (to about −0.5 m/s² when both leads are beyond 50 m or there is none).
- `3`: mode 2 plus CarrotNavi signal priority (navi 70% : comma 30%, route guidance and safe driving alike). A navi green releases the model's red stop only when the stop-line distance and every other safety condition match.
- `4`: CarrotNavi signal priority and the model stop correction only; the camera signal observer, display, start hold and slowing preparation are off.

A navi green alone never starts the car from a stop. Lights may be missed or misread, and assisted slowing alone will not stop the car. The driving model still controls stopping toward the stop line.

## Safe adjustment order

1. Record the current value in Carrot Web.
2. Save both a baseline profile and a file backup.
3. Write down the parameter, previous value, and reason for the change.
4. Change only one item by one `unit` step.
5. If a restart is required, restart only while parked and off-road.
6. Repeat the same test in a permitted, controlled environment.
7. Restore the previous value or baseline profile immediately if the result is worse or unclear.

See the Wiki [Tuning introduction](https://github.com/ajouatom/openpilot/wiki/Guide-Tuning) for the recommended steering and longitudinal adjustment order.

### Nav map and destinations

Open **Tools → Nav Map** in Carrot Web to view the map, search/select a destination, or clear it. Register a Public key under **Settings → Network → Mapbox** first; this feature does not need a Secret key. Destinations survive restart. Waze speed limits and camera alerts can be used alongside Mapbox routes and turn instructions. A connected Carrot navigator takes priority for speed, TBT and route; a missing Carrot route is never replaced with saved Mapbox geometry.

The map is generated onroad with usable position and guidance. USB screen mode `ClusterHudScreenMode=7` displays the same image beside the driving view, on the right. Choose CD210, Scarab or K-model Nav separately for internal inference. K-model Nav supports NOO without external hardware. Mapbox search, directions and tiles require network access and a suitable account/key. Search requests use Permanent Geocoding so selected destinations can be saved.
# Lead brake lamp observation (trial)

**Lead Brake Lamp Observation** (`LeadBrakeLights`) in Traffic Light settings
defaults OFF. ON displays/logs a central brake-lamp candidate on the immediate
radar/vision-matched lead in signal assistance modes 1/2. The USB/HUD road-camera
view shows `BRAKE?` for a candidate and `BRK ?` for unknown; unknown never means
verified brake-off. Mode 0 disables this processing too. Turns, uncertain or
missing leads, and busy signal iterations are skipped.

This is display/logging only, with no braking, stop or departure command.
The new Params key requires the normal build after updating. The current road
camera supplies 20fps. Reduced processing overhead does not establish sustained
20Hz detection; this change does not promise 20Hz or 50Hz detection.
