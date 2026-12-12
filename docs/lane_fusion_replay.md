# ATC and automatic overtake lane-fusion replay

The replay compares the original lane number with a two-lane topology hypothesis. The hypothesis runs in the offline tool. The on-device model, ATC, automatic overtake and return, target-space checks, navigation sources, settings, and CAN code use their original implementation.

## Inputs and interpretation

- The rlog `modelV2` carries four lane stripes, two road edges, line probabilities and lateral uncertainty. The hypothesis compares the left and ego lane widths along the same forward x coordinates and requires an observable left edge beyond the neighboring stripe. This distinguishes a consistently marked lane from a taper that looks wide at one point.
- A close right road edge can enclose the ego lane. When the margin is wider, a fresh OEM boundary must also corroborate it. A visible right lane, absent outer stripe, inconsistent profile, or unknown edge prevents a new two-lane hypothesis. A fresh white dashed left divider is required for this branch. A blue divider keeps the existing bus-lane policy.
- `carState.navLinkClass` identifies the road context. The 0x4B4 count is the map's **total**, validated by a recent 0x4A3 and a valid 0x4B4 position receipt within 1 second. Counts 0 and 15 are unknown. A mapped count of two only corroborates the observed geometry. IC/JC do not receive the experimental hypothesis. Existing ATC and automatic-overtake road policies still differ.
- The original 3-second `LaneNumber` confirmation also applies to the comparison. Losing corroboration removes the hypothesis on that frame. A change in context or gap in the model stream drops accumulated evidence. The recorded FSM still supplies the lane-crossing context. The tool uses unknown bus operation where it has no reconstructed jurisdiction and schedule.
- The original width tests (3.4 m on highway links, 2.9 m for ATC off them) remain visible alongside the topology. The replay checks the original automatic-overtake start predicates and target-side safety separately. A lane-count gate release means the other checks can be evaluated. It does not certify the target lane or assert a steering command.

## Reproduction

Run against the rlog schema from the recording commit. Specify consecutive segments in order, or use a ZIP with the original segment directory names and `rlog.zst` files.

```sh
python -m openpilot.tools.replay.lane_fusion_replay --all-frames --start 15 --end 50 rlog.zst
python -m openpilot.tools.replay.lane_fusion_replay --all-frames 00000dc0--74269331b7-selected-rlog.zip
```

The default output samples once a second and includes per-segment frame counts. `--all-frames` includes every comparison. Each record shows the current CAN and vision evidence, lane numbers, request phase and direction, previous numerical width checks, relevant radar and BSD status, and the recorded ATC/automatic-overtake state. The overtake simulation uses the recorded state and initial params with navigation ages derived from logger timestamps. Live SubMaster receipt times and mid-route setting changes are unavailable. The published model fields are the evidence of what the car actually did.

## EV6 comparison at `604d295d6d62178f686e679c101190fe2bcb0b76`

| Scenario | Original estimate | Offline comparison |
| --- | --- | --- |
| ATC left request, 30.08 s, 199 m | Map count 2, initial left stripe 3.07 m raw / 2.58 m average, ego unknown. Of 276 request frames, 262 had unknown ego lane and 14 had an unconfirmed lane. | First confirmed gate evaluation at 35.08 s, 136 m. In 53 frames (35.08–37.68 s) the numerical gate would allow evaluation. It held again when the geometry stopped corroborating the layout. |
| Actual left turn | At 44.08 s the guidance had become a turn. Around 46.22 s it reported physical lane 1 and blocked a further leftward lane change. | The ATC command and published turn behavior are unchanged. A lane-change gate is not a turn command. |
| Automatic overtake, segment 15 from 50 s and all of 16 | In 1,400 frames, the 120 km/h setting and the slow radar lead were compatible with overtaking during the initial interval. The 3.4 m average repeatedly prevented confirming lane 2. Recorded overtake state stayed IDLE. | 282 additional frames reached HIGH physical/general lane 2. The pre-arm predicates passed in 163 additional frames, all of which still failed the original left lane width check. Other confirmed samples were held by decel control or slower traffic on the left. Later, 16 original eligible frames still failed the dashed-divider check. |

Raw CAN in all three segments contained 0x4A3, 0x4B4 and OEM camera 0x2A4. In the ATC segment the map changed from one lane to two during preparation. In both highway segments it remained two. The map therefore corroborates scale and consistency. It cannot specify where ego is within the road.

Synthetic checks cover visible 2.67–3.55 m lanes, wide shoulders, a taper and pocket, an extra right lane, stale inputs and invalid probabilities, lane 1, IC/JC, blue markings, repeated frames, changed map count, and unchanged target-width and BSD checks. The two supplied drives do not independently validate every merger, turn-only lane, intersection or bus-lane layout. No thresholds for actuating control were evaluated or changed in this comparison.
