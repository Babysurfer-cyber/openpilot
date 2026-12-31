# Carrot Web User Guide

For Android device discovery and the ChatGPT voice setting assistant, see the [CarrotAssist guide](carrot-assist.md). Live setting reads and changes require both local device permission and ChatGPT connection authorization.

[한국어](../ko/carrot-web.md)

Carrot Web is a local web interface for viewing and managing carrotpilot from a phone, tablet, or PC connected to the same network as the device. It provides driving status, settings, logs, updates, and diagnostic tools.

> [!WARNING]
> Do not operate Carrot Web while driving. Change settings, select logs, enter terminal commands, and run tools only after parking safely.

## Connecting

1. Connect the carrotpilot device and your browser device to the same Wi-Fi network or hotspot.
2. Find the carrotpilot device IP address.
3. Open `http://device-IP:7000` in the browser.

Example: `http://192.168.0.25:7000`

Select the white button with the QR symbol on the device to show a large QR code for its current address. On C3, use the bottom-left button; on C4, use the bottom status-icon row. Scan it with a phone on the same network to connect. If the device IP changes while the QR screen is open, both the QR code and displayed address update automatically. Long addresses scale to fit instead of being shortened. The last QR refresh time appears below the address as numeric `HH:MM:SS`, with the 30-second auto-close countdown on the right. Tap the QR screen to close it, or leave it open and it closes when the countdown reaches zero.

Carrot Web is a local device-management interface. Do not expose it directly to the internet or give its address, a remote-support link, or terminal access to an untrusted person.

<a id="new-web"></a>
## The new Carrot Web

Port 7000 opens the new Carrot Web, rebuilt in Rust. There is no setting for it. The previous interface opens at the same address only when the new one cannot start, and the next boot tries the new one again.

| Menu | Main purpose |
|---|---|
| Drive | Live video with the HUD, destination and screen recording |
| Logs | Segment playback, analysis, downloads and transfers, and screen recordings |
| Settings | Carrot settings, search, favorites and change history |
| System | Updates, driving models, Bluetooth, backup and restore, diagnostics, device settings and power |
| Terminal | Local terminal |

These functions work as in the previous interface:

- **Full-resolution playback**: select `fcamera` in the log player to play the original front video. Select it again to return to qcamera. The choice is kept for the next playback. If the browser cannot play HEVC, or a segment has no original, qcamera plays instead.
- **Download a time range**: on the Logs page, choose the start and end (Korea Standard Time) and the file types to get the original segments of that time as one TAR file. The front, wide and standard video and the full log are all selected at first.
- **Download selected**: gets only the selected segments as one ZIP file. qcamera and rlog are selected at first. One file type of a single segment downloads as the original file. While the car is still recording, only the segments you picked are included. If a picked segment was removed meanwhile, **Retry** reads the list again and keeps the ones that are left.
- **Driving models**: choose from the models of this branch, such as Scarab, SC and Chronos 1.1. The choice is saved and applies after a restart.
- **Bluetooth remote**: shows the button names, the battery and connection state, and signals that are not supported yet. It follows the same rules as [Bluetooth](#bluetooth-connections-and-the-obd2-dongle) below.

The new interface also has these functions:

- **Bell notifications**: the bell at the top tells you that a reboot is required, an update is available or complete, how a log transfer ended, and which settings were added or removed. Open an entry to see what changed and to go to the related page. Added and removed settings are compared with the list this browser saw last.
- **Terminal**: a lost connection comes back by itself, and the last screen is still there after a visit to another page. After you select **Detach** or end the session, it stays disconnected. Copy, paste, the arrow keys and Enter are always in view, and an arrow key repeats while it is held. **Paste** can only insert the text (**Insert only**) or run it at once (**Run**).
- **Segment list**: an opened drive shows the newest segments first and up to ten of them at once if the screen is tall enough. The order can be changed in the log menu.

The AR overlay on the video and the terminal link for an outside helper exist only in the previous interface. The terminal of the new web is for the same network only.

If you cannot connect, check the current address and network of the device first. The sections below describe the previous interface, which opens when the new one cannot start.

## Pages at a glance

Navigation may appear as a left rail on a wide display or a bottom bar on a portrait phone.

| Page | Main purpose |
|---|---|
| Drive | Live road video, HUD and driving data, screen-recording control, and recorded-log replay |
| Settings | carrotpilot and device settings, search, favorites, profiles, and change history |
| Tools | Vehicle and language selection, web layout, Git management, backup/restore, and system actions |
| Logs | Dashcam routes, playback, analysis and upload, plus screen-recording playback and download |
| Terminal | Device terminal and time-limited remote-support sessions |

Some controls or content may be absent depending on device type, driving state, branch, and browser capabilities.

## Drive page

The Drive page displays live video and driving state. Its usual layout contains road video and an auxiliary information area. Use `Tools > Web Settings` to adjust split direction, visible areas, and content.

### Live video and HUD

With `CarrotVisionEnabled` on, you can start the web camera view while the external HUD is enabled. Simultaneous video use may increase device load; if video stutters, stop the web camera view and compare.

- Select `Start Drive Vision` to begin connecting to the camera stream.
- The HUD may show vehicle speed, set speed, speed limit, following gap, lead vehicle, and driving alerts.
- Enable or disable AR in `Tools > Web Settings`.
- If another browser owns the video stream, the page may say that it is in use elsewhere. Select `Use here` only when you intend to move the stream to the current browser.
- A parked device or unavailable camera/driving data produces a waiting state instead of live video.

The web video and HUD are reference displays. Always prioritize the vehicle's actual warnings and the road ahead.

The following-distance bar and its 25 m label show the current dynamically adjusted following target. This differs from measured lead distance and is hidden without a valid lead. See [following-gap settings](cruise-gap.md#following-gap).

### AR display and diagnostics

- Enabling **Show AR** in `Tools > Web Settings` overlays Carrot Navi driving guidance on the Carrot Vision video and requests additional real-time pose and position data only while it is enabled.
- **AR debug** shows sign, anchor, and draw counts plus the current blocking reason, and can copy or save its diagnostic history.
- The replay event timeline distinguishes recorded Carrot Navi connection changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance.

### Layout

`Tools > Web Settings > Layout` controls:

- horizontal or vertical split;
- split view, Area 1 full screen, or Area 2 full screen;
- road video or another supported content type in each area; and
- swapping the two areas.

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**, so the Drive page shows Carrot Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 Carrot Vision and Area 2 Carrot Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

### Starting and stopping a screen recording

The `Record` button on the Drive page toggles the device `ScreenRecord` state.

1. Select `Record` to start.
2. Confirm that a `REC` badge appears on the Drive navigation button.
3. Select `Record` again after capturing the required behavior.
4. Open `Logs > Screen Record` to play or download the saved file.

On the device's driving screen, tapping the car icon at the lower right starts and stops the same recording. `REC` appears above the icon while recording. The car icon is shown when `ShowTpms` is `2` or `3`.

On the modern screen a gray `REC` appears as soon as you tap, and turns into a red dot once the video is being saved. Tapping again while it is gray cancels the recording. If recording fails, `Storage full` (less than 2 GB free) or `Not recorded` is shown in the same place for five seconds.

Recordings are saved in one-minute files and are never deleted automatically. The modern screen uses about 2.3 GB per hour, so delete files you no longer need in `Logs > Screen Record`.

A screen recording helps explain what was visible, but it does not replace the raw driving log required for vehicle-control analysis. Use [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for abnormal driving behavior.

### Replaying a recorded drive

From `Logs > Dashcam`, open a segment menu and select `Replay` to display the saved road video with recorded driving data on the Drive page. Previous/next segment navigation, playback speed, HUD, events, graphs, sensor views, and raw-log analysis depend on the data stored in that segment and browser support.

Recorded replay may stop automatically when real driving begins.

## Settings page

The Settings page is divided into `Device` and `carrotpilot` tabs.

- Select a group, then an item, to change its value.
- Search by setting name or description.
- Long-press a setting to add or remove it from Favorites.
- Profiles save a group of values and allow selected values to be applied later.
- A setting detail page can show popular values, recent change history, and a verified Wiki guide.
- Risky settings display a warning, and some settings take effect only after reboot.
- Resetting defaults changes many values; make a backup first.

See [Understanding Settings](settings.md) for ranges, units, and a safe tuning order.

## Tools page

Tools contains management actions that can immediately change device or repository state.
Manage `ONNX Lane and BSD Detection` in **Settings → Driving → Steering → ONNX Lane & BSD**, not through a Tools shortcut.

### Jetson connection, IP and temperature

After Jetson integration, the **Tools → eGPU status card** in `carrot-wip` also
shows a connected Jetson's IP, temperature and current connection/error state,
even without a previous eGPU connection. Open Carrot Web using the comma IP;
the Jetson IP displayed inside the card is its management address. Expired
temperature/address readings are not presented as current values.

A healthy idle installation using the internal model without Jetson is distinct
from active inference losing its connection, a real error or excessive heat.
Do not suppress real faults to clear a warning. The eGPU model compilation button
is unavailable for a Jetson-only installation.

Jetson runtimes with automatic power setup select the board's installed NVIDIA
`MAXN_SUPER` profile at startup and configure its clocks. Power-mode selection
is automatic. A missing-profile or firmware-clock-limit message on the status
card calls for checking image and board boot-firmware compatibility. If the
message requests a reboot, fully reboot Jetson while parked. Setup results and
available profiles are also recorded in the route log.
`Non-Super boot firmware` indicates that the board is running a regular-mode
boot configuration. Check the Super boot configuration. GitPull on existing
images updates power-mode selection. Initial model preparation also takes time
to build the recipient's TensorRT engine.

The `v0.6.0-super-auto-preview` checks the Orin Nano 8GB developer kit
on SD startup. When needed, it stages the included NVIDIA 36.4.7 Super capsule
and automatically reboots. The next boot verifies firmware status, Super identity
and GPU clocks before model preparation. Keep power connected throughout the
firmware update. The USB boot screen reports failures, and DATA retains installation progress.
Boards unable to boot a JetPack 6.x SD require NVIDIA's prerequisite firmware
upgrade. Physical firmware installation and boot remain unverified for this preview.
See the [automatic firmware SD download and validation scope](https://github.com/ajouatom/openpilot/releases/tag/jetson-super-auto-sd-20261112).

Download the installer ZIP from the release above, extract it fully, and run 01,
then 02. Image preparation and the USB-C fix are automatic. Wi-Fi settings come from the connected
comma, so changing its SSID/password does not require removing the SD card.
The existing P-gear summary display remains intentional. See the guide's preview
notice for physical validation limits of each installation path.

### Quick actions

- `Car Select`: choose the vehicle maker and model.
- For the 2026 electric Staria, select `Hyundai Staria EV 2026`. Its accelerator and gear decoding differs from `Hyundai Staria 2023`; an existing selection is not migrated automatically. Reboot after selecting it, then check gear/pedal indications and CAN errors while parked.
- `Language`: change the Carrot Web language.
- `Web Settings`: configure the Drive layout, video, HUD, AR, and other web-only display options.
- `Info`: view and copy the device type, branch, commit, identifiers, and network information.

### Bluetooth connections and the OBD2 dongle

In **Tools → Bluetooth** (Bluetooth connections) choose a use for each device: a Bluetooth remote or the OBD2 dongle.

Remote buttons follow the same rules as the wheel buttons and the indicator lever. They work **only while cruise is active**. With cruise off no button does anything, so turn cruise on with the wheel buttons. Valid CAN and D are required, and the wheel buttons and the lever have priority.

| Remote action | What it does |
| --- | --- |
| Cruise +/− | The same speed steps as the wheel +/− |
| Long +/− | 30 km/h steps, about one a second while held |
| Cruise cancel | Disengages openpilot. The automatic cruise setting does not turn it back on. |
| Gap, LFA | The same as the wheel buttons |
| Carrot Cruise | Each press turns it on or off. Off returns to the saved speed. |
| Paddle decel | Cruise off and ready with paddle deceleration (the same as `PaddleMode` 2) |
| Lane change left/right | Turns the signal on, waits until it is really lit, then changes lanes under the lever one-touch conditions (torque, blind spot, lane line and delay settings). Canceled if the signal is not seen within 3 seconds. |
| Indicator left/right | Three flashes only. Never changes lanes. |

- The lane change and indicator buttons need **Panda/SPAS Indicator Output** (`CanfdBlinkerKick`) to be on.
- Using the indicator lever or hazard lights, or steering the other way, ends the lane change at once. One press is one lane.
- If cruise is disengaged before the lane change starts, the request and its signal end together. A lane change already under way keeps its signal until it is done.
- A lane change to the same side is accepted again one second after the last press. Anything quicker is treated as a bouncing contact and ignored.
- Five or more presses within one second are treated as a fault and lock the remote. **Bluetooth Remote Locked** appears with a sound, and the remote unlocks after five seconds without a signal. Cruise cancel still works while it is locked. Steps of a wheel or knob are not counted.
- A stuck button or a fault that keeps sending signals never turns a disengaged cruise back on.

- Plug a Bluetooth ELM327 dongle into the OBD port and close the phone app. The dongle accepts one device at a time.
- Stationary with cruise off, scan and press `Use as OBD2 dongle`. A BLE dongle needs no pairing.
  A dongle that asked your phone for a PIN uses `Use as OBD2 dongle (PIN pairing)`.
- Choosing the dongle turns OBD logging on; there is no separate setting. `Not used` or `Delete` turns it off.
- It connects only while driving. With the ignition off it releases the dongle so the phone app can connect again.
- Values are logged as `obdData` and only displayed. They are never used for vehicle control.
- C4 side column: on EVs pack voltage, power, BMS limit, battery temperature and the tires; on other cars the tires only.
  While connected, the first tap names each value for 5 seconds.
- The Carrot Web drive view tire badge prefers the dongle's values and falls back to the car's TPMS after 5 seconds without data.
- **Tools → OBD diagnostics (beta)** only **reads**: live values, cell voltages, ECU data, OBD standard values, trouble codes
  and module identification. It never clears trouble codes or sends write requests.

The EV values were checked on an Ioniq 5 PE. Other cars read the OBD standard (Mode 01) only, not yet verified on a car.

### Git Commands

- `git pull`: fetch and integrate new commits for the current branch.
- `git sync`: synchronize with the remote branch; local work may be cleaned up.
- `git reset`: move or reset code changes to a selected reference.
- `git log`: inspect commits and choose a commit or branch.
- `change branch`: choose a local or remote branch.
- `reset repo`: forcibly reset repository remotes and branch state.

> [!CAUTION]
> `git sync`, `git reset`, and `reset repo` can discard local code changes. If you do not understand the action, do not run it. For a support request, read the current branch and commit from `Info` instead.

### User / System

- `Reset Calib`: clear camera calibration and start calibration again.
- `capture tmux`: capture the current tmux log and download it through the browser.

This build does not send diagnostic logs to a server. When a process exits abnormally, its tmux log is stored on the device in `/data/carrot/process_crashes` (the latest 20). Nothing reports the device's local IP address to an external server.

- `install required`: check and install packages used by optional Carrot Web features.
- `delete all videos`: delete screen recordings.
- `delete all logs`: delete stored driving logs.
- `Rebuild All`: rebuild and restart the software.
- `reboot`: reboot the device.

After deleting logs or videos, Carrot Web cannot replay or upload them for analysis. Complete any support upload first.

### Settings backup and restore

The page provides file backup/restore, QR backup/restore, setting-value copy, and a full value view. Compare current and backup values before restoring. A backup from another vehicle or an older branch can have different meaning or recommended ranges even when parameter names match.

### System command field

The command field at the bottom of Tools accepts only server-allowlisted Git management or inspection commands and diagnostics such as `df`, `free`, and `uptime`. Output appears in the panel below it. Prefer the prepared buttons for routine device operations.

## Logs page

Logs has `Dashcam` and `Screen Record` tabs.

### Dashcam

- View a card and time range for each drive.
- Expand a card to see segments of about one minute each.
- Select a segment to play its road video.
- The segment menu offers recorded-drive replay, log upload, and original file downloads.
- `Drive Report` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings.
- Pick segments with the checkboxes, Select all, or range selection, then use `Download` to get only those segments as one ZIP. Each file type shows its size. One file type from one segment downloads as the original file.
- `Download dashcam range` gets the front, wide, and standard videos and the full log between a start and end time as one TAR.
- The top-right Logs menu provides sorting and quick upload of the newest 2, 5, or 10 completed logs.

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides reconnect, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys.

Terminal commands run immediately on the device and can have a much wider impact than prepared Tools actions. Do not enter a command you do not understand. If disconnected, try `Reconnect` first. `Clear` only clears the visible terminal display; it does not delete device files.

### Remote support

`Support` creates a time-limited terminal session for an external helper.

1. Enter a short symptom note.
2. Choose only the required duration—normally 15 minutes, 30 minutes, or one hour.
3. Prefer `Approve each` for command permission.
4. Send the support link and PIN only to the designated helper.
5. Read every command shown on the device and approve only what is required.
6. Select `Stop` as soon as support is complete.

Use `Allow all` or an unlimited session only if you understand the risk and will monitor the entire session. Never post the link or PIN in a public channel.

## Connection and display troubleshooting

1. Confirm that the browser and device are on the same network.
2. Check whether the device IP address changed.
3. Confirm the `http://device-IP:7000` address format.
4. Check whether a public Wi-Fi network blocks traffic between clients.
5. Refresh the page. If needed, reboot the device and wait for its services to start.
6. Include device type, vehicle, branch, commit, occurrence time, and exact error text in a support request.

If only video is missing, check whether another browser owns the stream, whether the device is ready to provide camera/driving data, and whether the browser supports the required video codec and WebRTC.

## Related guides

- [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md)
- [Understanding Settings](settings.md)
- [Buttons and Presets](buttons-presets.md)
- [Speed and Deceleration](speed-deceleration.md)
- [Cruise and Following Gap](cruise-gap.md)
- [Radar Tracks and Corner Radar](radar.md)

### Driving model selection (`carrot-wip`)

In Tools, open **Change model**. Internal and external choices save separately.
Choose Scarab (default), K-model Nav or CD210. ms-xy1.0 runs only these built-in models.
Park and restart comma for an internal change. Scarab and K-model Nav compile on first use. If preparation fails, CD210 runs for that boot.
The optional CD210 signal observer is unavailable on Scarab and K-model Nav.

The shared eGPU and Jetson choices are N16 Nav (default), Flip Flop, Light speed, Light speed 2 and Springbock.
Saving does not switch a running model. With ignition off and internet available, reboot
both comma and Jetson to download, verify, and apply the choice. A new Jetson model also
needs engine preparation. The eGPU downloads the official precompiled PKL without
recompiling the driving model itself.

`NOO supported` identifies models accepting route images and navigation inputs. Currently
external N16 Nav and internal K-model Nav support these inputs. This label does not establish current
route validity or driving performance. MD v3 has been retired from the list. Flip Flop uses
the official ONNX replaced on 2026-10-24; its hash differs from the historical MD v3 ONNX.

Choose a model in the dropdown to save it for the next reboot. The list is maintained by
the developers; user hide, delete and restore controls are not available. Catalog updates
arrive through Git Pull. Retired choices disappear from the list and their unused files
are cleaned up automatically while offroad. A running retired model remains protected
until the next boot selects the default and delivery switches the installed active model.
Jetson cleanup waits for an offroad connection and preserves an ONNX used by any available
model. Only the selected model is loaded into GPU memory.
