# NaviCore — Config Tool

The browser GUI at [`config_tool/index.html`](../config_tool/index.html). ~16 500 lines of
HTML + CSS + inline JavaScript in **one file**, no build step, no framework, no bundler.
Published to GitHub Pages and openable straight from disk.

Related: [PROTOCOLS.md](PROTOCOLS.md) · [CONFIG_SCHEMA.md](CONFIG_SCHEMA.md)

---

## 1. Why one file

The tool must run from `file://`, from GitHub Pages, and from a droid owner's laptop with
no toolchain. Everything is inline; the only siblings are:

| File | Role |
|---|---|
| [`flasher.js`](../config_tool/flasher.js) | ESP32-S3 flashing via esptool-js (loaded on demand from CDN) |
| [`serial-hub.js`](../config_tool/serial-hub.js) | `WcbSerialHub` — shares one Web Serial port across same-origin tabs |
| [`cmdlib/`](../config_tool/cmdlib/) | Vendored command library: `droidnet/` (third-party boards) + `navicore/` (native verbs) |

`index-Old.html` and `index1.html` are frozen snapshots nothing loads.

**There is no build step, so a syntax slip silently breaks all event wiring.** After every
edit run:

```
node C:\Users\ghulette\tools\jscheck.js config_tool/index.html
```

It compiles each inline `<script>` with `vm.Script` (parse only), catching brace/quote
imbalances and the `</script>`-inside-a-string mistake that the HTML parser turns into a
premature script close.

---

## 2. Connecting

Three transports, chosen in the connect modal:

| Mode | Function | What it talks to |
|---|---|---|
| **Direct USB** | `connectDirect()` | A NaviCore over Web Serial |
| **Via WCB** | `connectViaWcbOpt()` | A tethered bridge WCB that relays to NaviCore at slot 20 |
| **Shared port** | `connectSharedPort()` | A port already owned by another same-origin tab |

Transport is auto-detected at connect. **The first line on a fresh port is `?REC`, never JSON**
(`openPortAndStart()`, `identifyDevice`): a WCB runs any console line that starts with neither
`?` nor `;` as a broadcast out of its serial ports and onto the mesh, so the old direct probe's
bare JSON PINGs reached whatever device sat on a tethered WCB's ports (D-NC70,
`nctool.board_usb_probe_no_broadcast`). Bare `?REC` is read-only on both: a NaviCore answers
`[REC] state=…` (its unknown-command echo keeps the `?`, so `Unknown command: ?REC` counts as
one too), a WCB `Unknown command: REC` — it strips the `?` — and `Type '? ?' for help`. A
NaviCore older than `?REC` answers nothing. A NaviCore gets the direct PING
probe and no fall-back to Via WCB; a WCB goes Via WCB at once and stays there even if NaviCore
never answers through it; a port where neither spoke (a doorway forwarding only JSON, a board
still booting) gets the PING probe below. The probe is skipped when the caller forces Via WCB
or forbids bridging (the post-flash reconnect).

**The link a PONG came over is read from the PONG, not from the phase it lands in.** A
relayed PONG carries the NaviCore's mesh `id`; a direct one never does (`_pongRelayed`,
[PROTOCOLS.md §2](PROTOCOLS.md)). Each probe phase still takes an epoch (`_pongEpoch`) so it
counts only a reply that arrived during it, but a board that answers *late* (stalled
`loop()`, a busy USB host) replies after the direct phase gave up, during the Via-WCB probe —
and credited to that phase, the tool concluded it was bridged, reporting "Connected via WCB"
**with no WCB attached**. That is not cosmetic: Save strips WCB Network over the bridge, so a
misdetected session silently refuses to write those settings. A direct PONG in the bridge
phase now returns the session to Direct USB (`nctool.pong_epoch_slow_direct`). The other way
round, a **relayed** PONG answering the *direct* probe means the port is a WCB or relay
doorway that put the bare PING on the mesh: the tool switches to Via WCB, which also gates
USB OTA — `?OTALOCAL` is a `?` command a doorway runs itself, so an OTA "to the NaviCore"
would have targeted the WCB (D-NC30, `nctool.doorway_pong_misdetect`).

An auto-switch is also announced now, in a toast and the terminal. Changing transport changes
behaviour, and if the user did not plug in a bridge it is a misdetection they need to see.

Transport is **UI state as well as protocol state**. `viaWcbActive` gates which of the four
firmware buttons are enabled — flash, wipe and USB OTA need a direct link; relay OTA needs the
bridge — so **every site that assigns the flag must call `_updateFirmwareBtnState()`**. There are
four: `openPortAndStart()`, `connectSharedPort()` (its failed-attach path), the disconnect path,
and `onViaWcbToggle()`. Only the last used to, and a *successful* direct-USB auto-detect never
calls the toggle at all, so a USB reconnect after a Via-WCB session kept the dead session's
buttons: "Update over WCB" as the only enabled option.

**On a WCB every line the tool writes must be `;w20,`-wrapped or a `?` line.** A WCB runs any
other console line as a broadcast — out of each serial port with broadcast output, and onto
the mesh. So "Via a WCB" raises `viaWcbActive` **before** `sharedHub.join()`: the hub's state
event can open the port during the attach wait, and `onSharedState()` → `setConnected(true)` →
`startWcbStatusPoll()` sends its first `GET_WCB_STATUS` at once, which went out bare when the
flag was raised only after the wait (D-NC71, `nctool.via_wcb_nothing_bare`).

**`WcbSerialHub`** (`serial-hub.js`) exists because a Web Serial port can be open in exactly
one browsing context. One tab wins a Web Lock and becomes leader, owning the physical port;
followers proxy raw bytes over a `BroadcastChannel` and the leader mirrors reads back.
Leader failover rides the lock queue. Two constraints are deliberate:

- **All tabs must be same-origin** — that is the entire reason the Pages deploy publishes
  the tool under `greghulette.github.io`, alongside the WCB Wizard.
- **DTR is never asserted and there is no visibility handoff.** A WCB reboots on DTR, so
  either would reset the bridge board mid-session.

Flashing needs the raw port, so only the leader tab can flash. Firmware-flash buttons are
disabled while Via WCB is active.

**Page teardown releases the port.** A `pagehide` handler (`_releaseSerialOnUnload()`) deasserts DTR/RTS and closes, because a refresh otherwise abandons an open port and the CDC control lines settle wherever the driver leaves them — and on a NaviCore v2 (native USB, no bridge chip) those lines are what the USB Serial/JTAG peripheral watches to reset the chip. It also calls `sharedHub.leave()`, whose cross-tab `bye` posts synchronously so a follower can take a shared port over without waiting out the Web Lock.

Link loss (sleep, unplug) is caught by `handleLinkLost()` → `tryAutoReconnect()`, gated on
`_wantAutoReconnect` so a deliberate disconnect never re-opens the port. It is reached from
**both** directions: a fatal read error in `startReading()`, and a fatal write error in
`sendLine()` — a `read()` on a lost device can hang forever without ever rejecting, so the
write side is often the only thing that notices.

---

## 3. Layout

Eleven tabs (`data-tab=…`): **general, channels, logical, transmitter, wcb, audio,
maestro, wled, smoothing, serial, firmware**, plus modal editors:

**audio** holds all three sound destinations — HCR vocalizer, MP3 Trigger, DFPlayer Mini —
in one pane. It replaced the separate `hcr` and `mp3` tabs; `setConfigTab()` remaps those
stored names (and `dfplayer`) to `audio`, because a stale `rcConfigLastTab` in localStorage
would otherwise hit the unknown-name fallback and dump the user on **channels**.

| Editor | Entry point |
|---|---|
| Button / switch / knob action editor | `openModal()` → `buildTierCard()` → `buildActionRow()` |
| Command library browser | `openCmdLibrary()` |
| Clips library | `openClipsModal()` |
| Timeline editor | `openTimelineEditor()` |
| Action timeline (inline in a button tap's or switch position's card) | `setActionTier()` / `setSwitchTier()` → `_atBind()` |
| Cheat sheet | `openCheatSheet()` |
| Calibration wizard | sends `CALIB` on/off to mute dispatch, reads values from `PWM_UPDATE` |

The terminal is a resizable split pane; in Via WCB mode it grows a second column for raw
CLI to the bridge WCB. Debug chips map to the firmware's `SET_DEBUG_FLAGS` bitmask, so
turning a category off actually silences the board rather than hiding lines client-side.

### Motion layer

Open/close animation for the overlays, terminal drawer, Monitor sidebar, mode tabs and
transmitter zones. Every visual is CSS — the **MOTION LAYER** block at the end of the main
`<style>` (`nc-*` classes, `--nc-*` variables, `@keyframes nc*`). The JS **Motion layer**
section (`ncShow`, `ncHide`, `ncOpenActionModal`, `ncCfgIndicator`, `ncModeChanged`,
`ncFoldSidebar`, `ncInitRail`) only sets those classes and origin variables.

| Surface | What moves | Hook |
|---|---|---|
| Action modal (`#modal`) | grows out of the clicked control (`.nc-zoom`), which pulses (`.nc-src`); shrinks back into it on close; Apply flashes it green (`.nc-saved`). Each tier (Single / Double / Triple tap / Long press; a switch's Down / Mid / Up) has its own colour (`--nc-tier`) on its tab, count, card and row stripes; a tier switch is a short cross-fade with a 10 px drift toward the side you moved, and `ncTierDir()` eases the container height (kept gentle on purpose — a bigger slide, 3D turn or per-row stagger read as jumpy). Action rows inside a tier are one line each, numbered on the line in the colour of the device the action reaches — the action timeline's colour (`--ar-c`, §7b) — so a row and its dot match | `openModal` / `openSwitchModal` / `openKnobModal` → `ncOpenActionModal(sel)`; `closeModal`; `saveModalDispatch`; `setActionTier` / `setSwitchTier` → `ncTierDir` |
| Config window | unfolds down from the Config button (`.nc-drop`); one indicator slides to the active tab; each tab has its own colour (`--nc-tc`), copied to `.cfg-body` for the pane's title bar and headings; pane blocks rise in | `openHwSetup` / `closeHwSetup` / `setConfigTab` |
| Connect | grows from the Connect button; picking a method flies it into the status light (`.nc-fly`), which spins (`.connecting`) until `setConnected()` rewrites its class; green burst on link | `openConnectModal` / `closeConnectModal(toDot)` / `connectDirect` / `connectViaWcbOpt` |
| Other overlays | fade + pop in, fade out (meshstats, clips, timeline, timeline action, command library, calibration) | `ncShow` / `ncHide` |
| Mode tabs | the mode colour floods the tab (`::before` clip-path), a wave leaves the tab, configured outlines recolour left→right, and a glow in the mode colour sits behind the transmitter (`.tx-wrap::before`, cross-faded through the registered `--nc-mode-glow` — a background layer, not a filter on the SVG, which would re-rasterise it on every live-activity flash) | `setEditingMode` → `ncModeChanged` |
| Terminal drawer | springs up, drops away; header controls pop in; flowing colour edge; NaviCore / WCB pane chips in blue / orange; debug chips lit in their category's colour; lines slide in with a flash and keep a gutter in their type's colour | `setTerminalOpen` |
| Live channel monitor | one colour per channel, eight hues cycling down the list (CH1 blue … CH8 cyan, again from CH9) on a slim glowing bar; the control name takes its channel's colour; the matrix channel keeps its amber bar | CSS only (`#channels-grid .ch-row:nth-child(8n+k)`) |
| Monitor sidebar | sections fold away a beat apart, width eases to 42 px, a rail of live status lights pops in | sidebar toggle → `ncFoldSidebar`; `ncInitRail` |

Rules that are easy to break:

- **An overlay keeps `.open` through its close animation** (`.nc-closing` marks it, ≈280 ms),
  so code that tests `.open` still sees it until it is gone. The flip side: **every open path
  for an overlay closed with `ncHide()` must use `ncShow()`**, which cancels the pending close.
  A bare `classList.add('open')` inside the close window is undone when the timer fires. The
  terminal drawer follows the same rule, and its top-bar toggle treats `.nc-closing` as closed.
- **The action modal is aimed at whichever transmitter model is showing.** The X18, TwinXLite
  and X20 groups share zone classes and `data-btn` / `data-sw` / `data-knob` ids (some ids appear
  in more than one group; the X-Lite D-pads have two zones per slot). `ncZone()` uses the clicked
  zone, else the first match with client rects — only the active `.tx-model` group has any. A new
  model needs nothing here as long as its zones use the same classes and ids.
- **Configured button outlines are the mode colour**: `updateButtonHighlights()` writes
  `var(--nc-mode-color, var(--accent2))`, and `ncModeChanged()` sets `--nc-mode-color` on
  `<body>` (plus once at load, because `setEditingMode` early-returns for the starting mode).
- **The left→right recolour runs only while `.tx-wrap.nc-sweeping` is on** (≈0.9 s after a mode
  change). The same stroke carries the 10 Hz live-activity flash, which must stay instant; a
  permanent transition there would smear it. Each zone's delay (`--nc-sweep`) is measured from
  its SVG x the first time its model is visible.
- **The sidebar's end state is still exactly `.collapsed`** (42 px, sections `display:none`), so
  the drag handle's "dragging un-collapses" path is unchanged. The dragged width lives in the
  inline style and is restored after each fold. The rail mirrors `#sbus-dot` and the
  `.wcb-chip-dot`s through `MutationObserver`s rather than hooking their renderers, so it cannot
  drift from the expanded sidebar. It is dots only (no text fits in 42 px); each WCB dot
  carries its chip's name and state as a hover tooltip.
- **`prefers-reduced-motion: reduce`** turns every animation and transition here off (CSS) and
  makes `ncHide` / `setTerminalOpen` / `ncFoldSidebar` skip their timers — instant open and
  close, as before the layer existed.

---

## 4. Function map

Where to look when changing a given area:

| Area | Key functions |
|---|---|
| Inbound message routing | `handleBoardMessage()` — the switchboard for every board reply |
| Read loop / framing | `startReading()` |
| Outbound | `sendLine()` (raw, serialised, 512 B USB chunking) · `sendJSON()` (adds `sys:1`, wraps `;w20,`, fragments) |
| Config load | `applyConfig()` — also the migration point for older config shapes |
| Config save | `saveConfigToBoard()` + `_diffConfigBranches()` / `_diffMappings()` |
| Live monitor | `updatePWMDisplay()`, `updateChannelsGrid()`, `updateTransmitterAnimation()`, `markActiveChannels()` |
| Mesh status | `renderWcbStatus()`, `startWcbStatusPoll()`, `_maybeRequestWcbMeta()`, `_wcbPortTooltip()` (hover = that board's serial-port map) |
| Mesh stats | `_meshStatsChipLine()` (sidebar per-board), `_meshStatsGlanceHtml()` (footer), `renderMeshStats()` (modal table), `_meshStatsMergePage()` (paged reply), `requestMeshStats()` · `_statsReport()`, `renderStatsReport()` (the saved `?STATS,RPT` push setting) |
| Action rows | `buildActionRow()`, `renderArgs()`, `_renderMaestroActionArgs()`, `renderHcrParamFields()`, `renderMp3ArgField()` |
| Wire-command row (command + "Send to") | `_appendCommandView()` — shared by the tier rows *and* the timeline popover; `readActionFromFid()` reads it back |
| Command library | `ncCommandLibrary()`, `ncEncodeCommand()`, `ncDecodeCommand()`, `_cmdlibDestFieldHtml()` · live sequence source: `_wcbSeqRefresh()`, `_wcbSeqOptionsHtml()`, `_wcbSeqFieldHtml()`, `_cmdlibApplySeqSource()` |
| Maestro panel | `renderMaestroLocations()`, `_importMaestroFile()` (Control Center XML), `_maestroChInfo()` |
| Smoothing | `renderSmoothingPane()`, `_smoothProfiles()` |
| Clips | `clipsRefresh()`, `_clipListFeed()`, `renderClips()`, `clipRename()`, `clipDelete()` |
| Timeline editor | everything prefixed `_tl*` |
| Action timeline (§7b) | `_atBind()` / `_atUnbind()`, everything prefixed `_at*` / `AT_*`; the rows' lines `buildActionRow()`, `_arPaintTier()`, `_arOpen()`, `_arSettle()`; the tier test `_testTierActions()` |
| Fragmentation (receive) | fragment envelope handling in `handleBoardMessage()`, `_fragProgress()` |
| Bulk push | `_bulk*` family |
| Flashing | `flasher.js` → `flashFirmware(port, callbacks)` |

---

## 5. Save flow

Saving is diff-based, and the guard rails exist because each failure mode actually happened:

1. **`_configLoaded`** must be true. Before the first `CONFIG` arrives, `config.*` holds the
   file's static defaults; saving then would push `deviceId=3` and cut the bridge cord.
2. **`_configBaseline`** is a deep clone taken every time `CONFIG` arrives and refreshed
   after each successful save.
3. **`_stringifyStable()`** sorts object keys before comparing — plain `JSON.stringify`
   preserves insertion order, which differs between the spread-rebuilt config and its clone
   and produced a false diff on every save right after a load.
4. **`_diffConfigBranches()`** ships only changed top-level branches, and **sub-diffs
   `mappings` per button**. Without the sub-diff, one action edit marks all 108 mappings
   dirty — ~40 fragments over the bridge, enough to trip the board's task watchdog.
   Firmware rebuilds each *present* button key wholesale and leaves absent ones untouched,
   so a partial object is correct. A deleted button ships as `{}` to clear the slot.
5. **`_hwSetupBaseline`** is snapshotted when the Config window opens, so render-time
   padding cannot fabricate a phantom "unsaved changes" prompt on close.
6. **`_postFlashReload`** re-snapshots after a flash reconnect for the same reason.
7. The result is reported by a **toast driven by the board's actual ACK**, not by a
   terminal line the user never reads.
8. **An editor's Apply writes the object in the shape `rcConfigToJSON` prints it**: a
   field the firmware omits at its default is omitted (a knob's `smoothProfile` -1,
   `easeSwitchOverride` false, an output's `midClosed` false and `releaseIdleMs` 0), every
   field it always prints is written (an output's `maestroCh`, HCR Volume included),
   booleans are `true`, and a stored value the editor has no option for (an HCR `fn` it does
   not list) keeps an option of its own. Otherwise opening an editor and applying it
   unchanged differs from the baseline, and the next Save ships that branch
   (`nctool.noop_apply_every_editor`).
9. **Refresh asks before it discards unsaved edits** (`_configUnsaved()`): the `CONFIG` it
   pulls replaces `config` wholesale. Declined, nothing is sent.
10. **Each save carries a `saveId` that the ACK echoes**, and an ACK for any other id is
    ignored. On the wire it is `_saveWireId(n)`: a random per-tab base plus the tab's own
    count `n` (`_pendingSaveId`). Every tab reads every ACK on a shared WCB, so ids that
    counted from 1 in each tab let one tab's ACK confirm another tab's save
    (`nctool.multi_tab_save`).
11. **Via WCB, Save never sends what the firmware strips** from a bridged `SET_CONFIG`
    (`_stripBridgedPayload`): the `wcbNetwork` transport fields (`WCB_TRANSPORT_KEYS` —
    deviceId, octets, password, quantity, channel, region) and the droid-WiFi settings
    (`WIFI_RADIO_KEYS` — `wifiEnabled`, `wifiSsid`, `wifiPassword`, `wifiToken`). It says so
    (*"WCB Network and Droid WiFi changes were NOT sent"*) and keeps those values **out of the
    pending baseline**, so the edit stays unsaved instead of vanishing: had the tool sent them,
    the board would have dropped them while the ACK advanced the baseline over them. Through a
    WCB doorway — Intellex forces Via WCB there — those settings therefore change only over USB
    or the droid's own WiFi. `chanSync` is not among them and travels.

### Verified clip download

`clipDownloadVerified(name)` is the path anything that *stores* a clip must use — the ⤓
button on a Clips row today, backup/restore next. It is separate from the timeline editor's
downloader on purpose.

The editor accepts whatever arrives and compares counts at the end. **That cannot support
retry**: a re-requested range that partly arrives twice nets a shortfall of zero while events
are still missing. So this uses the ranged protocol (see
[PROTOCOLS.md](PROTOCOLS.md#ranged-clip-download)) — every event carries its absolute index,
completeness is a **set check over 0..count-1**, and only genuinely missing indices are
re-requested.

Three things make it refuse rather than return partial data:

- **`fc != count`** — the clip is truncated on the board (`loadClip` silently caps at the
  buffer size), so `count` alone would call a short read complete.
- **A changed `fp`** between the probe and any range — the buffer was replaced mid-assembly.
  A Record or Play trigger on the transmitter will do exactly that, and splicing ranges from
  two different buffers yields a plausible, *wrong* clip.
- **An incomplete set after the retry budget** — reported with the missing count.

**It never writes a partial file.** A clip file that is quietly short is worse than no file:
you would only discover it when you needed the restore.

Slice size is transport-aware — 48 events over the mesh (the bridge's relay queue is 16 deep,
so a big burst is precisely what gets dropped), 400 over USB where the `availableForWrite`
gate makes large slices safe.

### Clip backup and restore

| File | Shape | Written by |
|---|---|---|
| Single clip | `{navicore:'clip/v1', clip:{name,durationMs,mode,events}}` | ⤓ on a Clips row |
| Bundle | `{navicore:'config-backup/v1', config, clips:[…]}` | ⤓ All + config |

`clips` is an **optional** member of the existing backup shape, so a bundle restores through
the ordinary Import and an older tool ignores the extra key. The single-clip object is
byte-identical to one element of `clips`, so Import accepts either without branching.

**Restore defaults to skip-existing, and that is not timidity.** `EDITEND` overwrites
silently (`saveClip` truncates with no existence check) and `[CLIPITEM]` carries **no
mtime** — so nothing in the system can tell whether the backup copy or the on-droid copy is
newer. A blanket overwrite would let a month-old backup destroy a clip recorded yesterday
with no undo. Each collision prompts: *skip* (default), *overwrite*, or a new name.

Four guards, each closing a way this could destroy data instead of protecting it:

- **Pre-flight the flash.** `[CLIPFS]` reports total/used; a restore that would not fit is
  refused up front. A full partition mid-restore destroys the clip being overwritten *and*
  leaves a truncated `.ncr` that loads silently short.
- **Read back after each clip.** `listClips` re-opens every `.ncr` and reads its header, so
  comparing the reported event count after `EDITEND` is a genuine flash read-back rather than
  an echo of what was sent. The `n` field makes it exact.
- **`EDITCANCEL` on any failure.** An interrupted restore otherwise leaves the board wedged
  in `ST_EDITING`, which blocks the retry.
- **Skipped clips are named, never silently omitted.** A backup that quietly leaves clips out
  is one you discover is short when you need it.

Backup-all warns with real numbers before starting — clip count, bytes, and a time estimate
from the measured mesh ceiling (~150 events/s over the bridge). Uploads are ACK-gated per
event with the index echoed, so a retry after a lost ACK cannot duplicate.

**● Record arms Stop & Save only on the board's yes.** The board answers `?REC,START` with a
plain line, `[REC] recording…` or `[REC] busy / no buffer` (it refuses unless idle), which the
line dispatch feeds to the marker waiters while still printing it. `clipRecordToggle` waits
for that answer; with none (a reply lost on the mesh) it asks `?REC,INFO` for the state rather
than assume. Arming on a refused START is how the Stop & Save after it SAVEd the clip that was
replaying under the typed name (`nctool.clip_record_refused`).

### Live trigger flash

`flashAssignmentTier(mode, btn, tap)` lights the exact tier row in the assignment cards when
an `rc_trig` arrives, in the live-activity orange (`--accent3`) the transmitter graphic
already uses. It answers "which gesture did the board actually decode?" without inferring it
from whether hardware moved.

It mirrors `rcDispatch()`'s own rule rather than lighting one row blindly: **exclusive** fires
only the matched tier, **cumulative** fires every tier up to it, and a **long press (tier 4)
is always exclusive** regardless of the flag. A tier with no actions has no row, so nothing
lights — that absence is itself the signal that the gesture is unmapped.

The flash removes and re-adds its class with a forced reflow between, so a repeat tap pulses
again instead of silently extending the first flash. `transition: none` on the lit state makes
it snap on and fade off — a pulse, not a swell.

### Push-budget readout

A Via-WCB `SET_CONFIG` is fragmented, and the board's reassembly pool is
`FRAG_MAX_PARTS` (192) **static** `String` slots — a payload needing more is refused with
*"Use Direct USB for a config this large."* `updatePushBudget()` shows that same fragment count
live in the Config modal footer so the ceiling is visible on approach rather than at Save time.

Both refusals below live in one function, `_bridgedFragPlan()`, which `sendJSON()` and
`saveConfigToBoard()` share (the latter through `_bridgedSendRefusal()`). **Save asks it before
it latches the save as pending**: a refused bridged Save prints the abort line, shows an error
toast and leaves no pending save behind. Refusing only inside `sendJSON()` came too late —
`_pendingSaveBaseline` and the "Saving…" toast were already up, so the tool waited out the 12 s
watchdog for an ACK that could not come (`nctool.push_refused_not_pending`). `sendJSON()`
resolves `false` when it refuses or abandons a send.

`_pushBudgetInfo()` **must mirror `saveConfigToBoard()`'s payload construction exactly**, and
three transforms are easy to miss — each alone makes the number wrong by a large factor:

1. The payload is the **branch diff**, not the whole config, with `mappings` sub-diffed per
   button. A one-button edit is ~5 fragments; the full config is ~389.
2. Via WCB additionally **strips the `wcbNetwork` transport fields and the droid-WiFi
   settings** — the same `_stripBridgedPayload()` Save calls (§5 item 11).
3. `sendJSON()` wraps the result as `{sys:1, type:'SET_CONFIG', data, saveId}` and chunks
   **that** string. The count is over the outer wrapper; the per-fragment envelope is applied
   *after* chunking and so does not enter the count.

**There are two independent refusals, and the readout predicts both.** The fragment count is
the obvious one. The second is per-fragment: `sendJSON()` re-checks each *escaped* envelope
against `FRAG_MAX_ENV_BYTES` (187) and aborts **partway through the send** if one is over.
A chunk of 80 quote/backslash-heavy bytes escapes to ~193 B while the whole payload is only
8 fragments — 4 % of budget, solid green on a count-only readout, and the save still dies
halfway with the board left holding a partial reassembly. `_pushBudgetInfo()` therefore runs
the same per-chunk envelope check and reports `envOver`.

Two behaviours that are deliberate, not oversights:

- **It replays the DOM→config commits against a clone, not against `config`.** It cannot run
  them for real — they mutate the object `_configUnsaved()` diffs, so polling them would
  fabricate dirty state and make `closeHwSetup()` claim unsaved changes nobody made. But it
  cannot skip them either: the numeric fields are a few bytes and genuinely don't matter,
  while `syncPeerEventFromDom()` writes a whole action tier into `peerEvent` and
  `_snapshotLiveIntoSelectedProfile()` writes `wcbProfiles` — **a top-level branch that is
  *not* stripped over the bridge.** Skipping those can omit an entire branch the real Save
  ships. Replaying against `_deepClone(config)` is accurate and side-effect free.
- **It diffs against `_pendingSaveBaseline || _configBaseline`** — the same base
  `_configUnsaved()` uses. Diffing `_configBaseline` alone keeps counting a payload that has
  already been sent for the entire ACK window (up to 12 s; a 37-fragment bridged save takes
  ~3.7 s at the 100 ms pacing floor), showing a live budget for a Save that is gone and currently
  blocked. While a save is in flight the readout says so instead of showing a number.
- **It polls (750 ms) rather than hooking config mutations.** `config` is written from dozens
  of editors with no central "changed" event, so per-site hooks would rot on the next editor
  added. The readout only exists inside the Config modal, so the poll starts in
  `openHwSetup()` and is cleared in `closeHwSetup()` — self-limiting by construction.

The cap binds **only** on the Via-WCB path, and the readout branches on `viaWcbActive` alone —
exactly as `sendJSON()` routes. Not on `sharedActive`, and **not on `port`**: a real USB cable
into a tethered WCB leaves `port` non-null while `viaWcbActive` is true, fully subject to the
cap. The connected test is the Connect button's
`port || (sharedActive && sharedHub && sharedHub.portOpen)`, because a shared-hub step-down
leaves `sharedActive`/`viaWcbActive` set while the header reads Disconnected. Direct USB is
described as having no *fragment* cap rather than no limit — the firmware's serial accumulator
and SET_CONFIG parse doc are both 98304 B.

> **There is no 16 KB parse ceiling on the board**, despite what `_applyReassembled()`'s
> `cap` arithmetic looks like. ArduinoJson here is **7.4.3**, where the
> `DynamicJsonDocument` capacity argument is a legacy no-op and the document grows
> elastically. Read as an ArduinoJson 6 hard cap it yields the false conclusion that payloads
> over ~8 KB fail to parse. The comment there now says so explicitly. **A full-config push is already ~203 % of budget** —
normal saves fit only because they are diffs, which is why "Save without loading first"
(no `_configBaseline` → `_diffConfigBranches` returns the whole config) is called out in the
tooltip.

---

## 6. Command library

A data-driven catalog of droid-board commands, so users pick verbs instead of typing wire
strings.

```
cmdlib/
  droidnet/manifest.json  + boards/*.json   third-party boards (FlthyHPs, MagicPanel,
                                            RSeriesLogic, HCR, MP3, WLED, Maestro,
                                            RoamADome, UppitySpinner, AstroPixels, WCB config +
                                            sequences, …)
  wcb/manifest.json       + wcb-builder.json the WCB's own boards: Maestro (;M at the firmware's
                                            ranges + DroidNet's @A<name> trigger), DFPlayer (;D),
                                            Actions (serial text, ;V variables, ;P PWM)
  navicore/manifest.json  + navicore.json   NaviCore-native verbs (record / play / stop)
```

`cmdlib/droidnet/` is a **vendored MPL-2.0 snapshot** — our own boards never go in there.
Two local deltas to the snapshot are described below: the `source` field, and the
`wcb-sequences` board split out of `wcb-native`. A param's `enum` field is a **string id**
into the library-level `enums` map, not an inline list.

`cmdlib/wcb/` holds **the WCB's own boards**, in the same schema, and is the one copy both
tools read: this tool loads it, Intellex bundles it with this tool, and the WCB Wizard's
sequence builder carries a byte-for-byte copy (`Wizard/cmdlib/wcb/`), which a test in the
WCB repo holds to this one (`tests/wizard/unit/seq_builder.test.js`). Edit it here, then copy
it over the Wizard's, as for `cmdlib/droidnet/` (`cmdlib/wcb/NOTICE.md`). Its `wcb-maestro`
replaces the snapshot's narrow `maestro` and the inline `nc-maestro-wcb` (`NC_CMDLIB_SUPERSEDE`);
its `wcb-dfplayer` replaces the seed's of the same id on merge. The seed (`NC_CMDLIB_SEED`)
keeps both as the `file://` fallback, where `fetch()` of the files is blocked.

A few command fields in `cmdlib/wcb/` are tool hints the DroidNet schema lacks, ignored by a
consumer that does not know them: **`defaultPort`** — the serial port a freshly picked device
command goes to before label routing (`_cmdlibUse`: DroidNet's trigger goes to the first WCB's
Serial 0, where DroidNet listens); **`caseInsensitive`** — the device takes the fixed text in
either case, so `_ncCommandPattern` matches it so (`@AMonsterMash` and `@aMonsterMash`);
`laneName` and `shortName` name a step's lane and the step itself on a timeline: the Wizard's
sequence builder and this tool's action timeline (§7b). A template with **no fixed
text and a free-text field** (`wcb.serialText`, `{text}`) is never decoded: `ncDecodeCommand`
takes the first match, and such a template would claim every command after it. A lone enum
(`flthy.special.sequence`, `{special}`) matches only its codes and still decodes.

Each command declares `id, name, safety, encoder, template, params[], examples,
commentLabel, category`, plus routing metadata (`class`, `nativeWrapper`,
`durationSuffix`). `ncEncodeCommand()` renders a template into a wire string;
`ncDecodeCommand()` reverses it so an existing action re-opens in the picker instead of
appearing as opaque text.

**Where a freshly picked device command goes** (`_cmdlibResolveAction`, device branch), first of: a port the
command names (`defaultPort`); **where that device was put last time** (`_ncDeviceHomeOf`, below), while that place
still exists; **the device on the mesh as a node of its own** — a WDP client whose alias is one of the board's device
labels (`NC_BOARD_DEVICE_LABELS`: an Uppity Spinner is `Uppity Spinner` or `Periscope`) or a custom board's
`aliasMatch` — as a unicast to its id (`_cmdlibMeshDeviceDest`); the first WCB port labelled for it
(`_cmdlibLabelDest`); the first WCB's Serial 1. A custom board that delivers by unicast (`deliver: "wcb"`) takes its
remembered client before `_cmdlibAliasDest`. **A "Send to" changed on a row** whose command decodes to a library device
is remembered for that device (`_cmdlibRememberRowDest`): `W<w>S<p>`, a client's `W<n>`, or this controller's `S3`-`S5`,
never a broadcast. The WCB Wizard's sequence builder reads and writes the same key with the same rules
(`seq-builder.js sbHomeOf`, `sbMeshDeviceDest`), so a device placed in either tool is placed in both.

Users can add **private boards**, stored in `localStorage` and pushable to the droid's
`/cmdlib.json` — small libraries over `SET_CMDLIB`, large ones over the bulk-transfer path
(`_bulk*`). The droid stores the JSON opaquely; only size + FNV-1a hash are interpreted, so
the tool can skip re-pulling an unchanged library.

### Picker layout

The library builds **actions** — what a pilot fires from a transmitter switch. Boards of
setup/config verbs are therefore **hidden** (`NC_CMDLIB_HIDDEN`): nobody binds a button to
"set the hardware version" or "erase NVS", and those belong in the WCB Wizard, which is
built for them. `wcb-native` (71 verbs) is hidden today.

Hiding rather than deleting keeps the vendored snapshot byte-for-byte upstream apart from
the sequence split, and means a re-fetch can't bring the board back. Un-hide by removing
the id: its `NC_CMDLIB_ORDER_TOP` entry is still there, so it returns to its old slot.
**Known consequence** — `ncDecodeCommand()` only searches boards that are present, so an
action row already holding one of those commands keeps working (the wire string is stored
in the config and sent unchanged) but loses its `📚 Board · Command` hint and re-opens at
the list instead of the composer.

What survives renders collapsed. Related boards fold one level further into a **group**
(`NC_CMDLIB_GROUPS`), so a cluster is one row instead of six:

| Group | Members |
|---|---|
| **WCB** | Stored Sequences, HCR Vocalizer, MP3 Trigger, DFPlayer Mini, Maestro, WLED Lighting, Actions |
| **AstroPixels** | General, Sound, PSI, Logics, Holo, Servo |

A board joins by **id prefix** (`wcb-`, `astropixels-`) *or* by an explicit **`ids`**
listing — either is enough. `ids` exists for the member a prefix can't reach:
`nc-maestro-wcb` (the inline `;M` fallback, seen only when `cmdlib/wcb/` did not load) is
routed by the WCB exactly like the rest of the group, but it is one of NaviCore's own seed
boards so its id doesn't start with `wcb-`; the shared `wcb-maestro` joins by prefix. Its sibling `nc-maestro` is deliberately **out** — raw Pololu bytes to a
configured Maestro slot is a controller concern, not a WCB one.

Each group's `sub()` shortens a member's label inside it, since the shared part is now the
group header — `"WCB · HCR Vocalizer"` → `HCR Vocalizer`, `"Maestro (via WCB)"` →
`Maestro` (the qualifier only exists to tell it from the Pololu board outside, and the
group header already says WCB). Naming a new board
`WCB · <thing>` is what makes it fold in cleanly without touching `ids`.

Two ordering facts are easy to trip over:

- **A group renders at the position of its FIRST member**, so pinning a group means
  putting its members first *and contiguous* in `NC_CMDLIB_ORDER_TOP`. That is what puts
  WCB at the very top of the picker. A gap in that run — easy to introduce, since
  `nc-maestro-wcb` sits in the middle of it and does not look like it belongs — splits
  the cluster into two separate group rows. `_cmdlibNormalize()` does the sort, and the
  sort is stable, so unlisted boards keep their manifest order in the middle.
- **Order inside a group is that same array.** Stored Sequences leads the WCB group,
  because that is the one you reach for.

A search auto-expands every section with a match, so the extra level costs nothing when
you know what you are looking for.

### Live param sources

A param normally offers a fixed `enum` or a free-text box. It can instead declare a
**`source`** — a set of values that only exists on the droid, resolved at composer-render
time. One today:

| `source` | Field | Fed by |
|---|---|---|
| `wcb.sequences` | Dropdown of stored `?SEQ` keys, grouped by the board holding them, with a ⟳ that re-reads the mesh and a manual-entry escape — plus the chosen sequence's **contents** rendered underneath | `GET_WCB_SEQ` → `WCB_SEQ`, `GET_WCB_SEQVAL` → `WCB_SEQVAL` ([PROTOCOLS.md](PROTOCOLS.md#stored-sequences)) |

It is a `source` and not an `enum` because the values are not knowable to the library —
they are whatever the boards happen to store today. That also keeps the board file
portable: a consumer that does not implement the source sees an unknown extra field and
falls back to the plain text input, which is what makes it shippable upstream rather than
a NaviCore-only fork. Board files therefore keep the param's `pattern` as the validation
and fallback.

Things worth knowing before touching it:

- **The list is per board, and the destination is not chosen in the composer.** The action
  row picks where a command goes, so the picker offers every board's keys grouped by board
  rather than filtering to one — `;C<key>` is routinely broadcast, and a key that exists
  only on WCB 3 is still a valid broadcast.
- **The current value is always offered**, even when no board reports it. Re-opening the
  composer on an existing action must not rewrite its key just because that board is
  offline or the key was typed by hand.
- **Cached in memory only, keyed by board, validated against `seqHash`.** This is live
  mesh state, not a setting; a list that outlived the droid it came from would offer
  sequences that no longer exist. A board's hash moving invalidates its list
  (`_applyWcbSeqHash`), so an edit made in the Wizard shows up without polling.
- **Pulls are sequential** — `WCB_Client` allows one request in flight mesh-wide, across
  names *and* values, and rejects a second rather than queueing it. The name walk
  (`_wcbSeqRefresh`) goes board by board, and a value fetch waits out any pull already
  running. Both in-flight markers **self-clear on timeout**: they were cleared only by the
  reply handler, which never runs if the port closes mid-pull, and the stale marker then
  blocked every later pull for the rest of the session.
- **The chosen sequence's body is shown underneath**, one command per line with its
  `***` comment after it. `_seqValueToLines()` is a **port of the WCB Wizard's
  `seqValueToLines()`** and is deliberately behaviour-identical — a sequence has to read
  the same in both tools, and the Wizard is where it is authored. Keep them in step if
  either changes; a test asserts they agree line-for-line.
- **Which board's copy is not recoverable from the key.** The same key can exist on
  several boards with *different* contents, so each `<option>` carries `data-wcb`. When
  the composer re-opens on an existing action there is no option behind the value — the
  row stores only the wire string — so it falls back to the boards whose inventory holds
  that key, and says which one it is showing.
- **The delimiter is assumed to be `^`.** A WCB's is configurable but is not advertised
  over WDP, so an overridden one is not knowable here — the same assumption the tool's
  `^`-chain warning already makes.
- **Two `_cmdlibNormalize()` steps keep a library re-fetch from undoing this.** The
  vendored `wcb-sequences.json` carries the `source` field, and the six sequence verbs
  live there rather than in `wcb-native` — but "check online for a newer library" (and a
  user importing their own copy of the DroidNet files) replaces a board *wholesale*, from
  a snapshot that still has neither. So `_cmdlibApplySeqSource()` re-asserts the field,
  and `_cmdlibDropMovedCmds()` strips the six from `wcb-native` whenever `wcb-sequences`
  is present — without it every sequence command would list twice, and only one copy
  would have the picker. `_cmdlibDropMovedCmds()` is deliberately a no-op when the new
  board is absent, so it can never strand the commands. Delete both once the split and
  the field are upstream.

---

## 7. Timeline editor

Opens a recorded clip as an editable timeline: per-channel servo curves with draggable
keyframes and Photoshop-style tangent handles, discrete action markers, zoom/fit/trim,
RDP-based smoothing, easing insertion, undo history, and **live preview** that drives the
real servos to the cursor position via `?MAE` writes.

Transport is `?REC,EDITLOAD` down (`[CLIPDL:*]` lines) and
`EDITBEGIN,<mode>` / `EDITEV,<idx>,<json>` / `EDITEND` up, with indexed ACKs so a timeout retry
cannot duplicate an event. `EDITBEGIN` carries the clip's own mode (`_clipModeArg`), here and in
the clip restore, because the board saves the resident mode. It can also export a clip as
Maestro **script source**.

---

## 7b. Action timeline (buttons and switches)

A button tap's (single, double, triple, long press) or a switch position's actions are drawn
on a timeline **inline in its card, above its rows**, the way the WCB Wizard's Sequence
Builder draws a stored sequence (WCB `docs/SEQUENCE_BUILDER.md` §5): a lane per device, each
action at its **delay**. It is design E of the "Action tiles" canvas: a zoomable timeline over
the tier's actions, one line each. One timeline block (`#at-inline`, `_atInlineEl`) moves into
whichever tier's card shows (`_atBind`, from `setActionTier` / `setSwitchTier`); closing the
editor takes it out (`_atUnbind`). It is drawn from the rows (`_atSync`: a complete row is an
event at its delay, its id the row's `ai`), so there is no copy to apply: what it shows is what
the button's Apply saves.

**What a delay means, from the firmware.** `rcDispatch` hands every action of a tier to
`rcExecuteAction`, which schedules it `delayMs` after the **press** (`scheduleAction`), so an
action's time is its delay, not a gap after the action before it, and actions due at one time
fire in the tier's order. Not exclusive, a double tap fires the single tap's actions with its
own and a triple tap both (the cumulative branch); a long press always fires alone, as does a
switch position. A tier holds `RC_ACTIONS_PER_TIER` (10) actions (`MAX_ACTIONS_PER_TIER`), a
delay runs to `RC_MAX_DELAY_MS` — 30 min (`AT_DELAY_MAX`; the board clamps a longer one to it),
and the board holds `PENDING_ACTION_SLOTS` (32) delayed actions at once (`AT_PENDING_MAX`),
shared by every button and switch, dropping — never firing early — one past that. Times show in
seconds under a minute and `m:ss` past it (`_atFmtT`, `_atFmtShort`, the lines' `_arFmtTime`).
The tier's **▶ Test** follows the same rule (`_testTierActions`): it used to wait each delay in
turn, so two actions at 1000 ms fired at 1 s and 2 s instead of together.

**Those are this tool's maxima; a connected board's own hold.** The tool is published to Pages
ahead of any board's flash, so a board a version behind is normal. Every config a board sends ends
with its `limits` (CONFIG_SCHEMA.md §4), which `applyConfig(data, /*fromBoard=*/true)` reads into
`ncLimits()`; a board that sends none runs firmware from before them and stores 5 actions a tier, a
16-bit delay (one past 65535 ms wraps) and 8 slots, with the queue overflow firing at once
(`NC_LEGACY_LIMITS`). The rows' + Add action, the Delay spinner, a click on the timeline, its
zoom and its warnings all hold to `ncLimits()`, and **Save** (`saveConfigToBoard`) refuses, naming
each tier, a config holding more than the board stores (`_ncOverLimits`), so nothing is cut
without a word. With no board's config yet, the tool's own maxima apply.

- **The rows are one line each** (`buildActionRow`): ⋮⋮ (drag to reorder, `_arStartReorder`), the
  number and the time in the colour of the device the action reaches (`--ar-c`, the timeline's),
  that device, what it does and its note (`_arPaintTier`, the timeline's lane and label), ▶ (test
  it) and × (remove). The time is a field: click it and type the delay — ms (`1500`) or with a unit
  (`1.5s`, `2m`, `1:30`; a bare decimal is seconds), ↑ / ↓ step 100 ms (Shift 1 s), Enter or leaving
  it sets it and the row goes where it fires, Escape keeps it (`_arWireTime`, `_arParseTime`); it does
  not open the row. A click elsewhere on the line opens its fields below it — the same fields as before,
  with the delay ("Delay after press") and the note, ▲ / ▼ and Done; one row is open at a time,
  and its dot is ringed. Rows loaded from a config start folded; a new or blank row starts open.
  The fields keep their ids (`type-` / `fields-` / `delay-` / `note-<tier>-<ai>`), which
  `readActionFromUI` and Save read, open or not. A row with no command yet reads "no command
  yet": it is not on the timeline, and Save leaves it out (said under the timeline).
- **The list keeps the order the user made** (actions due at one time fire in it). Where the
  user changed a time — a dot dragged, a delay typed and the row closed — that row goes where it
  fires: before the first row due after it, so after those already at its time (`_arSettle`).
  A row only opened and closed stays where it is, so its tier saves as it was.
- **A lane per device an action reaches**, named with where it goes (`_atLaneOf`). A device
  string the library knows (`;W<n>;S<p><text>`, `;S<p><text>`, a local serial write) goes in
  its device's lane, "FlthyHPs Holoprojectors / WCB 2 · Serial 1", so two devices on one port
  are two lanes; text the library does not know shares a lane by port, named from the port's
  WDP label (`_wcbPortLabel`). A WCB verb goes in the lane of the device it drives, whichever
  board it is sent to (`;M1…` is Maestro 1, `;C`/`;SEQ` Sequences), and the native HCR, MP3,
  DFPlayer and WLED actions share the lane of the verb they become. Clip controls are Clips,
  a NaviCore Maestro slot's commands "Maestro slot n". The route reader (`_atSplitRoute`)
  takes the WCB's `;W<n>,` and one-digit `;W<d>` forms too.
- **A step fires at its dot**; the box to its right is only its label: the library command
  and its values (`_atStepLabel`, as the Wizard's `sbLabelOf`), else the action's summary
  without the device. Labels are measured (`_atTextW`, a canvas); steps too close to label
  stack into rows, and past three rows shrink to dots named by their tooltip.
- **Colour is the device, the same as in the Wizard.** The eight colours are seq-builder.css's
  (`--at-c1..8`, both themes, validated with the dataviz skill's `validate_palette.js` on this
  timeline's surface) and `AT_BOARD_SLOT` is its `SB_BOARD_SLOT` plus NaviCore's own boards;
  `tests/wizard/unit/seq_builder.test.js` in the WCB repo holds both equal. The editor gives
  colours out once for all its tiers (`_atColors`, reset when an editor opens, `_atReset`), so a
  device keeps its colour from tab to tab: lanes whose board has a home colour pick first, in the
  order they first fire, then the rest take the first free one (`_atAssignColors`). So a device
  wears its home colour, and a port no device is known on cannot take Maestro's blue by coming
  first (the Wizard picks strictly by appearance). No two lanes share a colour; a ninth is grey;
  every lane, step and line is labelled.
- **The taps that fire with this one** are drawn above it, read only, from their rows as they
  stand (`_atWithTiers`): a double tap shows "Single tap · fires with it", and Exclusive on takes
  it away. Their steps are something a moved step sticks to, and count toward the pending-slot
  warning.
- **The sequence an action runs is drawn under it.** An action carrying `;C<key>` or
  `;SEQ<key>` gets a row: the stored sequence's steps where they land (the action's delay plus
  each step's, `_atSeqSteps` following the WCB's `;T`/`;t` timing), in their devices' colours,
  its run hatched. Its body comes from the `GET_WCB_SEQVAL` pull the library's sequence field
  uses (`_atFetchRefs`, one at a time, each asked once while the editor is open), from the
  board the action goes to, or for a broadcast the first board whose pulled list has the key.
- **Editing on the timeline.** Drag a dot to change its row's delay; it sticks to another dot,
  a step of a tap firing with it, a sequence's step or 0 within 8 px, with a dashed guide
  (`_atSnap`); Alt places it to the ms; it never goes under 0 or past the board's longest delay
  (`_atStartDrag`). A click on a dot opens its row; a right-click removes it. A **click** on
  empty space adds an action there (`_atAddAt`): of the lane's kind on a lane (an MP3 action
  on the MP3 lane), any kind on the "＋ Action" row; it opens, and a command one opens the command
  library at once, routed as a new action row would be (`_cmdlibResolveAction`: a device's WDP
  label on a WCB port, its configured home, else WCB 1). A blank row the tier already has is used
  instead of adding another; a tier that holds what the board stores refuses, said under the
  timeline.
- **The zoom bar.** The view is a span of time across the track (`_atSetView`): − / + step
  through `AT_ZOOMS` (1 s … 30 min), the presets jump to 2 s, 10 s, 1 m, 5 m or 30 m (those past
  the board's longest delay hidden), **Fit** shows every dot and sequence step, and Ctrl+scroll
  zooms at the pointer. The readout says the view and the board's longest delay; a red line marks
  that delay where the view reaches it. The view opens fitted. A wide SVG draws its grid near what
  shows, re-drawn as it scrolls. **⤢ Expand** widens the editor to the window (up to 1400 px) and
  fits the view to the room; **⤡ Shrink** puts it back. It is remembered per browser
  (`nc_at_expanded`, `_atSetExpanded`) and comes and goes with the timeline, so the knob editor,
  which shares the modal, keeps its width.
- **Warnings** (`_atProblems`), under the timeline: a delay past the board's longest (error,
  until the row's delay is changed; Save refuses it); a press that queues more delayed actions
  than the board's slots with the taps that fire with it (warn); two timed sequences on one WCB
  overlapping, since a WCB runs one timed chain at a time and the second replaces the first
  (warn); clip controls, which ▶ Test skips (info).
- **▶ Preview** beside the tier's name plays the cursor in the browser and lights each action
  as it passes (`_atPreview`, `_atRunCursor`); nothing goes to the droid. **▶ Test** fires the
  rows as they stand through `_testTierActions`, the cursor running alongside.

## 8. Persistence in the browser

| `localStorage` key | Purpose |
|---|---|
| `rcDisplayUnit` | `sbus` \| `us` (labelled "PWM") |
| `rcTerminalAutoScroll`, `rcTerminalTimestamps` | Terminal prefs |
| `rcCalibAutoAdvance` | Calibration wizard |
| `rcConfigLastTab` | Reopen on the last tab |
| `nc_cmdlib_droid_sig` | Cached droid library signature |
| `rc_fw_branch` | **Dev only** — flash from a non-`main` branch |
| `navicore-cfg-creds-v1` | Cloud-backup username + password, **plaintext**, only when "remember on this device" is ticked |
| `nc_cmdlib_custom_v1` | Private command-library boards — the edit buffer and the bridge-mode store (see below) |
| `wcb_device_home_v1` | Where each library device was last put (`{ <board id>: { to, at } }`, §6), shared with the WCB Wizard's sequence builder. Only a default for a fresh pick, shown on the row before Apply |
| theme key | Light/dark choice |
| `navicore-wcb-profiles-v1`, `rc_maestro_channels` | **Dormant.** Pre-config stores, no longer read; left in place so un-migrated data stays recoverable |

**Nothing in browser storage may affect the configuration.** Every key above is a UI
preference, a cache, or dormant — with one exception that is credentials rather than
configuration: `navicore-cfg-creds-v1` holds the cloud-backup username and password in
plaintext on the shared `greghulette.github.io` origin, and those are the key material for
every stored backup. It is opt-in ("remember on this device") and still outstanding. The droid is the only home for config: `/config.json` for the
`RcConfig` object and `/cmdlib.json` for the custom command library.

Two keys used to break that rule and were removed — `rc_maestro_channels` (imported Maestro
channel names and travel endpoints) and `navicore-wcb-profiles-v1` (pre-config WCB credential
profiles). Both had a one-time fold that wrote a browser copy *into* the config when the board
carried none. Both folds are gone and the keys are purged at startup by
`_purgeLegacyConfigKeys()`. The `_maestroCh` mirror still exists but is **in-memory only** —
`_syncMaestroChFromConfig()` rebuilds it from `config.maestros[]` on every load, so it is
derived from the droid and never writes back.

The one deliberate exception is the custom command library. It is homed on the droid in
`/cmdlib.json` (see the Revision log for 2026-07-31), but a browser copy is retained as the
edit buffer and as the store for **bridge mode** — auto-syncing the library over the WCB bridge
is a multi-KB fragment transfer that suppressed `rc_hb`/`rc_ch` for its whole duration and
took config, live channel and SBUS down with it. Library sync is Direct-USB only for that
reason; do not "fix" it by re-enabling the bridged pull.

---

## 9. Two extras worth knowing

**A routing prefix typed into a command is its destination.** A wire-command row's WCB and
Serial dropdowns take a `;W<n>;S<p>` (or `;W<n>,` / `;W<n>;<verb>`) a user types or pastes at
the front of the command, and the field keeps the rest: `;w2;s3testing` becomes WCB 2 /
Serial 3 and `testing`, stored as the `;W2;S3` broadcast those make, and `;W3,;M11` WCB 3 /
auto-route and `;M11`, a unicast to WCB 3 (`adoptRoute` in `_appendCommandView()`). Left in
the field, the dropdowns kept showing WCB 1 and the action went there, for WCB 1 to forward.
It is taken when the field is left or on a paste, never mid-typing (`;w2;s` would read as
`;s` to WCB 2), and a `^` chain is left as typed: its first prefix is not the whole chain's
destination. A board past 20 or a port past 5 stays in the field.

**The `^`-chain warning.** A wire-command row shows a red line when the command is a `^`
chain, the destination is a single board, **and** at least one part starts with an
implicitly-routed verb (`;M` `;L` `;H` `;A` `;D` `;C`/`;SEQ` — the `IMPLICIT_ROUTED` regex).
Those are the only verbs the one-hop cap can drop; explicit `;w<n>` routing is not capped
and `;s`/`;P` never route, so `;w3;s4:PP100^;w3;s4:PL5` is correct and stays quiet. Full
rule in [PROTOCOLS.md §1](PROTOCOLS.md#1-transport-overview).

The check lives in `refreshChainWarn()` inside `_appendCommandView()` and re-runs on both
triggers that can change the answer — typing in the command box, and changing "Send to".
It keys on the hidden `-destsel` value (a bare board number means unicast), so it stays
correct as the destination dropdowns rewrite the action type. It is deliberately a
**warning, not an error**: a chain whose devices all live on the target board is valid, and
the tool cannot always know where a device is hosted. Authoring time is still the only
cheap place to catch this — the symptom in the field reads as "half my action works".

**Mesh Stats — config and view live apart, deliberately.** The **checkbox + Target WCB** are
*saved config* (`config.statsReport` → `rcConfig.statsReport`) and stay in **General**; the
numbers themselves are a *live diagnostic* that saves nothing and must never dirty the
config. They are shown in two places at two depths:

| Where | What | Function |
|---|---|---|
| **Sidebar**, under each WCB Status chip | A per-board line — `140 sent · 100% ack`, with `↻`/`✗` counts when non-zero — plus an all-links footer | `_meshStatsChipLine()`, `_meshStatsGlanceHtml()` |
| **📊 modal** (from the footer, or General) | Full per-board table, uptime, refresh, 5 s auto-poll | `renderMeshStats()` |

Every board gets numbers, not just unhealthy ones: an aggregate alone was too vague to act
on, and *which board* is the first thing you want to know. The modal adds the columns the
sidebar has no room for (retries, unguaranteed, recv, in-flight).

The sidebar stats are shown when the droid's own config says it uses them (`statsReport.enabled`), seeded on every config load — so they are there **from connect**, already covering everything since the board booted. The `stats` checkbox in the WCB Status header is a **session override** on top of that, for getting the compact list back without editing anything. Deliberately not persisted in localStorage: the config is where this belongs, so it travels with the droid and rides backups. The toggle gates the **poll** as well as the render, so a droid that does not use stats costs no mesh traffic.

Every peer gets a line, **including temporary ones** (a mgmt relay): they are real link targets whose sent/failed land in the aggregate, and hiding them once made the totals unexplainable. Only self is skipped. The modal adds a **"not currently listed"** row when the per-board rows do not sum to the aggregate — the library keeps counters for all 20 slots, so a board that drops off the roster would otherwise take its share of the totals with no row to hang it on.

`_meshStatsMergePage()` reassembles the bridged **paged** reply (see
[PROTOCOLS.md §2](PROTOCOLS.md#2-usb-serial-json-protocol)). It stages pages and promotes
only a contiguous set ending in `"last":1`, so a dropped page leaves the previous complete
snapshot up rather than rendering boards as "no traffic" that simply went missing.

**The badge wording is load-bearing.** These are *our* counters for *our* links: `⚠3` beside
WCB3 means "this board's link to WCB3", which could equally be our own radio. The section
reads **"This board's links"** and the tooltip is directional (`WCB 20 → WCB 3`), so nobody
power-cycles WCB3 over our antenna.

Polling rides the existing 3 s status timer at **1-in-5** (~15 s) rather than owning a
timer — these counters move slowly and a bridged poll competes with SBUS. The modal's 5 s
auto-poll is the "watching it right now" case and stops when the modal closes.

`renderMeshStats()` handles all three reply shapes: full rows, `pfilt` (only problem boards
survived the bridged shed), and no `peers` at all. Each says so — without that, a short list
reads as "every other board is idle" and a totals-only table as "no peer has any traffic".

**Cheat sheet QR.** The 📱 button publishes a generated cheat-sheet page through a live
Cloudflare Worker relay (source in [`tools/cheatsheet-relay-worker.js`](../tools/cheatsheet-relay-worker.js))
and shows a QR code for it.

**The Worker is deployed by hand.** There is no `wrangler.toml` — the source is pasted into the
Cloudflare dashboard editor — so the deployed copy **can silently lag the repo**, and nothing in the
tool can read its version. That is why `_cfgPut` translates every failure into an instruction: a
`413` in particular does **not** mean the payload is too big, because `cfgBackup` already refused
anything over `CFG_SLOT_MAX_B64` before the PUT — it means the deployed Worker is still enforcing an
older, smaller `CFG_MAX_BYTES` and needs redeploying. `404`/`405` likewise means the deployed copy
predates the `/cfg/` route entirely. Cloud backup **with clips** needs the current Worker; the local
Export path does not touch it.

**Export / Import.** The **Export** button (`exportConfigJson`) downloads the **complete**
config as JSON (`{navicore, savedAt, note, config}`) — every branch, including knob/servo
passthrough outputs. This is the real backup; the file interchanges with the cloud modal's
⤓ Download / 📂 Load. **Import** (`handleConfigImportFile`) sniffs the file: a leading `{`
takes the lossless JSON path (`_cfgExtractConfig` → `applyConfig`, left unsaved for review);
otherwise it falls back to the legacy **CSV** parser. `exportConfigCsv` still exists but is a
**partial, human-editable spreadsheet** export — it cannot represent the variable-length knob
output lists (per-mode passthrough), `peerEvent` actions, etc., so it is **not** a full backup.
What the CSV cannot carry, its importer keeps from the config already in the tool, so a CSV
exported and imported straight back leaves nothing for Save to send (`nctool.csv_roundtrip`):
a button row carries a band's **centre** only, so the band is kept when the centre is
unchanged and otherwise re-centred at its existing half-width (±12 when there is none); a
physical button keeps its stored label; a mapping's `exclusive` is `false`, never absent (the
firmware prints it on every mapping); and switches and knobs the CSV does not list — it lists
the active transmitter model's only — are kept, not dropped.

**Cloud config backup.** There is **no visible button** — click the "NaviCore" wordmark
four times quickly to open it. A **username + password** pair (independent of the WCB
password) both addresses and encrypts your backups: the slot base is
`SHA-256(slotSalt | user | pw)` and the AES-GCM-256 key is `PBKDF2(user | pw)` under a
distinct salt (`_cfgSlotBase` / `_cfgKey`, ≈16733/16738). Each pair therefore sees only its
own rolling ring of 10 backups (`CFG_BACKUP_MAX`) in Cloudflare KV — anyone can keep their
own configs under their own credentials, and forgetting either orphans them. Each backup
carries an optional note; "remember on this device" stores the pair in `localStorage`
(`CFG_CREDS_LS`). Beyond restore, each row has a **⤓ Download** to a decrypted, readable
`{navicore, savedAt, note, config}` JSON file; the modal also has **⤒ Upload** (encrypt a
config file from disk straight into a cloud slot) and **📂 Load** (apply a config file into
the tool, left unsaved for review). It's a convenience copy, not a vault — keep Export files
too.

**The droid-WiFi toggle lives at the bottom of this same modal** (`cfg-wifi-enable`), and that
placement is deliberate: the cloud modal is already behind the 4×-wordmark gesture, so the
toggle inherits an existing hiding place rather than adding a second secret. It writes
`config.wifiEnabled` and nothing else — no message is sent, so it needs a **Save** and then a
**reboot** (the firmware reads the flag only at boot), which the inline note states because a
silent toggle would otherwise look applied while the radio was untouched.

Be clear about what the hiding buys: nothing against anyone who opens DevTools or reads this
public repo. It stops ordinary users stumbling onto a radio they did not ask for. The real gate
is the firmware's `wifiEnabled` defaulting false with the bring-up code unreachable while it is.
The corollary is that a droid *reporting* WiFi on should say so in visible chrome even for a user
who cannot see the switch — hide the control, never the state. Deliberately **not** in the CSV
cheat-sheet export, which is a user-facing artifact; it does round-trip through config JSON and
cloud backups, because enabling it has to survive a restore.

**The access token** (`cfg-wifi-token`, `config.wifiToken`) sits under the AP name and password:
masked, with the same 👁 reveal. `config` only ever holds a **valid** token — `ncTokenProblem()`,
the tool's copy of the firmware's `rcWsTokenValid()` — because the firmware ignores an invalid
one, and storing it would show it saved while the board kept the old; the note turns red and
says the token is not applied. Blank = no token. It applies on Save, **live**, to WebSocket
sessions that open afterwards. The tool itself never sends `?AUTH`: Intellex signs in under it.
The board leaves the token out of the config it sends **over the mesh**, so a Via-WCB load drops
`config.wifiToken` (rather than keep a token an earlier droid left there, which a cloud backup
would then carry) and the field is disabled with a note; a bridged Save never sends it (§5
item 11). A backup taken over the mesh therefore has no token, and restoring it leaves the
board's token as it is.

**Region and channel sync** sit on the WCB Network tab. **Region** (`wcb-region`) lists
`NC_REGIONS` with the channels the tool assumes each allows (`_ncRegionMaxCh`: 11 for `01`, US,
CA, TW; 13 for the rest); the channel input's max follows it. A channel above the region's is
**not clamped** — moving the board off its mesh's channel quietly is worse than saying so — but
the note turns red and says the board would run on channel 1. Region is a transport field: it
shows in the REBOOT PENDING badge and saves over Direct USB only. **Channel sync**
(`wcb-chansync`, `config.chanSync`) applies on Save without a reboot, over either transport.

**WCB credential profiles.** On the WCB Network tab, save the current network credentials
(MAC octets, password, quantity, device id, channel) as a named profile and radio-toggle
between them — e.g. a *dev* mesh and an *in-droid* mesh — so one functional config can target
either. Stored **in the config** (`config.wcbProfiles` → firmware `rcConfig.wcbProfiles`, up to
`WCB_MAX_PROFILES` = 6), so they travel with the droid and ride along in cloud backup, the JSON
export, **and the CSV Export/Import** (`wcbProfile<N>_<field>` rows, incl. passwords). Selecting
a profile makes the WCB Network fields **edit that profile** — change a value and it's captured
back into the profile on the next profile switch or Save (`_snapshotLiveIntoSelectedProfile`);
editing the active identity that merely *matches* a profile (nothing selected) never rewrites
it. Loading a profile writes `config.wcbNetwork`, and because WCB Network changes apply over
**Direct USB only**, it still needs a Save over USB to switch the droid's mesh.

Profiles saved in the pre-config localStorage build (`navicore-wcb-profiles-v1`) are **no
longer imported** — that migration was removed along with the Maestro-channel one, because
nothing in browser storage may write into the config. The key is left in place but never read,
so anyone who never Saved those profiles to a droid can still recover them from DevTools; they
will not reappear on their own.

---

## 10. Adding a feature — checklist

1. Add the UI (HTML + CSS inline, matching the surrounding idiom).
2. Load it in `applyConfig()`; include it in the save path so the diff picks it up.
3. Route any new board reply in `handleBoardMessage()`.
4. If it crosses the mesh, check the 187-byte envelope budget and whether it needs
   fragmentation or bulk transfer.
5. Keep firmware/tool constant pairs in sync —
   [CONFIG_SCHEMA.md §6](CONFIG_SCHEMA.md#6-cross-file-invariants).
6. An action row (`appendActionFields` and the views it calls) is **built detached** and
   attached afterwards, so anything it reads while rendering must be held by reference:
   `document.getElementById` finds none of the row's own controls until then. Reading the
   destination by id is how a command stored with a `;W<n>;S<p>` prefix opened capped at
   95 instead of 95 minus the prefix (`nctool.command_view_cap_on_open`).
6. Syntax-check: `node C:\Users\ghulette\tools\jscheck.js config_tool/index.html`.
7. Push — the Pages workflow deploys `main` to `/config_tool` and any other branch to
   `/dev/<branch>/config_tool` automatically.
8. Update the wiki if the feature is user-visible.
9. A new overlay (`.modal-overlay`): open it with `ncShow()` and close it with `ncHide()` —
   never a bare `classList.add/remove('open')` (§3, Motion layer).

---

## Revision log

Newest first. Add a row whenever a code change alters what this page describes — same commit
as the code. Page body stays present-tense; history lives here.

| Date | Commit | Change |
|---|---|---|
| 2026-12-30 | — | **A device on the mesh gets its commands; a device's place is remembered** (§6, §8). A freshly picked device command goes to the device itself when it is a mesh client whose alias is one of its board's device labels (the Uppity Spinner: a unicast to its id), and before that to wherever that device was last put: a "Send to" changed on a row is kept per library board in `wcb_device_home_v1`, the key the WCB Wizard's sequence builder shares. A re-picked command on a row sent to a client keeps that client. Greg: "there is now an uppity spinner that is part of the wcb mesh. I want to autoroute to that"; "remembering a location for a device after I choose it the first time". |
| 2026-10-26 | — | **The time on an action's line is typed into** (§7b): click it and type the delay (ms, or with a unit: 1.5s, 2m, 1:30), ↑ / ↓ to step; Enter or leaving it sets the row's delay and the row goes where it fires; Escape keeps it. It no longer opens the row. |
| 2026-10-26 | — | **A click on the timeline adds an action** (§7b), as its + pointer says; it took a double click. The second click of a double click adds nothing more, and does not close the command library the first opened (the library's backdrop closes it on a single click only); the click that ends a dot's drag adds nothing. |
| 2026-10-26 | — | **A typed routing prefix is the destination** (§9): `;W<n>;S<p>` / `;W<n>,` / `;W<n>;` at the front of a wire command moves into the row's WCB and Serial dropdowns when the field is left or on a paste (`adoptRoute`); a chain stays as typed. |
| 2026-10-26 | — | **⤢ Expand** (§7b): a button on the timeline's zoom bar widens the button / switch editor to the window (up to 1400 px, `#modal.at-wide`) and fits the view to it; ⤡ Shrink puts it back; remembered per browser (`nc_at_expanded`). |
| 2026-10-26 | — | **The action timeline inline, the rows one line each** (§7b, design E of the "Action tiles" canvas): the timeline sits in the tier's card above its rows (`_atBind`) instead of a ⏱ window, with a zoom bar (− / +, Fit, presets, `_atSetView`), and is drawn from the rows: a dragged dot sets its row's delay and the row goes where it fires (`_arSettle`), a click opens its row, a double click adds one (and opens the library). Each row is a line (⋮⋮, number, time, device, what, note, ▶, ×) in its device's colour that opens to its fields (`buildActionRow`, `_arPaintTier`, `_arOpen`); ▶ Preview sits beside the name with ▶ Test, which runs the cursor. Gone: the window and its Apply, the step popover, the docked library, multi-select with Align and Space evenly, nudges and undo (the editor's Cancel drops its edits), the strip, and the position-coloured `#n` row tags. The button modal is 720 px wide. |
| 2026-10-26 | — | **A board's limits hold** (§7b): the tool reads the `limits` a board's config ends with into `ncLimits()` (`applyConfig(data, fromBoard)`; 5 / 65535 / 8 when a board sends none) and holds the rows, the Delay spinner and the action timeline to them; Save refuses a config past them (`_ncOverLimits`). |
| 2026-10-26 | — | **Longer delays, more actions** (§7b): `MAX_ACTIONS_PER_TIER` 5 → 10, `AT_DELAY_MAX` 65535 → 1 800 000 ms (30 min; also the Delay spinner's and the step editor's max), `AT_PENDING_MAX` 8 → 32, with the firmware's pairs. The action timeline zooms out to the whole 30 min (`AT_PX_MIN`) and shows times past a minute as `m:ss`. |
| 2026-10-26 | — | **Light theme readable**: the action modal's hard-coded dark elevation ramp (`#modal` base, header/footer, `.tier-card`, `.action-row`) gets a light counterpart under `.theme-light` — it stayed dark while its text turned dark. The terminal stays a dark console in both themes and re-declares the dark tokens so its input and chips match. Light `--faint` darkened to `#6b7585` (was 3:1 on white). |
| 2026-10-25 | — | **Action timeline** (§7b): ⏱ Timeline on a button tap or switch position, and a timing strip under each tier's name, after the WCB Wizard's Sequence Builder: a lane per device in the Wizard's colours and home slots, each action at its delay after the press, the taps that fire with it drawn above, the sequence an action runs drawn under it, multi-select with Align and Space evenly, sticking and nudges, the command library docked beside it, warnings, Preview, and ▶ Test of the unapplied timeline. `_cmdlibUse` split into `_cmdlibResolveAction`. The tier's ▶ Test now fires each action at its delay from the start, as a press does (`_testTierActions`); it waited each delay in turn. The Delay field's spinner goes to 65535, the board's limit. The same day `c60c7f5` had put this on the clip editor; this replaces it there (the clip editor is as it was, plus undo for an action drag and a popover delete). |
| 2026-10-23 | — | **`wcb.sequences`: a long value has time to arrive.** A sequence value over one mesh reply comes in parts (WCB_Client 1.20.0) and the RC waits for them, so a value pull's backstop is `NC_SEQVAL_TIMEOUT` (20 s); the TOOBIG note says the WCB's firmware is too old to send it, the only case left that answers it. |
| 2026-10-22 | — | **`wcb.sequences`: a long names list has time to arrive.** A list over one mesh reply comes in pages (WCB_Client 1.19.0, about 0.8 s a page) and the RC waits for it past its 6 s, so the picker's backstop for a names pull is `NC_SEQ_NAMES_TIMEOUT` (30 s, settled sooner by the RC's own answer); at 8 s the refresh walk asked the next board while the RC was still busy, which it refused. Value pulls keep `NC_SEQ_TIMEOUT` (8 s). |
| 2026-10-21 | — | **Access token, region, channel sync** (§9): a masked `cfg-wifi-token` with a reveal and `ncTokenProblem()` validation (only a valid token reaches `config`; disabled Via WCB, where the board does not send it); `wcb-region` (`NC_REGIONS`) with the channel input's max following it (`_ncRegionMaxCh`, 12-13 only under a 13-channel region; an out-of-region channel is flagged, not clamped); the `wcb-chansync` checkbox. §5 item 11: Via WCB, Save strips the WiFi settings as well as the `wcbNetwork` transport fields, region included (`_stripBridgedPayload`, shared with the push-budget readout), and keeps them out of the pending baseline — the firmware already dropped the WiFi ones while the ACK advanced the baseline over them. The profile CSV channel clamp is 1-13. Moved two stray 2026-08-25 rows from the §9 body into this log. |
| 2026-10-20 | _(uncommitted)_ | **§6: `cmdlib/wcb/`, the WCB's own boards, shared with the WCB Wizard** — Maestro at the firmware's ranges with DroidNet's `@A<name>` trigger (case-insensitive, Serial 0 by default), DFPlayer, Actions; `wcb-maestro` supersedes `maestro` and the inline `nc-maestro-wcb`; the `defaultPort` / `caseInsensitive` hints; a free-text-only template never decodes (it would claim every later command in this first-match decoder). Greg: NaviCore gets the DroidNet trigger too, and the libraries stay in sync. |
| 2026-10-13 | _(uncommitted)_ | **Live channel monitor: one colour per channel** (§3, Motion layer) — eight hues cycling down the list on a slim glowing bar; the matrix channel keeps its amber. CSS only. |
| 2026-10-13 | `84fb178` | **Motion layer** (§3): open/close animation for every overlay (action modal zooms from the clicked control on any transmitter model, Config drops from its button with colour-coded tabs, Connect folds into the status light), mode-colour flood + left→right outline recolour on mode change, terminal drawer spring + typed line colours, animated sidebar fold to a rail of live status lights. Action-modal tiers, the action rows within a tier (numbered steps) and terminal debug chips are colour-coded; a mode-colour glow sits behind the transmitter. Configured button outlines now take the active mode's colour, and Mode 3 is gold (`--mode3` #e0a526, was green #36c08a — too close to Mode 1 teal and to the Connected/Apply green). Overlays must open with `ncShow()` / close with `ncHide()`; all motion is off under `prefers-reduced-motion`. |
| 2026-10-07 | `304bd0f` | **Restore Defaults leaves the reset to Save** (D-NC74). RESET_DEFAULTS is RAM only, and the tool took the reset config as its diff baseline, so an unedited Save answered "No changes to save" and the reset was gone at the next reboot. The baseline stays the stored config, the reset shows as unsaved, and the toast says *Reset to factory defaults — Save to keep it on NaviCore*. |
| 2026-10-04 | `255161d` | **Connect via USB identifies the device with `?REC` before any JSON** (§2, D-NC70). On a tethered WCB the direct probe's up to six bare JSON PINGs were broadcast out of the WCB's serial ports and onto the mesh; a WCB is now recognised by its answer and connected Via WCB with nothing bare written. |
| 2026-10-04 | `6b0f3fe` | **A WCB doorway is no longer taken for a direct NaviCore** (§2, D-NC30). Any PONG satisfied the direct probe, so a relayed one left the session "direct" with USB OTA enabled against the WCB; a relayed PONG on the direct probe now switches to Via WCB, announced. |
| 2026-10-04 | `12e6da6` | **A slow direct board is no longer taken for a bridged one** (§2). The epoch only told which phase a PONG arrived in, so a direct PONG 3.5 s late satisfied the Via-WCB probe; the probe now reads the link from the PONG's shape (`id` = relayed). |
| 2026-10-04 | `6986e3b` | **Via a WCB writes nothing bare** (§2, D-NC71). `connectSharedPort()` raised `viaWcbActive` after waiting for the hub's port, and the status poll that `setConnected(true)` starts during that wait sent its first `GET_WCB_STATUS` unwrapped, which the WCB broadcast. The flag now goes up before `join()` and comes down on a failed attach. |
| 2026-10-04 | `a72459b` | **The Full Wipe texts tell the truth** (D-NC34): the button titles, the Firmware tab notes, the confirm and the completion log said the saved configuration is erased, but `flasher.js` erases only NVS and otadata and `/config.json` lives in LittleFS at 0x3D0000. They now say the config, command library and clips are kept, and point at Restore Defaults + Save for a reset. |
| 2026-10-04 | `0bab9ad` | **A refused Record no longer arms Stop & Save** (§5 Clip backup and restore). `clipRecordToggle` waited for a `[CLIPUL:REC]` marker no firmware prints, timed out, and assumed the START worked; it now waits for the board's `[REC] recording…` / `[REC] busy` line, and asks `?REC,INFO` when there is no answer. |
| 2026-10-04 | `a754e76` | **A restored clip keeps its own mode** (§7, D-NC33). `clipRestoreOne` and `_tlSave` send `?REC,EDITBEGIN,<mode>` (needs the matching firmware; an older board ignores it). |
| 2026-10-04 | `6954f5f` | **A CSV round trip leaves nothing for Save to send** (§9 Export / Import). The importer rebuilt every button band as centre ±10 where the tool's and the firmware's bands are ±12, relabelled the physical buttons with `getBtnLabel()`, wrote `exclusive:false` as an absent key, and replaced `config.knobs`/`config.switches` with only the active model's controls; a Save after Import narrowed every band on the board and dropped two knobs. |
| 2026-10-04 | `941a782` | **Two tabs on one WCB no longer take each other's save ACKs** (§5 item 10, D-NC35). The `saveId` on the wire is a random per-tab base plus the tab's count (`_saveWireId`), and the fragment `sid` starts at random per tab (`_nextOutSid`); both counted from 1 in every tab. |
| 2026-10-04 | `51f8a9c` | **Refresh asks before discarding unsaved edits** (§5 item 9, D-NC31). It sent `GET_CONFIG` at once, and `applyConfig` replaced the unsaved edit without a word. |
| 2026-10-04 | `005609d` | **A bridged Save the fragmenter cannot carry is refused before it is latched** (§5 Push-budget readout). The refusal (over 192 fragments, or a slice whose envelope is over 187 B) moved into `_bridgedFragPlan()`, shared by `sendJSON()` and `saveConfigToBoard()`; Save asks first, so it no longer shows "Saving…" for 12 s and leaves `_pendingSaveBaseline` set for a save that never left. `sendJSON()` now resolves `true`/`false`. |
| 2026-10-04 | `e07926b` | **A stored `;W<n>;S<p>` command opens with the prefix reserved in its field cap** (§10 item 6). `_appendCommandView`'s length and chain refreshers read the destination by id, and both run from `sync()` and the render-time check while the row is still detached, so the cap opened at 95 and the render-time over-length flag never fired. They read the hidden destination input by reference now. |
| 2026-10-04 | `40005e3` | **A no-op Apply changes nothing** (§5 item 8, D-NC32). `saveKnobModal` wrote every knob with its defaults spelled out (`smoothProfile: -1`, `easeSwitchOverride: false`, `midClosed: false`, `releaseIdleMs: 0`) and dropped an HCR Volume output's `maestroCh`, and the legacy HCR editor had no option for an `fn` it does not list, so its select fell back to PlayWAV and rewrote the action. Each untouched editor became a diff the next Save shipped. |
| 2026-08-28 | _(uncommitted)_ | The hidden WiFi block gained **AP name + password fields** with a show/hide eye, next to the toggle. The inline note restates the pending state on every edit and turns red on a password under 8 characters, because the firmware fails closed there — without the warning the user saves, reboots, finds no AP, and has only an unwatched serial line to go on. |
| 2026-08-28 | _(uncommitted)_ | **The relay chip now shows its mesh-stats line.** The bridging WCB is deliberately kept out of the roster arrays (so the bridged `WCB_STATUS` fits one packet) and is drawn as its own chip — but that chip was built by hand and never called `_meshStatsChipLine()`, so the busiest link on the mesh was the one link with no numbers. Every command to and from the RC crosses it: with a MgmtRelay bridging, the detail modal showed 2275 sent / 4 retries against 89 and 46 for the two real boards, while the sidebar showed nothing. Data was always present — `_meshStatsPeerRow()` is a plain id lookup with no roster filter, and the code at `_meshStatsChipLine` already states the line is drawn for temporary peers such as a mgmt relay. Purely a missing call. |
| 2026-08-28 | _(uncommitted)_ | **Upload fragments are filled adaptively** (`_fragChunks`), replacing the fixed `FRAG_CHUNK_BYTES` split at both call sites — the SET_CONFIG sender and `_pushBudgetInfo`, which must agree or the budget readout mispredicts. Each chunk grows while the *measured* escaped envelope stays inside `FRAG_ENV_TARGET_BYTES` (180 B), then is verified against the real serialized envelope and shrunk if needed, so an oversized fragment cannot ship. Two wins: **1.46×** fewer fragments on a realistic config (288 → 197), which is both faster and buys headroom against the RC's 192-fragment receive cap; and it **fixes a latent overflow** — the fixed 80 produced envelopes over the 187 B cap on escape-heavy content (75 of 76 for quote-dense input, worst 195 B; 25 of 25 for control chars, worst 515 B), which the client-side check turned into a refused save. A quote typed into a note field is escaped once by the config JSON and again by the envelope, so that was reachable. Verified by extracting the shipped functions and round-tripping realistic config, all-quotes, ASCII, CJK, surrogate pairs and control chars — every envelope ≤187 B, every round-trip byte-exact. |
| 2026-08-28 | _(uncommitted)_ | Added the hidden **droid-WiFi toggle** (`cfg-wifi-enable`) at the foot of the cloud-backup modal, reusing that modal's existing 4x-wordmark gesture rather than inventing a second secret entry point. It writes `config.wifiEnabled` only — no message is sent — so the inline note states that a Save and a reboot are both required; without it the toggle would read as applied while the radio was untouched. Recorded what the hiding does and does not buy (obscurity, not security — the firmware default is the real gate) and the corollary that a droid reporting WiFi on should show that in visible chrome even to a user who cannot see the switch. Deliberately excluded from the CSV cheat-sheet export; it does round-trip through config JSON and cloud backups so enabling survives a restore. |
|---|---|---|
| 2026-08-27 | _(uncommitted)_ | **A mgmt relay now shows in the WCB Status panel over the bridge.** `WCB_STATUS` gained a sparse `rows[]` form (`[[id,online,client,temporary],…]`), expanded tool-side into the same positional arrays the renderer already uses. The positional form cost a slot per id rather than per board, so a relay at id 19 pushed a three-board reply to 280 B against the 185 B one-packet budget, and the fit-loop trimmed from the TOP — dropping that relay first, and only over the bridge (Direct USB has no budget, which is why it appeared there and nowhere else). Sparse is 121 B for the same mesh. It also carries `temporary`, which the bridged builder never emitted, so a temp peer finally gets its `· temp` tag and loses the ✕ Forget button it could never honour. |
| 2026-08-27 | _(uncommitted)_ | Cloud-backup upload failures now name their cause and the fix instead of throwing a bare `upload failed (<status>)`. The Worker is deployed by pasting the source into the Cloudflare dashboard (no wrangler config), so the deployed copy can lag the repo silently and the tool cannot read its version — which made a stale Worker read as "cloud backup is broken". `413` is called out specifically: `cfgBackup` refuses anything over `CFG_SLOT_MAX_B64` *before* the PUT, so a `413` can only mean the deployed Worker has an older, smaller `CFG_MAX_BYTES`. `404`/`405` means it predates the `/cfg/` route; `403` names the token pair; `429` names the shared hourly cap. |
| 2026-08-27 | _(uncommitted)_ | Bridged-save timing figures updated for the new upload pacing (a 37-fragment save is ~3.7 s at the 100 ms floor, was ~5.7 s at 150 ms). `wcb-channel` input and the profile-editor `channel` field now cap at 11 rather than 13. |
| 2026-08-27 | _(uncommitted)_ | **Clip downloads ask for batched keyframes** (`,B`) and ingest `[CLIPDL:EVB,<firstIdx>]`, expanding each run back into the exact per-event object shape so the model builder and file writer are untouched. 5.0× fewer mesh packets. Sent unconditionally — old firmware's `toInt()` never saw the flag and replies in the per-event form, which the same code path still accepts, so there is no version handshake. Also: the OTA-over-WCB sender now appends a CRC-32 to each `?OTA,DATA` line (`<offset>:<crc32>`) and paces at 25 ms instead of 12 ms to stop outrunning the relay's serial ring — that ring overflow was corrupting the image silently and failing verification at 100%. |
| 2026-08-27 | _(uncommitted)_ | **Download All no longer cascades.** The `[CLIPDL:*]` reply stream was anonymous and `_clipRange` is a single global, so a range that timed out while the board was still streaming had its lines adopted by the NEXT clip: a stale `END` finished that session before its header arrived (*"no reply from the board"*), a stale `BEGIN` replaced its `count`/`fp` (*"the clip changed on the board mid-download"*), and stale events were stored under foreign absolute indices — pushing `got.size` past `total` and reporting a NEGATIVE shortfall (*"-32 of 16 events"*), while `if (got.size >= total) break` then skipped fetching the real events entirely. Each failure left more undrained stream to poison the next clip, so one timeout took out the rest of the backup. Three defences now: `_clipRangeFeed` accepts a `BEGIN`/`END` only if its `from`/`n`/`nm` answer the request actually sent, events only if the index is inside the requested range, and `_clipDlQuiesce()` drains the stream to silence before every clip (the probe is `(0,0)` for every clip, so identity alone cannot separate two probes). The range deadline now scales with the slice instead of a flat 15 s, and a timeout says so rather than claiming the board was silent. Needs the matching firmware for `nm`; the drain and range gating work without it. |
| 2026-08-27 | _(uncommitted)_ | **The firmware buttons now follow a reconnect.** `viaWcbActive` is assigned directly by `openPortAndStart()` and the disconnect path, both bypassing `_updateFirmwareBtnState()` — and a successful direct-USB auto-detect never calls `onViaWcbToggle()`, the only other caller. So disconnecting a Via-WCB session and reconnecting over USB left all four buttons on the previous transport: flash/wipe/USB-OTA greyed, "Update over WCB" the only option. Both sites now re-sync, and §2 records the invariant. Also corrected two comments claiming the flag is restored from `localStorage` — it is deliberately not persisted. |
| 2026-08-25 | _(uncommitted)_ | **Cloud backup can include clips** (§5), checkbox default ON. Payload is gzipped BEFORE encryption (ciphertext is incompressible, so the order is not a preference) with transparent decompress on read, so pre-gzip backups still restore. Size is refused client-side before the PUT rather than eating a bare 413, and the manifest write now retries — with clip-sized payloads, a slot that lands while the manifest fails leaves the ring describing the previous backup. Only VERIFIED clips are included; any that will not transfer completely are named and left out. |
| 2026-08-25 | _(uncommitted)_ | **Clip backup and restore** (§5): ⤓ per clip, ⤓ All + config (bundle), ⤒ Restore, and Import offering bundled clips. Restore defaults to skip-existing because `EDITEND` overwrites silently and `[CLIPITEM]` has no mtime, so nothing can tell which copy is newer. Guards: flash pre-flight via `[CLIPFS]`, per-clip read-back via `listClips` (a real flash re-read), `EDITCANCEL` on failure so the board never wedges in `ST_EDITING`, and skipped clips named rather than silently omitted. |
| 2026-08-25 | _(uncommitted)_ | **Transport auto-detect no longer misreports a slow direct board as bridged.** Probe phases now take an epoch and a PONG only satisfies its own (§2) — a reply arriving after the direct phase gave up was being credited to the Via-WCB probe, so the tool showed "Connected via WCB" with nothing bridged, and Save then silently stripped WCB Network. An auto-switch is announced rather than silent. |
| 2026-08-25 | _(uncommitted)_ | Added `clipDownloadVerified()` and the **⤓ per-clip download** (§5). Uses the ranged protocol so completeness is a set check over event indices rather than a count compare — a count cannot support retry, since a partly-duplicated re-request nets a shortfall of zero while events are still missing. Refuses on `fc != count` (truncated on the board), on a changed `fp` (buffer replaced mid-assembly by a Record/Play trigger), or on an incomplete set. **Never writes a partial file.** |
| 2026-08-24 | _(uncommitted)_ | Added the **live trigger flash** (§5) — an `rc_trig` lights the exact tier row that fired in the assignment cards, in the live-activity orange. Mirrors `rcDispatch()`: cumulative lights every tier up to the match, exclusive and long press light only their own. |
| 2026-08-24 | `8c4584c`+`6d026a3` | Added the **push-budget readout** (§5) — a live fragment count for the next Via-WCB Save, shown in the Config modal footer. `_pushBudgetInfo()` mirrors `saveConfigToBoard()`'s payload construction (branch diff + per-button `mappings` sub-diff, wcbNetwork strip over the bridge, and the `{sys:1,…}` wrapper `sendJSON()` actually chunks); getting any of the three wrong misreports by a large factor. Predicts BOTH bridged refusals — the 192-fragment cap and the per-fragment 187 B escaped-envelope abort (which can fire at 4% of budget). Polls rather than hooking mutations, and is honest that the cap binds only over the mesh. Also added the long-press tier tab and the Long Press (`holdMs`) field in Config → General. |
| 2026-08-21 | _(uncommitted)_ | The per-action remove (x) is no longer hidden on the LAST row of a tier. Deleting it is how you clear a tier that should fire nothing; hiding it meant the only route to an empty tier was blanking the fields and relying on `readActionFromUI()` dropping the row at save, which is undiscoverable and leaves a populated-looking row on screen. An empty tier is valid (`collectTierActions()` returns []) and "+ Add action" is on the card, so it is always recoverable. Reorder arrows stay gated on 2+ rows. |
| 2026-08-20 | _(uncommitted)_ | `NC_CMDLIB_HIDDEN_CMDS` hides individual commands from the picker, the per-command counterpart to `NC_CMDLIB_HIDDEN`. First use: Stored Sequences keeps only Run Sequence (short/long); Save / List / Clear All / Clear are management verbs nobody binds to a switch. Filtered in `_cmdlibRenderBoard()` at RENDER time, not stripped from the library — `ncDecodeCommand()` must still recognise an action already saved on a droid that uses one, or it would degrade to raw text. |
| 2026-08-20 | _(uncommitted)_ | "Via a WCB" is self-sufficient again. The attach path swallowed every `requestPort()` failure, so dismissing the browser port picker made the tab join portless, sit out a 4 s election it could not win, and then advise opening the WCB Wizard — which made sharing from the Wizard look like a hard requirement when the sole tab is meant to elect itself leader and own the tethered WCB directly. A cancelled picker with no existing leader now says so and stops; the open-failed case names a competing program instead. Separately, `join()` resets the step-down backoff, so a user-initiated Connect never waits out a 30 s timer it did not ask for. |
| 2026-08-19 | _(uncommitted)_ | Code-review follow-ups. Stopped purging the dormant pre-config keys — removing the folds is what the browser-storage rule requires, and deleting the keys as well destroyed the only copy of un-migrated Maestro channel data and WCB credentials. §9 no longer claims those profiles auto-import. The §8 key table was incomplete (missing the plaintext cloud-backup credentials, the custom command library, and the theme key) while asserting a complete audit; the write-only `rc_via_wcb_on` key and its dead write are gone. |
| 2026-08-19 | _(uncommitted)_ | `sendLine()` treats a `NetworkError`/`InvalidStateError` write failure as link loss and calls `handleLinkLost()`, so a dead port is detected even when the parked `read()` never rejects. |
| 2026-08-18 | _(uncommitted)_ | Browser storage no longer holds anything that affects the configuration. Removed `_foldLocalMaestroChIntoConfig()` and `_foldLegacyWcbProfiles()` — the two pre-config migrations that let a localStorage copy write into the config when the board carried none — and purge `rc_maestro_channels` / `navicore-wcb-profiles-v1` at startup. `_maestroCh` is now in-memory only, rebuilt from the config by `_syncMaestroChFromConfig()`. The custom command library keeps its browser copy deliberately: it is the edit buffer and the bridge-mode store, because a bridged library pull kills telemetry. |
| 2026-08-18 | _(uncommitted)_ | Calibration wizard: the manual-channel box is pre-populated, so it always outranked auto-detect and the "move the control, then Capture" path was unreachable. `renderCalibrationStep()` now records `calibrationState.manualSeed` and `captureCalibrationValue()` treats the box as an override only when the user changed it. New-peer action editor: `renderPeerEventEditor()` now calls `syncPeerEventFromDom()` first, so edits held only in the DOM survive a tab switch / profile load / modal reopen instead of being silently discarded. |
| 2026-08-17 | _(uncommitted)_ | Added `NC_CMDLIB_HIDDEN` and hid `wcb-native` (71 setup/config/routing/system/power verbs). The library builds ACTIONS — things a pilot fires from a transmitter switch — and none of those are: nobody binds a button to "set the hardware version" or "erase NVS", and the WCB Wizard is built for them. Hidden rather than deleted so the vendored snapshot stays byte-for-byte upstream apart from the sequence split, and so a re-fetch cannot bring it back; the board keeps its `NC_CMDLIB_ORDER_TOP` entry so removing the id restores its old slot. Known consequence: `ncDecodeCommand()` only searches present boards, so an action row already holding one of those commands still works but loses its 📚 hint and re-opens at the list. The WCB group is six members now, ending at WLED. |
| 2026-08-17 | _(uncommitted)_ | Added `NC_CMDLIB_HIDDEN` and hid `wcb-native` (71 setup/config/routing/system/power verbs). The library builds ACTIONS — things a pilot fires from a transmitter switch — and none of those are: nobody binds a button to "set the hardware version" or "erase NVS", and the WCB Wizard is built for them. Hidden rather than deleted so the vendored snapshot stays byte-for-byte upstream apart from the sequence split, and so a re-fetch cannot bring it back; the board keeps its `NC_CMDLIB_ORDER_TOP` entry so removing the id restores its old slot. Known consequence: `ncDecodeCommand()` only searches present boards, so an action row already holding one of those commands still works but loses its `📚` hint and re-opens at the list. The WCB group is six members now, ending at WLED. |
| 2026-08-17 | _(uncommitted)_ | The command library now shows **what a chosen sequence does**: its body is pulled with `GET_WCB_SEQVAL` and rendered under the field, one command per line with its `***` comment after it. `_seqValueToLines()` is a behaviour-identical port of the WCB Wizard's function of the same name (tested line-for-line against it) so a sequence reads the same in both tools. Each `<option>` now carries `data-wcb`, because the same key can exist on several boards with different contents and the board is not recoverable from the key alone. Bodies are cached per `<wcb>/<key>` and dropped when that board's `seqHash` moves — the fingerprint covers values, so an in-place edit that leaves the name list identical still invalidates. Also fixed: both in-flight markers now self-clear on timeout, where previously a port closed mid-pull left one set and blocked every later pull for the session. |
| 2026-08-17 | _(uncommitted)_ | Picker groups take an explicit **`ids`** list as well as an id prefix, so `nc-maestro-wcb` (the `;M` sequence + servo verbs) joins the **WCB** group despite being one of NaviCore's own seed boards. `nc-maestro` stays out — raw Pololu bytes to a configured Maestro slot is a controller concern, not a WCB one. `sub()` renders the member as plain `Maestro`, since the qualifier only exists to tell it from the Pololu board outside the group. Note the ordering trap this creates: `nc-maestro-wcb` now sits in the MIDDLE of the WCB run in `NC_CMDLIB_ORDER_TOP` and does not look like it belongs there, but moving it out of the run splits the cluster into two group rows. |
| 2026-08-17 | _(uncommitted)_ | Picker layout, so the sequence verbs are findable: the six stored-sequence commands split out of the 77-command `wcb-native` into their own vendored board (`wcb-sequences`, a pure move — that is the second local delta to the snapshot, see NOTICE.md), and all six `wcb-*` boards now fold into one **WCB** group. Two ordering facts are load-bearing and easy to trip over — a group renders at the position of its **first** member (so pinning WCB to the top means putting its members first *and contiguous* in `NC_CMDLIB_ORDER_TOP`), and order inside a group is that same array (Sequences leads, the 71-command native config trails). `NC_CMDLIB_ORDER_BOTTOM` is now empty. Added `_cmdlibDropMovedCmds()`: upstream still ships the six inside `wcb-native`, so a "check online" fetch re-adds them and every sequence command would list twice with only one copy carrying the live picker — it is a deliberate no-op when `wcb-sequences` is absent, so it can never strand them. |
| 2026-08-17 | _(uncommitted)_ | Command library: params can declare a **`source`** — values resolved from the droid at render time rather than a fixed `enum`. First one is `wcb.sequences`, a dropdown of the `?SEQ` keys the boards actually hold (grouped by board, ⟳ to re-read the mesh, manual-entry escape), fed by `GET_WCB_SEQ`. The vendored `wcb-native.json` carries it on `wcb.runSeq` / `wcb.runSeqLong` / `wcb.seqClear` — the snapshot's only local delta, and the shape of the upstream PR — so the note that it is *unmodified* no longer holds. `_cmdlibApplySeqSource()` re-asserts it after every merge because a fetch or import replaces that board wholesale and would otherwise silently drop the picker back to a text box; delete it once the field ships upstream. Lists are cached in memory only (live mesh state, not a setting) and invalidated by a board's `seqHash` moving. |
| 2026-08-13 | _(uncommitted)_ | Added `_releaseSerialOnUnload()` on `pagehide`: deasserts DTR/RTS, closes the port, and calls `sharedHub.leave()`. The Direct USB path had no teardown at all, so a refresh abandoned an open port. |
| 2026-08-13 | _(uncommitted)_ | Hovering a WCB Status chip now shows that board's serial-port map, from the WDP labels already cached in `wcbPortLabels` (`_wcbPortTooltip()`). Real WCBs only — a client device has no WCB ports. Distinguishes "nothing advertised yet" from "ports are empty". |
| 2026-08-13 | _(uncommitted)_ | Sidebar stats are now seeded from the droid config (`statsReport.enabled`) on every config load, so they appear **from connect** rather than needing a box ticked; the header checkbox is a session override and is no longer persisted in localStorage. |
| 2026-08-13 | _(uncommitted)_ | Sidebar stats put behind a `stats` checkbox in the WCB Status header, **off by default**, gating the background poll as well as the render so the default costs no mesh traffic. View-only state in `rcShowMeshStats`. Temporary peers now get a per-board line (their counters were in the aggregate with no row to explain them), and the modal shows a "not currently listed" remainder row so the columns always reconcile. |
| 2026-08-13 | _(uncommitted)_ | Mesh Stats split by depth: **per-board numbers under every chip** in the sidebar (not just a badge on unhealthy ones) plus an all-links footer, with the full table in a **📊 modal**. General keeps only the saved toggle + Target WCB. `_meshStatsMergePage()` reassembles the paged bridged reply. Polling folded into the 3 s status tick at 1-in-5 (~15 s). Per-board wording is directional so a link failure is not read as the remote board being broken. |
| 2026-08-12 | _(uncommitted)_ | Added the **Mesh Stats** section to the General tab: a saved `statsReport` toggle + Target WCB (the 30 s `;V` push) and a live `GET_MESH_STATS` readout with optional 5 s auto-poll. The live view saves nothing; the shared renderer notes when a bridged reply has shed its per-board rows. |
| 2026-08-12 | _(uncommitted)_ | Wire-command rows now warn (`refreshChainWarn()` in `_appendCommandView()`) when a `^`-chain is aimed at a **single** board **and** a part starts with an implicitly-routed verb (`IMPLICIT_ROUTED` = `;A` `;D` `;H` `;M` `;L` `;C`/`;SEQ`) — only those can be dropped by the WCB one-hop cap. Explicit `;w<n>` chains stay quiet. Re-evaluated on both the command text and the "Send to" destination. Indexed `_appendCommandView()` in the function map. |
| 2026-08-12 | _(uncommitted)_ | **Export** now downloads a **complete JSON backup** (was the lossy CSV, which silently dropped knob/servo passthrough outputs); **Import** auto-detects JSON vs legacy CSV. `exportConfigCsv` is retained as a partial spreadsheet export only. Added an 👁 show/hide toggle to the cloud-backup password field. The live monitor now **auto-re-subscribes** (re-sends `START_MONITOR` from `_sbusStaleTick` when the SBUS panel goes stale while a link is open), so it self-heals after a board reboot drops `wsMonitorActive`. |
| 2026-08-11 | _(uncommitted)_ | WCB profiles are now **edit-in-place**: selecting a profile makes the WCB Network fields edit that profile (captured back on switch/Save via `_snapshotLiveIntoSelectedProfile`), so changing a selected profile's password sticks to it instead of being lost. Profiles are also included in **CSV Export/Import** (`wcbProfile<N>_<field>` rows). |
| 2026-08-11 | _(uncommitted)_ | WCB profiles now live **in the config** (`config.wcbProfiles` ↔ firmware `rcConfig.wcbProfiles`, cap `WCB_MAX_PROFILES`=6) instead of browser localStorage — they travel with the droid + backups; legacy localStorage profiles auto-migrate on first Load. Also fixed a curly-quote (`”`) in the profile-select `querySelectorAll` that silently no-op'd the force-check. |
| 2026-08-11 | _(uncommitted)_ | Fixes: WCB-profile radios use `onclick` (not `onchange`) and force the clicked profile checked after the list rebuild, so selecting a profile whose creds match another's no longer snaps back. Mode Report drops in the `;V,MODE,{mode}` default whenever it is enabled with a blank command — on load too, not only when toggled on — so a config saved enabled-but-empty (firmware default template is empty) still shows the default. |
| 2026-08-11 | _(uncommitted)_ | Cloud backup: corrected the crypto model to the **username + password** pair (was still documented as WCB-password-derived); documented per-row **⤓ Download** to a decrypted config JSON, **⤒ Upload** a config file into a cloud slot, and **📂 Load** a config file into the tool. Added **WCB credential profiles** (dev / in-droid radio-toggle, `localStorage`, Direct-USB-only apply). |
| 2026-08-05 | _(uncommitted)_ | Separate `hcr` + `mp3` tabs merged into one **audio** tab (twelve tabs → eleven), with a stale-`rcConfigLastTab` remap; noted that NaviCore's own command-library boards live in `NC_CMDLIB_SEED`, never in the vendored MPL-2.0 snapshot, and that a param's `enum` is a string id. |
| 2026-08-04 | _(uncommitted)_ | Initial version. |
