# Android UI Guidelines (Anti-AI-Slop & Hardware Teleoperation)

> **Scope:** Native Kotlin + Jetpack Compose controller app (`06_ANDROID_APP/`) for the 4-DOF robotic arm digital twin and future ESP32-C6 / Bluetooth hardware.
> **Purpose:** Concrete visual, ergonomic, and architectural guardrails synthesized from online vibecoded Android guidelines and robotics teleoperation best practices.

---

## 1. Anti-AI-Slop Guardrails

| Avoid ("AI Slop") | Enforce Instead |
|---|---|
| Generic purple/indigo gradients, neon glows, glassmorphism | Neutral monochromatic graphite surfaces with **one** restrained blue accent |
| Pure `#000000` harsh background with nested rounded cards around every row | Layered off-black surfaces (`#111214` → `#16171A` → `#1D1F24`) separated by **1dp `#262930` hairlines** and whitespace |
| Random font sizes (`17sp`, `23sp`) and mixed fonts | Single sans-serif family with a strict modular scale (`11 / 13 / 15 / 18sp`) and `fontFeatureSettings = "tnum"` on every live numeric readout |
| Arbitrary spacing (`13dp`, `17dp`) | Strict **4dp / 8dp grid** (`4, 8, 12, 16, 24dp`) |
| Undersized web-style buttons (< 40dp) | Minimum **48×48dp** touch target on every interactive control, stepper, slider button, and icon action |
| Ignoring system bars / gesture pill | `enableEdgeToEdge()` with `WindowInsets.safeDrawing` padding on root layouts |
| Happy-path-only UI | Explicit states for **Offline**, **Connecting**, **Connected**, **Error (with Retry)**, **Scanning**, and **Empty (0 devices found)** |
| Spoofing connectivity | Clearly show `OFFLINE` when disconnected; local preview sliders never masquerade as live robot telemetry |

---

## 2. Design Tokens (Matched to Digital Twin Desktop UI)

### Surface & Border Colors
- `BgApp`: `#111214` (root canvas)
- `BgSurface`: `#16171A` (top bar, sheets, control strips)
- `BgRaised`: `#1D1F24` (segmented tracks, subtle wells, jog pad background)
- `BgHover / Pressed`: `#252830`
- `Border`: `#262930` (1dp hairlines)
- `BorderStrong`: `#343944`

### Text Colors
- `TextPrimary`: `#E5E7EB`
- `TextSecondary`: `#B4BAC4`
- `TextMuted`: `#7C8390`

### Semantic & Accent Colors
- `Accent`: `#3B82F6` (active tab, slider active track, primary action)
- `AccentSoft`: `#243B82F6` (~14% fill for active pills)
- `AxisX`: `#E06C75`
- `AxisY`: `#73C991`
- `AxisZ`: `#6EA8FE`
- `StatusOk`: `#22C55E` (connected, IK reached)
- `StatusWarn`: `#D99B26` (limit clamped, connecting, J4 locked)
- `EStop`: `#DC2626` (persistent 1-tap Stop button; vivid red reserved exclusively for safety stop & hard errors)

### Typography Scale
- **Display / Numeric Telemetry:** `18sp` Medium, `fontFeatureSettings = "tnum"`
- **Title / Section:** `15sp` SemiBold
- **Body / Controls:** `13sp` Medium (buttons, labels, row titles)
- **Metadata / Units / Badges:** `11sp` Medium, uppercase tracking where appropriate

### Corner Radii
- Controls, buttons, chips, segmented toggles: `4dp`–`6dp` (precision CAD instrument feel, not pill-heavy)
- Bottom sheets: `16dp` top corners only

---

## 3. Robotics Teleoperation Ergonomics

1. **Persistent Safety Bar:** Connection status, `HOME`, and solid red `STOP` stay pinned in the top control bar across both FK and IK tabs.
2. **Haptic Feedback:** Trigger `HapticFeedbackType.LongPress` on `STOP`, `HOME`, and J4 Lock toggles; `TextHandleMove` or `LongPress` on stepper presses and drag start.
3. **Direct vs. Precision Controls:** Pair touch dragging (XY planar jog pad + vertical Z track + joint sliders) with exact stepper buttons (`-5°/+5°`, `1/5/10/25 mm`) so operators can both slew quickly and position accurately.
4. **Immediate Safety Bypass:** Continuous drag commands coalesce and throttle to **30 Hz (33 ms)**. `STOP`, `HOME`, `J4 Lock`, drag-end commits, and stepper taps bypass the throttle and transmit immediately (`STOP` clears queued motion commands).
5. **Single Protocol Across All Links:** Every transport (Wi-Fi WebSocket to Digital Twin, Wi-Fi HTTP to ESP32-C6, BLE Nordic UART Service, Bluetooth Classic SPP) speaks flat newline-delimited JSON (`robot-remote-v1`).

---

## 4. Kotlin & Jetpack Compose Architecture Rules

- **Unidirectional Data Flow (UDF):** One immutable `ArmRemoteUiState` exposed via `StateFlow` from `ArmRemoteViewModel`.
- **Lifecycle-Safe Collection:** Always use `collectAsStateWithLifecycle()` in Compose.
- **No Logic in Composables:** Keep protocol encoding/parsing, BLE/SPP socket I/O, and coroutines strictly inside `protocol/`, `transport/`, and `viewmodel/` layers.
- **Deferred State Reads:** Avoid allocating objects or triggering expensive recompositions on every pointer frame; isolate Canvas jog pad state and throttle outbound sends in the ViewModel.
- **Stateless Reusable Components:** Hoist callbacks into screen composables (`TopControlBar`, `FkControlScreen`, `IkControlScreen`, `ConnectionSheet`) with `@Preview` support.
- **Android 12+ Bluetooth Permissions:** Declare `BLUETOOTH_SCAN` (`usesPermissionFlags="neverForLocation"`) and `BLUETOOTH_CONNECT`, keeping legacy `BLUETOOTH`/`BLUETOOTH_ADMIN`/`ACCESS_FINE_LOCATION` scoped to `maxSdkVersion="30"`.
