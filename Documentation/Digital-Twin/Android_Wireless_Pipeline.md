# Android Wireless Update Pipeline (`06_ANDROID_APP`)

This project uses a **dual-channel, verified wireless update pipeline** for your Android 11+ phone and tablets, using only official tools:
- **Channel A — Wireless ADB Push (Instant LAN):** Uses Google's Android CLI (`android install --use-delta-install`) with automatic fallback to Android SDK `adb install -r` over Android 11+ Wireless Debugging (`adb mdns services`).
- **Channel B — GitHub Releases OTA (Any Network):** Publishes signed release APKs and a SHA-256 `update-manifest.json` to the public repo [`KhandakerSiamAhmed/Digital-Twin-Arm-Remote`](https://github.com/KhandakerSiamAhmed/Digital-Twin-Arm-Remote). The app checks GitHub Releases on startup (and manually from the **Connection** sheet), verifies SHA-256 before launching the Android package installer, and never requires a token on your devices.

Both `debug` and `release` builds are signed with the **same persistent keystore**, so you can freely switch between Wireless ADB pushes and GitHub OTA updates on the same device without uninstalling or losing saved connection settings.

---

## 1. First-Time Install on Each Phone / Tablet

Pick **either** option once per device:

- **Option A — Direct GitHub Release APK (easiest, works over any Wi-Fi/mobile data):**
  1. Open `https://github.com/KhandakerSiamAhmed/Digital-Twin-Arm-Remote/releases/latest` on the phone/tablet.
  2. Download and tap `arm-remote-v*.apk` to install (allow browser/file manager to install unknown apps if prompted).
- **Option B — Wireless ADB (same Wi-Fi network, zero taps on device after pairing):**
  1. Pair the device once (see Section 2).
  2. Run `06_ANDROID_APP\pipeline\Push_Update.bat adb`.

---

## 2. One-Time Android 11+ Wireless Debugging Pairing

Perform this once per phone/tablet while on the same Wi-Fi as your PC:

1. On the Android device: **Settings → Developer options → Wireless debugging** → turn **ON**.
2. Tap **Pair device with pairing code** to display an **IP:port** and a **6-digit code**.
3. On your PC, run:
   ```bat
   "D:\DIgital Twin\06_ANDROID_APP\pipeline\Push_Update.bat" pair
   ```
4. Enter the pairing `IP:port`, the 6-digit code, and then the main **IP address & Port** shown on the Wireless debugging screen (it is a different port from the pairing dialog).
5. The script queries the device model/Android version and saves it locally in `06_ANDROID_APP\pipeline\devices.json` (ignored from version control).

> **Tip:** To push via Wireless ADB later, just make sure Wireless debugging is ON on the phone/tablet. `Push_Wireless_Adb.ps1` automatically discovers live `_adb-tls-connect._tcp` endpoints via mDNS and tries saved entries in `devices.json`.

---

## 3. Daily Wireless Update Commands

Run from Windows Command Prompt or PowerShell (or double-click `Push_Update.bat` to default to `adb`):

| Command | What it does |
|---|---|
| `Push_Update.bat adb` | Builds signed `release` APK, auto-discovers all online phone/tablet ADB devices, installs via `android install --use-delta-install` (fallback `adb install -r`), and launches `Arm Remote`. |
| `Push_Update.bat github` | Increments `version.properties`, runs unit tests + builds signed `release` APK, generates SHA-256 `update-manifest.json`, and publishes a GitHub Release on `KhandakerSiamAhmed/Digital-Twin-Arm-Remote`. |
| `Push_Update.bat all` | Publishes the new GitHub Release AND wirelessly pushes the exact same APK to all online ADB devices (`-SkipBuild`). |
| `Push_Update.bat pair` | Pairs a new Android 11+ device via Wireless Debugging. |

### Optional PowerShell Flags

```powershell
# Wireless ADB dry run (check APK, signing cert, and connected devices without installing)
powershell -NoProfile -ExecutionPolicy Bypass -File "06_ANDROID_APP\pipeline\Push_Wireless_Adb.ps1" -DryRun

# Push debug build without relaunching
powershell -NoProfile -ExecutionPolicy Bypass -File "06_ANDROID_APP\pipeline\Push_Wireless_Adb.ps1" -Variant debug -NoLaunch

# Publish a minor version bump with custom release notes
powershell -NoProfile -ExecutionPolicy Bypass -File "06_ANDROID_APP\pipeline\Publish_GitHub_Release.ps1" -Bump minor -Notes "Added gripper controls"
```

---

## 4. How In-App OTA Updates Work

1. On launch, the app cleans up any stale APK files in `cacheDir/updates/` and silently checks `https://api.github.com/repos/KhandakerSiamAhmed/Digital-Twin-Arm-Remote/releases/latest`.
   - Offline LAN/ESP32 usage never shows an error banner on a silent startup check.
2. You can also tap the status pill in the top bar (**Connection** sheet) → **App Update** → **Check for Updates** at any time.
3. If a newer `versionCode` (or semver tag) is available, a slim banner appears below the top bar with a **Download** button.
4. The APK is downloaded into the private `cacheDir/updates/` directory, its **SHA-256 checksum** is verified against `update-manifest.json` (or GitHub's asset digest), and on match the Android package installer is launched via a scoped `FileProvider` (`${applicationId}.updateprovider`).
5. On first OTA install, Android prompts you to allow **Install unknown apps** for Arm Remote (`REQUEST_INSTALL_PACKAGES`). Permission state is checked dynamically every time via `canRequestPackageInstalls()`.

---

## 5. Security & Keystore Backup

- **Signing keystore:** `C:\Users\siama\.android\armremote-ota.jks` (PKCS12, RSA-2048, valid 25 years).
- **Local Gradle credentials:** `06_ANDROID_APP\keystore.properties` (listed in `06_ANDROID_APP\.gitignore`).
- **Back up both files** securely offline (e.g., encrypted password manager / USB drive). If you lose `armremote-ota.jks`, Android will refuse seamless in-place updates for APKs signed with a new key and will require a one-time uninstall/reinstall on every device.
- **Never** commit, upload, or paste `armremote-ota.jks`, `keystore.properties`, or its password into GitHub or chat.
- **No `.git` repo in `D:\DIgital Twin`:** Releases are published remotely via the verified Antigravity GitHub plugin CLI (`gh.cmd`), preserving the workspace rule in `AGENT.md`.
