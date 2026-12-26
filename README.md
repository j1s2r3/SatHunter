# SatHunter

Interactive satellite sky-radar and collection app for **Flipper Zero + Apex 5 V2** (NMEA GPS on pins 15/16) streaming over Flipper Bluetooth to **Bluefy** on iOS.

- **Live Web App (open in Bluefy on iOS):** https://j1s2r3.github.io/SatHunter/
- **Flipper App:** `sathunter.fap` (place in `/ext/apps/GPIO/sathunter.fap`, built for Momentum `mntm-012` / API `87.1`)

SatHunter v1.2 is **live-only**. Demo Sky is removed from both the Flipper app and the web app.

## Quick Start
1. Ensure Bluetooth is **ON** in Flipper Settings.
2. Launch **Apps → GPIO → SatHunter** on Flipper Zero.
   - Press **OK** to save the SD card capture log now.
   - Press **Left** to cycle GPS baud rate (`AUTO`, `9600`, `38400`, `115200`).
   - Press **Right** to switch the Flipper screen page.
   - Press **Back** to exit cleanly (restores normal Flipper Bluetooth profile).
3. Open https://j1s2r3.github.io/SatHunter/ in **Bluefy** on iPhone, tap **Connect Flipper**, and pick your Flipper by name.

The web app badge shows **CONNECTING…** while the link is coming up, **LIVE** while live satellite snapshots are arriving, and **OFFLINE** when the Flipper is disconnected. A late disconnect event from an earlier connection is ignored, and a valid live Bluetooth frame marks the link LIVE again.

## SD Card Capture Log (Flipper)
SatHunter automatically logs satellite captures (locked, or signal strength SNR 30+) to `/ext/apps_data/sathunter/captures.csv` on the Flipper's SD card. Each unique satellite (e.g. `GPS,7`) gets one row with its best SNR, lowest/highest elevation, last azimuth, whether it was ever locked, and how many times it qualified. The log is reloaded on startup so captures persist across sessions, saved at most once every 5 seconds (and on clean exit) to limit SD wear. The Flipper screen shows the saved count as `SD:<n>`.

CSV columns: `constellation,prn,best_snr,min_elev,max_elev,last_az,locked_seen,captures_count`

## Dex Backup & Restore (Web App)
In the **Dex** tab:
- **Export JSON** downloads `sathunter-dex-YYYYMMDD.json` and shows the backup text; **Copy JSON** copies it to the clipboard (handy in Bluefy).
- **Import JSON** restores from a backup file or pasted JSON. Imports merge with your current Dex and never delete captures (best SNR, lowest elevation and earliest first-seen are kept). Demo-only captures from older backups are skipped.
- On first load of v1.2, captures that were only ever made in the old Demo mode are removed from the Dex. Captures that also have a live record are kept.

## Offline use
The web app caches itself for offline use, but loads the page from the network first when online so Bluefy picks up updates. After updating, reopen the page once while online.
