# SatHunter

Interactive satellite sky-radar and collection app for **Flipper Zero + Apex 5 V2** (NMEA GPS on pins 15/16) streaming over Flipper Bluetooth to **Bluefy** on iOS.

- **Live Web App (open in Bluefy on iOS):** https://j1s2r3.github.io/SatHunter/
- **Flipper App:** `sathunter.fap` (place in `/ext/apps/GPIO/sathunter.fap`, built for Momentum `mntm-012` / API `87.1`)

## Quick Start
1. Ensure Bluetooth is **ON** in Flipper Settings.
2. Launch **Apps → GPIO → SatHunter** on Flipper Zero.
   - Press **OK** to toggle Demo Sky (19 simulated satellites over BLE for indoor testing).
   - Press **Left** to cycle GPS baud rate (`AUTO`, `9600`, `38400`, `115200`).
   - Press **Back** to exit cleanly (restores normal Flipper Bluetooth profile).
3. Open https://j1s2r3.github.io/SatHunter/ in **Bluefy** on iPhone, tap **Connect Flipper**, and pick your Flipper by name.

## SD Card Capture Log (Flipper)
SatHunter automatically logs **real outdoor** satellite captures (locked, or signal strength SNR 30+) to `/ext/apps_data/sathunter/captures.csv` on the Flipper's SD card. Each unique satellite (e.g. `GPS,7`) gets one row with its best SNR, lowest/highest elevation, last azimuth, whether it was ever locked, and how many times it qualified. The log is reloaded on startup so captures persist across sessions, saved at most once every 5 seconds (and on clean exit) to limit SD wear. **Demo sky satellites are never written to the SD card.** The Flipper screen shows the saved count as `SD:<n>`.

CSV columns: `constellation,prn,best_snr,min_elev,max_elev,last_az,locked_seen,captures_count`

## Dex Backup & Restore (Web App)
In the **Dex** tab:
- **Export JSON** downloads `sathunter-dex-YYYYMMDD.json` and shows the backup text; **Copy JSON** copies it to the clipboard (handy in Bluefy).
- **Import JSON** restores from a backup file or pasted JSON. Imports merge with your current Dex and never delete captures (best SNR, lowest elevation and earliest first-seen are kept).
- Captures are tagged **LIVE** or **DEMO** (Demo Sky in the app, or the Flipper's own DEMO mode). **Clear Demo** removes demo-only captures without touching real outdoor catches.
