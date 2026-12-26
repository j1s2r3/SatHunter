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
