# 868 MHz Scanner

A spectrum analyzer for the EU 868 MHz band (863 to 870 MHz), built on the Seeed
XIAO ESP32S3 + Wio SX1262 kit. It shows what is transmitting on the band, how
strong it is and how often, so you can track down interference.

The board scans on its own and sends the results over Bluetooth or USB. View them
in the app (Android, Windows, Mac) or in the Python viewer on a PC.

<img width="1904" height="948" alt="image" src="https://github.com/user-attachments/assets/c4ef735a-30be-4d27-922e-9f14d2a6c307" />


## Contents

| Folder or file | What it is |
|---|---|
| `firmware/sx1262_868_bt/` | Arduino sketch for the board |
| `webapp/` | The app: open in Chrome or Edge, installable on Android and Windows |
| `scanner_view.py` | Python viewer for the PC, over Bluetooth or USB |

## 1. Flash the board

1. Arduino IDE with the ESP32 core installed (Boards Manager: "esp32" by Espressif).
2. Open `firmware/sx1262_868_bt/sx1262_868_bt.ino`.
3. Tools: Board **XIAO_ESP32S3**, USB CDC On Boot **Enabled**, Core Debug Level **None**.
4. Upload. No extra libraries are needed.

The board advertises over Bluetooth as **LoRaScanner868**. Its orange LED blinks
once per sweep while it is scanning.

## 2. App (phone or PC)

Browsers only allow Bluetooth on https pages, so put the `webapp` folder online
once, for example with GitHub Pages:

1. Create a public GitHub repository and upload the files inside `webapp`.
2. Settings, Pages: deploy from branch `main`, folder `/ (root)`.
3. Open `[https://<user>.github.io/<repository>/](https://look-a-furry.github.io/lora-868-scanner/)` in Chrome or Edge.
4. On Android: menu, **Install app**. On Windows: the install icon in the address bar.

Press **Connect** and choose LoRaScanner868. On iPhone use the Bluefy browser.

After changing any file in `webapp`, raise `VERSION` in `sw.js` so installed copies update.

## 3. Python viewer (PC)

```
py -m venv scanner_env
.\scanner_env\Scripts\python.exe -m pip install pyserial matplotlib numpy bleak
.\scanner_env\Scripts\python.exe scanner_view.py ble
```

Use `scanner_view.py COM5` (your port) for the USB cable instead of Bluetooth.

Options, all `key=value`:

| Option | Example | Effect |
|---|---|---|
| `start` `stop` `step` | `start=868000000 stop=868600000 step=5000` | Sweep range in Hz |
| `bw` | `bw=7300` | Filter width in Hz (narrower = finer detail, slower) |
| `zero` | `zero=868100000` | Watch one frequency over time |
| `log` | `log=scan.csv` | Save every sweep |
| `savefloor` / `baseline` | `savefloor=floor.npy` | Record and subtract the board's own noise |

Keys in the window: `r` resets max hold, `p` prints the strongest signals.

## Using it

- **Max hold** (magenta) catches short bursts; **average** (cyan) shows what is always there.
- Tap a peak and use **Watch** to see that frequency over time and its duty cycle.
  Continuous carriers and bursty sources (LoRa, alarms, meters) look very different there.
- Common signals: RFID readers at 865.7, 866.3, 866.9 and 867.5 MHz;
  LoRaWAN at 868.1, 868.3 and 868.5 MHz.
- A spike at 864.000 MHz is usually the board itself. To check for its own signals,
  scan with a 50 ohm load in place of the antenna.
- Levels are not calibrated and can be a few dB off. Use them to compare, not to measure.
- Only one Bluetooth client at a time. Range is about 10 to 30 m indoors.

## Troubleshooting

Open Tools, Serial Monitor in Arduino IDE (any baud rate) and press the R button
on the XIAO to see the startup log.

| Symptom | What to do |
|---|---|
| `reg 0x0740` is not `0x14` | The radio board is not detected: reseat the B2B connector |
| Board missing from the Connect list | Another phone or PC is still connected; disconnect it or power cycle the board |
| Windows cannot connect | Remove LoRaScanner868 under Windows Settings, Bluetooth & devices, then try again |
| Python says `numpy` or `bleak` not found | Run the viewer with the `scanner_env` Python shown above |
| Noise floor far above -120 dBm everywhere | Check the antenna is screwed on |

A `#BEAT` line every 5 seconds shows the board is alive, whether a client is
connected and the Bluetooth packet size (`mtu`).

Serial commands (USB or Bluetooth serial, one per line):
`SWEEP <startHz> <stopHz> <stepHz>`, `BW <hz>`, `DWELL <us>`, `ZERO <hz>`, `RUN`, `INFO`.
