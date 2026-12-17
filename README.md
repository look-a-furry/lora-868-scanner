# 868 MHz Scanner over Bluetooth

Seeed XIAO ESP32S3 + Wio SX1262 kit as an 868 MHz spectrum analyzer you can leave
anywhere within Bluetooth range (about 10 to 30 m indoors), powered from a USB
charger or battery. Your PC and phone keep their normal internet connection.

## 1. Flash the board

Open `firmware/sx1262_868_bt/sx1262_868_bt.ino` in Arduino IDE.
Board: XIAO_ESP32S3, USB CDC On Boot: Enabled. Upload. No libraries to install.

The board shows up in Bluetooth as **LoRaScanner868**. Only one phone or PC can be
connected at a time. Do not pair it in Windows or Android Bluetooth settings, the
app and the viewer connect by themselves.

## 2. PC: Python viewer over Bluetooth

    py -m venv scanner_env
    .\scanner_env\Scripts\python.exe -m pip install pyserial matplotlib numpy bleak
    .\scanner_env\Scripts\python.exe scanner_view.py ble

Every option from the USB version works the same way, for example
`scanner_view.py ble zero=868100000` or `scanner_view.py ble log=scan.csv`.
`scanner_view.py COM5` still uses the USB cable.

The board sends exactly the same text lines over Bluetooth as over USB, using the
standard BLE serial profile (Nordic UART Service). Any BLE serial terminal can read
them and send commands (`SWEEP`, `BW`, `DWELL`, `ZERO`, `RUN`, `INFO`), for example
"Serial Bluetooth Terminal" on Android. Send `INFO` first: the board only starts
streaming to a Bluetooth client after it has received a command from it.

## 3. Android (and PC) app

Browsers only allow Bluetooth on pages served from an https address, so the
`webapp` folder has to be put online once. GitHub Pages is free:

1. Create a GitHub account if you have none, then a new public repository,
   for example `scanner`.
2. Upload the files inside `webapp` (index.html, manifest.webmanifest, sw.js and
   the three icons) to the repository.
3. Repository Settings, Pages, Source: "Deploy from a branch", branch `main`,
   folder `/ (root)`, Save.
4. After a minute the app is at `https://<your user>.github.io/scanner/`.

On Android open that address in Chrome, then menu, **Install app** (or
"Add to Home screen"). It gets its own icon, opens full screen like any app,
and keeps working without internet after the first visit. Press **Connect** and
choose LoRaScanner868. Android asks for the "Nearby devices" permission the
first time.

On Windows the same address works in Chrome or Edge, and the install icon in the
address bar turns it into a desktop app.

iPhone and iPad browsers have no Web Bluetooth; use the free Bluefy app there.

When you change a file in `webapp`, also change `VERSION` in `sw.js` so installed
copies pick up the update.
