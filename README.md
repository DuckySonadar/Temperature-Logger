# Temperature-Logger

CircuitPython (9.2+) K-type thermocouple logger.

**Hardware:** QT Py ESP32-S3 + EYESPI BFF + Adafruit 2.8" ILI9341 capacitive-touch TFT (with microSD) + MCP9600 on the STEMMA QT port.

## Install
1. Copy `code.py` to `CIRCUITPY`.
2. Copy the libraries in `requirements.txt` into `CIRCUITPY/lib` (`circup install -r requirements.txt`).
3. Copy `settings.toml.example` to `CIRCUITPY/settings.toml` and fill in WiFi + timezone offset.
4. Insert a FAT32 microSD card in the display's slot.

## Use
- Screen always shows the current reading and a rolling 30 minute graph.
- Tap **START LOGGING** (or press the QT Py BOOT button) to create a new `/sd/log_YYYYMMDD_HHMMSS.csv`; tap again to stop. The file is flushed every row.
- CSV columns: `timestamp, elapsed_s, thermocouple_C, ambient_C` (ambient = MCP9600 cold junction).
- No time available? Files are named `log_0001.csv`... and `timestamp` is blank (use `elapsed_s`).

## If the screen/touch is wrong (not yet tested on hardware)
- Upside-down image: `DISPLAY_ROTATION = 270`.
- Taps miss the button: set `TOUCH_DEBUG = True`, tap the corners, and adjust `TOUCH_FLIP_X/Y`.
- Pin assumptions are in the config block at the top of `code.py`.
