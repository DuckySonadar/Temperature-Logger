# SPDX-License-Identifier: MIT
"""
K-type thermocouple logger for CircuitPython 9.2+ / 10.x

Hardware
  * Adafruit QT Py ESP32-S3
  * Adafruit EYESPI BFF (carries the display signals + SD card chip-select)
  * Adafruit 2.8" ILI9341 TFT with FT6206 capacitive touch + microSD slot
  * Adafruit MCP9600 thermocouple amplifier (I2C / STEMMA QT, address 0x67)

Behaviour
  * Reads the thermocouple once per SAMPLE_INTERVAL_S and always shows the
    current temperature plus a rolling 30 minute graph.
  * A large on-screen button (or the QT Py BOOT button) starts / stops logging
    to a new CSV file on the SD card.
  * Gets the wall-clock time from NTP over WiFi (see settings.toml).  If no time
    is available the logger still works; rows just carry elapsed seconds.
"""

import array
import gc
import os
import time

import board
import busio
import digitalio
import displayio
import rtc
import socketpool
import storage
import terminalio
import vectorio
import wifi

import adafruit_ili9341
import adafruit_mcp9600
import adafruit_ntp
import adafruit_sdcard
from adafruit_display_text import label
from adafruit_focaltouch import Adafruit_FocalTouch

try:
    from fourwire import FourWire  # CircuitPython 9.2+
except ImportError:  # pragma: no cover
    from displayio import FourWire

# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
# EYESPI BFF default routing for QT Py (per Adafruit's EYESPI BFF guide).
# If you moved a solder jumper, change the pin here.
TFT_CS_PIN = board.TX
TFT_DC_PIN = board.RX
SD_CS_PIN = board.A3
TFT_RST_PIN = None      # BFF does not route RST by default; set if you wired it
BACKLIGHT_PIN = None    # BFF does not route LIT by default; None = always on
# Optional: wire the MCP9600 VIN pad to this pin (instead of the STEMMA 3V) and the
# code will power-cycle the chip at start-up / on failed connects.  Some units stop
# answering after a soft reboot until power is removed.  None = not used.
MCP_POWER_PIN = None
# Adafruit's MCP9600 guide says the I2C frequency must be set explicitly.
I2C_FREQUENCY = 100000
# The MCP9600 NAKs zero-length writes (which is all an I2C scan does) and sometimes
# NAKs ordinary transfers too, so we talk to it directly and retry instead of
# trusting the scan.  0x67 is the Adafruit breakout's default address.
MCP9600_ADDRESS = 0x67
MCP_TRIES = 10

DISPLAY_ROTATION = 90   # 90 or 270 for landscape; swap if the image is upside down
# Touch calibration.  Set TOUCH_DEBUG = True to show raw -> mapped coordinates
# in the status line, then adjust the flips until taps land where you touch.
TOUCH_DEBUG = False
TOUCH_FLIP_X = False
TOUCH_FLIP_Y = False

DISPLAY_UNITS = "C"          # "C" or "F" (display only; the CSV is always in C)
SAMPLE_INTERVAL_S = 1.0      # seconds between readings (also the log interval)
WINDOW_S = 30 * 60           # rolling graph window
GRAPH_REDRAW_S = 2.0
TIME_RESYNC_OK_S = 6 * 3600  # re-sync interval once we have the time
TIME_RESYNC_FAIL_S = 600     # retry interval while we do not have the time

# settings.toml keys (all optional):
#   CIRCUITPY_WIFI_SSID, CIRCUITPY_WIFI_PASSWORD (leave empty for an open network)
#   TZ_OFFSET_HOURS  e.g. -5 for US Eastern standard time (no automatic DST)
#   NTP_SERVER       default "pool.ntp.org"
TZ_OFFSET_HOURS = os.getenv("TZ_OFFSET_HOURS", 0)
NTP_SERVER = os.getenv("NTP_SERVER", "pool.ntp.org")

SD_MOUNT = "/sd"
NATIVE_W, NATIVE_H = 240, 320  # ILI9341 panel in portrait

# UI geometry for the 320x240 landscape screen
GRAPH_X, GRAPH_Y, GRAPH_W, GRAPH_H = 10, 54, 300, 120
BTN_X, BTN_Y, BTN_W, BTN_H = 10, 200, 300, 36

NAN = float("nan")
C_BG, C_LINE, C_GRID, C_BORDER = 0, 1, 2, 3


# --------------------------------------------------------------------------
# Pure helpers (no hardware access, so they can be unit tested on a PC)
# --------------------------------------------------------------------------
class RollingWindow:
    """Fixed-size ring buffer of float32 samples (NaN = failed reading)."""

    def __init__(self, size):
        self.size = size
        self.buf = array.array("f", [NAN] * size)
        self.head = 0
        self.count = 0

    def add(self, value):
        self.buf[self.head] = value
        self.head = (self.head + 1) % self.size
        if self.count < self.size:
            self.count += 1

    def columns(self, width):
        """Map the window onto `width` pixel columns, newest at the right edge.

        Returns (columns, lo, hi); empty columns are None.
        """
        cols = [None] * width
        lo = hi = None
        n, size, buf = self.count, self.size, self.buf
        start = (self.head - n) % size
        for k in range(n):
            v = buf[(start + k) % size]
            if v != v:  # NaN
                continue
            cols[width - 1 - ((n - 1 - k) * width) // size] = v
            if lo is None or v < lo:
                lo = v
            if hi is None or v > hi:
                hi = v
        return cols, lo, hi


def map_touch(rx, ry, rotation, flip_x, flip_y, width, height):
    """Convert raw FT6206 portrait coordinates to screen coordinates."""
    if rotation == 90:
        x, y = ry, NATIVE_W - 1 - rx
    elif rotation == 270:
        x, y = NATIVE_H - 1 - ry, rx
    elif rotation == 180:
        x, y = NATIVE_W - 1 - rx, NATIVE_H - 1 - ry
    else:
        x, y = rx, ry
    if flip_x:
        x = width - 1 - x
    if flip_y:
        y = height - 1 - y
    return x, y


def to_display_units(celsius):
    return celsius * 9 / 5 + 32 if DISPLAY_UNITS == "F" else celsius


def time_string(with_date=False):
    t = time.localtime()
    if with_date:
        return "%04d-%02d-%02d %02d:%02d:%02d" % tuple(t[:6])
    return "%02d:%02d:%02d" % (t[3], t[4], t[5])


# --------------------------------------------------------------------------
# SD card logging
# --------------------------------------------------------------------------
class SDLogger:
    def __init__(self, spi, cs_pin):
        self.spi = spi
        self.cs = digitalio.DigitalInOut(cs_pin)
        self.mounted = False
        self.file = None
        self.path = None
        self.rows = 0
        self.t0 = 0.0

    def mount(self):
        if self.mounted:
            return True
        try:
            try:
                storage.umount(SD_MOUNT)
            except (OSError, ValueError):
                pass
            card = adafruit_sdcard.SDCard(self.spi, self.cs)
            storage.mount(storage.VfsFat(card), SD_MOUNT)
            self.mounted = True
        except (OSError, ValueError, RuntimeError):
            self.mounted = False
        return self.mounted

    def _new_path(self, clock_ok):
        if clock_ok:
            t = time.localtime()
            return "%s/log_%04d%02d%02d_%02d%02d%02d.csv" % ((SD_MOUNT,) + tuple(t[:6]))
        highest = 0
        for name in os.listdir(SD_MOUNT):
            if name.startswith("log_") and name.endswith(".csv"):
                digits = name[4:-4]
                if digits.isdigit():
                    highest = max(highest, int(digits))
        return "%s/log_%04d.csv" % (SD_MOUNT, highest + 1)

    def start(self, clock_ok):
        self.path = self._new_path(clock_ok)
        self.file = open(self.path, "w")
        self.file.write("timestamp,elapsed_s,thermocouple_C,ambient_C\n")
        self.file.flush()
        self.rows = 0
        self.t0 = time.monotonic()
        return self.path

    def write(self, clock_ok, hot, cold):
        stamp = time_string(True) if clock_ok else ""
        hot_s = "" if hot != hot else "%.4f" % hot
        cold_s = "" if cold != cold else "%.4f" % cold
        self.file.write(
            "%s,%.1f,%s,%s\n" % (stamp, time.monotonic() - self.t0, hot_s, cold_s)
        )
        self.file.flush()  # flush every row so pulling the card loses at most one
        self.rows += 1

    def stop(self):
        if self.file:
            try:
                self.file.close()
            except OSError:
                pass
        self.file = None

    @property
    def logging(self):
        return self.file is not None

    def card_lost(self):
        self.stop()
        self.mounted = False


# --------------------------------------------------------------------------
# Time over WiFi
# --------------------------------------------------------------------------
def sync_time():
    """Connect to WiFi and set the RTC from NTP.  Returns True on success."""
    ssid = os.getenv("CIRCUITPY_WIFI_SSID")
    if not ssid:
        return False
    try:
        if not wifi.radio.connected:
            password = os.getenv("CIRCUITPY_WIFI_PASSWORD")
            if password:
                wifi.radio.connect(ssid, password)
            else:  # open network
                wifi.radio.connect(ssid)
        pool = socketpool.SocketPool(wifi.radio)
        ntp = adafruit_ntp.NTP(
            pool, server=NTP_SERVER, tz_offset=TZ_OFFSET_HOURS, socket_timeout=5
        )
        rtc.RTC().datetime = ntp.datetime
        return time.localtime().tm_year >= 2024
    except Exception as err:  # WiFi/NTP failures are expected; never crash on them
        print("time sync failed:", repr(err))
        return False


# --------------------------------------------------------------------------
# Hardware setup
# --------------------------------------------------------------------------
_mcp_power = None


def power_cycle_mcp():
    """Cycle the MCP9600's supply if it is wired to MCP_POWER_PIN."""
    global _mcp_power
    if MCP_POWER_PIN is None:
        return
    if _mcp_power is None:
        _mcp_power = digitalio.DigitalInOut(MCP_POWER_PIN)
        _mcp_power.direction = digitalio.Direction.OUTPUT
    _mcp_power.value = False
    time.sleep(0.2)
    _mcp_power.value = True
    time.sleep(0.3)


def clear_bus(scl_pin, sda_pin):
    """Standard I2C bus clear: 9 clocks then a STOP, to free a half-finished transfer."""
    scl = digitalio.DigitalInOut(scl_pin)
    sda = digitalio.DigitalInOut(sda_pin)
    try:
        scl.switch_to_output(True)
        sda.switch_to_input()
        for _ in range(9):
            scl.value = False
            time.sleep(0.00002)
            scl.value = True
            time.sleep(0.00002)
        sda.switch_to_output(False)
        time.sleep(0.00002)
        sda.value = True
        time.sleep(0.00002)
    finally:
        scl.deinit()
        sda.deinit()


def i2c_pin_pairs():
    """(SCL, SDA) pairs to search: the STEMMA QT port first, then the header pads."""
    pairs = []
    for scl_name, sda_name in (("SCL1", "SDA1"), ("SCL", "SDA")):
        if hasattr(board, scl_name) and hasattr(board, sda_name):
            pairs.append((getattr(board, scl_name), getattr(board, sda_name)))
    return pairs


def close_buses(buses):
    for bus in buses:
        try:
            bus.deinit()
        except Exception:
            pass
    del buses[:]


def open_mcp9600(i2c, candidates):
    """Try each address several times.  Returns (MCP9600 or None, last error text)."""
    why = "no reply"
    for addr in candidates:
        for _ in range(MCP_TRIES):
            try:
                return adafruit_mcp9600.MCP9600(i2c, address=addr), ""  # K type default
            except OSError as err:  # NAK / I/O error: the chip sometimes needs a retry
                why = "0x%02X %r" % (addr, err)
                time.sleep(0.01)
            except (RuntimeError, ValueError) as err:  # answered, but not an MCP9600
                why = "0x%02X %r" % (addr, err)
                break
    print("MCP9600 init failed:", why)
    return None, why


def read_temperatures(mcp):
    """Hot and cold junction in C; retries because the chip occasionally NAKs."""
    for _ in range(3):
        try:
            return mcp.temperature, mcp.ambient_temperature
        except OSError:
            time.sleep(0.01)
    return NAN, NAN


def connect_sensors(pin_pairs, buses):
    """One attempt to find the MCP9600 and the touch controller.

    `buses` is filled with the open I2C buses (the caller closes them before the
    next attempt).  Returns (mcp or None, touch or None, message).
    """
    mcp = touch = None
    message = "MCP9600 not found - check wiring"
    for scl, sda in pin_pairs:
        try:
            clear_bus(scl, sda)
            i2c = busio.I2C(scl, sda, frequency=I2C_FREQUENCY)
        except (ValueError, RuntimeError) as err:
            print("I2C open failed:", repr(err))
            continue
        buses.append(i2c)
        while not i2c.try_lock():
            pass
        try:
            found = i2c.scan()
        finally:
            i2c.unlock()
        print("I2C scan", scl, sda, [hex(a) for a in found])
        if mcp is None:
            candidates = [MCP9600_ADDRESS] + [
                a for a in found if 0x60 <= a <= 0x67 and a != MCP9600_ADDRESS]
            mcp, why = open_mcp9600(i2c, candidates)
            if mcp is None:
                message = "MCP9600 not answering: " + why
        if touch is None and 0x38 in found:
            try:
                touch = Adafruit_FocalTouch(i2c, debug=False)
            except (ValueError, RuntimeError, OSError) as err:
                print("touch init failed:", repr(err))
    return mcp, touch, message


class UI:
    def __init__(self, display):
        self.display = display
        w, h = display.width, display.height
        root = displayio.Group()
        font = terminalio.FONT

        self.status = label.Label(font, text="starting...", color=0xAAAAAA,
                                  anchor_point=(0, 0), anchored_position=(4, 2))
        self.temp = label.Label(font, text="--.-- C", color=0xFFFFFF, scale=4,
                                anchor_point=(0, 0), anchored_position=(4, 14))
        self.stats = label.Label(font, text="", color=0xAAAAAA, line_spacing=1.3,
                                 anchor_point=(0, 0), anchored_position=(236, 16))

        self.graph_pal = displayio.Palette(4)
        self.graph_pal[C_BG] = 0x000000
        self.graph_pal[C_LINE] = 0xFFC800
        self.graph_pal[C_GRID] = 0x303030
        self.graph_pal[C_BORDER] = 0x707070
        self.bmp = displayio.Bitmap(GRAPH_W, GRAPH_H, 4)
        graph = displayio.TileGrid(self.bmp, pixel_shader=self.graph_pal,
                                   x=GRAPH_X, y=GRAPH_Y)
        self.y_hi = label.Label(font, text="", color=0x909090,
                                anchor_point=(0, 0), anchored_position=(GRAPH_X + 3, GRAPH_Y + 2))
        self.y_lo = label.Label(font, text="", color=0x909090,
                                anchor_point=(0, 1),
                                anchored_position=(GRAPH_X + 3, GRAPH_Y + GRAPH_H - 2))
        axis_y = GRAPH_Y + GRAPH_H + 3
        self.x_left = label.Label(font, text="-30 min", color=0x909090,
                                  anchor_point=(0, 0), anchored_position=(GRAPH_X, axis_y))
        self.x_mid = label.Label(font, text="-15", color=0x909090,
                                 anchor_point=(0.5, 0),
                                 anchored_position=(GRAPH_X + GRAPH_W // 2, axis_y))
        self.x_right = label.Label(font, text="now", color=0x909090,
                                   anchor_point=(1, 0),
                                   anchored_position=(GRAPH_X + GRAPH_W, axis_y))
        self.info = label.Label(font, text="", color=0xFFFFFF,
                                anchor_point=(0, 0), anchored_position=(GRAPH_X, axis_y + 12))

        self.btn_pal = displayio.Palette(1)
        self.btn_pal[0] = 0x00A000
        button = vectorio.Rectangle(pixel_shader=self.btn_pal, width=BTN_W,
                                    height=BTN_H, x=BTN_X, y=BTN_Y)
        self.btn_label = label.Label(font, text="START LOGGING", color=0xFFFFFF, scale=2,
                                     anchor_point=(0.5, 0.5),
                                     anchored_position=(BTN_X + BTN_W // 2, BTN_Y + BTN_H // 2))

        for item in (graph, self.y_hi, self.y_lo, self.x_left, self.x_mid, self.x_right,
                     self.status, self.temp, self.stats, self.info, button, self.btn_label):
            root.append(item)
        display.root_group = root
        self.width, self.height = w, h

    def refresh(self):
        self.display.refresh()

    def set_button(self, logging):
        self.btn_pal[0] = 0xC00000 if logging else 0x00A000
        self.btn_label.text = "STOP LOGGING" if logging else "START LOGGING"

    @staticmethod
    def in_button(x, y, margin=6):
        return (BTN_X - margin <= x <= BTN_X + BTN_W + margin
                and BTN_Y - margin <= y <= BTN_Y + BTN_H + margin)

    def draw_graph(self, window):
        bmp = self.bmp
        bmp.fill(C_BG)
        for i in range(5):  # horizontal grid
            y = (GRAPH_H - 1) * i // 4
            for x in range(0, GRAPH_W, 4):
                bmp[x, y] = C_GRID
        step = GRAPH_W * 600 // WINDOW_S  # one vertical line per 10 minutes
        for x in range(GRAPH_W - 1, -1, -step):
            for y in range(0, GRAPH_H, 4):
                bmp[x, y] = C_GRID
        for x in range(GRAPH_W):
            bmp[x, 0] = bmp[x, GRAPH_H - 1] = C_BORDER
        for y in range(GRAPH_H):
            bmp[0, y] = bmp[GRAPH_W - 1, y] = C_BORDER

        cols, lo, hi = window.columns(GRAPH_W)
        if lo is None:
            self.y_hi.text = self.y_lo.text = ""
            return None, None
        if hi - lo < 1.0:  # keep tiny noise from looking like a big swing
            mid = (hi + lo) / 2
            lo, hi = mid - 0.5, mid + 0.5
        pad = (hi - lo) * 0.08
        lo_s, hi_s = lo - pad, hi + pad
        scale = (GRAPH_H - 3) / (hi_s - lo_s)
        prev = None
        for x in range(GRAPH_W):
            v = cols[x]
            if v is None:
                prev = None
                continue
            y = GRAPH_H - 2 - int((v - lo_s) * scale)
            if prev is None:
                bmp[x, y] = C_LINE
            else:
                for yy in range(min(prev, y), max(prev, y) + 1):
                    bmp[x, yy] = C_LINE
            prev = y
        self.y_hi.text = "%.1f" % to_display_units(hi_s)
        self.y_lo.text = "%.1f" % to_display_units(lo_s)
        return lo, hi


def main():
    displayio.release_displays()
    spi = board.SPI()

    # SD card first (see Adafruit's display + SD sharing examples), then display.
    logger = SDLogger(spi, SD_CS_PIN)
    logger.mount()

    bus_kwargs = {"command": TFT_DC_PIN, "chip_select": TFT_CS_PIN}
    if TFT_RST_PIN is not None:
        bus_kwargs["reset"] = TFT_RST_PIN
    display_bus = FourWire(spi, **bus_kwargs)
    disp_kwargs = {"width": NATIVE_W, "height": NATIVE_H, "rotation": DISPLAY_ROTATION}
    if BACKLIGHT_PIN is not None:
        disp_kwargs["backlight_pin"] = BACKLIGHT_PIN
    display = adafruit_ili9341.ILI9341(display_bus, **disp_kwargs)
    display.auto_refresh = False  # we refresh explicitly so SPI use is serialised
    ui = UI(display)

    boot_button = None
    if hasattr(board, "BUTTON"):
        boot_button = digitalio.DigitalInOut(board.BUTTON)
        boot_button.pull = digitalio.Pull.UP

    pin_pairs = i2c_pin_pairs()
    buses = []
    failures = 0
    while True:
        close_buses(buses)  # release the pins before trying again
        power_cycle_mcp()
        mcp, touch, message = connect_sensors(pin_pairs, buses)
        if mcp is not None:
            break
        failures += 1
        ui.status.text = message
        ui.info.text = "Retrying (%d)... if it persists, unplug USB and replug" % failures
        ui.refresh()
        time.sleep(2)
    ui.info.text = ""

    ui.status.text = "Syncing time..."
    ui.refresh()
    clock_ok = sync_time()
    next_time_sync = time.monotonic() + (TIME_RESYNC_OK_S if clock_ok else TIME_RESYNC_FAIL_S)

    window = RollingWindow(int(WINDOW_S / SAMPLE_INTERVAL_S))
    now = time.monotonic()
    next_sample = now
    next_graph = now
    last_toggle = 0.0
    was_pressed = False
    notice = ""
    notice_until = 0.0
    touch_text = ""
    hot = cold = NAN
    stat_lo = stat_hi = None
    dirty = True

    def toggle_logging(at):
        nonlocal notice, notice_until, dirty
        dirty = True
        if logger.logging:
            logger.stop()
            ui.set_button(False)
            return
        if not logger.mount():
            notice, notice_until = "No SD card found", at + 4
            return
        try:
            path = logger.start(clock_ok)
        except OSError:
            logger.card_lost()
            notice, notice_until = "SD card error", at + 4
            return
        print("logging to", path)
        ui.set_button(True)

    while True:
        now = time.monotonic()

        # ---- input: touch button or BOOT button -------------------------
        pressed = False
        if touch is not None:
            try:
                pts = touch.touches
                if pts:
                    rx, ry = pts[0]["x"], pts[0]["y"]
                    x, y = map_touch(rx, ry, DISPLAY_ROTATION, TOUCH_FLIP_X,
                                     TOUCH_FLIP_Y, ui.width, ui.height)
                    if TOUCH_DEBUG:
                        touch_text = " raw %d,%d -> %d,%d" % (rx, ry, x, y)
                        dirty = True
                    pressed = ui.in_button(x, y)
            except (OSError, RuntimeError, KeyError):
                pass
        if boot_button is not None and not boot_button.value:
            pressed = True
        if pressed and not was_pressed and now - last_toggle > 0.4:
            last_toggle = now
            toggle_logging(now)
        was_pressed = pressed

        # ---- sampling ---------------------------------------------------
        if now >= next_sample:
            next_sample += SAMPLE_INTERVAL_S
            if next_sample < now:  # fell far behind (e.g. a slow NTP attempt)
                next_sample = now + SAMPLE_INTERVAL_S
            hot, cold = read_temperatures(mcp)
            window.add(hot)

            if logger.logging:
                try:
                    logger.write(clock_ok, hot, cold)
                except OSError:
                    logger.card_lost()
                    ui.set_button(False)
                    notice, notice_until = "SD write failed - log stopped", now + 6

            if hot != hot:
                ui.temp.text = "-- ERR --"
            else:
                ui.temp.text = "%.2f %s" % (to_display_units(hot), DISPLAY_UNITS)
            dirty = True

        if now >= next_graph:
            next_graph = now + GRAPH_REDRAW_S
            stat_lo, stat_hi = ui.draw_graph(window)
            if stat_lo is None:
                ui.stats.text = ""
            else:
                ui.stats.text = "Max %.1f\nMin %.1f\nAmb %.1f" % (
                    to_display_units(stat_hi), to_display_units(stat_lo),
                    to_display_units(cold) if cold == cold else 0.0)
            dirty = True

        # ---- idle time sync (never while logging, it can block for seconds) --
        if not logger.logging and now >= next_time_sync:
            ui.status.text = "Syncing time..."
            ui.refresh()
            clock_ok = sync_time() or clock_ok
            next_time_sync = time.monotonic() + (
                TIME_RESYNC_OK_S if clock_ok else TIME_RESYNC_FAIL_S)
            next_sample = time.monotonic()
            gc.collect()

        # ---- status text + redraw ---------------------------------------
        if dirty:
            ui.status.text = "%s  SD:%s  %s%s" % (
                time_string() if clock_ok else "--:--:--",
                "OK" if logger.mounted else "NONE",
                "CLK OK" if clock_ok else "NO CLK",
                touch_text,
            )
            if logger.logging:
                ui.info.text = "REC %s  %d rows" % (logger.path.split("/")[-1], logger.rows)
            elif now < notice_until:
                ui.info.text = notice
            else:
                ui.info.text = "Not logging"
            ui.refresh()
            dirty = False

        time.sleep(0.03)


if __name__ == "__main__":
    main()
