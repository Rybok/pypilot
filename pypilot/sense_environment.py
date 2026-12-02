#!/usr/bin/env python
#
#   Copyright (C) 2026 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

"""Publish Sense HAT (C) cabin air to Signal K.

Reads the LPS22HB barometer at I2C 0x5C and the SHTC3 temperature and
humidity sensor at 0x70. The QMI8658C (0x6A or 0x6B) and AK09918C (0x0C)
stay with the autopilot. The color sensor and ADC have no standard
Signal K weather path, so this program leaves them alone.

Values are Signal K SI units: pressure in pascals, temperature in
kelvin, relative humidity as a ratio from 0 to 1. The HAT sits on the
Pi, so the paths are environment.inside.*.

Requires I2C enabled. The Signal K connection needs the requests and
websocket-client packages (the signalk extra).
"""

import argparse
import ctypes
import fcntl
import json
import os
import time
from urllib.parse import urlparse

LPS22HB_ADDR = 0x5C
LPS22HB_WHO_AM_I_REG = 0x0F
LPS22HB_WHO_AM_I = 0xB1
LPS22HB_CTRL_REG1 = 0x10
# 1 Hz output, block data update so the three pressure bytes stay coherent.
LPS22HB_CTRL_REG1_1HZ = 0x12
LPS22HB_CTRL_REG2 = 0x11
# Reset value: register address auto-increments across PRESS_OUT.
LPS22HB_CTRL_REG2_AUTOINC = 0x10
LPS22HB_PRESS_OUT = 0x28
LPS22HB_LSB_PER_HPA = 4096.0
LPS22HB_HPA_MIN = 260.0
LPS22HB_HPA_MAX = 1260.0

SHTC3_ADDR = 0x70
SHTC3_WAKE = bytes((0x35, 0x17))
SHTC3_SLEEP = bytes((0xB0, 0x98))
SHTC3_ID_CMD = bytes((0xEF, 0xC8))
# Normal mode, temperature first, clock stretching off. A later plain
# read returns the sample; the bus is free during the conversion.
SHTC3_MEASURE = bytes((0x78, 0x66))
SHTC3_ID_MASK = 0x083F
SHTC3_ID = 0x0807
SHTC3_WAKE_WAIT = 0.001
SHTC3_MEASURE_WAIT = 0.020

PATH_PRESSURE = "environment.inside.pressure"
PATH_TEMPERATURE = "environment.inside.temperature"
PATH_HUMIDITY = "environment.inside.relativeHumidity"

SOURCE = "sense-hat"
CLIENT_ID = "pypilot-sense"
TOKEN_PATH = os.path.expanduser("~/.pypilot/signalk-sense-token")
HTTP_TIMEOUT = 5
OPEN_SERVER = "none"

I2C_RDWR = 0x0707
I2C_M_RD = 0x0001

# IMU addresses owned by pypilot.sense_hat. This program must not use them.
IMU_ADDRS = frozenset((0x6A, 0x6B, 0x0C))


class I2CMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.POINTER(ctypes.c_uint8)),
    ]


class I2CRdwr(ctypes.Structure):
    _fields_ = [
        ("msgs", ctypes.POINTER(I2CMsg)),
        ("nmsgs", ctypes.c_uint32),
    ]


def i2c_transfer(fd, addr, write, read_len):
    """One Linux i2c-dev transaction. A write plus a read is a repeated start."""
    msgs = []
    keepalive = []
    if write:
        buf = (ctypes.c_uint8 * len(write)).from_buffer_copy(bytes(write))
        keepalive.append(buf)
        msgs.append(I2CMsg(addr, 0, len(write), ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8))))
    rbuf = None
    if read_len:
        rbuf = (ctypes.c_uint8 * read_len)()
        keepalive.append(rbuf)
        msgs.append(I2CMsg(addr, I2C_M_RD, read_len, ctypes.cast(rbuf, ctypes.POINTER(ctypes.c_uint8))))
    if not msgs:
        raise ValueError("empty i2c transfer")
    array = (I2CMsg * len(msgs))(*msgs)
    payload = I2CRdwr(array, len(msgs))
    fcntl.ioctl(fd, I2C_RDWR, payload)
    if rbuf is None:
        return b""
    return bytes(rbuf)


class LinuxI2C:
    """Open /dev/i2c-N. Several processes may open the same bus."""

    def __init__(self, number):
        self.number = number
        self.fd = os.open(f"/dev/i2c-{number}", os.O_RDWR)

    def transaction(self, addr, write, read_len):
        return i2c_transfer(self.fd, addr, write, read_len)

    def close(self):
        fd = getattr(self, "fd", None)
        if fd is None:
            return
        self.fd = None
        try:
            os.close(fd)
        except OSError:
            pass


def crc8(data):
    """Sensirion CRC-8, polynomial 0x31, initial value 0xFF."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x31) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def decode_lps22hb_pressure(block):
    """Return pascals from three PRESS_OUT bytes, or None when out of range."""
    if block is None or len(block) < 3:
        return None
    raw = block[0] | (block[1] << 8) | (block[2] << 16)
    if raw & 0x800000:
        raw -= 0x1000000
    hpa = raw / LPS22HB_LSB_PER_HPA
    if hpa < LPS22HB_HPA_MIN or hpa > LPS22HB_HPA_MAX:
        return None
    return hpa * 100.0


def decode_shtc3(block):
    """Return (kelvin, humidity ratio) or None when a CRC fails."""
    if block is None or len(block) < 6:
        return None
    if crc8(block[0:2]) != block[2] or crc8(block[3:5]) != block[5]:
        return None
    raw_t = (block[0] << 8) | block[1]
    raw_rh = (block[3] << 8) | block[4]
    celsius = -45.0 + 175.0 * raw_t / 65536.0
    ratio = raw_rh / 65536.0
    if ratio < -0.01 or ratio > 1.05:
        return None
    ratio = min(1.0, max(0.0, ratio))
    return celsius + 273.15, ratio


def shtc3_id_ok(block):
    if block is None or len(block) < 3 or crc8(block[:2]) != block[2]:
        return False
    ident = (block[0] << 8) | block[1]
    return (ident & SHTC3_ID_MASK) == SHTC3_ID


def environment_delta(pressure_pa, temperature_k, humidity, source=SOURCE):
    """Signal K delta. Missing samples are left out of the update."""
    values = []
    if pressure_pa is not None:
        values.append({"path": PATH_PRESSURE, "value": pressure_pa})
    if temperature_k is not None:
        values.append({"path": PATH_TEMPERATURE, "value": temperature_k})
    if humidity is not None:
        values.append({"path": PATH_HUMIDITY, "value": humidity})
    if not values:
        return None
    return {"updates": [{"$source": source, "values": values}]}


class SenseEnvironment:
    """LPS22HB and SHTC3 on one bus. IMU addresses are never addressed."""

    def __init__(self, bus):
        self.bus = bus
        self.has_pressure = False
        self.has_humidity = False

    def probe(self):
        self.has_pressure = self._probe_pressure()
        self.has_humidity = self._probe_humidity()
        return self.has_pressure or self.has_humidity

    def _probe_pressure(self):
        try:
            who = self.bus.transaction(LPS22HB_ADDR, bytes([LPS22HB_WHO_AM_I_REG]), 1)
            if not who or who[0] != LPS22HB_WHO_AM_I:
                return False
            self.bus.transaction(LPS22HB_ADDR, bytes([LPS22HB_CTRL_REG2, LPS22HB_CTRL_REG2_AUTOINC]), 0)
            self.bus.transaction(LPS22HB_ADDR, bytes([LPS22HB_CTRL_REG1, LPS22HB_CTRL_REG1_1HZ]), 0)
        except OSError:
            return False
        return True

    def _probe_humidity(self):
        try:
            self.bus.transaction(SHTC3_ADDR, SHTC3_WAKE, 0)
            time.sleep(SHTC3_WAKE_WAIT)
            ident = self.bus.transaction(SHTC3_ADDR, SHTC3_ID_CMD, 3)
            ok = shtc3_id_ok(ident)
            self.bus.transaction(SHTC3_ADDR, SHTC3_SLEEP, 0)
        except OSError:
            return False
        return ok

    def read(self):
        pressure = temperature = humidity = None
        if self.has_pressure:
            try:
                block = self.bus.transaction(LPS22HB_ADDR, bytes([LPS22HB_PRESS_OUT]), 3)
                pressure = decode_lps22hb_pressure(block)
            except OSError as exc:
                print("LPS22HB read failed", exc)
        if self.has_humidity:
            try:
                temperature, humidity = self._read_shtc3()
            except OSError as exc:
                print("SHTC3 read failed", exc)
        return pressure, temperature, humidity

    def _read_shtc3(self):
        self.bus.transaction(SHTC3_ADDR, SHTC3_WAKE, 0)
        time.sleep(SHTC3_WAKE_WAIT)
        try:
            self.bus.transaction(SHTC3_ADDR, SHTC3_MEASURE, 0)
            time.sleep(SHTC3_MEASURE_WAIT)
            block = self.bus.transaction(SHTC3_ADDR, None, 6)
        finally:
            try:
                self.bus.transaction(SHTC3_ADDR, SHTC3_SLEEP, 0)
            except OSError:
                pass
        decoded = decode_shtc3(block)
        if not decoded:
            return None, None
        return decoded

    def close(self):
        close = getattr(self.bus, "close", None)
        if close:
            close()


def open_sensors(bus_number=None):
    """Open bus 1, then bus 0, matching the IMU probe. None when neither chip answers."""
    numbers = (bus_number,) if bus_number is not None else (1, 0)
    for number in numbers:
        try:
            bus = LinuxI2C(number)
        except OSError:
            continue
        sensor = SenseEnvironment(bus)
        try:
            found = sensor.probe()
        except Exception:
            sensor.close()
            continue
        if found:
            chips = []
            if sensor.has_pressure:
                chips.append("LPS22HB")
            if sensor.has_humidity:
                chips.append("SHTC3")
            print(f"Sense HAT environment sensors on i2c-{number}: {', '.join(chips)}")
            return sensor
        sensor.close()
    return None


def http_base_from_host(host):
    host = host.strip().rstrip("/")
    if "://" in host:
        return host
    if host.startswith("["):
        return "http://" + host
    if ":" in host:
        return "http://" + host
    return f"http://{host}:3000"


def signalk_urls(payload):
    """Return (websocket url, http base) from a /signalk discovery document."""
    ws = payload["endpoints"]["v1"]["signalk-ws"]
    parsed = urlparse(ws)
    scheme = "https" if parsed.scheme == "wss" else "http"
    return ws + "?subscribe=none", scheme + "://" + parsed.netloc


def join_href(base, href):
    if href.startswith("http://") or href.startswith("https://"):
        return href
    return base.rstrip("/") + "/" + href.lstrip("/")


def interpret_access_post(status, body):
    """Return 'open', a poll URL, or None."""
    if status == 404:
        return OPEN_SERVER
    if status in (202, 400) and isinstance(body, dict) and body.get("href"):
        return body["href"]
    return None


def interpret_access_poll(body):
    """Return a token, 'pending', or 'denied'."""
    if not isinstance(body, dict) or body.get("state") != "COMPLETED":
        return "pending"
    access = body.get("accessRequest") or {}
    if access.get("permission") == "APPROVED" and access.get("token"):
        return access["token"]
    return "denied"


def load_token(path=TOKEN_PATH):
    try:
        token = open(path).read().strip()
    except OSError:
        return None
    return token or None


def store_token(token, path=TOKEN_PATH):
    directory = os.path.dirname(path)
    os.makedirs(directory, mode=0o700, exist_ok=True)
    fd = os.open(path, os.O_CREAT | os.O_WRONLY | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as handle:
        handle.write(token)


def drop_token(path=TOKEN_PATH):
    try:
        os.unlink(path)
    except OSError:
        pass


class SignalKClient:
    """One websocket publisher. Uses its own token file, not the autopilot's."""

    def __init__(self, host, verify=True, source=SOURCE, token_path=TOKEN_PATH):
        self.host = host
        self.verify = verify
        self.source = source
        self.token_path = token_path
        self.token = load_token(token_path)
        self.http_base = None
        self.ws_url = None
        self.access_url = None
        self.ws = None
        self._denied_until = 0

    def close(self):
        ws = self.ws
        self.ws = None
        if ws:
            try:
                ws.close()
            except Exception:
                pass

    def publish(self, pressure_pa, temperature_k, humidity):
        delta = environment_delta(pressure_pa, temperature_k, humidity, self.source)
        if delta is None or not self._ready():
            return False
        try:
            self.ws.send(json.dumps(delta) + "\n")
        except Exception as exc:
            print("signalk send failed", exc)
            self.close()
            return False
        return True

    def _ready(self):
        if self.ws:
            return True
        try:
            if not self.ws_url and not self._discover():
                return False
            if not self.token and not self._obtain_token():
                return False
            return self._connect()
        except Exception as exc:
            print("signalk connection failed", exc)
            return False

    def _discover(self):
        requests = _requests(self.verify)
        if requests is None:
            return False
        base = http_base_from_host(self.host)
        try:
            response = requests.get(base + "/signalk", timeout=HTTP_TIMEOUT, verify=self.verify)
            response.raise_for_status()
            self.ws_url, self.http_base = signalk_urls(response.json())
        except Exception as exc:
            print("signalk discovery failed", base, exc)
            return False
        print("signalk found", self.ws_url)
        return True

    def _obtain_token(self):
        if self.token:
            return True
        if time.monotonic() < self._denied_until:
            return False
        requests = _requests(self.verify)
        if requests is None:
            return False
        if self.access_url:
            return self._poll_access(requests)
        try:
            response = requests.post(
                self.http_base + "/signalk/v1/access/requests",
                json={
                    "clientId": CLIENT_ID,
                    "description": "pypilot sense hat",
                    "permissions": "readwrite",
                },
                timeout=HTTP_TIMEOUT,
                verify=self.verify,
            )
        except Exception as exc:
            print("signalk access request failed", exc)
            return False
        try:
            body = response.json()
        except Exception:
            body = None
        result = interpret_access_post(response.status_code, body)
        if result == OPEN_SERVER:
            print("signalk security is off, connecting without a token")
            self.token = OPEN_SERVER
            return True
        if isinstance(result, str):
            self.access_url = join_href(self.http_base, result)
            print("signalk approve this client in the server admin:", self.access_url)
            return False
        print("signalk access request rejected", response.status_code)
        return False

    def _poll_access(self, requests):
        try:
            response = requests.get(self.access_url, timeout=HTTP_TIMEOUT, verify=self.verify)
            result = interpret_access_poll(response.json())
        except Exception as exc:
            print("signalk access poll failed", exc)
            return False
        if result == "pending":
            return False
        self.access_url = None
        if result == "denied":
            print("signalk access denied")
            self._denied_until = time.monotonic() + 60
            return False
        self.token = result
        try:
            store_token(result, self.token_path)
        except OSError as exc:
            print("signalk could not store token", self.token_path, exc)
        print("signalk received token")
        return True

    def _connect(self):
        try:
            import websocket
        except ImportError:
            print("signalk needs websocket-client (pip install websocket-client, or the signalk extra)")
            return False
        kwargs = {"timeout": HTTP_TIMEOUT}
        if self.token and self.token != OPEN_SERVER:
            kwargs["header"] = {"Authorization": "JWT " + self.token}
        if self.ws_url.startswith("wss://") and not self.verify:
            import ssl

            kwargs["sslopt"] = {"cert_reqs": ssl.CERT_NONE}
        try:
            self.ws = websocket.create_connection(self.ws_url, **kwargs)
            self.ws.settimeout(HTTP_TIMEOUT)
        except Exception as exc:
            status = getattr(exc, "status_code", None)
            if status in (401, 403):
                print("signalk rejected the token")
                self.token = None
                drop_token(self.token_path)
            else:
                print("signalk failed to connect", exc)
            self.ws = None
            self.ws_url = None
            return False
        return True


def _requests(verify):
    try:
        import requests
    except ImportError:
        print("signalk needs requests (pip install requests, or the signalk extra)")
        return None
    if not verify:
        try:
            from urllib3.exceptions import InsecureRequestWarning

            requests.packages.urllib3.disable_warnings(InsecureRequestWarning)
        except Exception:
            pass
    return requests


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Publish Sense HAT (C) cabin pressure, temperature, and humidity to Signal K"
    )
    parser.add_argument("--host", default="localhost", help="Signal K server (default localhost:3000)")
    parser.add_argument("--period", type=float, default=1.0, help="seconds between samples (default 1)")
    parser.add_argument("--bus", type=int, default=None, help="I2C bus number (default: try 1, then 0)")
    parser.add_argument("--source", default=SOURCE, help="Signal K $source (default sense-hat)")
    parser.add_argument("--insecure", action="store_true", help="skip TLS certificate checks")
    args = parser.parse_args(argv)
    if args.period <= 0:
        parser.error("--period must be greater than 0")
    return args


def run(sensor, client, period):
    while True:
        started = time.monotonic()
        pressure, temperature, humidity = sensor.read()
        client.publish(pressure, temperature, humidity)
        delay = period - (time.monotonic() - started)
        if delay > 0:
            time.sleep(delay)


def main(argv=None):
    args = parse_args(argv)
    sensor = open_sensors(args.bus)
    if sensor is None:
        print("Sense HAT environment sensors not found")
        return 1
    client = SignalKClient(args.host, verify=not args.insecure, source=args.source)
    try:
        run(sensor, client, args.period)
    except KeyboardInterrupt:
        return 0
    finally:
        client.close()
        sensor.close()


if __name__ == "__main__":
    raise SystemExit(main())
