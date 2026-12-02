"""Sense HAT cabin-air readings and the Signal K delta they produce."""

import pytest

from pypilot import sense_environment as env


class FakeBus:
    def __init__(self, responses):
        self.responses = list(responses)
        self.calls = []
        self.closed = False

    def transaction(self, addr, write, read_len):
        self.calls.append((addr, bytes(write) if write else None, read_len))
        if not self.responses:
            raise OSError("no response")
        item = self.responses.pop(0)
        if isinstance(item, Exception):
            raise item
        return item

    def close(self):
        self.closed = True


def shtc3_id_bytes():
    body = bytes((0x08, 0x07))
    return body + bytes((env.crc8(body),))


def shtc3_sample(temp_raw, rh_raw):
    temp = bytes((temp_raw >> 8, temp_raw & 0xFF))
    humid = bytes((rh_raw >> 8, rh_raw & 0xFF))
    return temp + bytes((env.crc8(temp),)) + humid + bytes((env.crc8(humid),))


def pressure_bytes(hpa):
    raw = int(round(hpa * env.LPS22HB_LSB_PER_HPA))
    return bytes((raw & 0xFF, (raw >> 8) & 0xFF, (raw >> 16) & 0xFF))


def test_pressure_converts_hpa_to_pascals():
    assert env.decode_lps22hb_pressure(pressure_bytes(1013.25)) == pytest.approx(101325.0)
    assert env.decode_lps22hb_pressure(pressure_bytes(260.0)) == pytest.approx(26000.0)
    assert env.decode_lps22hb_pressure(pressure_bytes(1260.0)) == pytest.approx(126000.0)


def test_pressure_rejects_out_of_range_and_short_reads():
    assert env.decode_lps22hb_pressure(pressure_bytes(259.0)) is None
    assert env.decode_lps22hb_pressure(pressure_bytes(1261.0)) is None
    assert env.decode_lps22hb_pressure(b"\x00\x00") is None


def test_shtc3_converts_to_kelvin_and_ratio():
    # 0x6666 is one count under 25 C; 0x8000 is 50% relative humidity.
    decoded = env.decode_shtc3(shtc3_sample(0x6666, 0x8000))
    assert decoded[0] == pytest.approx(273.15 + 25, abs=0.01)
    assert decoded[1] == pytest.approx(0.5)


def test_shtc3_rejects_a_bad_crc():
    block = bytearray(shtc3_sample(0x6666, 0x8000))
    block[2] ^= 0xFF
    assert env.decode_shtc3(bytes(block)) is None
    assert env.shtc3_id_ok(b"\x08\x07\x00") is False
    assert env.shtc3_id_ok(shtc3_id_bytes()) is True


def test_delta_uses_inside_paths_and_skips_missing_samples():
    delta = env.environment_delta(101325.0, 293.15, 0.55)
    values = delta["updates"][0]["values"]
    assert delta["updates"][0]["$source"] == "sense-hat"
    assert values == [
        {"path": "environment.inside.pressure", "value": 101325.0},
        {"path": "environment.inside.temperature", "value": 293.15},
        {"path": "environment.inside.relativeHumidity", "value": 0.55},
    ]
    humidity_only = env.environment_delta(None, None, 0.4, source="cabin")
    assert humidity_only["updates"][0]["$source"] == "cabin"
    assert humidity_only["updates"][0]["values"] == [
        {"path": "environment.inside.relativeHumidity", "value": 0.4}
    ]
    assert env.environment_delta(None, None, None) is None


def test_probe_and_read_stay_off_the_imu_addresses():
    bus = FakeBus([
        bytes((env.LPS22HB_WHO_AM_I,)),
        b"",
        b"",
        b"",
        shtc3_id_bytes(),
        b"",
        pressure_bytes(1000.0),
        b"",
        b"",
        shtc3_sample(0x6666, 0x8000),
        b"",
    ])
    sensor = env.SenseEnvironment(bus)
    assert sensor.probe() is True
    pressure, temperature, humidity = sensor.read()
    assert pressure == pytest.approx(100000.0)
    assert temperature == pytest.approx(273.15 + 25, abs=0.01)
    assert humidity == pytest.approx(0.5)

    addrs = {addr for addr, _write, _read in bus.calls}
    assert addrs.isdisjoint(env.IMU_ADDRS)
    assert addrs <= {env.LPS22HB_ADDR, env.SHTC3_ADDR}
    writes = [write for addr, write, _read in bus.calls if addr == env.LPS22HB_ADDR and write]
    assert bytes((env.LPS22HB_CTRL_REG1, env.LPS22HB_CTRL_REG1_1HZ)) in writes
    assert env.SHTC3_MEASURE in [write for _addr, write, _read in bus.calls]


def test_missing_chip_is_skipped():
    bus = FakeBus([OSError("no lps22"), b"", shtc3_id_bytes(), b""])
    sensor = env.SenseEnvironment(bus)
    assert sensor.probe() is True
    assert sensor.has_pressure is False
    assert sensor.has_humidity is True


def test_signalk_discovery_and_access_helpers():
    ws, base = env.signalk_urls(
        {"endpoints": {"v1": {"signalk-ws": "wss://boat.local:3443/signalk/v1/stream"}}}
    )
    assert ws == "wss://boat.local:3443/signalk/v1/stream?subscribe=none"
    assert base == "https://boat.local:3443"
    assert env.http_base_from_host("localhost") == "http://localhost:3000"
    assert env.http_base_from_host("10.0.0.5:3000") == "http://10.0.0.5:3000"
    assert env.join_href(base, "/signalk/v1/access/requests/1") == (
        "https://boat.local:3443/signalk/v1/access/requests/1"
    )
    assert env.interpret_access_post(404, {}) == env.OPEN_SERVER
    assert env.interpret_access_post(202, {"href": "/signalk/v1/access/requests/1"}) == (
        "/signalk/v1/access/requests/1"
    )
    assert env.interpret_access_poll({"state": "PENDING"}) == "pending"
    assert env.interpret_access_poll(
        {"state": "COMPLETED", "accessRequest": {"permission": "APPROVED", "token": "abc"}}
    ) == "abc"
    assert env.interpret_access_poll(
        {"state": "COMPLETED", "accessRequest": {"permission": "DENIED"}}
    ) == "denied"


def test_publish_sends_one_delta_when_the_socket_is_up():
    sent = []

    class Socket:
        def send(self, payload):
            sent.append(payload)

    client = env.SignalKClient("localhost", token_path="/nonexistent/signalk-sense-token")
    client.ws = Socket()
    assert client.publish(101325.0, None, 0.4) is True
    assert '"environment.inside.pressure"' in sent[0]
    assert "environment.inside.temperature" not in sent[0]
    assert client.publish(None, None, None) is False
