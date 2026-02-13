#!/usr/bin/env python3
"""
AeroTrackNow Ground Station Display
====================================
Reads binary telemetry packets from the ground station (via USB serial)
and displays live flight data in the terminal.

Usage:
    python ground_display.py COM3          (Windows — change COM3 to your port)
    python ground_display.py /dev/ttyUSB0  (Linux)
    python ground_display.py /dev/ttyACM0  (Linux — Teensy)

To find your port:
    Windows: Open Device Manager → Ports (COM & LPT)
    Linux:   ls /dev/ttyUSB* /dev/ttyACM*

Install dependency:
    pip install pyserial
"""

import sys
import struct
import time
import serial

# TelemetryPacket format — must match flight/test firmware
# Total size: 48 bytes (check with struct.calcsize)
PACKET_FORMAT = '<'  # little-endian
PACKET_FORMAT += 'B'   # msgType (uint8)
PACKET_FORMAT += 'I'   # time_ms (uint32)
PACKET_FORMAT += 'i'   # lat_e7 (int32)
PACKET_FORMAT += 'i'   # lon_e7 (int32)
PACKET_FORMAT += 'h'   # height_agl_dm (int16)
PACKET_FORMAT += 'H'   # pressure_hPa_x10 (uint16)
PACKET_FORMAT += 'h'   # temp_c_x10 (int16)
PACKET_FORMAT += 'H'   # ground_speed_cms (uint16)
PACKET_FORMAT += 'h'   # servo_left_x1000 (int16)
PACKET_FORMAT += 'h'   # servo_right_x1000 (int16)
PACKET_FORMAT += 'i'   # pred_lat_e7 (int32)
PACKET_FORMAT += 'i'   # pred_lon_e7 (int32)
PACKET_FORMAT += 'h'   # wind_north_cms (int16)
PACKET_FORMAT += 'h'   # wind_east_cms (int16)
PACKET_FORMAT += 'h'   # heading_deg_x10 (int16)
PACKET_FORMAT += 'H'   # heading_confidence_x1000 (uint16)
PACKET_FORMAT += 'H'   # wind_rejects / test_type (uint16)
PACKET_FORMAT += 'H'   # wind_layer_rejects / test_phase (uint16)
PACKET_FORMAT += 'B'   # mission_state (uint8)
PACKET_FORMAT += 'H'   # crc16 (uint16)

PACKET_SIZE = struct.calcsize(PACKET_FORMAT)
MSG_TELEMETRY = 0x03

# Test firmware states
TEST_STATE_NAMES = {0: "WAITING", 1: "DESCENDING", 2: "LANDED"}
# Flight firmware states (v4.0)
FLIGHT_STATE_NAMES = {
    0: "BOOT", 1: "WAIT_DROP", 2: "WAIT_STABLE", 3: "GUIDED",
    4: "FINAL_APP", 5: "TERM_HOME", 6: "FLARE", 7: "TERMINAL", 8: "LANDED"
}
TEST_NAMES = {0: "FREE_FLIGHT", 1: "SWEEP_UP", 2: "SWEEP_DOWN", 3: "TURN_RATE"}
FIX_NAMES = {0: "No fix", 1: "Dead reck", 2: "2D", 3: "3D", 4: "3D+DGNSS", 5: "RTK Fixed"}


def crc16_ccitt(data):
    """CRC16-CCITT matching the firmware implementation."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def decode_packet(raw):
    """Decode a raw telemetry packet. Returns dict or None if invalid."""
    if len(raw) != PACKET_SIZE:
        return None

    fields = struct.unpack(PACKET_FORMAT, raw)

    if fields[0] != MSG_TELEMETRY:
        return None

    # Verify CRC (CRC is over all bytes except the last 2)
    computed_crc = crc16_ccitt(raw[:-2])
    received_crc = fields[-1]
    if computed_crc != received_crc:
        return None

    mission_state = fields[18]
    # Detect firmware type: flight firmware has states 0-8, test firmware 0-2
    is_flight = mission_state > 2

    pkt = {
        'time_ms':    fields[1],
        'lat':        fields[2] / 1e7,
        'lon':        fields[3] / 1e7,
        'height_dm':  fields[4],
        'press_hPa':  fields[5] / 10.0,
        'temp_C':     fields[6] / 10.0,
        'speed_mps':  fields[7] / 100.0,
        'servo_L':    fields[8] / 1000.0,
        'servo_R':    fields[9] / 1000.0,
        'heading_deg': fields[14] / 10.0,
        'heading_conf': fields[15] / 1000.0,
        'state':      mission_state,
        'is_flight':  is_flight,
    }
    if is_flight:
        pkt['wind_n']     = fields[12] / 100.0
        pkt['wind_e']     = fields[13] / 100.0
        pkt['wind_rejects'] = fields[16]
        pkt['wind_layer_rejects'] = fields[17]
    else:
        pkt['gnss_fix']   = fields[12]
        pkt['gnss_hacc']  = fields[13]
        pkt['test_type']  = fields[16]
        pkt['test_phase'] = fields[17]
    return pkt


def display_packet(pkt, packet_count, error_count):
    """Print a formatted display of the telemetry data."""
    # Clear screen (works on most terminals)
    print("\033[2J\033[H", end="")

    height_m = pkt['height_dm'] / 10.0

    print("=" * 55)
    print("   AeroTrackNow Ground Station — LIVE TELEMETRY")
    print("=" * 55)

    if pkt.get('is_flight', False):
        # Flight firmware display
        state_name = FLIGHT_STATE_NAMES.get(pkt['state'], f"STATE_{pkt['state']}")
        import math
        wind_speed = (pkt.get('wind_n', 0)**2 + pkt.get('wind_e', 0)**2)**0.5
        print(f"  State: {state_name:15s}  Time: {pkt['time_ms']/1000:.0f} s")
        print("-" * 55)
        print(f"  GNSS:  {pkt['lat']:.7f}°N  {pkt['lon']:.7f}°E")
        print(f"  Alt:   {height_m:8.1f} m AGL")
        print(f"  Speed: {pkt['speed_mps']:8.2f} m/s")
        print("-" * 55)
        print(f"  Baro:  {pkt['press_hPa']:8.1f} hPa    Temp: {pkt['temp_C']:.1f}°C")
        print(f"  Heading: {pkt['heading_deg']:6.1f}°  (conf: {pkt['heading_conf']:.2f})")
        wind_dir = math.degrees(math.atan2(pkt.get('wind_e', 0), pkt.get('wind_n', 0))) % 360
        print(f"  Wind:  {wind_speed:.1f} m/s from {wind_dir:.0f}°")
        print("-" * 55)
        print(f"  Servo L: {pkt['servo_L']:+.3f}    Servo R: {pkt['servo_R']:+.3f}")
        print("-" * 55)
        print(f"  Packets: {packet_count}    Errors: {error_count}")
        print("=" * 55)
        if height_m < 5 and 3 <= pkt['state'] <= 6:
            print("  *** LOW ALTITUDE ***")
        if wind_speed > 8:
            print("  *** HIGH WIND — guidance may abort ***")
    else:
        # Test firmware display
        state_name = TEST_STATE_NAMES.get(pkt['state'], f"UNKNOWN({pkt['state']})")
        test_name = TEST_NAMES.get(pkt.get('test_type', 0), f"TYPE_{pkt.get('test_type', 0)}")
        fix_name = FIX_NAMES.get(pkt.get('gnss_fix', 0), f"FIX_{pkt.get('gnss_fix', 0)}")
        if pkt.get('gnss_fix', 0) == 5:
            print(f"  >>> RTK FIXED <<<   hAcc: {pkt.get('gnss_hacc', '?')} mm")
        elif pkt.get('gnss_fix', 0) == 4:
            print(f"  >>> RTK FLOAT <<<   hAcc: {pkt.get('gnss_hacc', '?')} mm")
        else:
            print(f"  GNSS: {fix_name}        hAcc: {pkt.get('gnss_hacc', '?')} mm")
        print("-" * 55)
        print(f"  State: {state_name:12s}  Test: {test_name}")
        print(f"  Phase: {pkt.get('test_phase', '?'):>3}           Time: {pkt['time_ms']/1000:.0f} s")
        print("-" * 55)
        print(f"  GNSS:  {pkt['lat']:.6f}°N  {pkt['lon']:.6f}°E")
        print(f"  Alt:   {height_m:8.1f} m AGL")
        print(f"  Speed: {pkt['speed_mps']:8.2f} m/s")
        print("-" * 55)
        print(f"  Baro:  {pkt['press_hPa']:8.1f} hPa    Temp: {pkt['temp_C']:.1f}°C")
        print(f"  Heading: {pkt['heading_deg']:6.1f}°  (conf: {pkt['heading_conf']:.2f})")
        print("-" * 55)
        print(f"  Servo L: {pkt['servo_L']:+.3f}    Servo R: {pkt['servo_R']:+.3f}")
        print("-" * 55)
        print(f"  Packets: {packet_count}    Errors: {error_count}")
        print("=" * 55)
        if height_m < 5 and state_name == "DESCENDING":
            print("  *** LOW ALTITUDE ***")

    if pkt['speed_mps'] > 15:
        print("  *** HIGH SPEED — check data ***")


def main():
    if len(sys.argv) < 2:
        print("Usage: python ground_display.py <serial_port>")
        print("Example: python ground_display.py COM3")
        print("Example: python ground_display.py /dev/ttyACM0")
        sys.exit(1)

    port = sys.argv[1]
    baud = 115200

    print(f"Connecting to {port} at {baud} baud...")

    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"ERROR: Cannot open {port}: {e}")
        sys.exit(1)

    print(f"Connected! Waiting for telemetry packets ({PACKET_SIZE} bytes each)...")
    print("Press Ctrl+C to quit.\n")

    buffer = bytearray()
    packet_count = 0
    error_count = 0

    try:
        while True:
            # Read available bytes
            data = ser.read(256)
            if data:
                buffer.extend(data)

            # Try to find and decode a packet
            while len(buffer) >= PACKET_SIZE:
                # Look for MSG_TELEMETRY byte
                try:
                    idx = buffer.index(MSG_TELEMETRY)
                except ValueError:
                    buffer.clear()
                    break

                # Discard bytes before the marker
                if idx > 0:
                    buffer = buffer[idx:]

                # Need at least PACKET_SIZE bytes from the marker
                if len(buffer) < PACKET_SIZE:
                    break

                # Try to decode
                candidate = bytes(buffer[:PACKET_SIZE])
                pkt = decode_packet(candidate)

                if pkt is not None:
                    packet_count += 1
                    display_packet(pkt, packet_count, error_count)
                    buffer = buffer[PACKET_SIZE:]
                else:
                    # Not a valid packet starting here — skip one byte and retry
                    error_count += 1
                    buffer = buffer[1:]

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n\nGround station stopped.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
