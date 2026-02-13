#!/usr/bin/env python3
"""
AeroTrackNow Mission Control — Ground Station for Competition
==============================================================
Combines three functions in one script:
  1. Sends TargetPacket to flight controller (tells it where to land)
  2. Relays RTK corrections from base station GNSS via LoRa
  3. Displays live flight telemetry

Usage:
    python mission_control.py --gs-port <port> --target-lat <lat> --target-lon <lon> --target-alt <alt>

    # With RTK base station:
    python mission_control.py --gs-port /dev/ttyACM0 --base-port /dev/ttyUSB0 \
        --target-lat 52.229770 --target-lon 21.011780 --target-alt 100.0

    # Without RTK (telemetry + target only):
    python mission_control.py --gs-port /dev/ttyACM0 \
        --target-lat 52.229770 --target-lon 21.011780 --target-alt 100.0

Install dependency:
    pip install pyserial
"""

import sys
import struct
import time
import math
import argparse
import serial

# ===================== CONSTANTS =====================
MSG_TARGET    = 0x01
MSG_RTK       = 0x02
MSG_TELEMETRY = 0x03

RTCM3_PREAMBLE = 0xD3
MAX_RTCM_FRAME = 254       # LoRa payload limit
BATCH_INTERVAL_S = 0.25
TARGET_SEND_INTERVAL_S = 5.0   # Re-send target every 5s until confirmed
MIN_TX_GAP_S = 0.2             # 200ms between any LoRa transmissions
BAUD = 115200

# ===================== TELEMETRY PACKET FORMAT =====================
# Must match TelemetryPacket struct in flight.ino (48 bytes)
PACKET_FORMAT = '<BIiihHhHhhiihhhHHHBH'
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

# Flight firmware states (v4.0)
FLIGHT_STATE_NAMES = {
    0: "BOOT", 1: "WAIT_DROP", 2: "WAIT_STABLE", 3: "GUIDED",
    4: "FINAL_APP", 5: "TERM_HOME", 6: "FLARE", 7: "TERMINAL", 8: "LANDED"
}
# Test firmware states (for compatibility)
TEST_STATE_NAMES = {0: "WAITING", 1: "DESCENDING", 2: "LANDED"}

FIX_NAMES = {0: "No fix", 1: "Dead reck", 2: "2D", 3: "3D", 4: "RTK Float", 5: "RTK Fixed"}


# ===================== CRC16-CCITT =====================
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


# ===================== TARGET PACKET =====================
def build_target_packet(lat_deg, lon_deg, alt_m):
    """Build a 15-byte TargetPacket with CRC16.

    Format: <Biii H  (1+4+4+4+2 = 15 bytes)
      [0x01][lat_e7 int32][lon_e7 int32][alt_cm int32][crc16 uint16]
    """
    lat_e7 = int(round(lat_deg * 1e7))
    lon_e7 = int(round(lon_deg * 1e7))
    alt_cm = int(round(alt_m * 100))

    # Pack everything except CRC
    data = struct.pack('<Biii', MSG_TARGET, lat_e7, lon_e7, alt_cm)
    crc = crc16_ccitt(data)
    return data + struct.pack('<H', crc)


# ===================== RTCM3 PARSER =====================
class RTCM3Parser:
    """Parses RTCM3 frames from a raw byte stream."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        """Feed raw bytes, return list of (msg_type, frame_bytes)."""
        self.buffer.extend(data)
        frames = []

        while len(self.buffer) >= 6:
            try:
                idx = self.buffer.index(RTCM3_PREAMBLE)
            except ValueError:
                self.buffer.clear()
                break

            if idx > 0:
                self.buffer = self.buffer[idx:]

            if len(self.buffer) < 3:
                break

            length = ((self.buffer[1] & 0x03) << 8) | self.buffer[2]
            if length > 1023:
                self.buffer = self.buffer[1:]
                continue

            frame_size = length + 6
            if len(self.buffer) < frame_size:
                break

            frame = bytes(self.buffer[:frame_size])
            self.buffer = self.buffer[frame_size:]

            msg_type = 0
            if length >= 2:
                msg_type = (frame[3] << 4) | ((frame[4] >> 4) & 0x0F)

            if frame_size > MAX_RTCM_FRAME:
                continue

            frames.append((msg_type, frame))

        if len(self.buffer) > 4096:
            self.buffer = self.buffer[-1024:]

        return frames


# ===================== TELEMETRY DECODER =====================
def decode_telemetry(raw):
    """Decode a 48-byte telemetry packet. Returns dict or None."""
    if len(raw) != PACKET_SIZE:
        return None
    fields = struct.unpack(PACKET_FORMAT, raw)
    if fields[0] != MSG_TELEMETRY:
        return None
    if crc16_ccitt(raw[:-2]) != fields[-1]:
        return None

    mission_state = fields[18]

    # Detect if this is flight firmware (states 0-8) or test firmware (states 0-2)
    is_flight = mission_state > 2 or (mission_state <= 2 and fields[12] != 0)

    if is_flight:
        # Flight firmware: fields[12]=wind_north_cms, fields[13]=wind_east_cms
        return {
            'time_ms': fields[1], 'lat': fields[2] / 1e7, 'lon': fields[3] / 1e7,
            'height_dm': fields[4], 'press_hPa': fields[5] / 10.0,
            'temp_C': fields[6] / 10.0, 'speed_mps': fields[7] / 100.0,
            'servo_L': fields[8] / 1000.0, 'servo_R': fields[9] / 1000.0,
            'pred_lat': fields[10] / 1e7, 'pred_lon': fields[11] / 1e7,
            'wind_n': fields[12] / 100.0, 'wind_e': fields[13] / 100.0,
            'heading_deg': fields[14] / 10.0, 'heading_conf': fields[15] / 1000.0,
            'wind_rejects': fields[16], 'wind_layer_rejects': fields[17],
            'state': mission_state, 'is_flight': True,
        }
    else:
        # Test firmware: fields[12]=gnss_fix, fields[13]=gnss_hacc_mm
        return {
            'time_ms': fields[1], 'lat': fields[2] / 1e7, 'lon': fields[3] / 1e7,
            'height_dm': fields[4], 'press_hPa': fields[5] / 10.0,
            'temp_C': fields[6] / 10.0, 'speed_mps': fields[7] / 100.0,
            'servo_L': fields[8] / 1000.0, 'servo_R': fields[9] / 1000.0,
            'gnss_fix': fields[12], 'gnss_hacc': fields[13],
            'heading_deg': fields[14] / 10.0, 'heading_conf': fields[15] / 1000.0,
            'test_type': fields[16], 'test_phase': fields[17],
            'state': mission_state, 'is_flight': False,
        }


# ===================== DISPLAY =====================
def display_flight(pkt, stats, target):
    """Display flight firmware telemetry."""
    print("\033[2J\033[H", end="")

    state_name = FLIGHT_STATE_NAMES.get(pkt['state'], f"STATE_{pkt['state']}")
    height_m = pkt['height_dm'] / 10.0
    wind_speed = (pkt['wind_n']**2 + pkt['wind_e']**2)**0.5

    print("=" * 62)
    print("   AeroTrackNow MISSION CONTROL — Competition Flight")
    print("=" * 62)

    # State with color hint
    if pkt['state'] <= 2:
        print(f"  State: {state_name:15s}  (pre-flight)")
    elif pkt['state'] <= 5:
        print(f"  State: {state_name:15s}  (GUIDING)")
    elif pkt['state'] == 6:
        print(f"  State: {state_name:15s}  *** FLARE ***")
    elif pkt['state'] == 8:
        print(f"  State: {state_name:15s}  *** LANDED ***")
    else:
        print(f"  State: {state_name}")

    print(f"  Time:  {pkt['time_ms']/1000:.0f} s")
    print("-" * 62)

    # Position
    print(f"  Position:  {pkt['lat']:.7f}N  {pkt['lon']:.7f}E")
    print(f"  Altitude:  {height_m:8.1f} m AGL")
    print(f"  Speed:     {pkt['speed_mps']:8.2f} m/s")
    print("-" * 62)

    # Target info
    if target:
        dist = distance_m(pkt['lat'], pkt['lon'], target[0], target[1])
        print(f"  Target:    {target[0]:.7f}N  {target[1]:.7f}E  ({target[2]:.0f}m MSL)")
        print(f"  Distance:  {dist:.1f} m to target")
        if pkt.get('pred_lat') is not None and pkt.get('pred_lon') is not None:
            pred_dist = distance_m(pkt['pred_lat'], pkt['pred_lon'], target[0], target[1])
            print(f"  Predicted: {pred_dist:.1f} m landing error")
    print("-" * 62)

    # Wind
    wind_dir = math.degrees(math.atan2(pkt['wind_e'], pkt['wind_n'])) % 360
    print(f"  Wind:      {wind_speed:.1f} m/s from {wind_dir:.0f} deg")
    print(f"  Heading:   {pkt['heading_deg']:6.1f} deg  (conf: {pkt['heading_conf']:.2f})")
    print("-" * 62)

    # Servos
    print(f"  Servo L:   {pkt['servo_L']:+.3f}    Servo R: {pkt['servo_R']:+.3f}")
    print("-" * 62)

    # Stats
    tgt_status = "CONFIRMED" if stats['target_confirmed'] else "SENDING..."
    print(f"  Target:    {tgt_status}")
    print(f"  Telemetry: {stats['pkt_count']} pkts  Errors: {stats['err_count']}")
    if stats['rtcm_bytes'] > 0:
        print(f"  RTCM:      {stats['rtcm_bytes']} bytes  {stats['rtcm_rate']:.1f} fr/s")
    else:
        print(f"  RTCM:      No base station connected")
    print("=" * 62)

    # Warnings
    if height_m < 5 and 3 <= pkt['state'] <= 6:
        print("  *** LOW ALTITUDE ***")
    if pkt['speed_mps'] > 15:
        print("  *** HIGH SPEED ***")
    if wind_speed > 8:
        print("  *** HIGH WIND — guidance may abort ***")


def display_test(pkt, stats):
    """Display test firmware telemetry (fallback)."""
    print("\033[2J\033[H", end="")
    state_name = TEST_STATE_NAMES.get(pkt['state'], f"STATE_{pkt['state']}")
    fix_name = FIX_NAMES.get(pkt.get('gnss_fix', 0), "??")
    height_m = pkt['height_dm'] / 10.0
    test_names = {0: "FREE_FLIGHT", 1: "SWEEP_UP", 2: "SWEEP_DOWN", 3: "TURN_RATE"}
    test_name = test_names.get(pkt.get('test_type', 0), "??")

    print("=" * 55)
    print("   AeroTrackNow — TEST FIRMWARE Telemetry")
    print("=" * 55)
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
    print(f"  GNSS:  {pkt['lat']:.7f}N  {pkt['lon']:.7f}E")
    print(f"  Alt:   {height_m:8.1f} m AGL")
    print(f"  Speed: {pkt['speed_mps']:8.2f} m/s")
    print("-" * 55)
    print(f"  Servo L: {pkt['servo_L']:+.3f}    Servo R: {pkt['servo_R']:+.3f}")
    print("-" * 55)
    print(f"  Packets: {stats['pkt_count']}    Errors: {stats['err_count']}")
    if stats['rtcm_bytes'] > 0:
        print(f"  RTCM: {stats['rtcm_bytes']} bytes  {stats['rtcm_rate']:.1f} fr/s")
    print("=" * 55)


def distance_m(lat1, lon1, lat2, lon2):
    """Haversine distance in meters."""
    import math
    R = 6371000.0
    dLat = math.radians(lat2 - lat1)
    dLon = math.radians(lon2 - lon1)
    a = (math.sin(dLat / 2) ** 2 +
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) *
         math.sin(dLon / 2) ** 2)
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


# ===================== MAIN =====================
def main():
    parser = argparse.ArgumentParser(
        description="AeroTrackNow Mission Control — Target + RTK + Telemetry")
    parser.add_argument("--gs-port", required=True,
                        help="Ground station Teensy serial port (e.g. /dev/ttyACM0 or COM3)")
    parser.add_argument("--base-port", default=None,
                        help="Base station GNSS serial port (e.g. /dev/ttyUSB0 or COM5). "
                             "Omit if no RTK base station.")
    parser.add_argument("--target-lat", type=float, required=True,
                        help="Target latitude in decimal degrees (e.g. 52.229770)")
    parser.add_argument("--target-lon", type=float, required=True,
                        help="Target longitude in decimal degrees (e.g. 21.011780)")
    parser.add_argument("--target-alt", type=float, required=True,
                        help="Target altitude in meters MSL (e.g. 100.0)")
    args = parser.parse_args()

    target = (args.target_lat, args.target_lon, args.target_alt)
    target_packet = build_target_packet(*target)

    print(f"Target: {target[0]:.7f}N, {target[1]:.7f}E, {target[2]:.1f}m MSL")
    print(f"Target packet: {target_packet.hex()} ({len(target_packet)} bytes)")
    print()

    # Open ground station serial
    print(f"Opening ground station on {args.gs_port}...")
    try:
        ser_gs = serial.Serial(args.gs_port, BAUD, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR: Cannot open {args.gs_port}: {e}")
        sys.exit(1)
    print(f"  Ground station connected.")

    # Open base station serial (optional)
    ser_base = None
    if args.base_port:
        print(f"Opening base GNSS on {args.base_port}...")
        try:
            ser_base = serial.Serial(args.base_port, BAUD, timeout=0.05)
            print(f"  Base GNSS connected.")
        except serial.SerialException as e:
            print(f"WARNING: Cannot open base GNSS {args.base_port}: {e}")
            print(f"  Continuing without RTK.")
            ser_base = None

    print()
    print("Mission Control active!")
    print("  Sending target to flight controller...")
    print("  Press Ctrl+C to quit.")
    print()

    rtcm_parser = RTCM3Parser() if ser_base else None
    telem_buffer = bytearray()

    stats = {
        'pkt_count': 0, 'err_count': 0,
        'rtcm_bytes': 0, 'rtcm_frames': 0, 'rtcm_rate': 0.0,
        'target_confirmed': False, 'target_sends': 0,
    }
    rtcm_frames_window = []
    pending_rtcm = bytearray()
    last_rtcm_send = 0.0
    last_target_send = 0.0
    last_tx_time = 0.0   # any TX (target or RTCM)

    try:
        while True:
            now = time.time()
            can_tx = (now - last_tx_time) >= MIN_TX_GAP_S

            # --- Send TargetPacket periodically until confirmed ---
            if not stats['target_confirmed'] and can_tx:
                if (now - last_target_send) >= TARGET_SEND_INTERVAL_S:
                    ser_gs.write(target_packet)
                    last_target_send = now
                    last_tx_time = now
                    stats['target_sends'] += 1
                    can_tx = False

            # --- Read RTCM3 from base GNSS ---
            if ser_base and rtcm_parser:
                base_data = ser_base.read(512)
                if base_data:
                    frames = rtcm_parser.feed(base_data)
                    for msg_type, frame in frames:
                        if len(pending_rtcm) + len(frame) <= MAX_RTCM_FRAME:
                            pending_rtcm.extend(frame)
                        else:
                            # Batch full — send it if we can, then start new batch
                            if pending_rtcm and can_tx:
                                packet = bytes([MSG_RTK]) + bytes(pending_rtcm)
                                ser_gs.write(packet)
                                stats['rtcm_bytes'] += len(pending_rtcm)
                                last_tx_time = now
                                last_rtcm_send = now
                                can_tx = False
                                pending_rtcm = bytearray(frame)
                            elif pending_rtcm and not can_tx:
                                pass  # Keep existing batch, drop this frame (TX gap)
                            else:
                                pending_rtcm = bytearray(frame)
                        stats['rtcm_frames'] += 1
                        rtcm_frames_window.append(now)

                # Send batched RTCM at interval
                if pending_rtcm and can_tx and (now - last_rtcm_send) >= BATCH_INTERVAL_S:
                    packet = bytes([MSG_RTK]) + bytes(pending_rtcm)
                    ser_gs.write(packet)
                    stats['rtcm_bytes'] += len(pending_rtcm)
                    pending_rtcm.clear()
                    last_rtcm_send = now
                    last_tx_time = now

            # --- Read telemetry from ground station ---
            gs_data = ser_gs.read(512)
            if gs_data:
                telem_buffer.extend(gs_data)

            # --- Decode telemetry ---
            while len(telem_buffer) >= PACKET_SIZE:
                try:
                    idx = telem_buffer.index(MSG_TELEMETRY)
                except ValueError:
                    telem_buffer.clear()
                    break
                if idx > 0:
                    telem_buffer = telem_buffer[idx:]
                if len(telem_buffer) < PACKET_SIZE:
                    break
                candidate = bytes(telem_buffer[:PACKET_SIZE])
                pkt = decode_telemetry(candidate)
                if pkt is not None:
                    stats['pkt_count'] += 1

                    # Check if target is confirmed (state > BOOT)
                    if pkt.get('is_flight', False) and pkt['state'] > 0:
                        stats['target_confirmed'] = True

                    # RTCM frame rate
                    cutoff = now - 5.0
                    rtcm_frames_window[:] = [t for t in rtcm_frames_window if t > cutoff]
                    stats['rtcm_rate'] = len(rtcm_frames_window) / 5.0

                    # Display
                    if pkt.get('is_flight', False):
                        display_flight(pkt, stats, target)
                    else:
                        display_test(pkt, stats)

                    telem_buffer = telem_buffer[PACKET_SIZE:]
                else:
                    stats['err_count'] += 1
                    telem_buffer = telem_buffer[1:]

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n\nMission Control stopped.")
        print(f"  Target sends: {stats['target_sends']}")
        print(f"  Target confirmed: {stats['target_confirmed']}")
        print(f"  Telemetry packets: {stats['pkt_count']}")
        print(f"  Telemetry errors: {stats['err_count']}")
        print(f"  RTCM bytes forwarded: {stats['rtcm_bytes']}")
    finally:
        ser_gs.close()
        if ser_base:
            ser_base.close()


if __name__ == "__main__":
    main()
