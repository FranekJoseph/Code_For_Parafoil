#!/usr/bin/env python3
"""
AeroTrackNow RTK Relay + Ground Station Display
=================================================
Bridges RTCM3 corrections from a local base station GNSS to the flight unit
via the ground station LoRa link, while simultaneously displaying live
telemetry from the flight unit.

Usage:
    python rtk_relay.py <base_gnss_port> <ground_station_port>

Example:
    python rtk_relay.py /dev/ttyUSB0 /dev/ttyACM0     (Linux)
    python rtk_relay.py COM5 COM3                       (Windows)

    Port A = base station GNSS (ArduSimple, 115200 baud, outputs RTCM3)
    Port B = ground station Teensy (115200 baud, LoRa bridge)

To identify ports:
    Linux:   ls /dev/ttyUSB* /dev/ttyACM*
    Windows: Device Manager -> Ports (COM & LPT)
    The ArduSimple usually shows as "u-blox GNSS receiver"
    The Teensy usually shows as "USB Serial"

Install dependency:
    pip install pyserial
"""

import sys
import struct
import time
import serial

# ===================== RTCM3 CONSTANTS =====================
RTCM3_PREAMBLE = 0xD3
MSG_RTK = 0x02
MAX_RTCM_FRAME = 254       # LoRa payload limit (255 - 1 header byte)
BATCH_INTERVAL_S = 0.25     # Send batched RTCM every 250ms
BASE_BAUD = 115200
GS_BAUD = 115200

# ===================== TELEMETRY DECODING =====================
PACKET_FORMAT = '<'     # little-endian
PACKET_FORMAT += 'B'    # msgType (uint8)
PACKET_FORMAT += 'I'    # time_ms (uint32)
PACKET_FORMAT += 'i'    # lat_e7 (int32)
PACKET_FORMAT += 'i'    # lon_e7 (int32)
PACKET_FORMAT += 'h'    # height_agl_dm (int16)
PACKET_FORMAT += 'H'    # pressure_hPa_x10 (uint16)
PACKET_FORMAT += 'h'    # temp_c_x10 (int16)
PACKET_FORMAT += 'H'    # ground_speed_cms (uint16)
PACKET_FORMAT += 'h'    # servo_left_x1000 (int16)
PACKET_FORMAT += 'h'    # servo_right_x1000 (int16)
PACKET_FORMAT += 'i'    # pred_lat_e7 (int32)
PACKET_FORMAT += 'i'    # pred_lon_e7 (int32)
PACKET_FORMAT += 'h'    # gnss_fix / wind_north_cms (int16)
PACKET_FORMAT += 'h'    # gnss_hacc_mm / wind_east_cms (int16)
PACKET_FORMAT += 'h'    # heading_deg_x10 (int16)
PACKET_FORMAT += 'H'    # heading_confidence_x1000 (uint16)
PACKET_FORMAT += 'H'    # test_type (uint16)
PACKET_FORMAT += 'H'    # test_phase (uint16)
PACKET_FORMAT += 'B'    # mission_state (uint8)
PACKET_FORMAT += 'H'    # crc16 (uint16)

PACKET_SIZE = struct.calcsize(PACKET_FORMAT)
MSG_TELEMETRY = 0x03

TEST_STATE_NAMES = {0: "WAITING", 1: "DESCENDING", 2: "LANDED"}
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


# ===================== RTCM3 FRAME PARSER =====================

class RTCM3Parser:
    """Parses RTCM3 frames from a raw byte stream.

    RTCM3 frame format:
        Byte 0:     0xD3 (preamble)
        Bytes 1-2:  6 reserved bits (0) + 10-bit payload length
        Bytes 3..3+length-1: payload
        Last 3 bytes: CRC-24Q

    Total frame size = 3 (header) + length + 3 (CRC) = length + 6
    """

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        """Feed raw bytes and return list of complete RTCM3 frames."""
        self.buffer.extend(data)
        frames = []

        while len(self.buffer) >= 6:  # minimum frame: 3 header + 0 payload + 3 CRC
            # Scan for preamble
            try:
                idx = self.buffer.index(RTCM3_PREAMBLE)
            except ValueError:
                self.buffer.clear()
                break

            if idx > 0:
                self.buffer = self.buffer[idx:]

            if len(self.buffer) < 3:
                break

            # Extract 10-bit payload length from bytes 1-2
            length = ((self.buffer[1] & 0x03) << 8) | self.buffer[2]

            if length > 1023:
                # Invalid length — skip this preamble byte
                self.buffer = self.buffer[1:]
                continue

            frame_size = length + 6  # 3 header + payload + 3 CRC

            if len(self.buffer) < frame_size:
                break  # Need more data

            frame = bytes(self.buffer[:frame_size])
            self.buffer = self.buffer[frame_size:]

            # Extract message type from payload (first 12 bits of payload)
            if length >= 2:
                msg_type = (frame[3] << 4) | ((frame[4] >> 4) & 0x0F)
            else:
                msg_type = 0

            # Drop frames that exceed LoRa limit
            if frame_size > MAX_RTCM_FRAME:
                continue

            frames.append((msg_type, frame))

        # Prevent buffer from growing unbounded
        if len(self.buffer) > 4096:
            self.buffer = self.buffer[-1024:]

        return frames


# ===================== TELEMETRY DECODER =====================

def decode_packet(raw):
    """Decode a raw telemetry packet. Returns dict or None if invalid."""
    if len(raw) != PACKET_SIZE:
        return None

    fields = struct.unpack(PACKET_FORMAT, raw)

    if fields[0] != MSG_TELEMETRY:
        return None

    computed_crc = crc16_ccitt(raw[:-2])
    received_crc = fields[-1]
    if computed_crc != received_crc:
        return None

    mission_state = fields[18]
    is_flight = mission_state > 2

    pkt = {
        'time_ms':     fields[1],
        'lat':         fields[2] / 1e7,
        'lon':         fields[3] / 1e7,
        'height_dm':   fields[4],
        'press_hPa':   fields[5] / 10.0,
        'temp_C':      fields[6] / 10.0,
        'speed_mps':   fields[7] / 100.0,
        'servo_L':     fields[8] / 1000.0,
        'servo_R':     fields[9] / 1000.0,
        'heading_deg': fields[14] / 10.0,
        'heading_conf': fields[15] / 1000.0,
        'state':       mission_state,
        'is_flight':   is_flight,
    }
    if is_flight:
        pkt['wind_n']     = fields[12] / 100.0
        pkt['wind_e']     = fields[13] / 100.0
    else:
        pkt['gnss_fix']   = fields[12]
        pkt['gnss_hacc']  = fields[13]
        pkt['test_type']  = fields[16]
        pkt['test_phase'] = fields[17]
    return pkt


# ===================== DISPLAY =====================

def display(pkt, pkt_count, err_count, rtcm_bytes, rtcm_rate, rtcm_frames):
    """Print formatted display with telemetry + RTCM stats."""
    print("\033[2J\033[H", end="")

    height_m = pkt['height_dm'] / 10.0

    print("=" * 60)
    print("   AeroTrackNow Ground Station — LIVE TELEMETRY + RTK")
    print("=" * 60)

    if pkt.get('is_flight', False):
        # Flight firmware display
        import math
        state_name = FLIGHT_STATE_NAMES.get(pkt['state'], f"STATE_{pkt['state']}")
        wind_speed = (pkt.get('wind_n', 0)**2 + pkt.get('wind_e', 0)**2)**0.5
        wind_dir = math.degrees(math.atan2(pkt.get('wind_e', 0), pkt.get('wind_n', 0))) % 360
        print(f"  State: {state_name:15s}  Time: {pkt['time_ms']/1000:.0f} s")
        print("-" * 60)
        print(f"  GNSS:  {pkt['lat']:.7f}N  {pkt['lon']:.7f}E")
        print(f"  Alt:   {height_m:8.1f} m AGL")
        print(f"  Speed: {pkt['speed_mps']:8.2f} m/s")
        print(f"  Wind:  {wind_speed:.1f} m/s from {wind_dir:.0f} deg")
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
        print("-" * 60)
        print(f"  State: {state_name:12s}  Test: {test_name}")
        print(f"  Phase: {pkt.get('test_phase', '?'):>3}           Time: {pkt['time_ms']/1000:.0f} s")
        print("-" * 60)
        print(f"  GNSS:  {pkt['lat']:.7f}N  {pkt['lon']:.7f}E")
        print(f"  Alt:   {height_m:8.1f} m AGL")
        print(f"  Speed: {pkt['speed_mps']:8.2f} m/s")

    print("-" * 60)
    print(f"  Baro:  {pkt['press_hPa']:8.1f} hPa    Temp: {pkt['temp_C']:.1f}C")
    print(f"  Heading: {pkt['heading_deg']:6.1f} deg  (conf: {pkt['heading_conf']:.2f})")
    print("-" * 60)
    print(f"  Servo L: {pkt['servo_L']:+.3f}    Servo R: {pkt['servo_R']:+.3f}")
    print("-" * 60)
    print(f"  Telemetry: {pkt_count} pkts  Errors: {err_count}")
    print(f"  RTCM:      {rtcm_bytes} bytes fwd  {rtcm_rate:.1f} frames/s  ({rtcm_frames} total)")
    print("=" * 60)

    if pkt.get('is_flight', False):
        if height_m < 5 and 3 <= pkt['state'] <= 6:
            print("  *** LOW ALTITUDE ***")
    else:
        if height_m < 5 and pkt['state'] == 1:
            print("  *** LOW ALTITUDE ***")
        if pkt.get('gnss_fix', 0) < 3:
            print("  *** NO 3D FIX — waiting for satellites ***")
    if pkt['speed_mps'] > 15:
        print("  *** HIGH SPEED — check data ***")


# ===================== MAIN =====================

def main():
    if len(sys.argv) < 3:
        print("Usage: python rtk_relay.py <base_gnss_port> <ground_station_port>")
        print()
        print("  base_gnss_port:      Serial port for the base station GNSS (ArduSimple)")
        print("  ground_station_port: Serial port for the ground station Teensy (LoRa)")
        print()
        print("Example:")
        print("  python rtk_relay.py /dev/ttyUSB0 /dev/ttyACM0")
        print("  python rtk_relay.py COM5 COM3")
        print()
        print("To identify ports:")
        print("  Linux:   ls /dev/ttyUSB* /dev/ttyACM*")
        print("  Windows: Device Manager -> Ports (COM & LPT)")
        sys.exit(1)

    base_port = sys.argv[1]
    gs_port = sys.argv[2]

    print(f"Opening base GNSS on {base_port} at {BASE_BAUD} baud...")
    try:
        ser_base = serial.Serial(base_port, BASE_BAUD, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR: Cannot open base GNSS port {base_port}: {e}")
        sys.exit(1)
    print(f"  Base GNSS connected.")

    print(f"Opening ground station on {gs_port} at {GS_BAUD} baud...")
    try:
        ser_gs = serial.Serial(gs_port, GS_BAUD, timeout=0.05)
    except serial.SerialException as e:
        ser_base.close()
        print(f"ERROR: Cannot open ground station port {gs_port}: {e}")
        sys.exit(1)
    print(f"  Ground station connected.")

    print(f"\nRTK Relay active! Forwarding RTCM3 corrections...")
    print(f"Telemetry display will appear when first packet arrives.")
    print(f"Press Ctrl+C to quit.\n")

    rtcm_parser = RTCM3Parser()
    telem_buffer = bytearray()

    # Stats
    pkt_count = 0
    err_count = 0
    rtcm_bytes_total = 0
    rtcm_frames_total = 0
    rtcm_frames_window = []     # timestamps for rate calculation

    # RTCM batching
    pending_rtcm = bytearray()
    last_rtcm_send = time.time()

    try:
        while True:
            now = time.time()

            # --- Read RTCM3 from base GNSS ---
            base_data = ser_base.read(512)
            if base_data:
                frames = rtcm_parser.feed(base_data)
                for msg_type, frame in frames:
                    # Check if adding this frame exceeds LoRa limit
                    if len(pending_rtcm) + len(frame) <= MAX_RTCM_FRAME:
                        pending_rtcm.extend(frame)
                    else:
                        # Send current batch, start new one
                        if pending_rtcm:
                            packet = bytes([MSG_RTK]) + bytes(pending_rtcm)
                            ser_gs.write(packet)
                            rtcm_bytes_total += len(pending_rtcm)
                            last_rtcm_send = now
                        pending_rtcm = bytearray(frame)

                    rtcm_frames_total += 1
                    rtcm_frames_window.append(now)

            # --- Send batched RTCM at interval ---
            if pending_rtcm and (now - last_rtcm_send) >= BATCH_INTERVAL_S:
                packet = bytes([MSG_RTK]) + bytes(pending_rtcm)
                ser_gs.write(packet)
                rtcm_bytes_total += len(pending_rtcm)
                pending_rtcm.clear()
                last_rtcm_send = now

            # --- Read telemetry from ground station ---
            gs_data = ser_gs.read(512)
            if gs_data:
                telem_buffer.extend(gs_data)

            # --- Try to decode telemetry packets ---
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
                pkt = decode_packet(candidate)

                if pkt is not None:
                    pkt_count += 1
                    # Calculate RTCM frame rate (frames in last 5 seconds)
                    cutoff = now - 5.0
                    rtcm_frames_window = [t for t in rtcm_frames_window if t > cutoff]
                    rtcm_rate = len(rtcm_frames_window) / 5.0

                    display(pkt, pkt_count, err_count,
                            rtcm_bytes_total, rtcm_rate, rtcm_frames_total)
                    telem_buffer = telem_buffer[PACKET_SIZE:]
                else:
                    err_count += 1
                    telem_buffer = telem_buffer[1:]

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n\nRTK Relay stopped.")
        print(f"  Total RTCM bytes forwarded: {rtcm_bytes_total}")
        print(f"  Total RTCM frames: {rtcm_frames_total}")
        print(f"  Total telemetry packets: {pkt_count}")
        print(f"  Telemetry errors: {err_count}")
    finally:
        ser_base.close()
        ser_gs.close()


if __name__ == "__main__":
    main()
