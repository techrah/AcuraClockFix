#!/usr/bin/env python3
"""Send a DLE-stuffed GN-80 0x75 test packet over serial (TX-only -> Pro Mini RX).

Matches the AcuraClockFix protocol:
  - 9600 baud, 8 data bits, Odd parity, 1 stop bit (8O1)
  - 49-byte unstuffed packet: [0x10, 0x75, payload(44B), checksum(1B), 0x10, 0x03]
  - XOR checksum over indices 2..45
  - DLE (0x10) byte-stuffing over indices 2..46
"""

import argparse
from datetime import date, timedelta
import sys
import time

GPS_BAUD_RATE = 9600

BYTE_DLE = 0x10
BYTE_EOF = 0x03
CMD_POS_DT = 0x75
PACKET_LENGTH = 49
CURR_DATE_IDX = 21  # [21]=YY, [22]=MM, [23]=DD (BCD)
PREV_DATE_IDX = 27  # [27]=YY, [28]=MM, [29]=DD (BCD)
CHECKSUM_START_IDX = 2
CHECKSUM_END_IDX = 45
CHECKSUM_IDX = 46
GPS_ROLLOVER_DAYS = 7168  # 1,024 weeks * 7 days


def dec_to_bcd(dec: int) -> int:
  return ((dec // 10) << 4) | (dec % 10)


def parse_date(value: str) -> date:
  """Parse a YYYY-MM-DD date string."""
  return date.fromisoformat(value)


def calculate_xor_checksum(buf: bytearray) -> int:
  checksum = 0
  for i in range(CHECKSUM_START_IDX, CHECKSUM_END_IDX + 1):
    checksum ^= buf[i]
  return checksum


def build_packet(curr_date: date, prev_date: date | None, include_dle: bool) -> bytearray:
  """Build an unstuffed 49-byte GN-80 0x75 packet."""
  pkt = bytearray(PACKET_LENGTH)
  pkt[0] = BYTE_DLE
  pkt[1] = CMD_POS_DT

  if include_dle:
    pkt[5] = BYTE_DLE

  pkt[CURR_DATE_IDX] = dec_to_bcd(curr_date.year % 100)
  pkt[CURR_DATE_IDX + 1] = dec_to_bcd(curr_date.month)
  pkt[CURR_DATE_IDX + 2] = dec_to_bcd(curr_date.day)

  if prev_date is not None:
    pkt[PREV_DATE_IDX] = dec_to_bcd(prev_date.year % 100)
    pkt[PREV_DATE_IDX + 1] = dec_to_bcd(prev_date.month)
    pkt[PREV_DATE_IDX + 2] = dec_to_bcd(prev_date.day)

  pkt[CHECKSUM_IDX] = calculate_xor_checksum(pkt)
  pkt[PACKET_LENGTH - 2] = BYTE_DLE
  pkt[PACKET_LENGTH - 1] = BYTE_EOF
  return pkt


def build_dummy_packet(cmd: int, payload: bytes) -> bytes:
  """Build a DLE-framed non-0x75 dummy packet with XOR checksum and byte-stuffing."""
  checksum = 0
  for b in payload:
    checksum ^= b

  wire = bytearray([BYTE_DLE, cmd])
  for b in payload:
    wire.append(b)
    if b == BYTE_DLE:
      wire.append(BYTE_DLE)
  wire.append(checksum)
  if checksum == BYTE_DLE:
    wire.append(BYTE_DLE)
  wire.extend([BYTE_DLE, BYTE_EOF])
  return bytes(wire)


def stuff_packet(pkt: bytearray) -> bytes:
  """Apply DLE byte-stuffing to payload and checksum (indices 2..46)."""
  wire = bytearray([pkt[0], pkt[1]])
  for b in pkt[2:-2]:
    wire.append(b)
    if b == BYTE_DLE:
      wire.append(BYTE_DLE)
  wire.extend([pkt[-2], pkt[-1]])
  return bytes(wire)


def format_hex(data: bytes | bytearray) -> str:
  return " ".join(f"{b:02X}" for b in data)


def main() -> None:
  parser = argparse.ArgumentParser(
      description="Transmit a DLE-stuffed GN-80 0x75 test packet (TX-only)."
  )
  parser.add_argument(
      "-p",
      "--port",
      required=True,
      help="Serial port device path (e.g. /dev/cu.usbserial-1440)",
  )
  parser.add_argument(
      "-d",
      "--curr-date",
      type=parse_date,
      default=date(2006, 8, 15),
      help="Current fix date as YYYY-MM-DD (default: 2006-08-15)",
  )
  parser.add_argument(
      "-P",
      "--prev-date",
      type=parse_date,
      default=date(2007, 1, 1),
      help="Previous fix date as YYYY-MM-DD (default: 2007-01-01)",
  )
  parser.add_argument(
      "-e",
      "--empty-prev-date",
      action="store_true",
      help="Leave previous fix date as 00 00 00 (uninitialized)",
  )
  parser.add_argument(
      "-s",
      "--include-dle",
      action="store_true",
      help="Set payload byte [5] to 0x10 to exercise DLE byte-stuffing",
  )
  parser.add_argument(
      "-m",
      "--include-dummy-packets",
      action="store_true",
      help="Wrap the 0x75 packet with non-0x75 dummy packets to verify pass-through",
  )
  parser.add_argument(
      "-r",
      "--repeat",
      type=int,
      default=1,
      help="Number of times to send the packet (default: 1)",
  )
  parser.add_argument(
      "-i",
      "--interval",
      type=float,
      default=1.0,
      help="Seconds to wait between repeated sends (default: 1.0)",
  )
  parser.add_argument(
      "-n",
      "--dry-run",
      action="store_true",
      help="Print packet bytes without opening the serial port",
  )
  args = parser.parse_args()

  prev_date = None if args.empty_prev_date else args.prev_date
  pkt = build_packet(args.curr_date, prev_date, args.include_dle)
  wire = stuff_packet(pkt)

  if args.include_dummy_packets:
    # Include a non-0x75 command with a stuffed 0x10 byte before, and another after
    dummy_before = build_dummy_packet(0x42, bytes([0xAA, 0xBB, BYTE_DLE, 0xCC]))
    dummy_after = build_dummy_packet(0x55, bytes([0x01, 0x02, 0x03, 0x04]))
    tx_stream = dummy_before + wire + dummy_after
  else:
    dummy_before = b""
    dummy_after = b""
    tx_stream = wire

  expected_curr = args.curr_date + timedelta(days=GPS_ROLLOVER_DAYS)
  expected_prev = (
      prev_date + timedelta(days=GPS_ROLLOVER_DAYS) if prev_date is not None else None
  )

  print(f"Input curr date : {args.curr_date}  -> expected patched: {expected_curr}")
  print(f"Input prev date : {prev_date}  -> expected patched: {expected_prev}")
  print(f"Unstuffed ({len(pkt)} B): {format_hex(pkt)}")
  print(f"0x75 wire ({len(wire)} B): {format_hex(wire)}")
  if args.include_dummy_packets:
    print(f"Dummy pre ({len(dummy_before)} B): {format_hex(dummy_before)}")
    print(f"Dummy pst ({len(dummy_after)} B): {format_hex(dummy_after)}")
    print(f"Full TX   ({len(tx_stream)} B): {format_hex(tx_stream)}")

  if args.dry_run:
    return

  try:
    import serial
  except ImportError:
    print("Missing dependency: pyserial (install with: pip install pyserial)", file=sys.stderr)
    sys.exit(1)

  with serial.Serial(
      port=args.port,
      baudrate=GPS_BAUD_RATE,
      bytesize=serial.EIGHTBITS,
      parity=serial.PARITY_ODD,
      stopbits=serial.STOPBITS_ONE,
      write_timeout=2.0,
  ) as ser:
    # Allow USB-to-serial adapter lines to settle before transmitting.
    time.sleep(0.1)
    for i in range(args.repeat):
      written = ser.write(tx_stream)
      ser.flush()
      print(f"[{i + 1}/{args.repeat}] Sent {written} bytes to {args.port} (9600 8O1)")
      if i + 1 < args.repeat:
        time.sleep(args.interval)


if __name__ == "__main__":
  main()
