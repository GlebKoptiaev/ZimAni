#!/usr/bin/env python3
"""ZIMANI bench console: logs live STM32 UART captures; simulates control frames locally.
Requires: pip install pyserial. No motion commands are sent to the robot.
"""
import argparse
import csv
import datetime as dt
import sys
import time


def frame(mode: int, b2: int, b3: int, b4: int = 0) -> bytes:
    data = bytes([0xA5, mode, b2, b3, b4])
    return data + bytes([sum(data) & 0xFF, 0xBB])


def main():
    parser = argparse.ArgumentParser(description='ZIMANI UART bench monitor and offline frame builder')
    parser.add_argument('--port', help='ST-LINK Virtual COM Port, e.g. COM9 or /dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--csv', default='zimani_uart_capture.csv')
    parser.add_argument('--demo', action='store_true', help='Print example frames, do not connect')
    args = parser.parse_args()
    if args.demo:
        print('Illustrative frames only; b2/b3 are NOT decoded speed values:')
        for name, mode, b2, b3 in [('STOP',3,0xF9,0x9A),('FORWARD',2,0x21,0xF3),('BACK',1,0xCE,0x1B)]:
            print(f'{name:8} {frame(mode,b2,b3).hex().upper()}')
        return
    if not args.port:
        parser.error('specify --port or --demo')
    try:
        import serial
    except ImportError:
        sys.exit('Install pyserial: python -m pip install pyserial')
    print('READ-ONLY capture; Ctrl+C to stop. No motor commands transmitted.')
    with serial.Serial(args.port, args.baud, timeout=1) as ser, open(args.csv,'a',newline='',encoding='utf-8') as fp:
        writer=csv.writer(fp)
        if fp.tell() == 0:
            writer.writerow(['utc','stm32_ms','channel','frame_hex','valid'])
        try:
            while True:
                raw=ser.readline().decode('ascii','replace').strip()
                if not raw: continue
                print(raw)
                parts=raw.split(',')
                if len(parts)!=4 or parts[0]!='F': continue
                try:
                    payload=bytes.fromhex(parts[3]); good=(len(payload)==7 and payload[0]==0xA5 and payload[-1]==0xBB and payload[5]==sum(payload[:5])&0xff)
                    writer.writerow([dt.datetime.now(dt.timezone.utc).isoformat(),int(parts[1]),parts[2],parts[3],int(good)])
                    fp.flush()
                except ValueError:
                    continue
        except KeyboardInterrupt:
            print('Capture stopped; saved:', args.csv)

if __name__ == '__main__':
    main()
