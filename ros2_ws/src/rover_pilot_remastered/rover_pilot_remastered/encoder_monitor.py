"""Print front and rear encoder rates from the W5500 TCP stream in the launch terminal."""
import argparse
import socket
import time

PORT = 47703


def monitor(side, host, interface):
    waiting = False
    while True:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.settimeout(3)
                if interface:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, interface.encode() + b'\0')
                sock.connect((host, PORT))
                with sock.makefile('rb') as stream:
                    while True:
                        line = stream.readline(48)
                        if not line.endswith(b'\n'):
                            raise ConnectionError('incomplete record or stream closed')
                        front, rear = map(float, line.split())
                        waiting = False
                        print(f'{side} front={front:.1f} rear={rear:.1f} ticks/s', flush=True)
        except (OSError, ValueError) as error:
            if not waiting:
                print(f'Waiting for {side} encoders at {host}:{PORT} ({error}), retrying', flush=True)
                waiting = True
            time.sleep(1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('side', choices=['left', 'right'])
    parser.add_argument('host')
    parser.add_argument('--interface', default='')
    args = parser.parse_args()
    try:
        monitor(args.side, args.host, args.interface)
    except KeyboardInterrupt:
        pass
