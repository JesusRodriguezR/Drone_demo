"""Bounded TCP diagnosis. Run outside the agent sandbox on the connected PC."""
import argparse
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.4.1', help='Direccion IPv4 del AI-deck')
    parser.add_argument('--port', type=int, default=5000)
    args = parser.parse_args()
    # Require numeric IPv4: DNS resolution is not bounded by socket timeouts.
    socket.inet_pton(socket.AF_INET, args.host)
    started = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(3)
        print(f'Probando TCP {args.host}:{args.port}, limite 3 s...', flush=True)
        try:
            sock.connect((args.host, args.port))
        except OSError as exc:
            print(f'NO CONECTADO ({time.monotonic()-started:.2f} s): {exc}', flush=True)
            print('Origen local:', sock.getsockname(), flush=True)
            print('No se recibieron imagenes ni se enviaron comandos al dron.')
            return 1
        print(f'TCP ABIERTO ({time.monotonic()-started:.2f} s). Origen: {sock.getsockname()}', flush=True)
        # Close immediately: the viewer must establish its own streaming session.
        return 0


if __name__ == '__main__':
    raise SystemExit(main())
