"""NanoCockpit viewer: official protocol client, latest frame, 30 Hz display.

Run install_nanocockpit.py once with internet, then join the AI-deck Wi-Fi.
Digital EV changes the displayed image, not the sensor integration time.
"""
import argparse
from collections import deque
import importlib
import importlib.util
from pathlib import Path
import sys
import signal
import struct
import threading
import time

import cv2
import numpy as np

VENDOR = Path(__file__).resolve().parent / "vendor" / "nanocockpit"


def exposure_lut(ev):
    return np.clip(np.arange(256, dtype=np.float64) * 2.0**ev, 0, 255).astype(np.uint8)


def load_client():
    sys.path.insert(0, str(VENDOR))
    try:
        return importlib.import_module("aideck_cpx_streamer.cpx").StreamerClient
    except ModuleNotFoundError as exc:
        raise RuntimeError("Falta el receptor oficial. Ejecuta: python install_nanocockpit.py") from exc


def load_tcp_transport():
    """Reuse the exact TCP receiver used by the working Linux compositor."""
    source = Path(__file__).resolve().parent / "cpx_tcp.py"
    if not source.is_file():
        raise RuntimeError("Falta cpx_tcp.py junto al visor")
    spec = importlib.util.spec_from_file_location("camera_working_tcp", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--ev", type=float, default=0.5, help="Compensacion digital en pasos EV")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--timeout", type=float, default=15.0, help="Limite sin imagenes, segundos")
    args = parser.parse_args()
    if not 1 <= args.fps <= 120 or not -3 <= args.ev <= 3 or args.timeout <= 0:
        parser.error("FPS debe estar entre 1 y 120; EV entre -3 y +3")
    if args.self_test:
        lut = exposure_lut(0.5)
        assert lut[0] == 0 and lut[255] == 255 and 140 <= int(lut[100]) <= 142
        assert np.array_equal(exposure_lut(0), np.arange(256, dtype=np.uint8))
        tcp = load_tcp_transport()
        decoder = tcp.PacketDecoder()
        packet = struct.pack('<HBB', 3, 0x63, 6) + b'abc'
        packets = decoder.feed(packet * 3 + packet[:5])
        assert len(packets) == 3 and bytes(decoder.buffer) == packet[:5]
        packets = decoder.feed(packet[5:])
        assert packets == [(bytes([0x63, 6]), b'abc')] and not decoder.buffer
        assert tcp.PacketDecoder().feed(packet[:2]) == []
        try:
            tcp.PacketDecoder().feed(struct.pack('<HBB', 5000, 0, 6))
        except ValueError:
            pass
        else:
            raise AssertionError('Invalid packet length accepted')
        print("OK: brillo y parser TCP (paquetes agrupados, fragmentados y longitud invalida)")
        return

    Client = load_client()
    tcp = load_tcp_transport()
    previous_signals = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    # The official client installs signal handlers, so construct on the main thread.
    client = Client(host=args.host, port=args.port, udp_send=False)
    # Match unreal_compositor.CameraFeed: bypass MultiClientTransport completely.
    transport = tcp.ReliableCPXTCP(args.host, args.port)
    client.cpx.transport = transport
    for sig, handler in previous_signals.items():
        signal.signal(sig, handler)
    transport_state = {"ever_connected": False, "tcp_packets": 0}
    client.cpx.add_callback(lambda packet: transport_state.update(
        tcp_packets=transport_state["tcp_packets"] + 1))
    lock = threading.Lock()
    stop = threading.Event()
    latest = [None, 0.0, None]
    received = deque(maxlen=240)
    errors = []

    def receive():
        try:
            for item in client.receive():
                if stop.is_set():
                    break
                if item is None:
                    continue
                frame, _tof, metadata = item
                now = time.monotonic()
                with lock:
                    latest[:] = [frame.copy(), now, metadata]
                    received.append(now)
                # Viewing requires no off-board inference or flight commands.
        except Exception as exc:
            errors.append(str(exc))

    worker = threading.Thread(target=receive, daemon=True)
    window = "NanoCockpit | Q: salir | +/-: brillo | 0: base"
    shown = deque(maxlen=120)
    ev = args.ev
    lut = exposure_lut(ev)
    last_stamp = None
    print(f"Receptor {args.host}:{args.port}; visor {args.fps:g} FPS; brillo {ev:+.2f} EV", flush=True)
    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 800, 800)
        worker.start()
        deadline = time.monotonic()
        started = deadline
        while not stop.is_set():
            now = time.monotonic()
            with lock:
                frame, stamp, metadata = latest
                rx = list(received)
            connected = transport.socket is not None
            transport_state["ever_connected"] |= connected
            canvas = np.zeros((540, 640, 3), np.uint8)
            if frame is not None:
                if frame.dtype != np.uint8:
                    # Official viewer documents 10-bit sensor data as /1023.
                    frame = np.clip(frame.astype(np.float32) * (255 / 1023), 0, 255).astype(np.uint8)
                image = cv2.LUT(frame, lut)
                if image.ndim == 2:
                    image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
                scale = min(640 / image.shape[1], 470 / image.shape[0])
                image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
                y, x = (470-image.shape[0])//2, (640-image.shape[1])//2
                canvas[y:y+image.shape[0], x:x+image.shape[1]] = image
                if stamp != last_stamp:
                    shown.append(now)
                    last_stamp = stamp
                stale = now - stamp > 1
                status = "SIN DATOS RECIENTES" if stale else f"{frame.shape[1]}x{frame.shape[0]}"
            else:
                status = ("TCP conectado" if connected else "TCP sin conexion")
                status += f" | TCP {transport_state['tcp_packets']} paquetes"
            def rate(values):
                recent = [v for v in values if now-v < 2]
                return (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0.0
            cv2.putText(canvas, status, (10, 490), cv2.FONT_HERSHEY_SIMPLEX, .5, (0,220,255), 1)
            cv2.putText(canvas, f"RX {rate(rx):.1f} | imagenes mostradas {rate(shown):.1f} FPS | EV {ev:+.2f}",
                        (10, 518), cv2.FONT_HERSHEY_SIMPLEX, .48, (220,220,220), 1)
            cv2.imshow(window, canvas)
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord('+'), ord('='), ord('-'), ord('0')):
                ev = 0 if key == ord('0') else np.clip(ev + (-.25 if key == ord('-') else .25), -3, 3)
                lut = exposure_lut(ev)
            if errors:
                raise RuntimeError(errors[-1])
            if now - (stamp if frame is not None else started) > args.timeout:
                if not transport_state['ever_connected']:
                    detail = "No se pudo abrir TCP 5000; el ping no comprueba este servicio."
                elif not transport_state['tcp_packets']:
                    detail = "TCP abrio pero no llegan paquetes: revisar streamer GAP8."
                else:
                    detail = f"Llegan {transport_state['tcp_packets']} paquetes TCP pero no imagenes: revisar protocolo/metadatos."
                raise RuntimeError(
                    f"Sin imagenes durante {args.timeout:g}s de {args.host}:{args.port}. "
                    f"{detail} Revisa los mensajes CPX TCP reconnect de la consola."
                )
            deadline += 1 / args.fps
            delay = deadline - time.monotonic()
            if delay > 0:
                stop.wait(delay)
            else:
                deadline = time.monotonic()
    finally:
        stop.set()
        client.shutdown()
        cv2.destroyAllWindows()
        if worker.is_alive():
            worker.join(timeout=2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
