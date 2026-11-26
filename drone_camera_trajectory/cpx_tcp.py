"""TCP-only CPX transport with complete incremental stream draining.

Avoids the NanoCockpit viewer's combined TCP/UDP receiver and its shared UDP
connection condition. TCP reads may contain partial packets or many packets.
"""
import socket
import struct
import threading
import time


class PacketDecoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, chunk):
        self.buffer.extend(chunk)
        packets = []
        offset = 0
        while len(self.buffer)-offset >= 4:
            length, = struct.unpack_from('<H',self.buffer,offset)
            if length > 4088:
                raise ValueError('Invalid CPX TCP packet length: %d' % length)
            if len(self.buffer)-offset < 4+length:
                break
            packets.append((bytes(self.buffer[offset+2:offset+4]),
                            bytes(self.buffer[offset+4:offset+4+length])))
            offset += 4+length
        if offset:
            del self.buffer[:offset]
        return packets


class ReliableCPXTCP:
    max_frame_length = 4090

    def __init__(self, host, port):
        from aideck_cpx_streamer.cpx.cpx import CPXHeader,CPXPacket
        self.Header,self.Packet = CPXHeader,CPXPacket
        self.host,self.port = host,port
        self.socket = None
        self.stop = threading.Event()
        self.lock = threading.Lock()

    def send(self, packet):
        wire = struct.pack('<H',len(packet.payload))+bytes(packet.header)+packet.payload
        with self.lock:
            if self.socket:
                self.socket.sendall(wire)

    def receive(self):
        while not self.stop.is_set():
            connection = None
            try:
                connection = socket.create_connection((self.host,self.port),timeout=3.)
                connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                connection.settimeout(.2)
                with self.lock:
                    self.socket = connection
                print('CPX TCP connected; receiving camera and timestamp packets',flush=True)
                decoder = PacketDecoder()
                last_received = time.monotonic()
                while not self.stop.is_set():
                    try:
                        chunk = connection.recv(65536)
                    except socket.timeout:
                        if time.monotonic()-last_received > 5.:
                            raise TimeoutError('No incoming CPX data for 5 seconds')
                        continue
                    if not chunk:
                        break
                    last_received = time.monotonic()
                    for header,payload in decoder.feed(chunk):
                        yield self.Packet(self.Header.from_buffer_copy(header),payload)
            except (OSError,ValueError) as error:
                if not self.stop.is_set():
                    print('CPX TCP reconnect:',error,flush=True)
            finally:
                with self.lock:
                    if self.socket is connection:
                        self.socket = None
                if connection:
                    connection.close()
            self.stop.wait(.5)

    def shutdown(self):
        self.stop.set()
        with self.lock:
            if self.socket:
                try: self.socket.shutdown(socket.SHUT_RDWR)
                except OSError: pass
