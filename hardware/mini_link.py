"""One outstanding request at a time on the Mini's private Wi-Fi network."""
import secrets
import socket

from core.mini import Sonar, STOP


class MiniLink:
    def __init__(self, host='192.168.4.1', port=4210):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(.085)
        self.sock.connect((host, port))
        self.ticket = 0

    def exchange(self, wheels):
        try:
            if not self.ticket:
                wheels = STOP
            a, b = (round(x*100) for x in wheels)
            nonce = secrets.randbits(31)
            self.sock.send(f'N1 {nonce} {self.ticket} {a} {b}'.encode())
            tag, echo, key, l, f, r = self.sock.recv(128).split()
            if tag != b'N1' or int(echo) != nonce or not 0 < int(key) < 2**31:
                raise ValueError('Unexpected reply')
            self.ticket = int(key)
            return Sonar(*(int(d)/1000 for d in (l,f,r)))
        except (OSError, ValueError):
            self.halt()
            raise

    def halt(self):
        self.ticket = 0
        try:
            self.sock.send(b'STOP')
        except OSError:
            pass

    def close(self):
        self.halt()
        self.sock.close()
