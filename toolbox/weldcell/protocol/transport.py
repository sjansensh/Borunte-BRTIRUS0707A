"""Transports: how a JSON frame gets to a controller and how the reply comes back.

The wire format has no length prefix and no terminator: one bare JSON object per
message. `TcpTransport` therefore parses incrementally, keeps any bytes that follow
a complete object, and matches replies to requests by `packID`, discarding late
replies to requests that already timed out. (The first scripts assumed one reply per
recv loop; a single dropped reply then poisoned every later exchange.)

OFFLINE GUARD: `TcpTransport` refuses any host that is not this machine unless the
environment variable WELDCELL_ALLOW_ROBOT is set to 1. Tests never set it, so no test
can reach the real arm.
"""
import ipaddress
import json
import os
import socket


class ProtocolError(Exception):
    """The controller's answer could not be understood, or did not arrive."""


class ReplyTimeout(ProtocolError):
    pass


def _is_loopback(host):
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def encode(frame):
    return json.dumps(frame, separators=(",", ":")).encode("ascii")


class JsonStream:
    """Splits a byte stream into JSON objects that arrive back to back."""

    def __init__(self):
        self._buf = ""
        self._dec = json.JSONDecoder()

    def feed(self, data):
        self._buf += data.decode("utf-8", errors="replace")
        out = []
        while True:
            s = self._buf.lstrip()
            if not s:
                self._buf = ""
                break
            try:
                obj, end = self._dec.raw_decode(s)
            except json.JSONDecodeError:
                self._buf = s           # incomplete: wait for more bytes
                break
            out.append(obj)
            self._buf = s[end:]
        return out


class TcpTransport:
    def __init__(self, host, port=9760, timeout=3.0, connect_timeout=3.0):
        if not _is_loopback(host) and os.environ.get("WELDCELL_ALLOW_ROBOT") != "1":
            raise PermissionError(
                f"refusing to connect to {host}: only this machine is allowed unless "
                "WELDCELL_ALLOW_ROBOT=1 is set by a person who is standing at the emergency stop")
        self.host, self.port, self.timeout = host, port, timeout
        self._sock = socket.create_connection((host, port), timeout=connect_timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._stream = JsonStream()
        self._pending = []
        self.stale_replies = 0

    def request(self, frame, timeout=None):
        """Send a frame and return the reply carrying the same packID."""
        want = frame.get("packID")
        if want is None:
            raise ValueError("a frame without packID gets no reply; use send_no_reply")
        self._sock.sendall(encode(frame))
        self._sock.settimeout(self.timeout if timeout is None else timeout)
        while True:
            while self._pending:
                reply = self._pending.pop(0)
                if str(reply.get("packID")) == str(want):
                    return reply
                self.stale_replies += 1          # answer to an earlier, timed-out request
            try:
                chunk = self._sock.recv(65536)
            except socket.timeout:
                raise ReplyTimeout(f"no reply to packID {want} within the timeout") from None
            if not chunk:
                raise ProtocolError("connection closed by the controller")
            self._pending.extend(self._stream.feed(chunk))

    def send_no_reply(self, frame):
        self._sock.sendall(encode(frame))

    def close(self):
        try:
            self._sock.close()
        except OSError:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class DirectTransport:
    """Talks to a FakeController in the same process, in simulated time.
    Each exchange advances the shared clock by `round_trip` seconds, like a real poll."""

    def __init__(self, fake, clock, round_trip=0.016):
        self.fake, self.clock, self.round_trip = fake, clock, round_trip
        self.stale_replies = 0

    def request(self, frame, timeout=None):
        if frame.get("packID") is None:
            raise ValueError("a frame without packID gets no reply; use send_no_reply")
        self.clock.sleep(self.round_trip)
        reply = self.fake.handle(json.loads(encode(frame)))      # through JSON, as on the wire
        if reply is None:
            self.clock.sleep(self.timeout_for(timeout))
            raise ReplyTimeout(f"no reply to packID {frame['packID']} within the timeout")
        return json.loads(encode(reply))

    def timeout_for(self, timeout):
        return 3.0 if timeout is None else timeout

    def send_no_reply(self, frame):
        self.fake.handle(json.loads(encode(frame)))

    def close(self):
        pass
