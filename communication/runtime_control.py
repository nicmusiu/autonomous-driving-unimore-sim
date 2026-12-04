"""Nonblocking GUI runtime commands, with sockets owned by their event loops."""

import zmq


OPPONENTS_ENABLED = "opponents.enabled"
RESET_ATTEMPT = "reset.attempt"
RESET_FAILED = "reset.failed"
FMU_WAITING = "reset.fmu_waiting"


def opponent_pose_keys(index):
    return tuple(f"opponents.{index}.{axis}" for axis in ("x", "y", "yaw"))


class RuntimeControl:
    """A simulator-bound PULL socket or a GUI-connected PUSH socket."""

    @classmethod
    def bind(cls, endpoint):
        return cls(endpoint, simulator=True)

    @classmethod
    def connect(cls, endpoint):
        return cls(endpoint)
    def __init__(self, endpoint, *, simulator=False):
        self._reset_requested = False
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.PULL if simulator else zmq.PUSH)
        try:
            if simulator:
                self._socket.bind(endpoint)
                self.endpoint = self._socket.getsockopt_string(zmq.LAST_ENDPOINT)
            else:
                self._socket.setsockopt(zmq.IMMEDIATE, 1)
                self._socket.connect(endpoint)
        except BaseException:
            self.close()
            raise

    def send(self, enabled):
        return self._send(b"1" if enabled else b"0")

    def send_reset(self):
        return self._send(b"reset")

    def _send(self, message):
        try:
            self._socket.send(message, flags=zmq.DONTWAIT)
        except zmq.Again:
            return False
        return True

    def receive(self, enabled):
        # Bound work per tick even if a client floods the socket.
        for _ in range(32):
            if not self._socket.poll(0, zmq.POLLIN):
                break
            message = self._socket.recv(flags=zmq.DONTWAIT)
            if message in (b"0", b"1"):
                enabled = message == b"1"
            elif message == b"reset":
                self._reset_requested = True
        return enabled

    def take_reset(self):
        requested, self._reset_requested = self._reset_requested, False
        return requested

    def close(self):
        self._socket.close(linger=0)
        self._context.term()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
