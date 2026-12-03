"""
flow_client.py - talk to the flow process (flow_control.py serve) from another process,
e.g. the temperature loop / PiTFT UI. Standard library only: no gpiod, no numpy.

    from flow_client import FlowClient

    fc = FlowClient()                         # 127.0.0.1:5725
    s = fc.set_targets(hot=180, cold=120)     # mL/min; returns the flow state
    s["hot"]["q"], s["hot"]["mode"], s["hot"]["fault"]
    fc.state()                                # read only
    fc.reset_faults()
    fc.stop_pumps()                           # both targets 0
    fc.close()

Keep calling set_targets() (or ping()) at least every 2 s: the flow process stops both pumps
when it hears nothing for TARGET_TIMEOUT_S, so a crashed client cannot leave them running.
Calls raise FlowClientError if the flow process is not reachable (after one reconnect attempt).

State format (per loop "hot" / "cold"):
    {"target": mL/min, "q": measured mL/min, "pwm": %, "mode": "OFF|PURGE|OPEN|CLOSED|FAULT",
     "fault": str | None, "warning": str | None, "e": mL/min, "integ": %, "n": pulses in FIR}
plus "t", "lag_ms", "lag_max_ms", "running", "targets_age_s", "error".
"""

import json
import socket
from typing import Optional

HOST, PORT = "127.0.0.1", 5725


class FlowClientError(ConnectionError):
    pass


class FlowClient:
    def __init__(self, host: str = HOST, port: int = PORT, timeout_s: float = 0.5):
        self.addr = (host, port)
        self.timeout_s = timeout_s
        self._sock: Optional[socket.socket] = None
        self._rf = None

    # ---- API ----
    def set_targets(self, hot: Optional[float] = None, cold: Optional[float] = None) -> dict:
        """Targets in mL/min (None = leave unchanged). Returns the flow state."""
        req = {"cmd": "set"}
        if hot is not None:
            req["hot"] = float(hot)
        if cold is not None:
            req["cold"] = float(cold)
        return self._call(req)["state"]

    def state(self) -> dict:
        return self._call({"cmd": "state"})["state"]

    def reset_faults(self) -> dict:
        return self._call({"cmd": "reset"})["state"]

    def stop_pumps(self) -> dict:
        return self._call({"cmd": "stop"})["state"]

    def ping(self) -> None:
        """Keep-alive without changing targets."""
        self._call({"cmd": "ping"})

    def close(self) -> None:
        for x in (self._rf, self._sock):
            try:
                if x:
                    x.close()
            except OSError:
                pass
        self._sock = self._rf = None

    def __enter__(self) -> "FlowClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- internals ----
    def _connect(self) -> None:
        self.close()
        self._sock = socket.create_connection(self.addr, timeout=self.timeout_s)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._rf = self._sock.makefile("rb")

    def _call(self, req: dict) -> dict:
        data = (json.dumps(req) + "\n").encode()
        for attempt in (1, 2):
            try:
                if self._sock is None:
                    self._connect()
                self._sock.sendall(data)
                line = self._rf.readline()
                if not line:
                    raise ConnectionError("flow process closed the connection")
                rep = json.loads(line)
                if not rep.get("ok"):
                    raise FlowClientError(rep.get("error", "flow process error"))
                return rep
            except FlowClientError:
                raise
            except (OSError, ValueError) as e:
                self.close()
                if attempt == 2:
                    raise FlowClientError(f"flow process not reachable at {self.addr[0]}:{self.addr[1]}: {e}") from e
        raise FlowClientError("unreachable")
