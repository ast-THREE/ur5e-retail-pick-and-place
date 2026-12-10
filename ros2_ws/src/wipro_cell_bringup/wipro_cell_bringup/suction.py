"""Request simulated suction changes and wait for the matching acknowledgment."""

import time
from uuid import uuid4

import rclpy
from std_msgs.msg import String

SUCTION_COMMAND = "/cell/suction/command"
SUCTION_STATE = "/cell/suction/state"


class Suction:
    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(String, SUCTION_COMMAND, 10)
        self.subscription = node.create_subscription(String, SUCTION_STATE, self.on_state, 10)
        self.pending = None
        self.reply = None
        self.held = None

    def on_state(self, message):
        fields = message.data.split()
        if len(fields) != 4 or fields[0] != self.pending:
            return
        _, status, held, detail = fields
        self.held = None if held == "-" else held
        self.reply = (status == "ok", detail)

    def request(self, operation, item="-", timeout=5.0):
        self.pending = uuid4().hex
        self.reply = None
        message = String(data=f"{self.pending} {operation} {item}")
        deadline = time.monotonic() + timeout
        resend = 0.0
        try:
            while self.reply is None and rclpy.ok() and time.monotonic() < deadline:
                now = time.monotonic()
                if now >= resend:
                    self.publisher.publish(message)
                    resend = now + 0.4
                rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.reply is None:
                raise TimeoutError(f"No suction acknowledgment for {operation} {item}")
            return self.reply
        finally:
            self.pending = None

    def require(self, operation, item="-"):
        okay, detail = self.request(operation, item)
        expected = item if operation == "attach" else None
        if not okay or self.held != expected:
            raise RuntimeError(f"Suction {operation} {item}: {detail}, held={self.held}")
        return detail
