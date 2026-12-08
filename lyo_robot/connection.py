"""Retry startup connections without granting a driving lease."""

class ConnectionRetry:
    def __init__(self, interval=5.):
        self.interval = interval
        self.enabled = True
        self.next_attempt = 0.

    def request(self):
        self.enabled = True
        self.next_attempt = 0.

    def pause(self):
        self.enabled = False

    def due(self, now, *, busy=False):
        if not self.enabled or busy or now < self.next_attempt:
            return False
        self.next_attempt = now + self.interval
        return True
