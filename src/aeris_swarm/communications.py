from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from typing import Any, DefaultDict, List

import numpy as np


@dataclass(frozen=True)
class RadioMessage:
    sender_id: int
    recipient_id: int
    deliver_at_s: float
    payload: Any


class CommunicationNetwork:
    def __init__(self, reliability: float, base_latency_s: float, seed: int) -> None:
        self.reliability = reliability
        self.base_latency_s = base_latency_s
        self.random = np.random.default_rng(seed)
        self._inboxes: DefaultDict[int, List[RadioMessage]] = defaultdict(list)
        self.sent = 0
        self.delivered = 0
        self.dropped = 0

    def send(
        self,
        sender_id: int,
        recipient_id: int,
        distance_m: float,
        radio_range_m: float,
        payload: Any,
        now_s: float,
    ) -> bool:
        self.sent += 1
        if distance_m > radio_range_m or self.random.random() > self.reliability:
            self.dropped += 1
            return False
        latency = self.base_latency_s + distance_m / 299792458.0 + self.random.uniform(0.0, 0.02)
        self._inboxes[recipient_id].append(RadioMessage(sender_id, recipient_id, now_s + latency, payload))
        return True

    def receive(self, recipient_id: int, now_s: float) -> List[Any]:
        remaining: List[RadioMessage] = []
        received: List[Any] = []
        for message in self._inboxes[recipient_id]:
            if message.deliver_at_s <= now_s:
                received.append(message.payload)
                self.delivered += 1
            else:
                remaining.append(message)
        self._inboxes[recipient_id] = remaining
        return received
