from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from typing import Any, DefaultDict, Dict, List

import numpy as np


@dataclass(frozen=True)
class RadioMessage:
    sender_id: int
    recipient_id: int
    deliver_at_s: float
    payload: Any
    size_bytes: int


class CommunicationNetwork:
    speed_of_light_mps = 299792458.0

    def __init__(
        self,
        reliability: float,
        base_latency_s: float,
        seed: int,
        bitrate_bps: float = 250000.0,
        packet_overhead_bytes: int = 64,
    ) -> None:
        if bitrate_bps <= 0.0:
            raise ValueError("Radio bitrate must be positive")
        self.reliability = reliability
        self.base_latency_s = base_latency_s
        self.bitrate_bps = bitrate_bps
        self.packet_overhead_bytes = packet_overhead_bytes
        self.random = np.random.default_rng(seed)
        self._inboxes: DefaultDict[int, List[RadioMessage]] = defaultdict(list)
        self._tokens: DefaultDict[int, float] = defaultdict(lambda: self.capacity_bytes)
        self._token_time: Dict[int, float] = {}
        self._transmission_end: DefaultDict[int, float] = defaultdict(float)
        self.capacity_bytes = bitrate_bps * 0.5 / 8.0
        self.sent = 0
        self.accepted = 0
        self.delivered = 0
        self.dropped = 0
        self.bandwidth_dropped = 0
        self.link_dropped = 0
        self.range_dropped = 0
        self.bytes_queued = 0

    def _packet_size(self, payload: Any) -> int:
        payload_sizes = {"Bid": 48, "Task": 144}
        return self.packet_overhead_bytes + payload_sizes.get(type(payload).__name__, 96)

    def _reserve(self, sender_id: int, size_bytes: int, now_s: float) -> bool:
        elapsed = max(0.0, now_s - self._token_time.get(sender_id, now_s))
        self._tokens[sender_id] = min(
            self.capacity_bytes,
            self._tokens[sender_id] + elapsed * self.bitrate_bps / 8.0,
        )
        self._token_time[sender_id] = now_s
        if self._tokens[sender_id] < size_bytes:
            return False
        self._tokens[sender_id] -= size_bytes
        return True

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
        if distance_m > radio_range_m:
            self.dropped += 1
            self.range_dropped += 1
            return False
        size_bytes = self._packet_size(payload)
        if not self._reserve(sender_id, size_bytes, now_s):
            self.dropped += 1
            self.bandwidth_dropped += 1
            return False
        start_s = max(now_s, self._transmission_end[sender_id])
        serialization_s = size_bytes * 8.0 / self.bitrate_bps
        self._transmission_end[sender_id] = start_s + serialization_s
        self.bytes_queued += size_bytes
        if self.random.random() > self.reliability:
            self.dropped += 1
            self.link_dropped += 1
            return False
        latency = (
            start_s - now_s
            + serialization_s
            + self.base_latency_s
            + distance_m / self.speed_of_light_mps
            + self.random.uniform(0.0, 0.02)
        )
        self._inboxes[recipient_id].append(RadioMessage(sender_id, recipient_id, now_s + latency, payload, size_bytes))
        self.accepted += 1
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
