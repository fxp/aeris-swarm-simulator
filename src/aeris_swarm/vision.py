from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .models import DroneSpec, FlightMode, Squad, SwarmState, Task, TaskKind, Team
from .tracking import ConstantVelocityTrack


@dataclass(frozen=True)
class CameraConfig:
    width: int = 320
    height: int = 240
    horizontal_fov_deg: float = 90.0
    max_range_m: float = 350.0

    @property
    def focal_px(self) -> float:
        return self.width / (2.0 * np.tan(np.deg2rad(self.horizontal_fov_deg) / 2.0))


@dataclass
class CVTrack:
    track_id: int
    truth_id: Optional[int]
    center: np.ndarray
    velocity_px: np.ndarray
    width_px: float
    hits: int
    misses: int
    confidence: float
    world: ConstantVelocityTrack


class SyntheticCamera:
    def __init__(self, config: CameraConfig, specs: Sequence[DroneSpec], seed: int) -> None:
        self.config = config
        self.specs = specs
        self.random = np.random.default_rng(seed)

    def render(
        self,
        state: SwarmState,
        sensor_id: int,
        hint: np.ndarray,
    ) -> Tuple[np.ndarray, Dict[int, Tuple[np.ndarray, float]]]:
        config = self.config
        camera_position = state.positions[sensor_id]
        forward = hint - camera_position
        forward /= max(float(np.linalg.norm(forward)), 1e-9)
        right = np.cross(forward, np.asarray([0.0, 0.0, 1.0]))
        right /= max(float(np.linalg.norm(right)), 1e-9)
        up = np.cross(right, forward)
        vertical = np.linspace(45.0, 125.0, config.height, dtype=np.float64)[:, None]
        image = np.repeat(vertical, config.width, axis=1).astype(np.uint8)
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        rendered: Dict[int, Tuple[np.ndarray, float]] = {}
        enemy_team = Team.RED if state.teams[sensor_id] == Team.BLUE else Team.BLUE
        target_ids = np.flatnonzero((state.teams == enemy_team) & state.active)
        if target_ids.size:
            delta = state.positions[target_ids] - camera_position
            depths = delta @ forward
            horizontal = delta @ right
            vertical_offset = delta @ up
            focal = config.focal_px
            wheelbases = np.asarray([self.specs[int(state.spec_indices[target_id])].wheelbase_m for target_id in target_ids])
            safe_depths = np.maximum(depths, 1e-9)
            u_values = config.width / 2.0 + focal * horizontal / safe_depths
            v_values = config.height / 2.0 - focal * vertical_offset / safe_depths
            widths = focal * wheelbases / safe_depths
            valid = (
                (depths > 1.0) & (depths <= config.max_range_m)
                & (widths >= 2.0) & (widths <= 100.0)
                & (u_values >= 0.0) & (u_values < config.width)
                & (v_values >= 0.0) & (v_values < config.height)
            )
            for index in np.flatnonzero(valid):
                target_id = int(target_ids[index])
                u, v, width_px = float(u_values[index]), float(v_values[index]), float(widths[index])
                center = np.asarray([u, v])
                rendered[target_id] = (center, width_px)
                cv2.ellipse(
                    image,
                    (int(round(u)), int(round(v))),
                    (max(1, int(round(width_px / 2.0))), max(1, int(round(width_px / 6.0)))),
                    0.0,
                    0.0,
                    360.0,
                    (35, 35, 225),
                    -1,
                    cv2.LINE_AA,
                )
        noise = self.random.normal(0.0, 1.5, image.shape).astype(np.int16)
        image = np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)
        return image, rendered


class VisionSensor:
    def __init__(self, sensor_id: int, config: CameraConfig, specs: Sequence[DroneSpec], seed: int) -> None:
        self.sensor_id = sensor_id
        self.config = config
        self.specs = specs
        self.camera = SyntheticCamera(config, specs, seed)
        self.tracks: Dict[int, CVTrack] = {}
        self.next_track_id = 1
        self.previous_gray: Optional[np.ndarray] = None
        self.last_image: Optional[np.ndarray] = None
        self.last_time_s: Optional[float] = None
        self.detections = 0
        self.false_candidates = 0

    def _detect(self, image: np.ndarray) -> List[Tuple[np.ndarray, float, float]]:
        mask = cv2.inRange(image, np.asarray([0, 0, 135]), np.asarray([110, 110, 255]))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((2, 2), dtype=np.uint8))
        count, _, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
        detections = []
        for index in range(1, count):
            x, y, width, height, area = stats[index]
            if area < 2 or width < 1 or height < 1:
                continue
            aspect = width / height
            if 0.2 <= aspect <= 5.0:
                detections.append((centers[index], float(width), float(area)))
        return detections

    def _measure_world(self, state: SwarmState, hint: np.ndarray, center: np.ndarray, width_px: float, target_id: int) -> np.ndarray:
        camera_position = state.positions[self.sensor_id]
        forward = hint - camera_position
        forward /= max(float(np.linalg.norm(forward)), 1e-9)
        right = np.cross(forward, np.asarray([0.0, 0.0, 1.0]))
        right /= max(float(np.linalg.norm(right)), 1e-9)
        up = np.cross(right, forward)
        focal = self.config.focal_px
        wheelbase = self.specs[int(state.spec_indices[target_id])].wheelbase_m
        depth = focal * wheelbase / max(width_px, 1.0)
        ray = (
            forward
            + right * ((center[0] - self.config.width / 2.0) / focal)
            + up * ((self.config.height / 2.0 - center[1]) / focal)
        )
        return camera_position + ray * depth

    def _truth_association(
        self,
        center: np.ndarray,
        width: float,
        rendered: Dict[int, Tuple[np.ndarray, float]],
    ) -> Optional[int]:
        if not rendered:
            return None
        target_id = min(rendered, key=lambda key: float(np.linalg.norm(rendered[key][0] - center)))
        projected, _ = rendered[target_id]
        if np.linalg.norm(projected - center) <= max(10.0, width * 1.5):
            return target_id
        return None

    def process(self, state: SwarmState, hint: np.ndarray, now_s: float) -> None:
        image, rendered = self.camera.render(state, self.sensor_id, hint)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        detections = self._detect(image)
        self.detections += len(detections)
        dt_s = 0.2 if self.last_time_s is None else max(0.01, now_s - self.last_time_s)
        assigned = set()
        for center, width, _ in detections:
            truth_id = self._truth_association(center, width, rendered)
            if truth_id is None:
                self.false_candidates += 1
                continue
            candidates = [
                track for track in self.tracks.values()
                if track.track_id not in assigned and np.linalg.norm(track.center + track.velocity_px * dt_s - center) <= 40.0
            ]
            if candidates:
                track = min(candidates, key=lambda item: float(np.linalg.norm(item.center + item.velocity_px * dt_s - center)))
                previous = track.center.copy()
                track.velocity_px = 0.7 * track.velocity_px + 0.3 * (center - previous) / dt_s
                track.center = center
                track.width_px = width
                track.hits += 1
                track.misses = 0
                track.confidence = min(1.0, track.confidence + 0.15)
                track.truth_id = truth_id
            else:
                track = CVTrack(
                    track_id=self.next_track_id,
                    truth_id=truth_id,
                    center=center,
                    velocity_px=np.zeros(2),
                    width_px=width,
                    hits=1,
                    misses=0,
                    confidence=0.25,
                    world=ConstantVelocityTrack(self._measure_world(state, hint, center, width, truth_id), now_s),
                )
                self.next_track_id += 1
            track.world.update(self._measure_world(state, hint, center, width, truth_id), now_s)
            self.tracks[track.track_id] = track
            assigned.add(track.track_id)
        coasting = [track for track_id, track in self.tracks.items() if track_id not in assigned]
        optical_points = None
        optical_status = None
        optical_error = None
        if coasting and self.previous_gray is not None:
            points = np.asarray([track.center for track in coasting], dtype=np.float32).reshape(-1, 1, 2)
            optical_points, optical_status, optical_error = cv2.calcOpticalFlowPyrLK(
                self.previous_gray,
                gray,
                points,
                None,
                winSize=(21, 21),
                maxLevel=2,
            )
        for index, track in enumerate(coasting):
            track.misses += 1
            track.confidence = max(0.0, track.confidence - 0.15)
            if optical_points is not None and optical_status[index, 0] == 1 and optical_error[index, 0] < 12.0 and track.truth_id is not None:
                track.center = optical_points[index, 0]
                track.world.update(self._measure_world(state, hint, track.center, track.width_px, track.truth_id), now_s)
            if track.misses > 5:
                del self.tracks[track.track_id]
        self.previous_gray = gray
        self.last_image = image
        self.last_time_s = now_s


class VisionSystem:
    def __init__(self, specs: Sequence[DroneSpec], seed: int, config: Optional[CameraConfig] = None) -> None:
        self.specs = specs
        self.seed = seed
        self.config = config or CameraConfig()
        self.sensors: Dict[int, VisionSensor] = {}
        self.squad_by_id: Dict[int, Squad] = {}
        self.frames = 0

    def update(self, state: SwarmState, squads: Sequence[Squad], tasks: Sequence[Task]) -> List[Tuple[Squad, Task]]:
        self.squad_by_id = {squad.squad_id: squad for squad in squads}
        task_by_id = {task.task_id: task for task in tasks}
        observations: List[Tuple[Squad, Task]] = []
        for squad in squads:
            if squad.team != Team.BLUE or not state.active[squad.leader_id]:
                continue
            sensor_id = squad.leader_id
            if sensor_id not in self.sensors:
                self.sensors[sensor_id] = VisionSensor(sensor_id, self.config, self.specs, self.seed + sensor_id)
            sensor = self.sensors[sensor_id]
            hint = task_by_id[squad.task_id].position if squad.task_id in task_by_id else None
            if hint is None:
                if sensor.tracks:
                    track = max(sensor.tracks.values(), key=lambda item: item.confidence)
                    hint = track.world.position.copy()
                else:
                    angle = state.time_s * 0.25 + sensor_id
                    hint = state.positions[sensor_id] + np.asarray([np.cos(angle) * 200.0, np.sin(angle) * 200.0, -50.0])
            sensor.process(state, hint, state.time_s)
            self.frames += 1
            for local_track_id, track in sensor.tracks.items():
                if track.hits < 2:
                    continue
                global_track_id = 20000 + sensor_id * 1000 + local_track_id
                observations.append((squad, Task(
                    task_id=global_track_id,
                    team=Team.BLUE,
                    kind=TaskKind.OBSERVE,
                    position=track.world.position,
                    radius_m=18.0,
                    value=4.0,
                    created_at=state.time_s,
                    expires_at=state.time_s + 2.5,
                    velocity=track.world.velocity,
                )))
        return observations

    def engagement_for(self, blue_id: int, state: SwarmState) -> Optional[Tuple[int, np.ndarray]]:
        squad = self.squad_by_id.get(int(state.squad_ids[blue_id]))
        if squad is None or squad.leader_id not in self.sensors:
            return None
        global_track_id = int(state.task_ids[blue_id])
        if global_track_id < 20000:
            return None
        local_track_id = global_track_id - squad.leader_id * 1000 - 20000
        track = self.sensors[squad.leader_id].tracks.get(local_track_id)
        if track is None or track.truth_id is None:
            return None
        if track.hits < 3 or track.misses > 1 or track.confidence < 0.6:
            return None
        return track.truth_id, track.world.position

    def metrics(self) -> Dict[str, Any]:
        tracks = [track for sensor in self.sensors.values() for track in sensor.tracks.values()]
        return {
            "camera_frames": self.frames,
            "camera_sensors": len(self.sensors),
            "detections": sum(sensor.detections for sensor in self.sensors.values()),
            "false_candidates": sum(sensor.false_candidates for sensor in self.sensors.values()),
            "active_tracks": len(tracks),
            "locked_tracks": sum(track.hits >= 3 and track.misses <= 1 and track.confidence >= 0.6 for track in tracks),
            "coasting_tracks": sum(track.misses > 0 for track in tracks),
        }
