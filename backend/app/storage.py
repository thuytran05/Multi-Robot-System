"""Pluggable Storage Interface (File-backed in-memory MVP; SQLite/PostgreSQL ready)."""

from __future__ import annotations

from abc import ABC, abstractmethod
import json
from pathlib import Path
from typing import Any


class StorageBackend(ABC):
    @abstractmethod
    def append_event(self, event: dict[str, Any]) -> None: ...

    @abstractmethod
    def get_events(self, limit: int = 100) -> list[dict[str, Any]]: ...

    @abstractmethod
    def save_benchmark_record(self, record: dict[str, Any]) -> None: ...

    @abstractmethod
    def list_benchmarks(self) -> list[dict[str, Any]]: ...


class FileBackedMemoryStorage(StorageBackend):
    """In-memory ring buffer + JSONL file persistence for events and benchmark runs."""

    def __init__(self, data_dir: Path, max_memory_events: int = 500) -> None:
        self.data_dir = data_dir
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.events_file = self.data_dir / "events.jsonl"
        self.benchmarks_file = self.data_dir / "benchmarks.jsonl"
        self.max_memory_events = max_memory_events
        self._events: list[dict[str, Any]] = []
        self._seen_keys: set[tuple[Any, ...]] = set()
        self._load_existing()

    def _load_existing(self) -> None:
        if self.events_file.exists():
            lines = self.events_file.read_text(encoding="utf-8").splitlines()[-self.max_memory_events:]
            for ln in lines:
                try:
                    ev = json.loads(ln)
                    self._events.append(ev)
                    self._seen_keys.add((ev.get("timestamp"), ev.get("message")))
                except Exception:
                    continue

    def append_event(self, event: dict[str, Any]) -> None:
        key = (event.get("timestamp"), event.get("message"))
        if key in self._seen_keys:
            return
        self._seen_keys.add(key)
        self._events.append(event)
        if len(self._events) > self.max_memory_events:
            self._events = self._events[-self.max_memory_events:]
        try:
            with self.events_file.open("a", encoding="utf-8") as f:
                f.write(json.dumps(event) + "\n")
        except Exception:
            pass

    def get_events(self, limit: int = 100) -> list[dict[str, Any]]:
        return list(reversed(self._events[-limit:]))

    def save_benchmark_record(self, record: dict[str, Any]) -> None:
        with self.benchmarks_file.open("a", encoding="utf-8") as f:
            f.write(json.dumps(record) + "\n")

    def list_benchmarks(self) -> list[dict[str, Any]]:
        if not self.benchmarks_file.exists():
            return []
        out: list[dict[str, Any]] = []
        for ln in self.benchmarks_file.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(ln))
            except Exception:
                continue
        return out
