"""Pydantic API schemas for warehouse_amr_system Backend."""

from __future__ import annotations

from pydantic import BaseModel, Field


class CreateTaskRequest(BaseModel):
    pickup_station: str | None = Field(default=None, description="Inbound station ID (e.g., INBOUND_1)")
    dropoff_station: str | None = Field(default=None, description="Sorting station ID (e.g., SORTING_A)")
    priority: int = Field(default=2, ge=1, le=4, description="1=LOW, 2=NORMAL, 3=HIGH, 4=URGENT")
    parcel_id: str | None = Field(default=None)


class AutoTaskConfigRequest(BaseModel):
    enabled: bool
    interval_sec: float = Field(default=12.0, ge=2.0, le=300.0)
    seed: int = Field(default=42)


class BatteryOverrideRequest(BaseModel):
    battery_pct: float = Field(ge=0.0, le=100.0)


class ControlResponse(BaseModel):
    success: bool
    message: str
    result: dict | None = None
