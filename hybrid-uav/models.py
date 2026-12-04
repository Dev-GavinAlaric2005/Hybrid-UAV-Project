from dataclasses import dataclass, field
from enum import Enum
from typing import List
import pandas as pd


class ControllerType(Enum):
    RULE_BASED = "Rule-Based"
    DP = "Dynamic Programming"
    MPC = "MPC"


@dataclass
class MissionPhase:
    name: str
    duration_min: float
    load_kw: float


@dataclass
class SimulationParameters:
    battry_capacity_kwh: float = 1.2
    initial_soc: float = .80
    target_soc: float = .65
    min_soc: float = .20
    max_soc: float = .95
    charge_efficiency: float = .95
    discharge_efficiency: float = .95
    fc_min_kw: float = 0.0
    fc_max_kw: float = 2.5
    fc_initial_kw: float = .5
    fc_efficiency: float = .50
    fc_tau_s: float = 8.0
    fc_ramp_kw_per_min: float = 3.0
    hydrogen_lhv_kwh_kg: float = 33.33
    dt_s: float = 5.0
    mpc_horizon: int = 8
    soc_weight: float = 2.0
    ramp_weight: float = .05
    terminal_soc_weight: float = 100.0
    mission: List[MissionPhase] = field(default_factory=list)

    @dataclass
    class SimulationResult:
        data: pd.DataFrame
        metrics: dict
