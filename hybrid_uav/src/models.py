# from dataclasses import dataclass, field
# from enum import Enum
# from typing import List
# import pandas as pd
#
#
# class ControllerType(Enum):
#     RULE_BASED = "Rule-Based"
#     DP = "Dynamic Programming"
#     MPC = "MPC"
#
#
# @dataclass
# class MissionPhase:
#     name: str
#     duration_min: float
#     load_kw: float
#
#
# @dataclass
# class SimulationParameters:
#     battery_capacity_kwh: float = 1.2
#     initial_soc: float = .80
#     target_soc: float = .65
#     min_soc: float = .20
#     max_soc: float = .95
#     charge_efficiency: float = .95
#     discharge_efficiency: float = .95
#     fc_min_kw: float = 0.0
#     fc_max_kw: float = 2.5
#     fc_initial_kw: float = .5
#     fc_efficiency: float = .50
#     fc_tau_s: float = 8.0
#     fc_ramp_kw_per_min: float = 3.0
#     hydrogen_lhv_kwh_kg: float = 33.33
#     dt_s: float = 5.0
#     mpc_horizon: int = 8
#     soc_weight: float = 2.0
#     ramp_weight: float = .05
#     terminal_soc_weight: float = 100.0
#     mission: List[MissionPhase] = field(default_factory=list)
#
# @dataclass
# class SimulationResult:
#     data: pd.DataFrame
#     metrics: dict
#

import numpy as np
from .config import PlantConfig, MissionConfig

def mission_profile(m: MissionConfig):
    m.validate()
    n=max(2,int(round(m.duration_s/m.dt))+1)
    t=np.linspace(0,m.duration_s,n)
    # Phase fractions: takeoff 5%, climb 15%, cruise 55%, maneuver 15%, landing 10%.
    f=np.array([0.05,0.15,0.55,0.15,0.10])
    edges=np.cumsum(f)*m.duration_s
    p=np.select([t<=edges[0],t<=edges[1],t<=edges[2],t<=edges[3]],
                [m.takeoff_w,m.climb_w,m.cruise_w,m.maneuver_w],default=m.landing_w).astype(float)
    return t,p

def fc_step(p_fc, p_ref, dt, cfg: PlantConfig):
    """First-order actuator with symmetric ramp-rate and power saturation."""
    p_ref=float(np.clip(p_ref,cfg.fc_min,cfg.fc_max))
    lagged=p_fc+(p_ref-p_fc)*(1-np.exp(-dt/cfg.tau_fc))
    max_delta=cfg.ramp_fc*dt
    return float(np.clip(lagged,p_fc-max_delta,p_fc+max_delta))

def hydrogen_rate_g_s(p_fc_w, cfg: PlantConfig):
    """LHV-based system fuel flow: electrical stack power / (eta_e * LHV)."""
    return max(0.0,float(p_fc_w))/(cfg.fc_efficiency*cfg.h2_lhv_j_g)

def battery_step(soc, p_batt_bus_w, dt, cfg: PlantConfig):
    """Positive battery power means discharge; negative means charge."""
    if p_batt_bus_w >= 0:
        delta=(p_batt_bus_w/cfg.eta_discharge)*dt/(cfg.battery_wh*3600)
    else:
        delta=(p_batt_bus_w*cfg.eta_charge)*dt/(cfg.battery_wh*3600)
    return float(soc-delta)

def required_source_power(load_w,cfg):
    return max(0.0,float(load_w))/(1.0-cfg.converter_loss)