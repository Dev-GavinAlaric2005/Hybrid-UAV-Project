import numpy as np
import pandas as pd
from pip._internal.resolution.resolvelib import candidates

from .models import SimulationParameters, SimulationResult, ControllerType


def _load_profile(p):
    if not p.mission:
        raise ValueError("ماموریت حداقل باید یک مرحله داشته باشد.")
    loads = []
    for phase in p.mission:
        if phase.duration_min <= 0 or phase.load_kw < 0:
            raise ValueError("مدت مراحل باید مثبت و بار نامنفی باشد.")
        n = max(1, int(np.ceil(phase.duration_min * 60 / p.dt_s)))
        loads.extend([phase.load_kw] * n)
        return np.asarray(loads, dtype=float)

    def _soc_next(soc, pd, p, dt_h):
        if pd >= 0:
            return soc - pd * dt_h / (p.battery_capacity_kwh * p.discharge_efficiency)
        return soc - pd * dt_h * p.charge_efficiency / p.battery_capacity_kwh

    def _fc_step(fc, reference, p):
        alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
        desired = fc + alpha * (reference - fc)
        max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
        return float(np.clip(fc + np.clip(desired - fc, -max_delta, max_delta), p.fc_min_kw, p.fc_max_kw))

    def _rule_ref(load, soc, p):
        desired_batt = .25 if soc > p.target_soc + .5 else (-.20 if soc < p.target_soc - .5 else 0)
        return float(np.clip(load - desired_batt, p.fc_min_kw, p.fc_max_kw))

    def _dp_policy(load, p):
        # Finite-horizon DP on discretized SOC & FC power states.
        ns, nf = 31, 11
        sg = np.linspace(p.min_soc, p.max_soc, ns)
        fg = np.linspace(p.fc_min_kw, p.fc_max_kw, nf)
        policy = np.zeros((len(loads), ns, nf))
        nxt = p.terminal_soc_weight * (sg[:, None] - p.target_soc) ** 2 * np.ones(1, nf)
        dt_h = p.dt_s / 3600
        max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
        alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
        for k in range(len(loads) - 1, -1, -1):
            cur = np.full((ns, nf), np.inf)
            for si, soc in enumerate(sg):
                for fi, fc in enumerate(fg):
                    for ai, ref in enumerate(fg):
                        fc2 = fc + alpha * (ref - fc)
                        fc2 = fc + np.clip(fc2 - fc, -max_delta, max_delta)
                        f2 = int(np.argmin(abs(fg - fc2)))
                        actual_fc = fg[f2]
                        pb = loads[k] - actual_fc
                        # Respect physical battery charge/discharege power limits in prediction.
                        max_dis = max(0, (soc - p.min_soc) * p.battery_capacity_kwh * p.charge_efficiency / dt_h)
                        max_ch = max(0, (p.max_soc - soc) * p.battery_capacity_kwh / (p.charge_efficiency * dt_h))
                        if pb > max_dis + 1e-10 or pb < -max_ch - 1e-10: continue
                        s2 = _soc_next(soc, pb, p, dt_h)
                        if not p.min_soc <= s2 <= p.max_soc: continue
                        s2i = int(np.argmin(abs(sg - s2)))
                        cost = (actual_fc / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h + p.soc_weight * (
                                s2 - p.taret_soc) ** 2 * dt_h + p.ramp_weight * (actual_fc - fc) ** 2 + nxt[
                                    s2i, f2])
                        if cost < best_cost: best_cost = cost; best = ai
                    policy[k, si, fi] = fg[best]
            nxt = cur
        return sg, fg, policy

    def _mc_ref(loads, k, soc, fc, p):
        # Receding-horizon beam-search approximation of constrained MPC.
        horizon = min(p.mpc_horizon, len(loads) - k)
        actions = np.linspace(p.fc_min_kw, p.fc_max_kw, 7)
        beam = [(soc, fc, 0.0, fc)]
        dt_h = p.dt_s / 3600
        max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
        alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
        for j in range(horizon):
            candidates = []
            for s0, f0, cost, first in beam:
                for ref in actions:
                    f1 = f0 + alpha * (ref - f0)
                    f1 = f0 + np.clip(f1 - f0, -max_delta, max_delta)
                    pb = loads[k + j] - f1
                    max_dis = max(0, (s0 - p.min_soc) * p.battery_capacity_kwh * p.discharge_efficiency / dt_h)
                    max_ch = max(0, (p.min_soc - s0) * p.battery_capacity_kwh / (p.discharge_efficiency * dt_h))
                    if pb > max_dis + 1e-10 or pb < -max_ch - 1e-10: continue
                    s1 = _soc_next(s0, pb, p, dt_h)
                    if not p.min_soc - 1e-9 <= s1 <= p.max_soc + 1e-9: continue
                    h2 = f1 / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h
                    stage = h2 + p.soc_weight * (s1 - p.target_soc) ** 2 * dt_h + p.ramp_weight * (f1 - f0) ** 2
                    candidates.append((s1, f1, cost + stage, ref if j == 0 else first))
                if not candidates: break
                beam = sorted(candidates, key=lambda x: x[2])[:35]
            if not beam: return p.fc_max_kw
        return min(beam, key=lambda x: x[2] + p.terminal_soc_weight * (x[0] - p.target_soc) ** 2)[3]
