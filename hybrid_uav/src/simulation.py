# ================================================================================#
# OLD Code
# ================================================================================#
# import numpy as np
# import pandas as pd
# from .models import SimulationParameters, SimulationResult, ControllerType
#
#
# def _load_profile(p):
#     if not p.mission:
#         raise ValueError("مأموریت حداقل باید یک مرحله داشته باشد.")
#     loads = []
#     for phase in p.mission:
#         if phase.duration_min <= 0 or phase.load_kw < 0:
#             raise ValueError("مدت مراحل باید مثبت و بار نامنفی باشد.")
#         n = max(1, int(np.ceil(phase.duration_min * 60 / p.dt_s)))
#         loads.extend([phase.load_kw] * n)
#     return np.asarray(loads, dtype=float)
#
#
# def _soc_next(soc, pb, p, dt_h):
#     if pb >= 0:
#         return soc - pb * dt_h / (p.battery_capacity_kwh * p.discharge_efficiency)
#     return soc - pb * dt_h * p.charge_efficiency / p.battery_capacity_kwh
#
#
# def _fc_step(fc, reference, p):
#     alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
#     desired = fc + alpha * (reference - fc)
#     max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
#     return float(np.clip(fc + np.clip(desired - fc, -max_delta, max_delta), p.fc_min_kw, p.fc_max_kw))
#
#
# def _rule_ref(load, soc, p):
#     desired_batt = .25 if soc > p.target_soc + .05 else (-.20 if soc < p.target_soc - .05 else 0)
#     return float(np.clip(load - desired_batt, p.fc_min_kw, p.fc_max_kw))
#
#
# def _dp_policy(loads, p):
#     # Finite-horizon DP on discretized SOC and FC power states.
#     ns, nf = 31, 11
#     sg = np.linspace(p.min_soc, p.max_soc, ns)
#     fg = np.linspace(p.fc_min_kw, p.fc_max_kw, nf)
#     policy = np.zeros((len(loads), ns, nf))
#     nxt = p.terminal_soc_weight * (sg[:, None] - p.target_soc) ** 2 * np.ones((1, nf))
#     dt_h = p.dt_s / 3600
#     max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
#     alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
#     for k in range(len(loads) - 1, -1, -1):
#         cur = np.full((ns, nf), np.inf)
#         for si, soc in enumerate(sg):
#             for fi, fc in enumerate(fg):
#                 for ai, ref in enumerate(fg):
#                     fc2 = fc + alpha * (ref - fc)
#                     fc2 = fc + np.clip(fc2 - fc, -max_delta, max_delta)
#                     f2 = int(np.argmin(abs(fg - fc2)))
#                     actual_fc = fg[f2]
#                     pb = loads[k] - actual_fc
#                     # Respect physical battery charge/discharge power limits in prediction.
#                     max_dis = max(0, (soc - p.min_soc) * p.battery_capacity_kwh * p.discharge_efficiency / dt_h)
#                     max_ch = max(0, (p.max_soc - soc) * p.battery_capacity_kwh / (p.charge_efficiency * dt_h))
#                     if pb > max_dis + 1e-10 or pb < -max_ch - 1e-10: continue
#                     s2 = _soc_next(soc, pb, p, dt_h)
#                     if not p.min_soc - 1e-9 <= s2 <= p.max_soc + 1e-9: continue
#                     s2i = int(np.argmin(abs(sg - s2)))
#                     h2 = actual_fc / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h
#                     stage = h2 + p.soc_weight * (s2 - p.target_soc) ** 2 * dt_h + p.ramp_weight * (actual_fc - fc) ** 2
#                     cur[si, fi] = min(cur[si, fi], stage + nxt[s2i, f2])
#                 if not np.isfinite(cur[si, fi]):
#                     cur[si, fi] = 1e8
#                 # Store reference that minimizes the transition cost.
#                 best = 0;
#                 best_cost = np.inf
#                 for ai, ref in enumerate(fg):
#                     fc2 = fc + alpha * (ref - fc)
#                     fc2 = fc + np.clip(fc2 - fc, -max_delta, max_delta)
#                     f2 = int(np.argmin(abs(fg - fc2)));
#                     actual_fc = fg[f2]
#                     pb = loads[k] - actual_fc
#                     max_dis = max(0, (soc - p.min_soc) * p.battery_capacity_kwh * p.discharge_efficiency / dt_h)
#                     max_ch = max(0, (p.max_soc - soc) * p.battery_capacity_kwh / (p.charge_efficiency * dt_h))
#                     if pb > max_dis + 1e-10 or pb < -max_ch - 1e-10: continue
#                     s2 = _soc_next(soc, pb, p, dt_h)
#                     if not p.min_soc <= s2 <= p.max_soc: continue
#                     s2i = int(np.argmin(abs(sg - s2)))
#                     cost = (actual_fc / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h
#                             + p.soc_weight * (s2 - p.target_soc) ** 2 * dt_h
#                             + p.ramp_weight * (actual_fc - fc) ** 2 + nxt[s2i, f2])
#                     if cost < best_cost: best_cost = cost; best = ai
#                 policy[k, si, fi] = fg[best]
#         nxt = cur
#     return sg, fg, policy
#
#
# def _mpc_ref(loads, k, soc, fc, p):
#     # Receding-horizon beam-search approximation of constrained MPC.
#     horizon = min(p.mpc_horizon, len(loads) - k)
#     actions = np.linspace(p.fc_min_kw, p.fc_max_kw, 7)
#     beam = [(soc, fc, 0.0, fc)]
#     dt_h = p.dt_s / 3600
#     max_delta = p.fc_ramp_kw_per_min * p.dt_s / 60
#     alpha = 1 - np.exp(-p.dt_s / p.fc_tau_s)
#     for j in range(horizon):
#         candidates = []
#         for s0, f0, cost, first in beam:
#             for ref in actions:
#                 f1 = f0 + alpha * (ref - f0)
#                 f1 = f0 + np.clip(f1 - f0, -max_delta, max_delta)
#                 pb = loads[k + j] - f1
#                 max_dis = max(0, (s0 - p.min_soc) * p.battery_capacity_kwh * p.discharge_efficiency / dt_h)
#                 max_ch = max(0, (p.max_soc - s0) * p.battery_capacity_kwh / (p.charge_efficiency * dt_h))
#                 if pb > max_dis + 1e-10 or pb < -max_ch - 1e-10: continue
#                 s1 = _soc_next(s0, pb, p, dt_h)
#                 if not p.min_soc - 1e-9 <= s1 <= p.max_soc + 1e-9: continue
#                 h2 = f1 / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h
#                 stage = h2 + p.soc_weight * (s1 - p.target_soc) ** 2 * dt_h + p.ramp_weight * (f1 - f0) ** 2
#                 candidates.append((s1, f1, cost + stage, ref if j == 0 else first))
#         if not candidates: break
#         beam = sorted(candidates, key=lambda x: x[2])[:35]
#     if not beam: return p.fc_max_kw
#     return min(beam, key=lambda x: x[2] + p.terminal_soc_weight * (x[0] - p.target_soc) ** 2)[3]
#
#
# def simulate(p: SimulationParameters, controller: ControllerType):
#     if p.battery_capacity_kwh <= 0 or p.dt_s <= 0 or p.fc_tau_s <= 0 or p.fc_ramp_kw_per_min <= 0:
#         raise ValueError("ظرفیت باتری، گام زمانی، ثابت زمانی و نرخ تغییر باید مثبت باشند.")
#     if not (
#             0 <= p.min_soc < p.max_soc <= 1 and p.min_soc <= p.initial_soc <= p.max_soc and p.min_soc <= p.target_soc <= p.max_soc):
#         raise ValueError("مقادیر SOC نامعتبر هستند.")
#     if not (0 < p.fc_efficiency <= 1 and 0 < p.charge_efficiency <= 1 and 0 < p.discharge_efficiency <= 1):
#         raise ValueError("راندمان‌ها باید بین صفر و یک باشند.")
#     if p.fc_max_kw <= p.fc_min_kw or not p.fc_min_kw <= p.fc_initial_kw <= p.fc_max_kw:
#         raise ValueError("محدوده توان پیل سوختی نامعتبر است.")
#     loads = _load_profile(p)
#     if controller == ControllerType.DP:
#         sg, fg, policy = _dp_policy(loads, p)
#     else:
#         sg = fg = policy = None
#
#     soc = p.initial_soc;
#     fc = p.fc_initial_kw;
#     h2 = 0.0;
#     rows = []
#     dt_h = p.dt_s / 3600
#     for k, load in enumerate(loads):
#         if controller == ControllerType.RULE_BASED:
#             ref = _rule_ref(load, soc, p)
#         elif controller == ControllerType.DP:
#             si = int(np.argmin(abs(sg - soc)));
#             fi = int(np.argmin(abs(fg - fc)))
#             ref = float(policy[k, si, fi])
#         else:
#             ref = _mpc_ref(loads, k, soc, fc, p)
#         fc = _fc_step(fc, ref, p)
#         requested_pb = load - fc
#         max_dis = max(0, (soc - p.min_soc) * p.battery_capacity_kwh * p.discharge_efficiency / dt_h)
#         max_ch = max(0, (p.max_soc - soc) * p.battery_capacity_kwh / (p.charge_efficiency * dt_h))
#         pb = float(np.clip(requested_pb, -max_ch, max_dis))
#         unserved = load - fc - pb
#         soc = float(np.clip(_soc_next(soc, pb, p, dt_h), p.min_soc, p.max_soc))
#         h2 += fc / (p.fc_efficiency * p.hydrogen_lhv_kwh_kg) * dt_h
#         rows.append((k * p.dt_s / 60, load, fc, pb, soc, h2, unserved))
#     df = pd.DataFrame(rows, columns=["time_min", "load_kw", "fc_kw", "battery_kw", "soc", "hydrogen_cumulative_kg",
#                                      "unserved_kw"])
#     metrics = {
#         "hydrogen_kg": float(h2), "final_soc": float(soc),
#         "initial_soc": float(p.initial_soc), "soc_delta": float(soc - p.initial_soc),
#         "unserved_kwh": float((df.unserved_kw.abs().sum()) * dt_h),
#         "max_unserved_kw": float(df.unserved_kw.abs().max()),
#         "duration_min": float(len(loads) * p.dt_s / 60),
#         "peak_fc_kw": float(df.fc_kw.max()),
#     }
#     return SimulationResult(df, metrics)
#
#
# def compare_controllers(p):
#     return {c.value: simulate(p, c) for c in ControllerType}
# ================================================================================#
# NEW Code
# ================================================================================#
# from dataclasses import dataclass
# import numpy as np
# import pandas as pd
# from .models import mission_profile,hydrogen_rate_g_s
# from .controllers import rule_controller, dp_policy,dp_controller,mpc_controller,feasible_step
# from .config import PlantConfig,MissionConfig,OptimizerConfig
#
# @dataclass
# class SimulationResult:
#     data: pd.DataFrame
#     summary: dict
#
# def simulate(method, cfg,mission,opt,t,loads,dp_data=None):
#     cfg.validate(); mission.validate()
#     soc=cfg.soc_initial; p_fc=cfg.fc_min
#     h2=cfg.h2_initial_g
#     rows=[]
#     for k in range(len(t)-1):
#         dt=float(t[k+1]-t[k])
#         if method=="Rule-Based":
#             ref=rule_controller(soc,p_fc,loads[k],dt,cfg)
#         elif method=="DP(Dynamic-Programming)":
#             ref=dp_controller(k,soc,p_fc,dp_data)
#         elif method=="MPC(Model-Predictive-Control)":
#             end=min(len(loads),k+opt.mpc_horizon)
#             ref=mpc_controller(soc,p_fc,loads[k:end],dt,cfg,opt)
#         else: raise ValueError("روش ناشناخته")
#         print(f"DEBUG - Selected method: {method!r}")
#     step=feasible_step(soc,p_fc,ref,loads[k],dt,cfg)
#     if step is None:
#         #If no feasible command exists, saturate battery contribution and record unmet load.
#         pnext=p_fc
#         desired=loads[k]/(1-cfg.converter_loss)-pnext
#         pbatt=float(np.clip(desired,-cfg.battery_charge_max,cfg.battery_discharge_max))
#         snext = float(
#             np.clip(__import__("src.models", fromlist=["battery_step"]).battery_step(soc, pbatt, dt, cfg), cfg.soc_min,
#                     cfg.soc_max))
#         unmet = max(0.0, loads[k] / (1 - cfg.converter_loss) - pnext - pbatt)
#     else:
#         pnext, pbatt, snext = step;
#         unmet = 0.0
#     rate = hydrogen_rate_g_s(pnext, cfg)
#     h2 = max(0.0, h2 - rate * dt)
#     rows.append({"time_s": t[k], "load_power_w": loads[k], "fc_power_w": pnext,
#                  "battery_power_w": pbatt, "soc": soc, "h2_remaining_g": h2,
#                  "h2_rate_g_s": rate, "unmet_power_w": unmet})
#     soc, p_fc = snext, pnext
#
#     df = pd.DataFrame(rows)
#     consumed = cfg.h2_initial_g - h2
#     dP = df.fc_power_w.diff().dropna()
#     summary = {"روش": method, "هیدروژن مصرفی (g)": consumed, "SOC نهایی (%)": soc * 100,
#                "انرژی تأمین‌نشده (Wh)": float(df.unmet_power_w.sum() * mission.dt / 3600),
#                "RMS تغییر توان پیل (W)": float(np.sqrt(np.mean(dP.to_numpy() ** 2))) if len(dP) else 0.0,
#                "حداقل SOC (%)": float(df.soc.min() * 100),
#                "توان متوسط پیل (W)": float(df.fc_power_w.mean())}
#     return SimulationResult(df, summary)
#
# def run_comparison(cfg,mission,opt):
#     t,loads=mission_profile(mission)
#     dp=dp_policy(loads,mission.dt,cfg,opt)
#     out={}
#     for method in ["Rule-based","DP","MPC"]:
#         out[method]=simulate(method,cfg,mission,opt,t,loads,dp)
#     return out


from dataclasses import dataclass

import numpy as np
import pandas as pd

from .models import (
    mission_profile,
    hydrogen_rate_g_s,
    battery_step,
)

from .controllers import (
    rule_controller,
    dp_policy,
    dp_controller,
    mpc_controller,
    feasible_step,
)

from .config import (
    PlantConfig,
    MissionConfig,
    OptimizerConfig,
)


@dataclass
class SimulationResult:
    data: pd.DataFrame
    summary: dict


# ============================================================
# Simulation Method Names
# ============================================================

METHOD_ALIASES = {
    "Rule-Based": "Rule-Based",
    "Rule-based": "Rule-Based",
    "rule-based": "Rule-Based",

    "DP": "DP(Dynamic-Programming)",
    "DP(Dynamic-Programming)": "DP(Dynamic-Programming)",

    "MPC": "MPC(Model-Predictive-Control)",
    "MPC(Model-Predictive-Control)": "MPC(Model-Predictive-Control)",
}


# ============================================================
# Main Simulation Function
# ============================================================

def simulate(method, cfg, mission, opt, t, loads, dp_data=None):
    # Validate configurations
    cfg.validate()
    mission.validate()

    # Normalize method name
    method = METHOD_ALIASES.get(method, method)

    supported_methods = [
        "Rule-Based",
        "DP(Dynamic-Programming)",
        "MPC(Model-Predictive-Control)",
    ]

    if method not in supported_methods:
        raise ValueError(
            f"روش ناشناخته: {method!r}. "
            f"روش‌های مجاز: {supported_methods}"
        )

    # Initial conditions
    soc = cfg.soc_initial
    p_fc = cfg.fc_min
    h2 = cfg.h2_initial_g

    rows = []

    # ========================================================
    # Time Simulation Loop
    # ========================================================

    for k in range(len(t) - 1):

        dt = float(t[k + 1] - t[k])

        if dt <= 0:
            raise ValueError(
                f"گام زمانی نامعتبر در اندیس {k}: {dt}"
            )

        # ----------------------------------------------------
        # Controller Selection
        # ----------------------------------------------------

        if method == "Rule-Based":

            ref = rule_controller(
                soc,
                p_fc,
                loads[k],
                dt,
                cfg,
            )

        elif method == "DP(Dynamic-Programming)":

            if dp_data is None:
                raise ValueError(
                    "داده‌های Dynamic Programming موجود نیستند."
                )

            ref = dp_controller(
                k,
                soc,
                p_fc,
                dp_data,
            )

        elif method == "MPC(Model-Predictive-Control)":

            end = min(
                len(loads),
                k + opt.mpc_horizon,
            )

            ref = mpc_controller(
                soc,
                p_fc,
                loads[k:end],
                dt,
                cfg,
                opt,
            )

        # ----------------------------------------------------
        # Feasibility Check
        # ----------------------------------------------------

        step = feasible_step(
            soc,
            p_fc,
            ref,
            loads[k],
            dt,
            cfg,
        )

        if step is None:

            # No feasible command:
            # Saturate battery contribution.

            pnext = p_fc

            desired = (
                    loads[k] / (1 - cfg.converter_loss)
                    - pnext
            )

            pbatt = float(
                np.clip(
                    desired,
                    -cfg.battery_charge_max,
                    cfg.battery_discharge_max,
                )
            )

            snext = float(
                np.clip(
                    battery_step(
                        soc,
                        pbatt,
                        dt,
                        cfg,
                    ),
                    cfg.soc_min,
                    cfg.soc_max,
                )
            )

            unmet = max(
                0.0,
                loads[k] / (1 - cfg.converter_loss)
                - pnext
                - pbatt,
            )

        else:

            pnext, pbatt, snext = step

            pnext = float(pnext)
            pbatt = float(pbatt)
            snext = float(snext)

            unmet = 0.0

        # ----------------------------------------------------
        # Hydrogen Consumption
        # ----------------------------------------------------

        rate = float(
            hydrogen_rate_g_s(
                pnext,
                cfg,
            )
        )

        h2_consumed = rate * dt

        h2 = max(
            0.0,
            h2 - h2_consumed,
        )

        # ----------------------------------------------------
        # Save Simulation Data
        # ----------------------------------------------------

        rows.append({

            "time_s": float(t[k]),

            "load_power_w": float(loads[k]),

            "fc_power_w": pnext,

            "battery_power_w": pbatt,

            "soc": soc,

            "h2_remaining_g": h2,

            "h2_rate_g_s": rate,

            "unmet_power_w": float(unmet),

        })

        # Update system states

        soc = snext
        p_fc = pnext

    # ========================================================
    # Results DataFrame
    # ========================================================

    df = pd.DataFrame(rows)

    if df.empty:
        raise ValueError(
            "شبیه‌سازی هیچ گام زمانی معتبری تولید نکرد."
        )

    # ========================================================
    # Performance Metrics
    # ========================================================

    consumed = cfg.h2_initial_g - h2

    # Fuel cell power variation
    dP = df["fc_power_w"].diff().dropna()

    rms_power_change = (
        float(np.sqrt(np.mean(dP.to_numpy() ** 2)))
        if len(dP) > 0
        else 0.0
    )

    # Unmet energy calculation using actual time steps
    time_steps = np.diff(t).astype(float)

    unmet_energy_wh = float(
        np.sum(
            df["unmet_power_w"].to_numpy()
            * time_steps
        ) / 3600.0
    )

    # Final summary
    summary = {

        "روش": method,

        "هیدروژن مصرفی (g)": float(consumed),

        "SOC نهایی (%)": float(soc * 100),

        "انرژی تأمین‌نشده (Wh)": unmet_energy_wh,

        "RMS تغییر توان پیل (W)": rms_power_change,

        "حداقل SOC (%)": float(
            df["soc"].min() * 100
        ),

        "توان متوسط پیل (W)": float(
            df["fc_power_w"].mean()
        ),

    }

    return SimulationResult(
        data=df,
        summary=summary,
    )


# ============================================================
# Comparison Between Control Strategies
# ============================================================

def run_comparison(cfg, mission, opt):
    # Generate mission profile
    t, loads = mission_profile(mission)

    # Dynamic Programming optimization
    dp = dp_policy(
        loads,
        mission.dt,
        cfg,
        opt,
    )

    # Supported simulation methods
    methods = [
        "Rule-Based",
        "DP(Dynamic-Programming)",
        "MPC(Model-Predictive-Control)",
    ]

    results = {}

    # Run all simulation methods
    for method in methods:
        results[method] = simulate(
            method=method,
            cfg=cfg,
            mission=mission,
            opt=opt,
            t=t,
            loads=loads,
            dp_data=dp,
        )

    return results
