import numpy as np
from pyparsing import actions
from scipy.optimize import minimize
from .models import fc_step, hydrogen_rate_g_s, battery_step


def feasible_step(soc, p_fc, p_ref, load, dt, cfg):
    """
    Evaluate one feasible energy-management transition.

    Positive battery power means discharge.
    Negative battery power means charging.
    """

    # Fuel-cell actual output after actuator dynamics
    pnext = fc_step(p_fc, p_ref, dt, cfg)

    # Required battery power at the DC bus
    required_power = load / (1.0 - cfg.converter_loss)
    pbatt = required_power - pnext

    # Check battery charge/discharge limits
    if (
            pbatt > cfg.battery_discharge_max + 1e-9
            or pbatt < -cfg.battery_charge_max - 1e-9
    ):
        return None

    # Calculate next battery SOC
    snext = battery_step(soc, pbatt, dt, cfg)

    # Check SOC constraints
    if (
            snext < cfg.soc_min - 1e-9
            or snext > cfg.soc_max + 1e-9
    ):
        return None

    return pnext, pbatt, snext


def rule_controller(soc, p_fc, load, dt, cfg):
    # Load-following reference with low-pass physical FC response; battery buffers residual.
    target = np.clip(load / (1 - cfg.converter_loss), cfg.soc_min, cfg.soc_max)
    return float(target)


def dp_policy(loads, dt, cfg, opt):
    """
    Finite-horizon Dynamic Programming
    Discretized states:
        SOC
        Actual fuel-cell power
    """

    ns = max(7, opt.dp_soc_points)
    nf = max(5, opt.dp_power_points)

    soc_grid = np.linspace(
        cfg.soc_min,
        cfg.soc_max,
        ns
    )

    fc_grid = np.linspace(
        cfg.fc_min,
        cfg.fc_max,
        nf
    )

    actions = fc_grid.copy()

    n = len(loads)

    # Terminal cost
    V = np.full(
        (ns, nf),
        np.inf,
        dtype=float
    )

    for i, soc in enumerate(soc_grid):
        V[i, :] = (
                opt.w_soc
                * 100.0
                * (soc - cfg.soc_target) ** 2
        )

    # IMPORTANT:
    # Policy must have three dimensions:
    # [time, SOC index, fuel-cell power index]

    policy = np.zeros(
        (n, ns, nf),
        dtype=int
    )

    # Backward dynamic programming
    for k in range(n - 1, -1, -1):

        Vnew = np.full_like(V, np.inf)

        for i, soc in enumerate(soc_grid):

            for j, p_fc in enumerate(fc_grid):

                best_cost = np.inf
                best_action = 0

                for action_idx, action in enumerate(actions):

                    step = feasible_step(
                        soc,
                        p_fc,
                        action,
                        loads[k],
                        dt,
                        cfg
                    )

                    if step is None:
                        continue

                    pnext, pbatt, snext = step

                    # Nearest discretized state
                    next_soc_idx = int(
                        np.argmin(
                            np.abs(soc_grid - snext)
                        )
                    )

                    next_fc_idx = int(
                        np.argmin(
                            np.abs(fc_grid - pnext)
                        )
                    )

                    # Hydrogen consumption
                    fuel_cost = (
                            hydrogen_rate_g_s(pnext, cfg)
                            * dt
                            * opt.w_h2
                    )

                    # Fuel-cell ramp penalty
                    ramp_cost = (
                            opt.w_ramp
                            * (pnext - p_fc) ** 2
                            / max(cfg.fc_max ** 2, 1.0)
                    )

                    # Total transition cost
                    total_cost = (
                            fuel_cost
                            + ramp_cost
                            + V[next_soc_idx, next_fc_idx]
                    )

                    if total_cost < best_cost:
                        best_cost = total_cost
                        best_action = action_idx

                Vnew[i, j] = best_cost

                policy[k, i, j] = best_action

        V = Vnew

    return soc_grid, fc_grid, actions, policy


def rule_controller(soc, p_fc, load, dt, cfg):
    # Required fuel-cell power
    required_power = (
            load / (1.0 - cfg.converter_loss)
    )

    # SOC-based correction
    soc_error = cfg.soc_target - soc

    soc_correction = 0.5 * soc_error * cfg.fc_max

    # Adjust reference power
    target = required_power + soc_correction

    # Respect fuel-cell operating limits
    target = np.clip(
        target,
        cfg.fc_min,
        cfg.fc_max
    )

    return float(target)


def dp_controller(k, soc, p_fc, dp_data):
    sg, fg, actions, policy = dp_data

    # Find nearest discretized state
    i = int(
        np.argmin(np.abs(sg - soc))
    )

    j = int(
        np.argmin(np.abs(fg - p_fc))
    )

    # Protect against invalid time index
    k = min(
        max(int(k), 0),
        policy.shape[0] - 1
    )

    # Read optimal action index
    action_idx = int(
        policy[k, i, j]
    )

    action_idx = np.clip(
        action_idx,
        0,
        len(actions) - 1
    )

    return float(actions[action_idx])


def mpc_controller(soc, p_fc, load_forecast, dt, cfg, opt):
    H = len(load_forecast)
    if H == 0: return cfg.fc_min
    # Load-following warm start helps SLSQP avoid a flat infeasibility plateau.
    x0 = np.clip(np.asarray(load_forecast) / (1 - cfg.converter_loss), cfg.fc_min, cfg.fc_max)

    def objective(refs):
        s = soc;
        p = p_fc;
        cost = 0.0
        for q, load in zip(refs, load_forecast):
            pn = fc_step(p, q, dt, cfg)
            pb = load / (1 - cfg.converter_loss) - pn
            sn = battery_step(s, pb, dt, cfg)
            # Smooth penalties keep the objective informative even outside constraints.
            over_dis = max(0.0, pb - cfg.battery_discharge_max)
            over_chg = max(0.0, -cfg.battery_charge_max - pb)
            low_soc = max(0.0, cfg.soc_min - sn)
            high_soc = max(0.0, sn - cfg.soc_max)
            cost += opt.w_h2 * hydrogen_rate_g_s(pn, cfg) * dt
            cost += opt.w_ramp * ((pn - p) / max(cfg.fc_max, 1.0)) ** 2
            cost += 2.0 * (pb / max(cfg.battery_discharge_max, 1.0)) ** 2
            cost += 1e5 * (over_dis ** 2 + over_chg ** 2)
            cost += 1e7 * (low_soc ** 2 + high_soc ** 2)
            s, p = sn, pn
        cost += opt.w_soc * 100.0 * (s - cfg.soc_target) ** 2
        return float(cost)

    res = minimize(objective, x0, method="SLSQP",
                   bounds=[(cfg.fc_min, cfg.fc_max)] * H,
                   options={"maxiter": 100, "ftol": 1e-8, "disp": False})
    if res.success and np.all(np.isfinite(res.x)): return float(res.x[0])
    return rule_controller(soc, p_fc, load_forecast[0], dt, cfg)
