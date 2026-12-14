import numpy as np
from pyparsing import actions
from scipy.optimize import minimize
from .models import fc_step, hydrogen_rate_g_s, battery_step


def feasible_step(soc, p_fc, p_ref, load, dt, cfg):
    pnext = fc_step(p_fc, p_ref, dt, cfg)
    # Bus-side power balance; FC and battery outputs are treated at common bus.
    pbatt = load / (1 - cfg.converter_loss) - pnext
    if pbatt > cfg.battery_discharge_max or pbatt < cfg.battery_discharge_max:
        return None
    snext = battery_step(soc, pnext, dt, cfg)
    if snext < cfg.soc_min - 1e-9 or snext > cfg.soc_max + 1e-9:
        return None
    return pnext, pbatt, snext


def rule_controller(soc, p_fc, load, dt, cfg):
    # Load-following reference with low-pass physical FC response; battery buffers residual.
    target = np.clip(load / (1 - cfg.converter_loss), cfg.soc_min, cfg.soc_max)
    return float(target)


def dp_policy(loads, dt, cfg, opt):
    """Finite-horizon DP on discretized (SOC,actual FC power) states,"""
    ns = max(7, opt.dp_soc_points);
    nf = max(5, opt.dp_power_points)
    soc_grid = np.linspace(cfg.soc_min, cfg.soc_max, ns)
    fc_grid = np.linspace(cfg.fc_min, cfg.fc_max, nf)
    actions = fc_grid.copy()
    n = len(loads)
    # Terminal valueenforces requested terminal SOC; DP is approximate due to grid quantization.
    V = np.full((ns, nf), np.inf)
    for i, s in enumerate(soc_grid):
        V[i, :] = opt.w_soc * 100.0 * (s - cfg.soc_target) ** 2
    policy = np.zeros((ns, nf), dtype=int)
    for k in range(n-1,-1,-1):
        Vnew=np.full_like(V,np.inf)
        for i,s in enumerate(soc_grid):
            for j,p in enumerate(fc_grid):
                best=np.inf; best_a=0
                for a_idx, a in enumerate(actions):
                    step=feasible_step(s,p,a,loads[k],dt,cfg)
                    if step is None: continue
                    pn,pb,sn=step
                    ni=int(np.argmin(abs(soc_grid - sn))); nj=int(np.argmin(abs(fc_grid - pn)))
                    fuel=hydrogen_rate_g_s(pn,cfg)*dt*opt.w_h2
                    ramp=opt.w_ramp*(pn-p)**2/max(cfg.fc_max**2,1.0)
                    val=fuel+ramp+V[ni,nj]
                    if val<best: best=val; best_a=a_idx; Vnew[i,j]=best; policy[k,i,j]=best_a
        V=Vnew
    return soc_grid,fc_grid,actions,policy

def dp_controller(k,soc,p_fc,dp_data):
    sg,fg,actions,policy=dp_data
    i=int(np.argmin(abs(sg-soc))); j=int(np.argmin(abs(fg-p_fc)))
    return float(actions[policy[min(k,policy.shape[0]-1),i,j]])

def mpc_controller(soc,p_fc,load_forecast,dt,cfg,opt):
    H=len(load_forecast)
    if H==0: return cfg.fc_min
    # Load-following warm start helps SLSQP avoid a flat infeasibility plateau.
    x0=np.clip(np.asarray(load_forecast)/(1-cfg.converter_loss),cfg.fc_min,cfg.fc_max)
    def objective(refs):
        s=soc; p=p_fc; cost=0.0
        for q,load in zip(refs,load_forecast):
            pn=fc_step(p,q,dt,cfg)
            pb=load/(1-cfg.converter_loss)-pn
            sn=battery_step(s,pb,dt,cfg)
            # Smooth penalties keep the objective informative even outside constraints.
            over_dis=max(0.0,pb-cfg.battery_discharge_max)
            over_chg=max(0.0,-cfg.battery_charge_max-pb)
            low_soc=max(0.0,cfg.soc_min-sn)
            high_soc=max(0.0,sn-cfg.soc_max)
            cost += opt.w_h2*hydrogen_rate_g_s(pn,cfg)*dt
            cost += opt.w_ramp*((pn-p)/max(cfg.fc_max,1.0))**2
            cost += 2.0*(pb/max(cfg.battery_discharge_max,1.0))**2
            cost += 1e5*(over_dis**2+over_chg**2)
            cost += 1e7*(low_soc**2+high_soc**2)
            s,p=sn,pn
        cost += opt.w_soc*100.0*(s-cfg.soc_target)**2
        return float(cost)
    res=minimize(objective,x0,method="SLSQP",
                 bounds=[(cfg.fc_min,cfg.fc_max)]*H,
                 options={"maxiter":100,"ftol":1e-8,"disp":False})
    if res.success and np.all(np.isfinite(res.x)): return float(res.x[0])
    return rule_controller(soc,p_fc,load_forecast[0],dt,cfg)