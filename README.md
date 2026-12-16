# Hybrid UAV Energy Management Simulator

A Streamlit-based educational engineering simulator for a PEM fuel-cell / Li-ion battery hybrid UAV.

## Features
- Configurable fuel-cell, battery, mission and optimizer parameters
- Five-phase mission power profile
- First-order fuel-cell response with ramp-rate and power limits
- Battery SOC model with charge/discharge efficiencies
- LHV-based hydrogen consumption estimate
- Rule-based, discretized Dynamic Programming (DP), and receding-horizon MPC strategies
- Interactive Plotly charts, CSV export, PDF comparison report
- Unit tests

## Run on Windows / Linux
```bash
python -m venv .venv
# Windows:
.venv\Scripts\activate
# Linux/macOS:
source .venv/bin/activate
pip install -r requirements.txt
python -m streamlit run main.py
```
Open the local URL printed by Streamlit (usually http://localhost:8501).

## Run tests
```bash
pytest -q
```

## Model equations and sign conventions
- Positive battery power = discharge; negative = charge.
- Bus power balance: `P_FC + P_batt = P_load / (1 - converter_loss)`.
- Fuel-cell actuator: first-order response with a symmetric ramp-rate limiter.
- Hydrogen flow: `m_dot = P_FC / (eta_FC * LHV_H2)`, where LHV is configured in J/g.
- Battery SOC is updated using separate charge/discharge efficiencies and energy capacity.

## Important engineering limitations
This is a transparent, tunable lumped-parameter model intended for coursework, algorithm comparison and sensitivity studies. It is not a validated flight model. It does not resolve electrochemical polarization curves, reactant flow dynamics, compressor parasitics, thermal/water management, battery equivalent-circuit voltage dynamics, motor/propeller aerodynamics, altitude effects, or certified degradation laws. The FC efficiency is treated as a constant; for high-fidelity work, replace it with a measured efficiency map and validated component models.

DP uses a discretized two-state grid (SOC and actual FC power); grid quantization means it is an approximate optimum for the discretized model. MPC uses SLSQP optimization and a fallback command if optimization fails. Always inspect unmet energy and terminal SOC before comparing fuel use.
