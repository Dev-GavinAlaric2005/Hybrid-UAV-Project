# ============================================================
# HYBRID UAV ENERGY MANAGEMENT SIMULATOR
# Streamlit User Interface
# ============================================================

import json
import re
from pathlib import Path
from dataclasses import asdict

import numpy as np
import pandas as pd
import streamlit as st
import plotly.express as px
import plotly.graph_objects as go

from hybrid_uav.src.config import (
    PlantConfig,
    MissionConfig,
    OptimizerConfig,
)

from hybrid_uav.src.simulation import run_comparison

from hybrid_uav.src.reports import make_pdf_report

# ============================================================
# 1. APPLICATION CONFIGURATION
# ============================================================

st.set_page_config(
    page_title="Hybrid UAV Simulator",
    page_icon="🚁",
    layout="wide",
    initial_sidebar_state="expanded",
)

SCENARIO_DIR = Path("scenarios")
SCENARIO_DIR.mkdir(parents=True, exist_ok=True)

st.markdown("""
<style>

/* KPI Metric Cards */
div[data-testid="stMetric"] {
    background-color: #111e30 !important;
    border: 1px solid #263b54 !important;
    border-radius: 14px !important;
    padding: 18px !important;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.20);
}

/* Metric Labels */
div[data-testid="stMetricLabel"] {
    color: #a9bbcf !important;
}

/* Metric Values */
div[data-testid="stMetricValue"] {
    color: #f1f7ff !important;
    font-weight: 700 !important;
}

/* Metric Delta */
div[data-testid="stMetricDelta"] {
    color: #73d8ce !important;
}

/* Metric Text */
div[data-testid="stMetric"] label,
div[data-testid="stMetric"] p {
    color: #a9bbcf !important;
}

</style>
""", unsafe_allow_html=True)

# ============================================================
# 2. DEFAULT CONFIGURATION
# ============================================================

DEFAULTS = {
    # Fuel cell
    "fc_max": 1000.0,
    "fc_min": 100.0,
    "tau_fc": 12.0,
    "ramp_fc": 100.0,
    "fc_efficiency": 0.50,
    "h2_initial_g": 100.0,
    "h2_lhv_j_g": 120000.0,

    # Battery
    "battery_wh": 500.0,
    "soc_initial": 90,
    "soc_min": 20,
    "soc_target": 60,
    "battery_discharge_max": 800.0,
    "battery_charge_max": 300.0,
    "eta_discharge": 0.95,
    "eta_charge": 0.95,
    "converter_loss": 5,

    # Mission
    "dt": 5,
    "duration_min": 20,
    "cruise_w": 450.0,
    "takeoff_w": 900.0,
    "climb_w": 750.0,
    "maneuver_w": 650.0,
    "landing_w": 350.0,

    # Optimizer
    "mpc_horizon": 8,
    "dp_soc_points": 25,
    "dp_power_points": 7,
    "w_h2": 1.0,
    "w_soc": 20.0,
    "w_ramp": 0.2,
}

# Initialize widget state
for key, value in DEFAULTS.items():
    if key not in st.session_state:
        st.session_state[key] = value


# ============================================================
# 3. SCENARIO MANAGEMENT
# ============================================================

def scenario_to_dict(plant, mission, optimizer, name):
    return {
        "application": "Hybrid UAV Energy Management Simulator",
        "version": 1,
        "name": name,
        "plant": asdict(plant),
        "mission": asdict(mission),
        "optimizer": asdict(optimizer),
    }


def apply_scenario(data):
    if not isinstance(data, dict):
        raise ValueError("ساختار فایل سناریو معتبر نیست.")

    plant = data.get("plant", {})
    mission = data.get("mission", {})
    optimizer = data.get("optimizer", {})

    if not all(isinstance(x, dict) for x in
               (plant, mission, optimizer)):
        raise ValueError("بخش‌های سناریو معتبر نیستند.")

    sections = [
        (plant, {
            "fc_max": "fc_max",
            "fc_min": "fc_min",
            "tau_fc": "tau_fc",
            "ramp_fc": "ramp_fc",
            "fc_efficiency": "fc_efficiency",
            "h2_initial_g": "h2_initial_g",
            "h2_lhv_j_g": "h2_lhv_j_g",
            "battery_wh": "battery_wh",
            "soc_initial": "soc_initial",
            "soc_min": "soc_min",
            "soc_target": "soc_target",
            "battery_discharge_max": "battery_discharge_max",
            "battery_charge_max": "battery_charge_max",
            "eta_discharge": "eta_discharge",
            "eta_charge": "eta_charge",
            "converter_loss": "converter_loss",
        }),
        (mission, {
            "dt": "dt",
            "duration_s": "duration_min",
            "cruise_w": "cruise_w",
            "takeoff_w": "takeoff_w",
            "climb_w": "climb_w",
            "maneuver_w": "maneuver_w",
            "landing_w": "landing_w",
        }),
        (optimizer, {
            "mpc_horizon": "mpc_horizon",
            "dp_soc_points": "dp_soc_points",
            "dp_power_points": "dp_power_points",
            "w_h2": "w_h2",
            "w_soc": "w_soc",
            "w_ramp": "w_ramp",
        }),
    ]

    for section, mapping in sections:
        for source_key, target_key in mapping.items():

            if source_key in section:

                value = section[source_key]

                if not isinstance(value, (int, float)):
                    raise ValueError(
                        f"مقدار {source_key} باید عددی باشد."
                    )

                if not np.isfinite(value):
                    raise ValueError(
                        f"مقدار {source_key} نامعتبر است."
                    )

                if target_key == "duration_min":
                    value = float(value) / 60.0

                elif target_key in (
                        "soc_initial",
                        "soc_min",
                        "soc_target",
                ):
                    value = round(float(value) * 100)

                elif target_key == "converter_loss":
                    value = round(float(value) * 100)

                st.session_state[target_key] = value

    st.session_state["scenario_name"] = data.get(
        "name", "Loaded Scenario"
    )


# ============================================================
# 4. HEADER
# ============================================================

header_left, header_right = st.columns([4, 1])

with header_left:
    st.title("🚁 Hybrid UAV Energy Management")

    st.caption(
        "Fuel Cell + Battery | Rule-Based | Dynamic Programming | MPC"
    )

with header_right:
    st.markdown(
        "<h3 style='text-align:right;color:#64748b'>"
        "ENGINEERING SIMULATOR"
        "</h3>",
        unsafe_allow_html=True,
    )

st.divider()

# ============================================================
# 5. SIDEBAR - SCENARIO LOADING
# ============================================================

with st.sidebar:
    st.title("⚙️ System Control")

    st.subheader("Scenario Manager")

    uploaded_scenario = st.file_uploader(
        "بارگذاری سناریوی JSON",
        type=["json"],
        key="scenario_file_upload",
    )

    if st.button(
            "📂 بارگذاری فایل انتخاب‌شده",
            use_container_width=True,
    ):

        if uploaded_scenario is None:

            st.warning("ابتدا فایل JSON را انتخاب کن.")

        else:

            try:

                scenario_data = json.loads(
                    uploaded_scenario.getvalue().decode("utf-8")
                )

                apply_scenario(scenario_data)

                st.success("سناریو بارگذاری شد.")

                st.rerun()

            except Exception as exc:

                st.error(f"خطا در بارگذاری سناریو: {exc}")

    local_scenarios = sorted(
        SCENARIO_DIR.glob("*.json")
    )

    if local_scenarios:

        selected_scenario = st.selectbox(
            "سناریوهای ذخیره‌شده در پروژه",
            local_scenarios,
            format_func=lambda p: p.stem,
        )

        if st.button(
                "بارگذاری سناریوی محلی",
                use_container_width=True,
        ):

            try:

                data = json.loads(
                    selected_scenario.read_text(
                        encoding="utf-8"
                    )
                )

                apply_scenario(data)

                st.success("سناریوی محلی بارگذاری شد.")

                st.rerun()

            except Exception as exc:

                st.error(str(exc))

    st.divider()

# ============================================================
# 6. SIDEBAR - PHYSICAL SYSTEM CONFIGURATION
# ============================================================

with st.sidebar:
    st.header("1. Fuel Cell Parameters")

    fc_max = st.number_input(
        "حداکثر توان پیل سوختی (W)",
        min_value=100.0,
        max_value=10000.0,
        step=50.0,
        key="fc_max",
    )

    fc_min = st.number_input(
        "حداقل توان پیل سوختی (W)",
        min_value=0.0,
        max_value=10000.0,
        step=25.0,
        key="fc_min",
    )

    tau = st.number_input(
        "ثابت زمانی پیل (s)",
        min_value=0.1,
        max_value=120.0,
        step=1.0,
        key="tau_fc",
    )

    ramp = st.number_input(
        "نرخ تغییر توان (W/s)",
        min_value=1.0,
        max_value=2000.0,
        step=5.0,
        key="ramp_fc",
    )

    fc_eff = st.slider(
        "بازده الکتریکی پیل",
        0.20,
        0.90,
        step=0.01,
        key="fc_efficiency",
    )

    h2 = st.number_input(
        "هیدروژن اولیه (g)",
        min_value=1.0,
        max_value=10000.0,
        step=10.0,
        key="h2_initial_g",
    )

    h2_lhv = st.number_input(
        "ارزش حرارتی پایین هیدروژن (J/g)",
        min_value=1000.0,
        max_value=200000.0,
        step=1000.0,
        key="h2_lhv_j_g",
    )

    st.divider()

    st.header("2. Battery Parameters")

    capacity = st.number_input(
        "ظرفیت باتری (Wh)",
        min_value=1.0,
        max_value=10000.0,
        step=10.0,
        key="battery_wh",
    )

    soc0 = st.slider(
        "SOC اولیه (%)",
        1,
        100,
        key="soc_initial",
    )

    soc_min = st.slider(
        "حداقل SOC (%)",
        0,
        99,
        key="soc_min",
    )

    soc_target = st.slider(
        "SOC هدف انتهایی (%)",
        0,
        100,
        key="soc_target",
    )

    batt_dis = st.number_input(
        "حداکثر توان تخلیه (W)",
        min_value=0.0,
        max_value=10000.0,
        step=25.0,
        key="battery_discharge_max",
    )

    batt_chg = st.number_input(
        "حداکثر توان شارژ (W)",
        min_value=0.0,
        max_value=10000.0,
        step=25.0,
        key="battery_charge_max",
    )

    eta_dis = st.slider(
        "بازده تخلیه",
        0.50,
        1.00,
        step=0.01,
        key="eta_discharge",
    )

    eta_chg = st.slider(
        "بازده شارژ",
        0.50,
        1.00,
        step=0.01,
        key="eta_charge",
    )

    loss = st.slider(
        "تلفات مبدل (%)",
        0,
        50,
        key="converter_loss",
    )

    st.divider()

    st.header("3. Mission Configuration")

    dt = st.select_slider(
        "گام زمانی (s)",
        options=[1, 2, 5, 10],
        key="dt",
    )

    duration = st.number_input(
        "مدت مأموریت (min)",
        min_value=1,
        max_value=240,
        step=1,
        key="duration_min",
    )

    takeoff = st.number_input(
        "توان برخاست (W)",
        min_value=0.0,
        max_value=10000.0,
        step=10.0,
        key="takeoff_w",
    )

    climb = st.number_input(
        "توان اوج‌گیری (W)",
        min_value=0.0,
        max_value=10000.0,
        step=10.0,
        key="climb_w",
    )

    cruise = st.number_input(
        "توان کروز (W)",
        min_value=0.0,
        max_value=10000.0,
        step=10.0,
        key="cruise_w",
    )

    maneuver = st.number_input(
        "توان مانور (W)",
        min_value=0.0,
        max_value=10000.0,
        step=10.0,
        key="maneuver_w",
    )

    landing = st.number_input(
        "توان فرود (W)",
        min_value=0.0,
        max_value=10000.0,
        step=10.0,
        key="landing_w",
    )

    st.divider()

    st.header("4. Optimizer Parameters")

    horizon = st.slider(
        "افق پیش‌بینی MPC",
        1,
        30,
        key="mpc_horizon",
    )

    dp_soc = st.slider(
        "تعداد نقاط شبکه SOC",
        7,
        61,
        step=2,
        key="dp_soc_points",
    )

    dp_power = st.slider(
        "تعداد نقاط شبکه توان",
        5,
        21,
        step=2,
        key="dp_power_points",
    )

    w_h2 = st.number_input(
        "وزن مصرف هیدروژن",
        min_value=0.0,
        max_value=100.0,
        step=0.1,
        key="w_h2",
    )

    w_soc = st.number_input(
        "وزن SOC",
        min_value=0.0,
        max_value=1000.0,
        step=0.5,
        key="w_soc",
    )

    w_ramp = st.number_input(
        "وزن تغییر توان پیل",
        min_value=0.0,
        max_value=100.0,
        step=0.1,
        key="w_ramp",
    )

# ============================================================
# 7. CREATE CONFIGURATION OBJECTS
# ============================================================

plant = PlantConfig(

    # Fuel Cell
    fc_max=fc_max,
    fc_min=fc_min,
    tau_fc=tau,
    ramp_fc=ramp,
    fc_efficiency=fc_eff,
    h2_initial_g=h2,
    h2_lhv_j_g=h2_lhv,

    # Battery
    battery_wh=capacity,
    soc_initial=soc0 / 100,
    soc_min=soc_min / 100,
    soc_max=1.0,
    soc_target=soc_target / 100,

    battery_discharge_max=batt_dis,
    battery_charge_max=batt_chg,

    eta_discharge=eta_dis,
    eta_charge=eta_chg,

    # Power Converter
    converter_loss=loss / 100,
)

mission = MissionConfig(

    dt=float(dt),

    duration_s=float(duration * 60),

    takeoff_w=float(takeoff),
    climb_w=float(climb),
    cruise_w=float(cruise),
    maneuver_w=float(maneuver),
    landing_w=float(landing),

)

optimizer = OptimizerConfig(

    mpc_horizon=int(horizon),

    dp_soc_points=int(dp_soc),
    dp_power_points=int(dp_power),

    w_h2=float(w_h2),
    w_soc=float(w_soc),
    w_ramp=float(w_ramp),

)

# ============================================================
# 8. VALIDATION
# ============================================================

configuration_valid = True

try:

    plant.validate()
    mission.validate()

    if soc_target < soc_min:
        raise ValueError(
            "SOC هدف نباید کمتر از حداقل SOC باشد."
        )

    if soc_target > 100:
        raise ValueError("SOC هدف نامعتبر است.")

    if optimizer.mpc_horizon < 1:
        raise ValueError("افق MPC باید مثبت باشد.")

except Exception as exc:

    configuration_valid = False

    st.error(
        f"Configuration Error: {exc}"
    )

# ============================================================
# 9. SCENARIO SAVE
# ============================================================

st.sidebar.divider()

st.sidebar.subheader("💾 Save Scenario")

scenario_name = st.sidebar.text_input(
    "نام سناریو",
    value=st.session_state.get(
        "scenario_name",
        "My_Hybrid_UAV_Scenario",
    ),
    key="scenario_name",
)

if st.sidebar.button(
        "ذخیره سناریو در پروژه",
        use_container_width=True,
        disabled=not configuration_valid,
):

    try:

        safe_name = re.sub(
            r"[^A-Za-z0-9_\-\u0600-\u06FF]+",
            "_",
            scenario_name.strip(),
        ).strip("_")

        if not safe_name:
            safe_name = "Hybrid_UAV_Scenario"

        scenario_data = scenario_to_dict(
            plant,
            mission,
            optimizer,
            scenario_name,
        )

        scenario_path = SCENARIO_DIR / f"{safe_name}.json"

        scenario_path.write_text(
            json.dumps(
                scenario_data,
                ensure_ascii=False,
                indent=4,
            ),
            encoding="utf-8",
        )

        st.sidebar.success(
            f"سناریو ذخیره شد: {scenario_path.name}"
        )

    except Exception as exc:

        st.sidebar.error(str(exc))

# ============================================================
# 10. SCENARIO DOWNLOAD
# ============================================================

scenario_json = json.dumps(
    scenario_to_dict(
        plant,
        mission,
        optimizer,
        scenario_name,
    ),
    ensure_ascii=False,
    indent=4,
)

st.sidebar.download_button(
    "⬇ دانلود سناریوی JSON",
    data=scenario_json.encode("utf-8"),
    file_name="hybrid_uav_scenario.json",
    mime="application/json",
    use_container_width=True,
    disabled=not configuration_valid,
)

# ============================================================
# 11. SIMULATION EXECUTION
# ============================================================

st.subheader("Simulation Control")

col_run, col_reset = st.columns([3, 1])

with col_run:
    run_clicked = st.button(
        "🚀 اجرای شبیه‌سازی و مقایسه الگوریتم‌ها",
        type="primary",
        use_container_width=True,
        disabled=not configuration_valid,
    )

with col_reset:
    if st.button(
            "پاک‌سازی نتایج",
            use_container_width=True,
    ):

        for key in [
            "results",
            "summaries",
            "simulation_plant",
            "simulation_mission",
        ]:
            st.session_state.pop(key, None)

        st.rerun()

if run_clicked:

    with st.spinner(
            "در حال اجرای Rule-Based، DP و MPC ..."
    ):

        try:

            results = run_comparison(
                plant,
                mission,
                optimizer,
            )

            st.session_state["results"] = results

            st.session_state["summaries"] = pd.DataFrame(
                [
                    result.summary
                    for result in results.values()
                ]
            ).set_index("روش")

            st.session_state["simulation_plant"] = plant
            st.session_state["simulation_mission"] = mission

            st.session_state["simulation_scenario"] = scenario_name

            st.success(
                "شبیه‌سازی با موفقیت انجام شد."
            )

        except Exception as exc:

            st.error(
                "خطا در اجرای شبیه‌سازی"
            )

            st.exception(exc)

# ============================================================
# 12. RESULTS
# ============================================================

if "results" in st.session_state:

    results = st.session_state["results"]

    summaries = st.session_state["summaries"]

    st.divider()

    st.header("📊 Simulation Results")

    st.caption(
        f"سناریوی اجراشده: "
        f"{st.session_state.get('simulation_scenario', 'Unknown')}"
    )

    # --------------------------------------------------------
    # Select strategy for KPI display
    # --------------------------------------------------------

    selected_method = st.selectbox(
        "انتخاب الگوریتم برای نمایش شاخص‌های عملکرد",
        list(results.keys()),
    )

    selected_summary = results[selected_method].summary

    # --------------------------------------------------------
    # KPI Cards
    # --------------------------------------------------------

    metric_columns = st.columns(4)

    metric_columns[0].metric(
        "Hydrogen Consumption",
        f"{selected_summary['هیدروژن مصرفی (g)']:.3f} g",
    )

    metric_columns[1].metric(
        "Final SOC",
        f"{selected_summary['SOC نهایی (%)']:.2f} %",
    )

    metric_columns[2].metric(
        "Unmet Energy",
        f"{selected_summary['انرژی تأمین‌نشده (Wh)']:.4f} Wh",
    )

    metric_columns[3].metric(
        "Fuel Cell RMS",
        f"{selected_summary['RMS تغییر توان پیل (W)']:.2f} W",
    )

    # --------------------------------------------------------
    # Comparison Table
    # --------------------------------------------------------

    st.subheader("Algorithm Comparison")

    st.dataframe(
        summaries.style.format("{:.4f}"),
        use_container_width=True,
    )

    # --------------------------------------------------------
    # Results Tabs
    # --------------------------------------------------------

    tabs = st.tabs([
        "⚡ Power Analysis",
        "🔋 Battery & Hydrogen",
        "📈 Mission Profile",
        "📊 Detailed Comparison",
        "🚁 3D UAV Model",
        "📄 Reports & Export",
    ])

    # ========================================================
    # TAB 1 - POWER ANALYSIS
    # ========================================================

    with tabs[0]:

        st.subheader("Fuel Cell Power")

        frames = []

        for name, result in results.items():
            frame = result.data[
                [
                    "time_s",
                    "fc_power_w",
                ]
            ].copy()

            frame["Method"] = name

            frames.append(frame)

        power_data = pd.concat(
            frames,
            ignore_index=True,
        )

        fig_fc = px.line(
            power_data,
            x="time_s",
            y="fc_power_w",
            color="Method",
            title="Fuel Cell Output Power",
            labels={
                "time_s": "Time (s)",
                "fc_power_w": "Fuel Cell Power (W)",
            },
        )

        fig_fc.update_layout(
            hovermode="x unified",
            template="plotly_white",
        )

        st.plotly_chart(
            fig_fc,
            use_container_width=True,
        )

        st.subheader("Battery Power")

        frames = []

        for name, result in results.items():
            frame = result.data[
                [
                    "time_s",
                    "battery_power_w",
                ]
            ].copy()

            frame["Method"] = name

            frames.append(frame)

        battery_power_data = pd.concat(
            frames,
            ignore_index=True,
        )

        fig_battery = px.line(
            battery_power_data,
            x="time_s",
            y="battery_power_w",
            color="Method",
            title="Battery Power",
            labels={
                "time_s": "Time (s)",
                "battery_power_w": "Battery Power (W)",
            },
        )

        fig_battery.add_hline(
            y=0,
            line_dash="dash",
            line_color="gray",
        )

        fig_battery.update_layout(
            hovermode="x unified",
            template="plotly_white",
        )

        st.plotly_chart(
            fig_battery,
            use_container_width=True,
        )

        st.caption(
            "توان مثبت باتری نشان‌دهنده تخلیه و توان منفی نشان‌دهنده شارژ است."
        )

    # ========================================================
    # TAB 2 - SOC AND HYDROGEN
    # ========================================================

    with tabs[1]:

        frames = []

        for name, result in results.items():
            frame = result.data[
                [
                    "time_s",
                    "soc",
                    "h2_remaining_g",
                ]
            ].copy()

            frame["Method"] = name

            frames.append(frame)

        energy_data = pd.concat(
            frames,
            ignore_index=True,
        )

        fig_soc = px.line(
            energy_data,
            x="time_s",
            y="soc",
            color="Method",
            title="Battery State of Charge",
            labels={
                "time_s": "Time (s)",
                "soc": "SOC",
            },
        )

        fig_soc.add_hline(
            y=plant.soc_min,
            line_dash="dash",
            annotation_text="Minimum SOC",
        )

        fig_soc.update_yaxes(
            tickformat=".0%",
            range=[0, 1],
        )

        fig_soc.update_layout(
            hovermode="x unified",
            template="plotly_white",
        )

        st.plotly_chart(
            fig_soc,
            use_container_width=True,
        )

        fig_h2 = px.line(
            energy_data,
            x="time_s",
            y="h2_remaining_g",
            color="Method",
            title="Remaining Hydrogen",
            labels={
                "time_s": "Time (s)",
                "h2_remaining_g": "Hydrogen (g)",
            },
        )

        fig_h2.update_layout(
            hovermode="x unified",
            template="plotly_white",
        )

        st.plotly_chart(
            fig_h2,
            use_container_width=True,
        )

    # ========================================================
    # TAB 3 - MISSION PROFILE
    # ========================================================

    with tabs[2]:

        base_result = results[selected_method].data

        fig_load = px.line(
            base_result,
            x="time_s",
            y="load_power_w",
            title="Mission Load Profile",
            labels={
                "time_s": "Time (s)",
                "load_power_w": "Required Load Power (W)",
            },
        )

        fig_load.update_layout(
            template="plotly_white",
            hovermode="x unified",
        )

        st.plotly_chart(
            fig_load,
            use_container_width=True,
        )

        st.info(
            "پروفایل مأموریت از پنج مرحله برخاست، اوج‌گیری، "
            "کروز، مانور و فرود تشکیل شده است."
        )

        st.subheader("Unmet Power")

        fig_unmet = px.line(
            base_result,
            x="time_s",
            y="unmet_power_w",
            title="Unmet Load Power",
            labels={
                "time_s": "Time (s)",
                "unmet_power_w": "Unmet Power (W)",
            },
        )

        st.plotly_chart(
            fig_unmet,
            use_container_width=True,
        )

    # ========================================================
    # TAB 4 - DETAILED COMPARISON
    # ========================================================

    with tabs[3]:

        st.subheader("Performance Metrics")

        st.bar_chart(
            summaries[
                [
                    "هیدروژن مصرفی (g)",
                    "SOC نهایی (%)",
                ]
            ]
        )

        st.subheader("Detailed Simulation Data")

        method_data = st.selectbox(
            "الگوریتم موردنظر",
            list(results.keys()),
            key="detail_method",
        )

        st.dataframe(
            results[method_data].data,
            use_container_width=True,
            height=400,
        )

    # ========================================================
    # TAB 5 - 3D UAV VISUALIZATION
    # ========================================================

    with tabs[4]:

        st.subheader("🚁 3D Hybrid UAV Engineering Model")

        st.caption(
            "Conceptual 3D model of a hybrid fixed-wing UAV "
            "with four electric lift rotors."
        )

        fig_3d = go.Figure()

        # ========================================================
        # 1. FUSELAGE
        # ========================================================

        u = np.linspace(0, 2 * np.pi, 60)
        v = np.linspace(0, np.pi, 40)

        x_body = 1.8 * np.outer(np.cos(u), np.sin(v))
        y_body = 0.19 * np.outer(np.sin(u), np.sin(v))
        z_body = 0.19 * np.outer(np.ones_like(u), np.cos(v)) + 0.12

        fig_3d.add_trace(
            go.Surface(
                x=x_body,
                y=y_body,
                z=z_body,
                colorscale=[
                    [0, "#64748b"],
                    [0.5, "#cbd5e1"],
                    [1, "#f1f5f9"]
                ],
                showscale=False,
                name="Fuselage",
                hovertemplate="Fuselage<extra></extra>"
            )
        )

        # ========================================================
        # 2. MAIN WING
        # ========================================================

        span = np.linspace(-2.6, 2.6, 50)
        chord = 0.95 - 0.25 * np.abs(span) / 2.6

        X, Y = np.meshgrid(
            np.linspace(-0.45, 0.45, 12),
            span
        )

        Z = np.zeros_like(X) + 0.10

        leading_edge = 0.35 - 0.15 * np.abs(Y) / 2.6

        X = leading_edge + X * (chord[:, None] / 0.9)

        fig_3d.add_trace(
            go.Surface(
                x=X,
                y=Y,
                z=Z,
                colorscale=[
                    [0, "#075985"],
                    [1, "#38bdf8"]
                ],
                showscale=False,
                opacity=0.95,
                name="Main Wing",
                hovertemplate="Main Wing<extra></extra>"
            )
        )

        # ========================================================
        # 3. HORIZONTAL TAIL
        # ========================================================

        tail_y = np.linspace(-0.95, 0.95, 25)

        tail_x = np.linspace(-1.65, -1.20, 10)

        TX, TY = np.meshgrid(tail_x, tail_y)

        TZ = np.zeros_like(TX) + 0.13

        fig_3d.add_trace(
            go.Surface(
                x=TX,
                y=TY,
                z=TZ,
                colorscale=[
                    [0, "#0f766e"],
                    [1, "#5eead4"]
                ],
                showscale=False,
                name="Horizontal Tail",
                hovertemplate="Horizontal Tail<extra></extra>"
            )
        )

        # ========================================================
        # 4. VERTICAL STABILIZER
        # ========================================================

        fig_3d.add_trace(
            go.Mesh3d(
                x=[-1.55, -1.15, -1.45],
                y=[0, 0, 0],
                z=[0.15, 0.15, 0.95],
                i=[0],
                j=[1],
                k=[2],
                color="#f97316",
                opacity=0.95,
                name="Vertical Stabilizer"
            )
        )

        # ========================================================
        # 5. CANOPY
        # ========================================================

        u_canopy = np.linspace(0, 2 * np.pi, 40)
        v_canopy = np.linspace(0, np.pi / 2, 20)

        CX = 0.55 + 0.48 * np.outer(
            np.cos(u_canopy),
            np.sin(v_canopy)
        )

        CY = 0.13 * np.outer(
            np.sin(u_canopy),
            np.sin(v_canopy)
        )

        CZ = 0.25 + 0.18 * np.outer(
            np.ones_like(u_canopy),
            np.cos(v_canopy)
        )

        fig_3d.add_trace(
            go.Surface(
                x=CX,
                y=CY,
                z=CZ,
                colorscale=[
                    [0, "#0c4a6e"],
                    [1, "#7dd3fc"]
                ],
                showscale=False,
                opacity=0.9,
                name="Cockpit Canopy"
            )
        )

        # ========================================================
        # 6. MOTOR POSITIONS
        # ========================================================

        rotor_positions = [
            (0.25, -1.65),
            (0.25, 1.65),
            (-0.25, -1.65),
            (-0.25, 1.65)
        ]

        rotor_radius = 0.38

        theta = np.linspace(0, 2 * np.pi, 100)

        for index, (rx, ry) in enumerate(rotor_positions):
            # Motor arm
            fig_3d.add_trace(
                go.Scatter3d(
                    x=[rx, 0.0],
                    y=[ry, 0.0],
                    z=[0.12, 0.12],
                    mode="lines",
                    line=dict(
                        color="#94a3b8",
                        width=8
                    ),
                    showlegend=False,
                    hoverinfo="skip"
                )
            )

            # Motor housing
            fig_3d.add_trace(
                go.Scatter3d(
                    x=[rx],
                    y=[ry],
                    z=[0.20],
                    mode="markers",
                    marker=dict(
                        size=9,
                        color="#0f172a",
                        line=dict(
                            color="#e2e8f0",
                            width=2
                        )
                    ),
                    name=f"Motor {index + 1}"
                )
            )

            # Rotor disc
            fig_3d.add_trace(
                go.Scatter3d(
                    x=rx + rotor_radius * np.cos(theta),
                    y=ry + rotor_radius * np.sin(theta),
                    z=np.full_like(theta, 0.22),
                    mode="lines",
                    line=dict(
                        color="#ef4444",
                        width=5
                    ),
                    name=f"Rotor {index + 1}",
                    showlegend=False,
                    hovertemplate=f"Rotor {index + 1}<extra></extra>"
                )
            )

        # ========================================================
        # 7. NOSE MARKER
        # ========================================================

        fig_3d.add_trace(
            go.Scatter3d(
                x=[1.78],
                y=[0],
                z=[0.12],
                mode="markers",
                marker=dict(
                    size=6,
                    color="#facc15"
                ),
                name="Nose"
            )
        )

        # ========================================================
        # 8. MODEL LAYOUT
        # ========================================================

        fig_3d.update_layout(

            title=dict(
                text="HYBRID UAV | 3D ENGINEERING MODEL",
                x=0.5,
                font=dict(
                    size=20,
                    color="#e2e8f0"
                )
            ),

            paper_bgcolor="#0b1220",
            plot_bgcolor="#0b1220",

            scene=dict(

                bgcolor="#0b1220",

                xaxis=dict(
                    title="Longitudinal Axis (m)",
                    backgroundcolor="#111e30",
                    gridcolor="#334155",
                    color="#cbd5e1",
                    zerolinecolor="#64748b",
                    range=[-2.2, 2.2]
                ),

                yaxis=dict(
                    title="Lateral Axis (m)",
                    backgroundcolor="#111e30",
                    gridcolor="#334155",
                    color="#cbd5e1",
                    zerolinecolor="#64748b",
                    range=[-3.1, 3.1]
                ),

                zaxis=dict(
                    title="Vertical Axis (m)",
                    backgroundcolor="#111e30",
                    gridcolor="#334155",
                    color="#cbd5e1",
                    zerolinecolor="#64748b",
                    range=[-0.2, 1.2]
                ),

                aspectmode="manual",

                aspectratio=dict(
                    x=1.5,
                    y=1.8,
                    z=0.65
                ),

                camera=dict(
                    eye=dict(
                        x=1.8,
                        y=1.8,
                        z=1.35
                    ),
                    center=dict(
                        x=0,
                        y=0,
                        z=0
                    ),
                    up=dict(
                        x=0,
                        y=0,
                        z=1
                    ),
                    projection=dict(
                        type="perspective"
                    )
                ),

            ),

            height=750,

            margin=dict(
                l=0,
                r=0,
                t=65,
                b=0
            ),

            legend=dict(
                orientation="h",
                yanchor="bottom",
                y=0.01,
                xanchor="center",
                x=0.5,
                font=dict(
                    color="#e2e8f0"
                ),
                bgcolor="rgba(17,30,48,0.8)"
            ),

            showlegend=True,

        )

        st.plotly_chart(
            fig_3d,
            use_container_width=True,
            config={
                "displayModeBar": True,
                "scrollZoom": True,
                "displaylogo": False,
                "responsive": True
            }
        )

        st.info(
            "این مدل، نمایش هندسی شماتیک پهپاد است و "
            "جایگزین مدل CAD یا تحلیل آیرودینامیکی نیست."
        )

    # ========================================================
    # TAB 6 - REPORTS AND EXPORT
    # ========================================================

    with tabs[5]:

        st.subheader("PDF Engineering Report")

        pdf_summary = make_pdf_report(
            summaries
        )

        st.download_button(
            "📄 دانلود گزارش مقایسه PDF",
            data=pdf_summary,
            file_name="Hybrid_UAV_Engineering_Report.pdf",
            mime="application/pdf",
            use_container_width=True,
        )

        st.divider()

        st.subheader("CSV Export")

        csv_method = st.selectbox(
            "انتخاب الگوریتم برای خروجی CSV",
            list(results.keys()),
            key="csv_method",
        )

        csv_data = results[csv_method].data.to_csv(
            index=False
        ).encode("utf-8-sig")

        st.download_button(
            "⬇ دانلود اطلاعات شبیه‌سازی CSV",
            data=csv_data,
            file_name=f"{csv_method}_simulation.csv",
            mime="text/csv",
            use_container_width=True,
        )

        st.divider()

        st.subheader("JSON Scenario Export")

        export_data = json.dumps(
            scenario_to_dict(
                st.session_state["simulation_plant"],
                st.session_state["simulation_mission"],
                optimizer,
                st.session_state.get(
                    "simulation_scenario",
                    "Hybrid UAV Scenario",
                ),
            ),
            ensure_ascii=False,
            indent=4,
        )

        st.download_button(
            "⬇ دانلود سناریوی شبیه‌سازی",
            data=export_data.encode("utf-8"),
            file_name="Hybrid_UAV_Results_Scenario.json",
            mime="application/json",
            use_container_width=True,
        )

        st.info(
            "گزارش PDF شامل جدول مقایسه شاخص‌های عملکرد سه الگوریتم است. "
            "داده‌های کامل زمانی از طریق CSV قابل دریافت هستند."
        )


# ============================================================
# 13. INITIAL SCREEN
# ============================================================

else:

    st.divider()

    st.header("Welcome to Hybrid UAV Simulator")

    st.markdown("""
    این نرم‌افزار برای تحلیل و مقایسه سیستم مدیریت انرژی پهپاد
    هیبریدی مجهز به پیل سوختی PEM و باتری طراحی شده است.

    ### قابلیت‌های نرم‌افزار

    - تعریف مشخصات فیزیکی پیل سوختی و باتری
    - تنظیم شرایط و پروفایل مأموریت
    - بهینه‌سازی مدیریت انرژی با سه روش کنترلی
    - تحلیل مصرف هیدروژن و تغییرات SOC
    - مقایسه توان خروجی منابع انرژی
    - نمایش سه‌بعدی شماتیک پهپاد
    - ذخیره و بارگذاری سناریوها
    - تولید گزارش PDF و خروجی CSV

    ### Getting Started

    1. پارامترهای سیستم را از نوار کناری تنظیم کن.
    2. شرایط مأموریت را مشخص کن.
    3. تنظیمات الگوریتم‌های بهینه‌سازی را تعیین کن.
    4. دکمه اجرای شبیه‌سازی را انتخاب کن.
    5. نتایج را در تب‌های مختلف بررسی کن.
    """)

    st.warning(
        "این مدل یک شبیه‌ساز مهندسی با پارامترهای متمرکز است "
        "و نتایج آن به‌تنهایی تأییدیه پرواز واقعی محسوب نمی‌شود."
    )

# ============================================================
# 14. FOOTER
# ============================================================

st.divider()

st.caption(
    "Hybrid UAV Energy Management Simulator | "
    "Python + Streamlit + NumPy + SciPy + Plotly"
)
