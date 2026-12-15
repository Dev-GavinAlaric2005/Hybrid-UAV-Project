# import streamlit as st
# import pandas as pd
# import matplotlib.pyplot as plt
# from hybrid_uav.src.models import SimulationParameters, MissionPhase, ControllerType
# from hybrid_uav.src.simulation import simulate, compare_controllers
# from hybrid_uav.src.reports import build_excel, build_pdf
#
# st.set_page_config(page_title="Hybrid UAV | Energy Lab", page_icon="⚡", layout="wide")
#
# st.markdown("""
# <style>
# :root { color-scheme: dark; }
# .stApp { background: #0b1220; color: #e7eef8; }
# [data-testid="stSidebar"] { background: #101b2d; border-right: 1px solid #26364d; }
# .block-container { padding-top: 1.5rem; max-width: 1500px; }
# h1,h2,h3 { color: #eaf3ff; }
# .hero { padding: 1.3rem 1.5rem; border:1px solid #263b54; border-radius:16px;
#         background:linear-gradient(120deg,#14263d,#102b38); margin-bottom:1rem; }
# .hero small { color:#73d8ce; letter-spacing:1.5px; font-weight:700; }
# .hero p { color:#a9bbcf; margin-bottom:0; }
# .metric { background:#111e30; border:1px solid #263b54; border-radius:14px;
#           padding:14px 16px; min-height:104px; }
# .metric .label { color:#9db0c6; font-size:.82rem; }
# .metric .value { color:#f1f7ff; font-size:1.55rem; font-weight:750; margin-top:7px; }
# .section { color:#74d8ce; font-weight:700; margin:1rem 0 .5rem; }
# div[data-testid="stMetric"] { background:#111e30; border:1px solid #263b54;
#   border-radius:12px; padding:12px; }
# .stButton>button, .stDownloadButton>button { border-radius:9px; font-weight:700; }
# div[data-testid="stDataFrame"] { border:1px solid #263b54; border-radius:10px; }
# .note { color:#9fb1c6; font-size:.86rem; }
# </style>
# """, unsafe_allow_html=True)
#
# def metric(label, value):
#     st.markdown(f'<div class="metric"><div class="label">{label}</div><div class="value">{value}</div></div>', unsafe_allow_html=True)
#
# def plot_line(x, series, title, ylabel):
#     fig, ax = plt.subplots(figsize=(10, 3.2))
#     fig.patch.set_facecolor("#111e30")
#     ax.set_facecolor("#111e30")
#     for name, values in series.items():
#         ax.plot(x, values, linewidth=2, label=name)
#     ax.set_title(title, color="#e7eef8", pad=12)
#     ax.set_xlabel("Time (min)", color="#9db0c6")
#     ax.set_ylabel(ylabel, color="#9db0c6")
#     ax.tick_params(colors="#9db0c6")
#     for spine in ax.spines.values(): spine.set_color("#344861")
#     ax.grid(alpha=.18, color="#9db0c6")
#     ax.legend(facecolor="#17283d", edgecolor="#344861", labelcolor="#e7eef8")
#     fig.tight_layout()
#     st.pyplot(fig, use_container_width=True)
#     plt.close(fig)
#
# st.markdown("""
# <div class="hero">
#   <small>HYBRID UAV · ENERGY MANAGEMENT LAB</small>
#   <h1>شبیه‌ساز مدیریت انرژی پهپاد هیبریدی</h1>
#   <p>مدیریت توان پیل سوختی PEM و باتری لیتیومی | تحلیل Rule-Based، DP و MPC</p>
# </div>
# """, unsafe_allow_html=True)
#
# with st.sidebar:
#     st.markdown("## ⚙️ تنظیمات شبیه‌سازی")
#     page = st.radio("بخش نرم‌افزار", ["داشبورد و اجرا", "مدل و معادلات", "راهنما"])
#     st.markdown("---")
#     st.markdown("### باتری")
#     cap = st.number_input("ظرفیت باتری (kWh)", .1, 100.0, 1.2, .1)
#     soc0 = st.slider("SOC اولیه", 0.05, 1.0, .80, .01)
#     soc_target = st.slider("SOC هدف", 0.05, 1.0, .65, .01)
#     soc_min = st.slider("حداقل SOC", 0.0, .9, .20, .01)
#     soc_max = st.slider("حداکثر SOC", .1, 1.0, .95, .01)
#     eta_ch = st.slider("راندمان شارژ", .5, 1.0, .95, .01)
#     eta_dis = st.slider("راندمان دشارژ", .5, 1.0, .95, .01)
#     st.markdown("---")
#     st.markdown("### پیل سوختی")
#     fc_min = st.number_input("حداقل توان FC (kW)", 0.0, 20.0, 0.0, .1)
#     fc_max = st.number_input("حداکثر توان FC (kW)", .1, 50.0, 2.5, .1)
#     fc_initial = st.number_input("توان اولیه FC (kW)", 0.0, 50.0, .5, .1)
#     fc_eta = st.slider("راندمان پیل سوختی", .1, .8, .50, .01)
#     tau = st.number_input("ثابت زمانی FC (s)", .1, 300.0, 8.0, .5)
#     ramp = st.number_input("حد نرخ تغییر توان (kW/min)", .1, 100.0, 3.0, .1)
#     st.markdown("---")
#     st.markdown("### تنظیمات عددی")
#     dt = st.number_input("گام زمانی (s)", .5, 60.0, 5.0, .5)
#     horizon = st.slider("افق پیش‌بینی MPC (گام)", 2, 30, 8)
#     st.caption("مقادیر پیش‌فرض نمونه آموزشی هستند، نه مشخصات تأییدشده یک پهپاد واقعی.")
#
# if page == "مدل و معادلات":
#     st.subheader("مدل ریاضی سیستم")
#     st.markdown("**تراز توان با قرارداد مثبت بودن توان باتری در دشارژ:**")
#     st.latex(r"P_{FC}+P_{Bat}+P_{unserved}=P_{Load}")
#     st.markdown("**مدل مرتبه اول پیل سوختی:**")
#     st.latex(r"\\tau_{FC}\\dot P_{FC}+P_{FC}=P_{FC,ref}")
#     st.markdown("**مدل SOC باتری:**")
#     st.latex(r"\\dot{SOC}=-\\frac{P_{Bat}}{\\eta_d E_{Bat}}\\quad (P_{Bat}\\geq 0)")
#     st.latex(r"\\dot{SOC}=-\\frac{\\eta_c P_{Bat}}{E_{Bat}}\\quad (P_{Bat}<0)")
#     st.markdown("**مصرف هیدروژن با راندمان ثابت:**")
#     st.latex(r"\\dot m_{H_2}=\\frac{P_{FC}}{\\eta_{FC}\\,LHV_{H_2}}")
#     st.warning("این مدل سطح سیستم و آموزشی است. مدل الکتروشیمیایی، دما، فشار، افت ولتاژ و تخریب واقعی پیل سوختی در آن لحاظ نشده‌اند.")
#     st.stop()
#
# if page == "راهنما":
#     st.subheader("راهنمای استفاده")
#     st.markdown("""
# 1. پارامترهای باتری و پیل سوختی را در نوار کناری تنظیم کنید.
# 2. در جدول مأموریت، مدت و توان بار هر مرحله را تغییر دهید.
# 3. روش کنترل را انتخاب کنید یا گزینه مقایسه همه روش‌ها را اجرا کنید.
# 4. نتایج توان، SOC، هیدروژن و انرژی تأمین‌نشده را بررسی کنید.
# 5. گزارش Excel و PDF را دریافت کنید.
#
# **قرارداد علامت:** توان باتری مثبت به معنی دشارژ و توان منفی به معنی شارژ است.
# """)
#     st.info("برای نتیجه علمی قابل دفاع، قیود، مدل و پارامترها باید با داده‌های مرجع یا مشخصات واقعی سامانه تطبیق داده شوند.")
#     st.stop()
#
# st.subheader("مأموریت پروازی")
# default_phases = [
#     ("برخاست", 2.0, 2.1), ("اوج‌گیری", 3.0, 1.8),
#     ("پرواز پایدار", 8.0, 1.0), ("مانور", 2.0, 1.7),
#     ("نزول", 3.0, .6), ("فرود", 2.0, .8)
# ]
# if "mission_df" not in st.session_state:
#     st.session_state.mission_df = pd.DataFrame(default_phases, columns=["مرحله", "مدت (دقیقه)", "بار (kW)"])
# edited = st.data_editor(st.session_state.mission_df, num_rows="dynamic", use_container_width=True, key="mission_editor")
# st.session_state.mission_df = edited
#
# controller_labels = {"Rule-Based": ControllerType.RULE_BASED, "Dynamic Programming": ControllerType.DP, "MPC": ControllerType.MPC}
# col_a, col_b = st.columns([2, 1])
# with col_a:
#     mode = st.selectbox("روش کنترل", ["Rule-Based", "Dynamic Programming", "MPC"])
# with col_b:
#     compare = st.checkbox("مقایسه هر سه کنترل‌کننده", value=True)
#
# if st.button("▶ اجرای شبیه‌سازی", type="primary", use_container_width=True):
#     try:
#         if not (0 <= soc_min < soc_max <= 1 and soc_min <= soc0 <= soc_max and soc_min <= soc_target <= soc_max):
#             raise ValueError("محدوده SOC یا SOC اولیه/هدف نامعتبر است.")
#         phases = [MissionPhase(str(r["مرحله"]), float(r["مدت (دقیقه)"]), float(r["بار (kW)"]))
#                   for _, r in edited.iterrows()]
#         params = SimulationParameters(
#             battery_capacity_kwh=cap, initial_soc=soc0, target_soc=soc_target,
#             min_soc=soc_min, max_soc=soc_max, charge_efficiency=eta_ch,
#             discharge_efficiency=eta_dis, fc_min_kw=fc_min, fc_max_kw=fc_max,
#             fc_initial_kw=fc_initial, fc_efficiency=fc_eta, fc_tau_s=tau,
#             fc_ramp_kw_per_min=ramp, dt_s=dt, mpc_horizon=horizon, mission=phases
#         )
#         with st.spinner("در حال اجرای مدل و کنترل‌کننده‌ها..."):
#             if compare:
#                 results = compare_controllers(params)
#             else:
#                 results = {mode: simulate(params, controller_labels[mode])}
#         st.session_state.results = results
#         st.session_state.params = params
#     except Exception as e:
#         st.error(str(e))
#
# results = st.session_state.get("results")
# params_saved = st.session_state.get("params")
# if results:
#     st.markdown("---")
#     st.subheader("شاخص‌های عملکرد")
#     chosen = results.get(mode, next(iter(results.values())))
#     c1,c2,c3,c4 = st.columns(4)
#     with c1: st.metric("مصرف هیدروژن", f"{chosen.metrics['hydrogen_kg']:.5f} kg")
#     with c2: st.metric("SOC نهایی", f"{chosen.metrics['final_soc']:.1%}")
#     with c3: st.metric("انرژی تأمین‌نشده", f"{chosen.metrics['unserved_kwh']:.5f} kWh")
#     with c4: st.metric("مدت مأموریت", f"{chosen.metrics['duration_min']:.1f} min")
#
#     tab1, tab2, tab3 = st.tabs(["نمودارها", "مقایسه و داده‌ها", "گزارش‌ها"])
#     with tab1:
#         plot_line(chosen.data.time_min, {"بار":chosen.data.load_kw, "پیل سوختی":chosen.data.fc_kw, "باتری":chosen.data.battery_kw},
#                   "توزیع توان منابع", "Power (kW)")
#         plot_line(chosen.data.time_min, {"SOC":chosen.data.soc},
#                   "وضعیت شارژ باتری", "SOC")
#         plot_line(chosen.data.time_min, {"هیدروژن تجمعی":chosen.data.hydrogen_cumulative_kg},
#                   "مصرف تجمعی هیدروژن", "Hydrogen (kg)")
#     with tab2:
#         summary = pd.DataFrame([{"کنترل‌کننده":name, **res.metrics} for name,res in results.items()])
#         st.dataframe(summary, use_container_width=True, hide_index=True)
#         st.caption("توجه: مقایسه تنها زمانی منصفانه است که SOC نهایی و انرژی تأمین‌نشده نیز در کنار هیدروژن بررسی شوند.")
#         st.dataframe(chosen.data, use_container_width=True, hide_index=True)
#     with tab3:
#         summary = pd.DataFrame([{"کنترل‌کننده":name, **res.metrics} for name,res in results.items()])
#         excel_bytes = build_excel(summary, {name:res.data for name,res in results.items()})
#         pdf_bytes = build_pdf(summary, chosen, params_saved)
#         st.download_button("⬇ دریافت گزارش Excel", excel_bytes,
#                            "HybridUAV_Report.xlsx",
#                            "application/vnd.openxmlformats-officedocument.spreadsheetml.sheet")
#         st.download_button("⬇ دریافت گزارش PDF", pdf_bytes,
#                            "HybridUAV_Report.pdf", "application/pdf")
# else:
#     st.info("پارامترها را تنظیم کنید و «اجرای شبیه‌سازی» را بزنید تا داشبورد نتایج نمایش داده شود.")


