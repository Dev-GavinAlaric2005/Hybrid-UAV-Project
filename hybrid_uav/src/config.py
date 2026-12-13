from dataclasses import dataclass

@dataclass
class PlantConfig:
    fc_max: float = 1000.0
    fc_min: float = -100.0
    tau_fc: float = 12.0
    ramp_fc: float = 100.0
    fc_efficiency: float = 0.50
    h2_initial_g: float = 100.0
    battery_wh: float = 500.0
    soc_initial: float = 0.90
    soc_max: float = 1.0
    soc_min: float = 0.20
    soc_target: float = 0.60
    battery_discharge_max: float = 800.0
    battery_charge_max: float = 300.0
    eta_discharge: float = 0.95
    eta_charge: float = 0.95
    converter_loss: float = 0.05
    h2_lhv_j_g: float = 120000.0

    def validate(self):
        if not (0 < self.fc_efficiency <= 1): raise ValueError("بازده پیل باید بین صفر و یک باشد.")
        if self.tau_fc <= 0 or self.battery_wh <= 0: raise ValueError("ثابت زمانی و ظرفیت باتری باید مثبت باشند.")
        if not (0 <= self.soc_min < self.soc_initial <= self.soc_max <= 1): raise ValueError("محدوده SOC نامعتبر است.")
        if not (0 <= self.converter_loss < 1): raise ValueError("تلفات مبدل نامعتبر است.")
        if self.fc_min < 0 or self.fc_max <= self.fc_min: raise ValueError("محدوده توان پیل نامعتبر است.")
        if self.h2_initial_g <= 0: raise ValueError("جرم هیدروژن باید مثبت باشد.")

@dataclass
class MissionConfig:
    dt: float = 5.0
    duration_s: float = 1200.0
    takeoff_w: float = 900.0
    climb_w: float = 750.0
    cruise_w: float = 450.0
    maneuver_w: float = 650.0
    landing_w: float = 350.0

    def validate(self):
        if self.dt <= 0 or self.duration_s <= 0: raise ValueError("زمان‌بندی مأموریت نامعتبر است.")
        if min(self.cruise_w, self.takeoff_w, self.climb_w, self.maneuver_w, self.landing_w) < 0:
            raise ValueError("توان بار نمی‌تواند منفی باشد.")


@dataclass
class OptimizerConfig:
    mpc_horizon: int = 8
    dp_soc_points: int = 25
    dp_power_points: int = 7
    w_h2: float = 1.0
    w_soc: float = 20.0
    w_ramp: float = 0.2