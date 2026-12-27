"""
DARPA Lift Challenge 2.0 (DLC-2) — Heavy-Lift VTOL Sizing & Power Simulator
Uses actuator disk (momentum) theory to estimate hover power, disk loading,
and mission energy requirements for a <55 lb aircraft carrying a 220+ lb payload
over a 10 nautical mile circuit.

No external dependencies required (Python 3 standard library only).
"""

import math
from dataclasses import dataclass

# Physical constants
G = 9.80665              # m/s^2
RHO_SL = 1.225           # kg/m^3 (sea-level standard air density)
LB_TO_KG = 0.45359237
FT_TO_M = 0.3048
NM_TO_M = 1852.0
W_TO_HP = 1.0 / 745.7


@dataclass
class AircraftConfig:
    name: str
    dry_weight_lb: float           # Aircraft empty weight (must be < 55 lb)
    payload_lb: float              # Target payload (min 220 lb for DLC-2)
    fuel_or_batt_lb: float         # Energy storage mass
    num_rotors: int                # Number of lifting rotors
    rotor_diameter_ft: float       # Diameter of each rotor (ft)
    figure_of_merit: float = 0.70  # Hover efficiency (typical 0.65 - 0.78)
    drivetrain_eff: float = 0.85   # Motor/ESC/gearbox efficiency
    cruise_speed_kt: float = 25.0  # Assumed cruise speed (knots)
    cruise_power_factor: float = 0.78  # Ratio of cruise power to hover power
    mission_nm: float = 10.0       # Target circuit distance (nautical miles)
    hover_margin_min: float = 4.0  # Takeoff, landing, and reserve hover time (min)


def analyze_config(cfg: AircraftConfig, rho: float = RHO_SL) -> dict:
    # Masses & weights
    total_mass_lb = cfg.dry_weight_lb + cfg.payload_lb + cfg.fuel_or_batt_lb
    total_mass_kg = total_mass_lb * LB_TO_KG
    thrust_n = total_mass_kg * G

    # Rotor geometry
    radius_m = (cfg.rotor_diameter_ft * FT_TO_M) / 2.0
    single_disk_area_m2 = math.pi * (radius_m ** 2)
    total_disk_area_m2 = single_disk_area_m2 * cfg.num_rotors

    # Disk loading
    disk_loading_n_m2 = thrust_n / total_disk_area_m2
    disk_loading_lb_ft2 = total_mass_lb / (total_disk_area_m2 / (FT_TO_M ** 2))

    # Ideal & actual hover power (Momentum Theory: P_ideal = T^(3/2) / sqrt(2 * rho * A))
    ideal_hover_w = (thrust_n ** 1.5) / math.sqrt(2.0 * rho * total_disk_area_m2)
    shaft_hover_w = ideal_hover_w / cfg.figure_of_merit
    input_hover_w = shaft_hover_w / cfg.drivetrain_eff

    # Mission timing & energy
    cruise_time_hr = cfg.mission_nm / cfg.cruise_speed_kt
    hover_time_hr = cfg.hover_margin_min / 60.0
    cruise_input_w = input_hover_w * cfg.cruise_power_factor

    total_energy_wh = (input_hover_w * hover_time_hr) + (cruise_input_w * cruise_time_hr)
    energy_mass_kg = cfg.fuel_or_batt_lb * LB_TO_KG
    required_specific_energy_wh_kg = total_energy_wh / energy_mass_kg if energy_mass_kg > 0 else float("inf")

    payload_to_dry = cfg.payload_lb / cfg.dry_weight_lb

    return {
        "name": cfg.name,
        "dry_weight_lb": cfg.dry_weight_lb,
        "total_weight_lb": total_mass_lb,
        "payload_ratio": payload_to_dry,
        "disk_loading_lb_ft2": disk_loading_lb_ft2,
        "hover_power_kw": input_hover_w / 1000.0,
        "hover_power_hp": input_hover_w * W_TO_HP,
        "mission_time_min": (cruise_time_hr + hover_time_hr) * 60.0,
        "total_energy_kwh": total_energy_wh / 1000.0,
        "req_wh_per_kg": required_specific_energy_wh_kg,
    }


def print_report(results: list[dict]) -> None:
    print("=" * 92)
    print("DARPA LIFT CHALLENGE 2.0 — PRELIMINARY SIZING TRADE STUDY")
    print("=" * 92)
    header = (
        f"{'Configuration':<28} | {'AUW(lb)':>7} | {'P:W':>5} | "
        f"{'DL(psf)':>7} | {'Hover(kW)':>9} | {'Energy(kWh)':>11} | {'Req Wh/kg':>9}"
    )
    print(header)
    print("-" * 92)
    for r in results:
        print(
            f"{r['name']:<28} | {r['total_weight_lb']:>7.1f} | {r['payload_ratio']:>5.2f} | "
            f"{r['disk_loading_lb_ft2']:>7.2f} | {r['hover_power_kw']:>9.2f} | "
            f"{r['total_energy_kwh']:>11.2f} | {r['req_wh_per_kg']:>9.0f}"
        )
    print("-" * 92)
    print("Reference Specific Energy (usable at shaft/bus):")
    print("  • High-discharge LiPo / Li-ion battery pack : ~180 - 260 Wh/kg")
    print("  • Gasoline / Jet-A (w/ ~25% engine eff.)    : ~2,800 - 3,200 Wh/kg")
    print("=" * 92)


if __name__ == "__main__":
    candidates = [
        AircraftConfig(
            name="Quadrotor (4x 5ft, Electric)",
            dry_weight_lb=36.0,
            payload_lb=220.0,
            fuel_or_batt_lb=18.0,
            num_rotors=4,
            rotor_diameter_ft=5.0,
            figure_of_merit=0.68,
            drivetrain_eff=0.86,
        ),
        AircraftConfig(
            name="Octocopter (8x 3.5ft, Hybrid)",
            dry_weight_lb=44.0,
            payload_lb=220.0,
            fuel_or_batt_lb=10.0,
            num_rotors=8,
            rotor_diameter_ft=3.5,
            figure_of_merit=0.66,
            drivetrain_eff=0.80,
        ),
        AircraftConfig(
            name="Coaxial Heli (2x 9ft, ICE)",
            dry_weight_lb=45.0,
            payload_lb=220.0,
            fuel_or_batt_lb=9.0,
            num_rotors=2,
            rotor_diameter_ft=9.0,
            figure_of_merit=0.72,
            drivetrain_eff=0.85,
        ),
        AircraftConfig(
            name="Single Rotor (1x 12ft, ICE)",
            dry_weight_lb=44.0,
            payload_lb=220.0,
            fuel_or_batt_lb=10.0,
            num_rotors=1,
            rotor_diameter_ft=12.0,
            figure_of_merit=0.74,
            drivetrain_eff=0.82,
        ),
    ]

    results = [analyze_config(c) for c in candidates]
    print_report(results)
