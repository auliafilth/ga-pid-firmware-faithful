"""
check_model.py - Print the consistency report for the physical model (problem 1)
and the unit conversion of the thesis gains (problem 2).

  python check_model.py
"""
from gapid import load_config
from gapid import physics as ph
from gapid.fwsim import Firmware


def main():
    cfg = load_config()
    p = ph.MotorParams(**cfg["physics"], V_supply=cfg["hardware"]["supply_voltage"])
    print("=== Physical model (thesis Table 3.2 parameters) ===")
    print(ph.report(p, cfg["loads"]))
    print("\n=== Load inertia: thesis formula (ring) vs solid disc ===")
    for ld in cfg["loads"][1:]:
        print(f"{ld['name']}: ring m r^2 = {ph.load_inertia(ld['mass_kg'], ld['radius_m'], 'ring'):.3e}  "
              f"disc m r^2/2 = {ph.load_inertia(ld['mass_kg'], ld['radius_m'], 'disc'):.3e} kg m^2")
    print("\n=== Gains flashed in the thesis, interpreted in both unit systems ===")
    for g in cfg["gain_registry"]:
        kp, ki, kd, s = ph.gains_sim_to_firmware(g["Kp"], g["Ki"], g["Kd"], p)
        print(f"{g['id']}: as typed (PWM/RPM) = ({g['Kp']}, {g['Ki']}, {g['Kd']}); "
              f"what the simulation actually optimised would be ({kp:.4f}, {ki:.4f}, {kd:.4f}) in firmware units")
    fw = Firmware.from_dict(cfg["firmware"])
    print(f"\n=== Measurement chain ===\nencoder counts per output rev = {fw.counts_per_output_rev:.1f}; "
          f"speed resolution = {fw.rpm_per_count:.2f} RPM per count at dt = {fw.dt} s; "
          f"IIR filter time constant = {-fw.dt/__import__('math').log(1-fw.filter_alpha):.3f} s")


if __name__ == "__main__":
    main()
