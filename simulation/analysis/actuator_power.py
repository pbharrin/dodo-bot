"""Battery-side accounting for consecutive 500 Hz v7_drive.Sample records."""
from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class Loads:
    # UNO Q planning case, not measured policy draw; see v7_energy_budget.md.
    compute_W: float = 2
    compute_efficiency: float = 2 / 2.2
    # Peripherals and driver losses remain planning assumptions.
    peripheral_W: float = 2
    dc_efficiency: float = .90
    driver_idle_W: float = .75
    driver_phase_ohm: float = .020
    # Fraction of available generated DC that reaches the common bus.
    recovery: float = 0
    charge_limit_A: float = 0

    def __post_init__(self):
        if (not all(np.isfinite(v) and v >= 0 for v in asdict(self).values())
                or not 0 < self.compute_efficiency <= 1
                or not 0 < self.dc_efficiency <= 1 or self.recovery > 1):
            raise ValueError("Invalid electrical load or efficiency")


def runtime_min(average_W, nominal_Wh, reserve=.20):
    if not 0 <= reserve < 1 or nominal_Wh <= 0 or average_W <= 0:
        raise ValueError("Require positive discharge and capacity, reserve in [0, 1)")
    return 60 * nominal_Wh * (1-reserve) / average_W


def power(torque, speed, current, params, loads):
    """Arrays are [tick, drive]. Positive battery power is discharge."""
    joint = torque * speed
    shaft = current * params["kt_Nm_per_A"] * params["ratio"] * speed
    transmission = shaft - joint
    if np.min(transmission) < -1e-8:
        raise ValueError("Inconsistent torque/current signs or ratio")
    # Balanced peak Iq, zero Id. Effective inverter path loss is separate
    # from winding heat. Joint damping/friction already load the servo.
    copper = 1.5 * current**2 * params["phase_ohm"]
    driver = 1.5 * current**2 * loads.driver_phase_ohm + loads.driver_idle_W
    dc = shaft + copper + driver
    auxiliary = loads.compute_W / loads.compute_efficiency + loads.peripheral_W / loads.dc_efficiency
    demand = np.maximum(dc, 0).sum(axis=1) + auxiliary
    available = np.maximum(-dc, 0).sum(axis=1)
    recovered = np.minimum(available * loads.recovery,
                           demand + loads.charge_limit_A * params["bus_V"])
    battery = demand - recovered
    dumped = available - recovered
    np.testing.assert_allclose(battery, auxiliary + dumped +
                               (joint + transmission + copper + driver).sum(axis=1), atol=1e-9)
    return dict(joint=joint, transmission=transmission, copper=copper, driver=driver,
                dc=dc, auxiliary=auxiliary, available=available, recovered=recovered,
                dumped=dumped, battery=battery)


def summarize(robot, samples, loads=Loads()):
    """Summarize an arbitrary contiguous trace from Drive.step, including all peaks."""
    if not samples or any(s.overspeed.any() for s in samples):
        raise ValueError("Empty or overspeed trace: cannot estimate battery energy")
    tau, speed, amps = (np.stack([getattr(s, k) for s in samples])
                        for k in ("torque", "velocity", "current"))
    p = power(tau, speed, amps, robot.params, loads)
    watts = p["battery"]
    bus = watts / robot.params["bus_V"]
    out = dict(seconds=len(samples)*robot.dt, loads=asdict(loads),
               energy_Wh=float(watts.sum()*robot.dt/3600), average_W=float(watts.mean()),
               peak_W=float(watts.max()), average_A=float(bus.mean()), peak_A=float(bus.max()),
               peak_charge_A=float(max(0., -bus.min())), peak_dump_W=float(p["dumped"].max()),
               auxiliary_W=p["auxiliary"], joints={})
    for k in ("available", "recovered", "dumped"):
        out[k+"_W"] = float(p[k].mean())
    for i in range(robot.model.nu):
        j = p["joint"][:, i]
        rec = dict(rms_Nm=float(np.sqrt(np.mean(tau[:, i]**2))),
                   peak_Nm=float(abs(tau[:, i]).max()), peak_rad_s=float(abs(speed[:, i]).max()),
                   rms_Iq_A=float(np.sqrt(np.mean(amps[:, i]**2))),
                   peak_Iq_A=float(abs(amps[:, i]).max()),
                   positive_W=float(np.maximum(j, 0).mean()),
                   braking_W=float(np.maximum(-j, 0).mean()))
        for k in ("transmission", "copper", "driver", "dc"):
            rec[k+"_W"] = float(p[k][:, i].mean())
        out["joints"][robot.model.actuator(i).name] = rec
    for k in ("positive_W", "braking_W", "transmission_W", "copper_W", "driver_W"):
        out[k] = sum(rec[k] for rec in out["joints"].values())
    return out
