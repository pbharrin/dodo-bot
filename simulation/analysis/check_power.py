# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["numpy"]
# ///
"""Hand-calculated electrical checks independent of the MuJoCo controller."""
import numpy as np

from actuator_power import Loads, power, runtime_min


def check():
    # Two idealized 1 Nm/A drives; 10 A with 80 milliohm phase resistance
    # dissipates 12 W. At 10 rad/s each moving shaft exchanges 100 W.
    params = dict(bus_V=20, kt_Nm_per_A=.1, ratio=10, phase_ohm=.08)
    amps = np.array([[10., 0.], [10., -10.], [-10., 0.]])
    speed = np.array([[0., 0.], [10., 10.], [10., 0.]])
    loads = dict(driver_phase_ohm=0, driver_idle_W=0, compute_W=0, peripheral_W=0)
    controller = Loads(driver_phase_ohm=0, driver_idle_W=0, peripheral_W=0)
    np.testing.assert_allclose(power(amps, speed, amps, params, controller)["battery"],
                               [14.2, 114.2, 2.2])
    for recovery, charge, expected in [(0, 0, [12, 112, 0]), (1, 0, [12, 24, 0]),
                                       (1, 2, [12, 24, -40]), (.5, 5, [12, 68, -44])]:
        result = power(amps, speed, amps, params,
                       Loads(**loads, recovery=recovery, charge_limit_A=charge))
        np.testing.assert_allclose(result["battery"], expected)
        np.testing.assert_allclose(result["available"], [0, 88, 88])
    np.testing.assert_allclose(runtime_min(177.6, 111), 30)
    np.testing.assert_allclose(runtime_min(213.12, 133.2), 30)
    print("Holding loss, simultaneous braking, recovery, charge cap and reserve passed")


if __name__ == "__main__":
    check()
