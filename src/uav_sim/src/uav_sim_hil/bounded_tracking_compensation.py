"""Direct, bounded tracking-error attitude compensation.

This module is intentionally ROS-free.  It only consumes measured attitude
and a causal detector decision.  It never consumes a scheduled ``Fault_Flag``
or a configured fault parameter.  The detector/plant separation therefore
remains explicit in the controller integration.
"""

import math


DEG = math.pi / 180.0


def clamp(value, lower, upper):
    return max(float(lower), min(float(upper), float(value)))


def wrap_pi(value):
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


class BoundedTrackingErrorCompensator:
    """Ramped bounded roll/pitch correction with slew limiting.

    ``detector_confirmed`` is the only activation input.  Before the first
    confirmation the output is exactly zero.  Once confirmed, a later healthy
    detector decision causes a controlled release over ``recovery_time``.
    """

    def __init__(self, k_chi=0.30, k_roll=0.40,
                 k_gamma=0.20, k_pitch=0.30,
                 roll_bound_deg=1.5, pitch_bound_deg=0.75,
                 roll_slew_deg_s=6.0, pitch_slew_deg_s=3.0,
                 activation_time=0.20, recovery_time=0.40):
        self.k_chi = float(k_chi)
        self.k_roll = float(k_roll)
        self.k_gamma = float(k_gamma)
        self.k_pitch = float(k_pitch)
        self.roll_bound = abs(float(roll_bound_deg)) * DEG
        self.pitch_bound = abs(float(pitch_bound_deg)) * DEG
        self.roll_slew = abs(float(roll_slew_deg_s)) * DEG
        self.pitch_slew = abs(float(pitch_slew_deg_s)) * DEG
        self.activation_time = max(float(activation_time), 1.0e-9)
        self.recovery_time = max(float(recovery_time), 1.0e-9)
        self.reset()

    def reset(self):
        self.alpha = 0.0
        self.delta_roll = 0.0
        self.delta_pitch = 0.0
        self.confirmed_once = False

    def step(self, dt, detector_confirmed,
             chi_desired, chi_actual, gamma_desired, gamma_actual,
             roll_cmd_nominal, pitch_cmd_nominal,
             roll_actual, pitch_actual):
        dt = max(float(dt), 0.0)
        confirmed = bool(detector_confirmed)
        if confirmed:
            self.confirmed_once = True
            self.alpha = min(1.0, self.alpha + dt / self.activation_time)
        elif self.confirmed_once:
            self.alpha = max(0.0, self.alpha - dt / self.recovery_time)
        else:
            self.alpha = 0.0

        e_chi = wrap_pi(float(chi_desired) - float(chi_actual))
        e_gamma = float(gamma_desired) - float(gamma_actual)
        e_roll = wrap_pi(float(roll_cmd_nominal) - float(roll_actual))
        e_pitch = float(pitch_cmd_nominal) - float(pitch_actual)
        raw_roll = clamp(self.k_chi * e_chi + self.k_roll * e_roll,
                         -self.roll_bound, self.roll_bound)
        raw_pitch = clamp(self.k_gamma * e_gamma + self.k_pitch * e_pitch,
                          -self.pitch_bound, self.pitch_bound)
        target_roll = self.alpha * raw_roll
        target_pitch = self.alpha * raw_pitch
        if not self.confirmed_once:
            # No detector confirmation has ever occurred: the handoff
            # requires an exact zero command, not merely a small value.
            target_roll = 0.0
            target_pitch = 0.0
        roll_step = self.roll_slew * dt
        pitch_step = self.pitch_slew * dt
        if roll_step > 0.0:
            self.delta_roll += clamp(target_roll - self.delta_roll,
                                     -roll_step, roll_step)
        else:
            self.delta_roll = target_roll
        if pitch_step > 0.0:
            self.delta_pitch += clamp(target_pitch - self.delta_pitch,
                                      -pitch_step, pitch_step)
        else:
            self.delta_pitch = target_pitch
        self.delta_roll = clamp(self.delta_roll,
                                -self.roll_bound, self.roll_bound)
        self.delta_pitch = clamp(self.delta_pitch,
                                 -self.pitch_bound, self.pitch_bound)
        return {
            "detector_confirmed": confirmed,
            "alpha_comp": self.alpha,
            "e_chi": e_chi,
            "e_gamma": e_gamma,
            "e_roll": e_roll,
            "e_pitch": e_pitch,
            "delta_roll_raw": raw_roll,
            "delta_pitch_raw": raw_pitch,
            "delta_roll": self.delta_roll,
            "delta_pitch": self.delta_pitch,
            "roll_cmd_final_pre_safety": float(roll_cmd_nominal) + self.delta_roll,
            "pitch_cmd_final_pre_safety": float(pitch_cmd_nominal) + self.delta_pitch,
        }


def disabled_result(chi_desired, chi_actual, gamma_desired, gamma_actual,
                    roll_cmd_nominal, pitch_cmd_nominal,
                    roll_actual, pitch_actual):
    """Return a diagnostic-compatible identity result for disabled mode."""
    e_chi = wrap_pi(float(chi_desired) - float(chi_actual))
    e_gamma = float(gamma_desired) - float(gamma_actual)
    e_roll = wrap_pi(float(roll_cmd_nominal) - float(roll_actual))
    e_pitch = float(pitch_cmd_nominal) - float(pitch_actual)
    return {
        "detector_confirmed": False, "alpha_comp": 0.0,
        "e_chi": e_chi, "e_gamma": e_gamma,
        "e_roll": e_roll, "e_pitch": e_pitch,
        "delta_roll_raw": 0.0, "delta_pitch_raw": 0.0,
        "delta_roll": 0.0, "delta_pitch": 0.0,
        "roll_cmd_final_pre_safety": float(roll_cmd_nominal),
        "pitch_cmd_final_pre_safety": float(pitch_cmd_nominal),
    }
