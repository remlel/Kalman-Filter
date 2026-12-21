from dataclasses import dataclass, field
from typing import Literal
import numpy as np



# Khi-2 law thresholds, indexed by confidence level, then by degrees of freedom
KHI2_THRESHOLDS: dict[str, dict[int, float]] = {
    "70": {1: 1.07, 2: 2.41, 3: 3.67, 4: 4.88},
    "80":  {1: 1.64,  2: 3.22,  3: 4.64,  4: 5.99},
    "95":  {1: 3.84,  2: 5.99,  3: 7.81,  4: 9.49},
    "999": {1: 10.83, 2: 13.82, 3: 16.27, 4: 18.47},
}
KhiLevel = Literal["70", "80", "95", "999"]


@dataclass
class TrackerConfig:
    """
    Dataclass containing every user input parameters. 
    Those parameters are either tracking parameters or dataset/scenario related parameters.
    """

    # ---| Tracking Parameters |--- #

    # Partial or Full measurements initialization
    allow_partial_init : bool = True
    # Partial or Full measurements update
    allow_partial_update : bool = True
    # Forcing a degraded initialization (evaluate partial initialization performance)
    force_degraded_init: bool = True

    # Strategy for updates : "ekf" / "ekf_heuristic_reset" / "ekf_hybrid_reset" / "cmkf" / "ukf" / "ukf_heuristic_reset" / "ukf_particle_init" / "iekf"
    update_strategy: str = "iekf"

    # Restart threshold for "ekf_heuristic_reset" / "hybrid_heuristic_reset" / "ukf_heuristic_reset"
    reset_threshold: float = 1.2
    # IEKF maximum number of iterations
    num_iteration: float = 3
    # IEKF target point update step
    eps = 1e-2

    # Transition Model : "CV_CQ" / "CV_AQ"
    transition_model: str = "CV_CQ"
    # EMA coefficient for adaptative Q
    K_ema: float = 1
 
    # Nominal thresholds for accepting a measurement as consistent with the model (i.e. not an outlier / false alarm)
    nominal_gating_level: KhiLevel = "95"
    # Entry thresholds for IEKF update startegy
    gating_entry_iekf: KhiLevel = "999"
    # Maneuver thresholds for adaptive Q transition model
    maneuver_level: KhiLevel = "70"
    
    # Number of generated points for Monte Carlo simulation (also the number of particles for "ukf_particle_init")
    N : int  = 1000
    # "ukf_particle_init": resampling when the effective sample size drops below this fraction of N
    ess_resample_ratio: float = 0.5
    # "ukf_particle_init": minimal effective sample size at handover (below: Gaussian reinitialization from the measurement)
    ess_min_handover: int = 20
    # Maximal number of missed detections before killing track
    max_missed_detect: int  = 10

    # ---| Dataset Parameters |--- #

    # Time Step
    dt         : float     | None = None 
    # Standard Deviation of radar measuremnts
    sigma_r    : float      = 1                      # Using the 1 m range resolution
    sigma_v_rad: float      = 0.76                   # Using the 0.76 m/s velocity resolution
    sigma_az   : float      = np.radians(3)          # Using the 3° standard deviation 
    sigma_el   : float      = np.radians(3)          # Using the 3° standard deviation
    # Process Noise Standard Deviation (Data-Driven Tuning) [m/s²]
    sigma_acc  : float      = 6.79                   # Square root of the trace of the 3D acceleration covariance matrix
    # Speed Standard Deviation (Data-Driven Tuning) [m/s]
    sigma_vel  : float      = 8.75                   # Square root of the trace of the 3D velocity covariance matrix
    # Radar Position (Boresight direction = x axis)
    radar_pos  : np.ndarray = field(default_factory=lambda:np.array([0.0, 0.0, 0.0]))
    # Antenna
    az_max     : float      = np.radians(45)
    az_min     : float      = np.radians(-45)
    el_max     : float      = np.radians(45)
    el_min     : float      = np.radians(-45)
    Rmax       : float      = 150                    # max detection range on the boresight axis
     
    @property
    def gating_thresholds(self) -> dict[int, float]:
        """Nominal gate (common to all filters, used for benchmarks)."""
        return KHI2_THRESHOLDS[self.nominal_gating_level]

    @property
    def iekf_entry_thresholds(self) -> dict[int, float]:
        return KHI2_THRESHOLDS[self.gating_entry_iekf]

    @property
    def maneuver_thresholds(self) -> dict[int, float]:
        return KHI2_THRESHOLDS[self.maneuver_level]

    @property
    def q_var_axis(self) -> float:
        """Per-axis acceleration variance injected in Q: the 3D variance (trace) is shared equally among the 3 axes."""
        return self.sigma_acc**2 / 3

    @property
    def sigma_array(self) -> np.ndarray:
        return np.array([
            self.sigma_r,
            self.sigma_v_rad,
            self.sigma_az,
            self.sigma_el
        ])

    @property
    def R_elementary(self) -> np.ndarray:
        """ Measurement Noise Covariance Matrix"""
        return np.diag([
            self.sigma_r**2, 
            self.sigma_v_rad**2, 
            self.sigma_az**2, 
            self.sigma_el**2
        ])

    @property
    def antenna_array(self) -> np.ndarray:
        return np.array([
            self.az_max, 
            self.az_min, 
            self.el_max, 
            self.el_min, 
            self.Rmax
        ])