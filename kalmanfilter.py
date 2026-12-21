import numpy as np
from config import TrackerConfig
from update_strategies import *



class KalmanFilter:
    """
    Generic mathematical engine of a Kalman Filter. 
    This class contains no business logic (radar, drone, etc.), only the state and covariance equations.
    """

    def __init__(self, initial_state: np.ndarray, initial_covariance: np.ndarray, config: TrackerConfig):
        """
        Defines initial state and uncertainties.
        
        Args:
            initial_state (np.ndarray): Initial state vector (ex: 6x1)
            initial_covariance (np.ndarray): Initial covariance matrix P (ex: 6x6)
        """

        self.x = initial_state
        self.p = initial_covariance

        if config.update_strategy.lower() == "ekf":
            self.updater = EKF(config)
        elif config.update_strategy.lower() == "ekf_heuristic_reset":
            self.updater = EKF_HeuristicReset(config)
        elif config.update_strategy.lower() == "ekf_hybrid_reset":
            self.updater = EKF_HybridReset(config)
        elif config.update_strategy.lower() == "cmkf":
            self.updater = CMKF(config)
        elif config.update_strategy.lower() == "ukf":
            self.updater = UKF(config)
        elif config.update_strategy.lower() == "ukf_heuristic_reset":
            self.updater = UKF_HeuristicReset(config)
        elif config.update_strategy.lower() == "ukf_particle_init":
            self.updater = UKF_ParticleInit(config)
        elif config.update_strategy.lower() == "iekf":
            self.updater = IEKF(config)
        else:
            raise ValueError(f"Unknown Strategy: {config.update_strategy}")


    def predict(self, F: np.ndarray, Q: np.ndarray) -> None:
        """
        Phase 1 : Prediction (Time Update).
        Advances the state and covariance over time.
        
        Args:
            F (np.ndarray): State transition matrix. 
            Q (np.ndarray): Covariance matrix of process noise.
            
        """
        
        # Prediction of the next state
        self.x = F @ self.x
        
        # Prediction of the next covariance matrix
        self.p = F @ self.p @ F.T + Q

        # Hook for update strategies carrying additional representations of the state (e.g. particles)
        self.updater.on_predict(F)