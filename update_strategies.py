from abc import ABC, abstractmethod
import numpy as np
from models import get_initial_state, conv_Sphe2Cart, h_nonlinear, h_nonlinear_batch, compute_jacobian, get_Q_CV



class UpdateStrategy(ABC):

    def __init__(self, config):
        self.config = config
        # Initialization of EMA for adaptative Q
        self.ratio_ema = 0

    def compute_update_matrices(self, tracker, mask, R_part):
        """Generic compute of the jacobian, covariance innovation and Kalman gain matrices. Truncated accordingly ot the mask."""

        # Calculating jacobian for predicated state
        H_full = compute_jacobian(h_nonlinear, tracker.kalmanfilter.x, self.config.radar_pos)
        # Truncating jacobian accordingly to available measurements
        H_part = H_full[mask, :]
        # Calculating truncated covariance innovation 
        S_part = H_part @ tracker.kalmanfilter.p @ H_part.T + R_part
        # Kalman Gain
        K_part = tracker.kalmanfilter.p @ H_part.T @ np.linalg.solve(S_part, np.eye(S_part.shape[0]))

        return H_part, S_part, K_part

    def apply_ekf_update(self, tracker, y_part, K_part, H_part):
        """ Generic mathematical EKF update step. Updates the state and covariance matrices of the tracker in place."""
        
        # State Update
        tracker.kalmanfilter.x = tracker.kalmanfilter.x + K_part @ y_part
        # Covariance Update (Joseph form equivalent)
        I = np.eye(tracker.kalmanfilter.p.shape[0])
        tracker.kalmanfilter.p = (I - K_part @ H_part) @ tracker.kalmanfilter.p

    def on_predict(self, F):
        """Hook called after each prediction of the Kalman filter. Does nothing by default (used by filters carrying particles)."""
        pass

    def entry_thresholds(self):
        """Gating thresholds (indexed by degrees of freedom) used to accept a measurement. Overridden by filters using a specific entry gate (IEKF)."""
        return self.config.gating_thresholds

    def inflate_covariance(self, tracker, D2, dof):
        """
        Adaptive Q ("CV_AQ" transition model): inflates the predicted covariance in place when the normalized
        Mahalanobis distance of the innovation indicates a maneuver. Common to every filter: the caller then
        recomputes its own innovation covariance and Kalman gain with the inflated covariance.
        """

        # Calculating ratio (Normalizing DOF)
        current_ratio = D2 / self.config.maneuver_thresholds[dof]

        # Calculating EMA Mahalanobis distance & scale factor
        if self.ratio_ema == 0 : self.ratio_ema = current_ratio
        self.ratio_ema = (1-self.config.K_ema)*self.ratio_ema  + self.config.K_ema*current_ratio
        scale_factor = max(1, self.ratio_ema)

        # Inflating the predicted covariance with the additional process noise
        tracker.kalmanfilter.p += get_Q_CV(self.config.dt, (scale_factor - 1)*self.config.q_var_axis)

    @abstractmethod
    def apply(self, tracker, z_meas, z_pred, mask, R):
        pass

#---------------------------------------------------------------------------------------------------------------------------------------------------------#

class EKF_Gating(UpdateStrategy):
    """Handles dynamic truncation and standard Mahalanobis gating. Delegates the actual update logic to subclasses if gating succeeds."""

    def __init__(self, config):
        super().__init__(config)

    def apply(self, tracker, z_meas, z_pred, mask, R):

        # ---| Dynamic truncation |--- #
        
        z_meas_part = z_meas[mask]          # Only keeping valid measures
        z_pred_part = z_pred[mask]          # Only keeping the associated predicted measures
        R_part = R[np.ix_(mask, mask)]      # Only keeping the lines and columns associated to the valid measures

        H_part, S_part, K_part = self.compute_update_matrices(tracker, mask, R_part)

        # ---| Gating |--- #

        # Calculating truncated mahalanobis parameters
        D2 = calculate_mahalanobis(z_meas_part, z_pred_part, S_part)
        dof = np.sum(mask)

        if D2 > self.entry_thresholds()[dof]:
            # Measurement rejected
            return False

        if self.config.transition_model == "CV_AQ":
            # Adaptive Q: inflating the covariance, then recomputing the innovation covariance and Kalman gain
            self.inflate_covariance(tracker, D2, dof)
            S_part = H_part @ tracker.kalmanfilter.p @ H_part.T + R_part
            K_part = tracker.kalmanfilter.p @ H_part.T @ np.linalg.solve(S_part, np.eye(S_part.shape[0]))

        # Gating passed: calling the specific update of the child class
        return self.perform_update(tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part)

    @abstractmethod
    def perform_update(self, tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part):
        """Must be implemented by child classes to define what happens after gating succeeds."""
        pass



class EKF(EKF_Gating):
    """Traditional update mechanism of the standard EKF."""
    
    def perform_update(self, tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part):

        # Measurement Innovation 
        y_part = z_meas_part - z_pred_part
        self.apply_ekf_update(tracker, y_part, K_part, H_part)
        
        return True


        
class EKF_HeuristicReset(EKF_Gating):
    """Restarts the track (stops using the information inertia of the system) if the comparison 
    of the predicted and initialisation covariance matrices crosses a threshold."""

    def perform_update(self, tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part):

        # 1. Check for reset condition
        if attempt_heuristic_reset(tracker, mask, z_meas_part, self.config):
            return True
            
        # 2. Fallback to mathematical EKF update 
        y_part = z_meas_part - z_pred_part      # Measurement Innovation
        self.apply_ekf_update(tracker, y_part, K_part, H_part)
        return True

        

class EKF_HybridReset(EKF_Gating):
    """Partially restarts the track (stops using the position information inertia of the system) if the comparison of the predicted and 
    initialisation position covariance matrices crosses a threshold. The update method keeps the velocity information inertia of the system."""

    def perform_update(self, tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part):

        # 1. Check for reset condition
        if attempt_heuristic_hybrid_reset(tracker, mask, z_meas_part, self.config):
            return True
            
        # 2. Fallback to mathematical EKF update
        y_part = z_meas_part - z_pred_part      # Measurement Innovation
        self.apply_ekf_update(tracker, y_part, K_part, H_part)
        return True

#----------------------------------------------------------------------------------------------------------------------------------------------------------#

class CMKF(UpdateStrategy):
    """Uses a Centered Measurement Kalman Filter. The discrepency between prediction and measurement is calculated in the cartesian coordonates system.
    This filter induces two (partial) updates: position then velocity."""

    def __init__(self, config):
        super().__init__(config)
        # COMPOSITION : CMKF has a fallback startegy to treat partial mesaurements
        self.fallback_strategy = EKF(self.config)

    def apply(self, tracker, z_meas, z_pred, mask, R):

        # Transactional Backup (Rollback) 
        x_backup = np.copy(tracker.kalmanfilter.x)
        p_backup = np.copy(tracker.kalmanfilter.p)

        # ---| 1. Position Update |--- #

        if np.all(mask):

            Z_cart_pos = np.array(conv_Sphe2Cart(z_meas[[0, 2, 3]].flatten())).reshape(3, 1)      # Removing speed component
            H_lin = np.eye(3, 6)  
            X_pred_pos = H_lin @ tracker.kalmanfilter.x                                                    # Linear matrix only keeping cartesian coordonates of the position
            Y_cart = Z_cart_pos - X_pred_pos                                                      # Calculating the discrepency between prediction position and measurement position

            R_pol_pos = R[np.ix_([0, 2, 3], [0, 2, 3])]
            z_meas_pos = z_meas[[0, 2, 3]]
            J_s2c_pos = compute_jacobian(conv_Sphe2Cart, z_meas_pos)
            R_cart = J_s2c_pos @ R_pol_pos @ J_s2c_pos.T
            S_cart = H_lin @ tracker.kalmanfilter.p @ H_lin.T + R_cart
            K_cart = tracker.kalmanfilter.p @ H_lin.T @ np.linalg.solve(S_cart, np.eye(S_cart.shape[0]))

            # --- Cartesian Position Gating --- #

            D2 = calculate_mahalanobis(Z_cart_pos, X_pred_pos, S_cart)
            gating_threshold = self.config.gating_thresholds[3]
    
            if D2 <= gating_threshold:

                if self.config.transition_model == "CV_AQ":
                    # Adaptive Q: inflating the covariance, then recomputing the cartesian innovation covariance and Kalman gain
                    self.inflate_covariance(tracker, D2, 3)
                    S_cart = H_lin @ tracker.kalmanfilter.p @ H_lin.T + R_cart
                    K_cart = tracker.kalmanfilter.p @ H_lin.T @ np.linalg.solve(S_cart, np.eye(S_cart.shape[0]))

                tracker.kalmanfilter.x = tracker.kalmanfilter.x + K_cart @ Y_cart                                 # Updating position
                tracker.kalmanfilter.p = (np.eye(K_cart.shape[0]) - K_cart @ H_lin) @ tracker.kalmanfilter.p      # Updating covariance matrix: including position-velocity covariances

            else:
                # Measurement rejected: no update at all
                return False

        # ---| 2. Velocity Update |--- #

            z_pred_full_new = h_nonlinear(tracker.kalmanfilter.x, tracker.radar_pos)
            H_full_new = compute_jacobian(h_nonlinear, tracker.kalmanfilter.x, tracker.radar_pos)

            # Extracting only the radial velocity components (index 1)
            v_rad_meas = z_meas[1].reshape(1, 1)
            v_rad_pred = z_pred_full_new[1].reshape(1, 1)
            H_v_rad = H_full_new[1, :].reshape(1, 6)
 
            # Recomputing S & K for the radial velocity with the NEW covariance matrix
            R_v_rad = R[1, 1].reshape(1, 1)
            S_v_rad = H_v_rad @ tracker.kalmanfilter.p @ H_v_rad.T + R_v_rad
            K_v_rad = tracker.kalmanfilter.p @ H_v_rad.T @ np.linalg.solve(S_v_rad, np.eye(S_v_rad.shape[0]))

            # --- Radial Velocity Gating --- #
            
            D2_vel = calculate_mahalanobis(v_rad_meas, v_rad_pred, S_v_rad)
            gating_threshold = self.config.gating_thresholds[1]

            if D2_vel <= gating_threshold:
        
                # Second Update (Using standard EKF math for the 1D velocity)
                y_v_rad = v_rad_meas - v_rad_pred       # v_rad innovation
                self.apply_ekf_update(tracker, y_v_rad, K_v_rad, H_v_rad)
                return True

            else:
                # Measurement rejected: Rollback
                tracker.kalmanfilter.x = x_backup
                tracker.kalmanfilter.p = p_backup
                return False
                
        else:
            # Fallback : If partial measurement 
            return self.fallback_strategy.apply(tracker, z_meas, z_pred, mask, R)

#---------------------------------------------------------------------------------------------------------------------------------------------------------#

class UKF_Gating(UpdateStrategy):
    """Uses an Unscented Kalman Filter. The filter by passes the jacobian, fondamentally it is the same as a Monte Carlo simulation,
      but by chosing wisely a limited number of points based on Gaussian assumption (sigma points)."""

    def __init__(self, config):
        super().__init__(config)

    def unscented_transform(self, tracker, mask, R):
        """
        Propagates sigma points (generated from the current state and covariance) through the measurement function.
        Returns the predicted measurement (full, 4 components), the truncated innovation covariance and the Kalman gain.
        """

        # ---| 1. Unscented Transform Hyper Parameters |--- #

        n = 6                               # Input dimension
        alpha = 1e-3                        # Dispersion of the sigma points around the mean
        k = 0                               # Secondary scaling factor
        beta = 2                            # Distribution information (2 for gaussian distribution)
        Lambda = (alpha ** 2) * (n + k) - n

        # ---| 2. Initialization |--- #

        sigma_points_cart = np.zeros((n, 2*n+1))
        sigma_points_pol = np.zeros((4, 2*n+1))
        weights_mean = np.zeros(2*n+1)
        weights_cov = np.zeros(2*n+1)

        # ---| 3. Creating Sigma Points |--- #

        L = np.linalg.cholesky((n+Lambda)*tracker.kalmanfilter.p)    # P = symmetric positive-definite matrix -> L = lower triangular

        # Central point
        sigma_points_cart[:, 0] = tracker.kalmanfilter.x.flatten()
        weights_mean[0] = Lambda/(n+Lambda)
        weights_cov[0] = weights_mean[0] + (1.0 - (alpha ** 2) + beta)

        # Peripheral points
        for i in range(n):
            sigma_points_cart[:, i+1] = tracker.kalmanfilter.x.flatten() + L[:, i]
            weights_mean[i+1] = 1/(2*(n+Lambda))
            weights_cov[i+1] = 1/(2*(n+Lambda))
            sigma_points_cart[:, i+1+n] = tracker.kalmanfilter.x.flatten() - L[:, i]
            weights_mean[i+1+n] = 1/(2*(n+Lambda))
            weights_cov[i+1+n] = 1/(2*(n+Lambda))

        # ---| 4. Non-Linear Projection : State -> Measurement |--- #
        
        for i in range(2*n+1):
            sigma_points_pol[:, i] = h_nonlinear(sigma_points_cart[:, i], tracker.radar_pos).flatten()

        z_pred_ukf = np.zeros(4)
        for i in range(2*n+1):
            z_pred_ukf += weights_mean[i] * sigma_points_pol[:, i]       # Weighted average

        # ---| 5. Non-Linear Projection : Uncertainty Matrices |--- #

        # Initialization
        S_part = np.copy(R[np.ix_(mask, mask)] )          
        P_xz = np.zeros((n, np.sum(mask)))

        for i in range(2*n+1):
            # Polar discrepency
            z_diff = sigma_points_pol[mask, i].reshape(-1, 1) - z_pred_ukf[mask].reshape(-1, 1)
            
            # Cartesian difference
            x_diff = sigma_points_cart[:, i].reshape(6, 1) - tracker.kalmanfilter.x
            
            # Innovation Covariance Matrix (replaces H * P * H^T + R)
            S_part += weights_cov[i] * (z_diff @ z_diff.T)
            
            # Crossed Covariance P_xz (replaces P * H^T)
            P_xz += weights_cov[i] * (x_diff @ z_diff.T)

        # Kalman Gain
        K_part = P_xz @ np.linalg.inv(S_part)

        return z_pred_ukf, S_part, K_part

    def apply(self, tracker, z_meas, z_pred, mask, R):

        # ---| 1. Unscented Transform |--- #

        z_pred_ukf, S_part, K_part = self.unscented_transform(tracker, mask, R)

        # ---| 2. Gating |--- #

        D2 = calculate_mahalanobis(z_meas[mask], z_pred_ukf[mask].reshape(-1, 1), S_part)
        dof = np.sum(mask)

        if D2 > self.entry_thresholds()[dof]:
            # Measurement rejected
            return False

        if self.config.transition_model == "CV_AQ":
            # Adaptive Q: inflating the covariance, then regenerating the sigma points from the inflated covariance
            self.inflate_covariance(tracker, D2, dof)
            z_pred_ukf, S_part, K_part = self.unscented_transform(tracker, mask, R)

        # Innovation
        y_part = z_meas[mask] - z_pred_ukf[mask].reshape(-1, 1)

        # Calling specific update of the child class
        return self.perform_update(tracker, K_part, y_part, S_part, mask, z_meas)

    def apply_ukf_update(self, tracker, K_part, y_part, S_part):
        """
        Generic mathematical UKF update step. Updates the covariance matrice by using an equivalent formula which isn't using the Jacobian.
        """

        # State Update 
        tracker.kalmanfilter.x = tracker.kalmanfilter.x + K_part @ y_part
        # Covariance Update
        tracker.kalmanfilter.p = tracker.kalmanfilter.p - K_part @ S_part @ K_part.T

    @abstractmethod
    def perform_update(self, tracker, K_part, y_part, S_part, mask, z_meas):
        """Must be implemented by child classes to define what happens after gating succeeds."""
        pass



class UKF(UKF_Gating):
    """Traditional update mechanism of the standard UKF."""

    def perform_update(self, tracker, K_part, y_part, S_part, mask, z_meas):

        self.apply_ukf_update(tracker, K_part, y_part, S_part)
        return True
        


class UKF_HeuristicReset(UKF_Gating):
    """Restarts the track (stops using the information inertia of the system) if the comparison 
        of the predicted and initialisation covariance matrices crosses a threshold."""

    def perform_update(self, tracker, K_part, y_part, S_part, mask, z_meas):
        
        # 1. Check for reset condition
        if attempt_heuristic_reset(tracker, mask, z_meas, self.config):
            return True
            
        # 2. Fallback to mathematical UKF update
        self.apply_ukf_update(tracker, K_part, y_part, S_part)
        return True



class UKF_ParticleInit(UpdateStrategy):
    """
    UKF whose partially initialized phase is handled by a particle filter.
    After a partial initialization (unobserved azimuth and elevation), the state is non-Gaussian (uniform over a spherical shell):
    the Monte Carlo samples of the initialization are kept as particles, propagated and weighted by the measurement likelihood.
    At the first accepted complete measurement, the particles are summarized by their weighted mean and covariance (handover)
    and the track continues with a standard UKF. Tracks initialized with a complete measurement use the standard UKF directly.
    The exported state and covariance are always the weighted mean and covariance of the particles (Gaussian summary).
    """

    # Diagnostic: effective sample size at each handover, and number of Gaussian reinitializations (fallback)
    handover_ess = []
    fallback_count = 0

    def __init__(self, config):
        super().__init__(config)
        # COMPOSITION : standard UKF used outside the particle phase
        self.ukf = UKF(self.config)
        self.particles = None           # (N x 6) particles, None outside the particle phase
        self.weights = None             # (N,) normalized weights
        self.rng = np.random.default_rng(0)     # Dedicated generator: the global random stream is left untouched

    def load_particles(self, samples):
        """Starts the particle phase with the Monte Carlo samples of a partial initialization (uniform weights)."""
        self.particles = np.array(samples, dtype=float)
        self.weights = np.full(len(self.particles), 1.0 / len(self.particles))

    def on_predict(self, F):
        """Propagates the particles with the constant velocity model and random accelerations (equivalent to Q)."""
        if self.particles is None:
            return
        dt = self.config.dt
        N = len(self.particles)
        G = np.vstack((0.5 * dt**2 * np.eye(3), dt * np.eye(3)))                        # Acceleration -> state (Q = sigma^2 G G^T)
        acc = self.rng.normal(0.0, np.sqrt(self.config.q_var_axis), size=(N, 3))
        self.particles = self.particles @ F.T + acc @ G.T

    def export_moments(self, tracker):
        """Gaussian summary of the particles: weighted mean and covariance written in the Kalman filter."""
        x = self.weights @ self.particles
        diff = self.particles - x
        tracker.kalmanfilter.x = x.reshape(-1, 1)
        tracker.kalmanfilter.p = (self.weights[:, None] * diff).T @ diff

    def resample(self):
        """Systematic resampling (duplicates likely particles, removes unlikely ones)."""
        N = len(self.particles)
        positions = (self.rng.random() + np.arange(N)) / N
        idx = np.minimum(np.searchsorted(np.cumsum(self.weights), positions), N - 1)
        self.particles = self.particles[idx]
        self.weights = np.full(N, 1.0 / N)

    def apply(self, tracker, z_meas, z_pred, mask, R):

        # ---| Outside the particle phase: standard UKF |--- #
        if self.particles is None:
            return self.ukf.apply(tracker, z_meas, z_pred, mask, R)

        # ---| 1. Particles projected into the measurement space |--- #

        Z = h_nonlinear_batch(self.particles, tracker.radar_pos)[:, mask]      # (N x m) predicted measurements
        z_meas_part = z_meas[mask].flatten()
        R_part = R[np.ix_(mask, mask)]

        # ---| 2. Gating (moments of the predicted measurements) |--- #

        z_mean = self.weights @ Z
        dZ = Z - z_mean
        S_part = (self.weights[:, None] * dZ).T @ dZ + R_part
        D2 = calculate_mahalanobis(z_meas_part.reshape(-1, 1), z_mean.reshape(-1, 1), S_part)

        if D2 > self.entry_thresholds()[np.sum(mask)]:
            # Measurement rejected: the particles keep being propagated
            return False

        # ---| 3. Weighting by the measurement likelihood |--- #

        innov = z_meas_part - Z
        log_lik = -0.5 * np.sum((innov @ np.linalg.inv(R_part)) * innov, axis=1)
        log_w = np.log(np.maximum(self.weights, 1e-300)) + log_lik
        w = np.exp(log_w - np.max(log_w))
        self.weights = w / np.sum(w)
        ess = 1.0 / np.sum(self.weights**2)

        # ---| 4. Handover or Resampling |--- #

        # Complete measurement: handover
        if np.all(mask):
            UKF_ParticleInit.handover_ess.append(ess)
            if ess >= self.config.ess_min_handover:
                # Gaussian summary of the posterior particles
                self.export_moments(tracker)
            else:
                # Too few representative particles: Gaussian reinitialization from the complete measurement
                UKF_ParticleInit.fallback_count += 1
                tracker.kalmanfilter.x, tracker.kalmanfilter.p = get_initial_state(z_meas, self.config)
            # End of the particle phase: the track continues with the standard UKF
            self.particles, self.weights = None, None
            return True

        # Partial measurement: resampling
        self.export_moments(tracker)
        if ess < self.config.ess_resample_ratio * len(self.particles):
            self.resample()

        return True



#class Gaussian_Mixture_UKF(UpdateStrategy):

#---------------------------------------------------------------------------------------------------------------------------------------------------------#

class IEKF(EKF_Gating):

    def __init__(self, config):
        super().__init__(config)

    def entry_thresholds(self):
        """Permissive entry gate: the final (nominal) gate is applied after the iterations, on the relinearized innovation."""
        return self.config.iekf_entry_thresholds

    def perform_update(self, tracker, mask, z_meas_part, z_pred_part, K_part, H_part, R_part):
        kf = tracker.kalmanfilter
        x_origin = kf.x.copy()  
        x_prev = x_origin              
        H, K = H_part, K_part
        S = H @ kf.p @ H.T + R_part    
        z_lin_part = z_pred_part           
        y = z_meas_part - z_lin_part     

        for i in range(self.config.num_iteration):
            x_next = x_origin + K @ y                           # Computing new point from prior  
            step = np.linalg.norm(x_next[:3] - x_prev[:3])      # Position step between successive points
            x_prev = x_next                                         

            # Stop conditions
            if step < self.config.eps or i == self.config.num_iteration - 1:
                break
            # Jacobian and Kalman gain at next point
            kf.x = x_next
            H, S, K = self.compute_update_matrices(tracker, mask, R_part)
            z_lin_part = h_nonlinear(x_next)[mask] + H @ (x_origin - x_next) 
            y = z_meas_part - z_lin_part  

        kf.x = x_origin     # Restoring prior (in case of rejection and for final update)          

        # Final gatting for the corrected innovation from the last iteration
        D2 = calculate_mahalanobis(z_meas_part, z_lin_part, S)
        gating_threshold = self.config.gating_thresholds[np.sum(mask)]

        if D2 > gating_threshold:
            return False                    
        else:                       
            self.apply_ekf_update(tracker, y, K, H)
            return True

#------------------------------------------------------------------------------------------------------------------#
#                                          ---| Utility Functions |---                                             #
#------------------------------------------------------------------------------------------------------------------#


def attempt_heuristic_reset(tracker, mask, z_meas, config):

    # Evaluating restart if measurement is complete
    if np.all(mask):
        # Fetching initial state vector and covariance matrix in case of restart
        X_init, P_init = get_initial_state(z_meas, config) 
        
        # Calculation of the ratio of traces
        trace_pred = np.trace(tracker.kalmanfilter.p)
        trace_init = np.trace(P_init)
        
        # Threshold evaluation
        if (trace_pred / trace_init) > config.reset_threshold:
            # RESET : The prediction is overwritten by the new initialization.
            tracker.kalmanfilter.x = X_init
            tracker.kalmanfilter.p = P_init
            return True
            
    return False


def attempt_heuristic_hybrid_reset(tracker, mask, z_meas_part, config):

    if np.all(mask):
        X_init, P_init = get_initial_state(z_meas_part, config) 
        
        # Calculation of the ratio of position traces (first 3x3 block)
        trace_pred_pos = np.trace(tracker.kalmanfilter.p[0:3, 0:3])
        trace_init_pos = np.trace(P_init[0:3, 0:3])
        
        if (trace_pred_pos / trace_init_pos) > config.reset_threshold:
            # RESET: Hybrid state fusion
            tracker.kalmanfilter.x = np.vstack((X_init[0:3], tracker.kalmanfilter.x[3:6]))
            
            P_reset = np.zeros((6, 6))
            P_reset[0:3, 0:3] = P_init[0:3, 0:3]
            P_reset[3:6, 3:6] = tracker.kalmanfilter.p[3:6, 3:6]
            tracker.kalmanfilter.p = P_reset
            return True
            
    return False


def calculate_mahalanobis(meas: np.ndarray, pred: np.ndarray, S: np.ndarray) -> float:
        """
        Computes the squared Mahalanobis distance between the actual measurement 
        and the predicted measurement.
        
        Args:
            z_meas (np.ndarray): The radar measurement vector.
            z_pred (np.ndarray): The converted prediction into measurement.
            S (np.ndarray): Covariance Innovation (plausible innovation)
        Returns:
            D2 (float) : Mahalanobis distance
        """

        innovation = meas - pred
        D2 = innovation.T @ np.linalg.solve(S, innovation)      # Same as : inov.T x inv(S) x inov

        return D2.item()