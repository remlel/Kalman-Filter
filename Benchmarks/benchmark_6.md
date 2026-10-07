# Benchmark 6 — Transition Model: Adaptive Q

## 1. Objective

Up to this point, our evaluations have focused on comparing different Kalman Filter architectures while maintaining a static Constant Velocity (CV) transition model. The objective of this benchmark is to evaluate whether implementing a more sophisticated, dynamic transition model can successfully enhance tracking performance during target maneuvers.

Instead of expanding the state vector to include a Constant Acceleration (CA) hypothesis, this approach utilizes an **Adaptive Process Noise (Adaptive Q)** strategy. The baseline CV transition matrix remains unchanged, but the process noise matrix Q is dynamically scaled when a maneuver is detected. This detection is managed through a dual-threshold gating mechanism applied to the Mahalanobis distance of the measurement residual (which follows a chi-squared distribution based on the variable dimension of the incoming measurements):

*   **Rejection Gate (99.9% threshold):** A highly permissive outer boundary designed to reject only severe outliers and clutter. This prevents the filter from discarding valid measurements during aggressive maneuvers.
*   **Maneuver Gate (95% threshold):** A tighter inner boundary used to flag potential deviation from the constant velocity model.
*   **Temporal Confirmation:** To avoid destabilizing the filter on isolated false alarms, a maneuver is only confirmed—and the Q matrix amplified—if the residual exceeds the 95% Maneuver Gate for 3 consecutive time steps.

**Methodology and Fair Comparison:**
It is critical to note that all previous benchmarks utilized a strict 95% threshold for measurement rejection. Increasing this rejection gate to 99.9% will inherently alter the tracking metrics, likely reducing overall precision in favor of higher track availability. 

To ensure an honest and rigorous evaluation, we will first re-evaluate the baseline static CV model using the new 99.9% rejection threshold. By comparing the Adaptive Q model against this updated baseline, we can isolate the performance changes caused purely by the widened gate from the actual benefits provided by the dynamic Q scaling mechanism.