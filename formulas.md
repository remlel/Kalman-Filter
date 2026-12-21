# Extended Kalman Filter (EKF) - Equations Reference

## 1. Vectors & Matrices Definition
* **State Vector** $`X`$ **(6x1):** $`[x, y, z, v_x, v_y, v_z]^T`$
* **Measurement Vector** $`Z`$ **(4x1):** $`[r, \dot{r}, \theta, \phi]^T`$ (Range, Doppler, Azimuth, Elevation)
* **Transition Matrix** $`F`$ **(6x6):** Linear kinematic model (State transition)
* **Process Noise Covariance** $`Q`$ **(6x6):** Uncertainty in the kinematic model (e.g., accelerations)
* **Measurement Function** $`h(X)`$**:** Non-linear mapping from Cartesian state to Spherical measurement
* **Jacobian Matrix** $`H`$ **(4x6):** Partial derivatives of $`h(X)`$ with respect to $`X`$
* **Measurement Noise Covariance** $`R`$ **(4x4):** Radar measurement uncertainties (variances)

---

## 2. Predict Phase (Time Update)
Advances the state and covariance matrices to the current time step.

**State Prediction:**

$$
\hat{X}_{k|k-1} = F \hat{X}_{k-1|k-1}
$$

**Covariance Prediction:**

$$
P_{k|k-1} = F P_{k-1|k-1} F^T + Q
$$

---

## 3. Update Phase (Measurement Update)
Corrects the prediction using the new radar measurement.

**Innovation (Measurement Residual):**

$$
Y_k = Z_k - h(\hat{X}_{k|k-1})
$$

**Innovation Covariance:**

$$
S_k = H_k P_{k|k-1} H_k^T + R
$$

**Kalman Gain:**

$$
K_k = P_{k|k-1} H_k^T S_k^{-1}
$$

**State Update:**

$$
\hat{X}_{k|k} = \hat{X}_{k|k-1} + K_k Y_k
$$

**Covariance Update:**

$$
P_{k|k} = (I - K_k H_k) P_{k|k-1}
$$

---

# Mahalanobis Distance

## 1. Formula

The Mahalanobis distance is defined as

$$
D^2 = (z_{meas} - z_{pred})^T S^{-1} (z_{meas} - z_{pred})
$$

where

- $`z_{meas}`$ is the measurement.
- $`z_{pred}`$ is the predicted measurement.
- $`S`$ is the innovation covariance matrix.

The innovation is

$$
Y = z_{meas} - z_{pred}
$$

---

## 2. Intuition

Unlike the Euclidean distance, the Mahalanobis distance evaluates the **consistency** of the innovation with respect to its expected uncertainty.

A given innovation may be:
- perfectly acceptable if the measurement uncertainty is large,
- highly unlikely if the measurement uncertainty is small.

Therefore, the Mahalanobis distance is a **relative** distance, whereas the Euclidean distance is an **absolute** distance.

---

## 3. Role of the Innovation Covariance

The innovation covariance matrix

$$
S = H P H^T + R
$$

describes the expected uncertainty of the innovation.

Its inverse $`S^{-1}`$ weights each direction according to its uncertainty:

- **large variance** → small penalty,
- **small variance** → large penalty.

If $`S = I`$, the Mahalanobis distance reduces to the standard Euclidean distance.

---

## 4. Geometric Interpretation

The expression

$$
D^2 = \nu^T S^{-1} \nu
$$

is a **quadratic form**.

Since $`S^{-1}`$ is symmetric positive definite,

$$
D = \sqrt{\nu^T S^{-1} \nu}
$$

defines a norm.

Instead of measuring distances with circles (Euclidean geometry), the Mahalanobis distance measures distances with ellipsoids whose shape is determined by the covariance matrix.

---

## 5. Gating

The squared Mahalanobis distance $`D^2`$ is compared with a threshold $`\gamma`$.

Assuming consistency between prediction model and target behaviour as well as gaussian errors:

$$
\tilde{y}_k \sim \mathcal{N}(0, S_k)
$$

$`D^2`$ follows a Chi-square distribution whose degrees of freedom correspond to the measurement dimension:

$$
D^2 \sim \chi^2(n)
$$

where $`n`$ is the number of measurement components.

For a **4-dimensional measurement** (`Range`, `Radial Speed`, `Azimuth`, `Elevation`), the most common thresholds are:

| Confidence level | Threshold $`\gamma`$ |
|-----------------:|--------------------:|
| 95% | **9.49** |
| 99% | **13.28** |

The threshold therefore defines the size of the **validation gate** (an ellipsoid in the measurement space):

- **Small** $`\gamma`$ → stricter gate, more measurements are rejected.
- **Large** $`\gamma`$ → more permissive gate, more measurements are accepted.

If

$$
D^2 < \gamma
$$

the innovation is considered statistically consistent with the predicted uncertainty, and the measurement is accepted.

Otherwise, the innovation is considered too unlikely under the assumed Gaussian model, and the measurement is rejected.

---

# Converted Measurement Kalman Filter (CMKF) - Equations Reference

## 1. Specific Vectors & Matrices
* **Converted Measurement** $`Z_{cart}`$ **(3x1):** $`[x_{meas}, y_{meas}, z_{meas}]^T`$ obtained via Spherical-to-Cartesian conversion.
* **Doppler Measurement** $`Z_{vel}`$ **(1x1):** $`[v_{rad}]`$
* **Linear Observation Matrix** $`H_{lin}`$ **(3x6):** $`\begin{bmatrix} I_{3\times3} & 0_{3\times3} \end{bmatrix}`$ (Extracts only Cartesian positions).
* **Converted Noise Covariance** $`R_{cart}`$ **(3x3):** Cartesian projection of the polar position noise.
* **Conversion Jacobian** $`J_{s2c}`$ **(3x3):** Partial derivatives of the Spherical-to-Cartesian transformation evaluated at the measurement.

---

## 2. Stage 1: Linear Position Update
Transforms the measurement to Cartesian space to perform a purely linear Kalman update.

**Converted Measurement & Covariance:**

$$
Z_{cart} = \text{Sphe2Cart}(r, \theta, \phi)
$$

$$
R_{cart} = J_{s2c} R_{pos} J_{s2c}^T
$$

**Linear Innovation & Gain:**

$$
Y_{cart} = Z_{cart} - H_{lin} \hat{X}_{k|k-1}
$$

$$
S_{cart} = H_{lin} P_{k|k-1} H_{lin}^T + R_{cart}
$$

$$
K_{cart} = P_{k|k-1} H_{lin}^T S_{cart}^{-1}
$$

**Intermediate State & Covariance Update:**

$$
\hat{X}_{int} = \hat{X}_{k|k-1} + K_{cart} Y_{cart}
$$

$$
P_{int} = (I - K_{cart} H_{lin}) P_{k|k-1}
$$

> **Note - Velocity Correction:** Although $`H_{lin}`$ zeroes out the velocity components of the measurement, the velocity state is still corrected during this stage thanks to the position-velocity cross-correlations implicitly stored in $`P_{k|k-1}`$.

---

## 3. Stage 2: Non-Linear Doppler Update
Updates the filter using the radial velocity measurement. Crucially, the non-linear Jacobian is evaluated around the newly corrected intermediate state $`\hat{X}_{int}`$.

**Non-Linear Innovation (Doppler only):**

$$
Y_{vel} = v_{rad} - h_{vrad}(\hat{X}_{int})
$$

**Jacobian & Innovation Covariance:**

$$
H_{vrad} = \left. \frac{\partial h_{vrad}}{\partial X} \right|_{X = \hat{X}_{int}} \quad \text{(Size: 1x6)}
$$

$$
S_{vel} = H_{vrad} P_{int} H_{vrad}^T + R_{vrad}
$$

**Final State & Covariance Update:**

$$
K_{vel} = P_{int} H_{vrad}^T S_{vel}^{-1}
$$

$$
\hat{X}_{k|k} = \hat{X}_{int} + K_{vel} Y_{vel}
$$

$$
P_{k|k} = (I - K_{vel} H_{vrad}) P_{int}
$$

> **Note - Partial Measurements Constraint:** The Spherical-to-Cartesian conversion inherently requires angles (Azimuth and Elevation). If the incoming measurement is partial (e.g., Range/Doppler only), the CMKF architecture cannot be applied. The pipeline must dynamically fall back to the Standard EKF update for these specific measurements.

---

# Unscented Kalman Filter (UKF) - Equations Reference

> **Note - Core Concept:** The UKF entirely discards Jacobians and linearization. It uses the Unscented Transform (UT) to deterministically sample the probability distribution (Sigma Points) and pass them through the true non-linear measurement function. This directly overcomes Jensen's inequality $`E[h(X)] \neq h(E[X])`$, and accurately captures the posterior mean and covariance to the 3rd order.

## 1. UT Parameters & Sigma Points Generation
The state space of dimension $`N`$ is represented by $`2N+1`$ deterministically chosen Sigma Points.

**UT Scaling Parameters:**
* $`N`$: State dimension (6 for 3D position & velocity)
* $`\lambda`$: Scaling parameter defining the spread of the points ($`\lambda = \alpha^2(N+\kappa)-N`$)
* $`\gamma = \sqrt{N+\lambda}`$: Covariance multiplier

**Weights Formulation:**

$$
W_0^{(m)} = \frac{\lambda}{N+\lambda} \quad \text{(Mean weight for the central point)}
$$

$$
W_0^{(c)} = \frac{\lambda}{N+\lambda} + (1 - \alpha^2 + \beta) \quad \text{(Covariance weight for the central point)}
$$

$$
W_i^{(m)} = W_i^{(c)} = \frac{1}{2(N+\lambda)} \quad \text{for } i = 1, \dots, 2N \quad \text{(Weights for the peripheral points)}
$$

**Sigma Points Creation** ($`\mathcal{X}_i`$)**:**

A matrix $`L`$ is derived from the Cholesky decomposition of the predicted covariance: $`L = \text{cholesky}(P_{k|k-1})`$ with $`L L^T = P_{k|k-1}`$

$$
\mathcal{X}_0 = \hat{X}_{k|k-1}
$$

$$
\mathcal{X}_i = \hat{X}_{k|k-1} + \gamma L_i \quad \text{for } i = 1, \dots, N
$$

$$
\mathcal{X}_{i+N} = \hat{X}_{k|k-1} - \gamma L_i \quad \text{for } i = 1, \dots, N
$$

(Where $`L_i`$ is the $`i`$-th column of the matrix $`L`$.)

---

## 2. Measurement Projection (Non-Linear)
Each Sigma Point is projected through the non-linear measurement function $`h(X)`$.

**Projected Sigma Points** ($`\mathcal{Z}_i`$)**:**

$$
\mathcal{Z}_i = h(\mathcal{X}_i) \quad \text{for } i = 0, \dots, 2N
$$

**Predicted Measurement Weighted Mean:**

$$
\hat{Z}_{k} = \sum_{i=0}^{2N} W_i^{(m)} \mathcal{Z}_i
$$

---

## 3. Update Phase (Jacobian-Free)
Replaces the standard $`H P H^T`$ and $`P H^T`$ matrices with cross-correlations of the Sigma Points.

**Measurement Innovation:**

$$
Y_k = Z_{meas} - \hat{Z}_{k}
$$

**Innovation Covariance** ($`S_k`$)**:**

$$
S_k = \sum_{i=0}^{2N} W_i^{(c)} (\mathcal{Z}_i - \hat{Z}_{k})(\mathcal{Z}_i - \hat{Z}_{k})^T + R
$$

**State-Measurement Cross-Covariance** ($`P_{xz}`$)**:**

$$
P_{xz} = \sum_{i=0}^{2N} W_i^{(c)} (\mathcal{X}_i - \hat{X}_{k|k-1})(\mathcal{Z}_i - \hat{Z}_{k})^T
$$

**Kalman Gain & Final Update:**

$$
K_k = P_{xz} S_k^{-1}
$$

$$
\hat{X}_{k|k} = \hat{X}_{k|k-1} + K_k Y_k
$$

$$
P_{k|k} = P_{k|k-1} - K_k S_k K_k^T
$$

---

> **Note - Covariance Update Formula:** Since the matrix $`H`$ is never explicitly computed, the classical EKF covariance update equation $`P = (I - KH)P`$ cannot be used. The equivalent, stable formulation $`P = P - K S K^T`$ is utilized instead.

---

# Iterated Extended Kalman Filter (IEKF) - Equations Reference

> **Note - Core Concept:** The IEKF is an EKF whose measurement update is repeated several times. It re-linearizes $`h`$ at the successively improved estimate $`X_i`$, which reduces the linearization error. Each iteration is a Gauss-Newton step on the MAP cost (Section 0). The prior $`\hat{X}_{k|k-1}`$, $`P_{k|k-1}`$ stays fixed during all iterations.

## 0. MAP Framework (Maximum A Posteriori)
The MAP estimate is the state that maximizes the posterior density $`p(X \mid Z_{meas})`$, i.e. the most probable state given the prior (prediction) and the measurement.

**Gaussian assumptions:**
* Prior:

$$
X \sim \mathcal{N}\left(\hat{X}_{k|k-1}, P_{k|k-1}\right)
$$

* Measurement:

$$
Z_{meas} = h(X) + v, \quad v \sim \mathcal{N}(0, R)
$$

**Bayes' rule:**

$$
p(X \mid Z_{meas}) \propto p(Z_{meas} \mid X) p(X)
$$

Taking the negative logarithm, the posterior maximization becomes a minimization of the cost $`J`$ (up to an additive constant):

$$
J(X) = \frac{1}{2}(X - \hat{X}_{k|k-1})^T P_{k|k-1}^{-1} (X - \hat{X}_{k|k-1}) + \frac{1}{2}(Z_{meas} - h(X))^T R^{-1} (Z_{meas} - h(X))
$$

$$
\hat{X}_{MAP} = \arg\min_X J(X)
$$

* **Prior term:** penalizes the distance to the prediction, weighted by $`P_{k|k-1}^{-1}`$.
* **Measurement term:** penalizes the measurement residual, weighted by $`R^{-1}`$.

**Link with the filters:**
* If $`h`$ is linear, $`J`$ is quadratic and the Kalman update gives $`\hat{X}_{MAP}`$ exactly.
* If $`h`$ is non-linear, $`J`$ has no closed-form minimizer. The EKF approximates it with a single linearization at the prior. The IEKF minimizes it iteratively: linearizing $`h`$ at $`X_i`$ turns $`J`$ into a quadratic $`\tilde{J}_i`$, whose minimizer is $`X_{i+1}`$ (a Gauss-Newton step).

## 1. Models & Notation

**IEKF Parameters:**
* $`\hat{X}_{k|k-1}`$, $`P_{k|k-1}`$: predicted state and covariance (from the prediction step, unchanged)
* $`X_i`$: linearization point (state) at iteration $`i`$ (current estimate), with $`X_0 = \hat{X}_{k|k-1}`$
* $`H_i = \dfrac{\partial h}{\partial X}\Big|_{X=X_i}`$: measurement Jacobian evaluated at $`X_i`$
* $`n_{iter}`$: number of iterations

---

## 2. Iterative Update Loop
For $`i = 0, \dots, n_{iter}-1`$:

**Jacobian at the current linearization point:**

$$
H_i = \frac{\partial h}{\partial X}\Big|_{X=X_i}
$$

**Corrected Innovation** (consistent with the model linearized at $`X_i`$):

$$
\tilde{Y}_i = Z_{meas} - \left(h(X_i) + H_i(\hat{X}_{k|k-1} - X_i)\right)
$$

**Innovation Covariance:**

$$
S_i = H_i P_{k|k-1} H_i^T + R
$$

**Kalman Gain:**

$$
K_i = P_{k|k-1} H_i^T S_i^{-1}
$$

**New Linearization Point:**

$$
X_{i+1} = \hat{X}_{k|k-1} + K_i \tilde{Y}_i
$$

> **Note - First Iteration = EKF:** At $`i=0`$, $`X_0 = \hat{X}_{k|k-1}`$, so the last term vanishes: $`\tilde{Y}_0 = Z_{meas} - h(\hat{X}_{k|k-1})`$. This is the classical EKF innovation. With $`n_{iter}=1`$, the IEKF is exactly the EKF.

> **Note - Why the extra term:** Each $`X_{i+1}`$ is computed from the **prior** $`\hat{X}_{k|k-1}`$, not from $`X_i`$. The term $`H_i(\hat{X}_{k|k-1} - X_i)`$ keeps the innovation consistent with this: it is the predicted measurement of the linearized model $`h(X) \approx h(X_i) + H_i(X - X_i)`$ evaluated at the prior. Using $`Z - h(\hat{X}_{k|k-1})`$ together with $`H_i, S_i`$ would mix the true non-linear $`h`$ at the prior with a model linearized elsewhere.

**Stopping criterion (optional):** stop early if $`\|X_{i+1} - X_i\| < \epsilon`$, or if the MAP cost (Section 3) no longer decreases.

---

## 3. Gating (Two-Stage)
The gate must test the measurement against the **prior**, with a statistic that still follows a $`\chi^2`$ law. Gating only on $`Z - h(X_{final})`$ is not valid: the state has already been pulled toward the measurement, so an outlier can be absorbed.

**Stage 1 - Coarse gate at the predicted point (before iterating):**

$$
d_0^2 = \tilde{Y}_0^T S_0^{-1} \tilde{Y}_0
$$

with

$$
Y_0 = Z_{meas} - h(\hat{X}_{k|k-1}), \qquad S_0 = H_0 P_{k|k-1} H_0^T + R
$$

Reject if $`d_0^2 > \chi^2_{M}(p_{coarse})`$ (generous threshold, e.g. $`p = 0.9999`$). Removes gross outliers and avoids diverging iterations.

**Stage 2 - Final gate at the converged point (after iterating):**

$$
d^2 = \tilde{Y}_{last}^T S_{last}^{-1} \tilde{Y}_{last}
$$

Equivalent to the MAP cost at $`X^{\ast}`$ (the converged estimate):

$$
d^2 = (X^{\ast} - \hat{X}_{k|k-1})^{T} P_{k|k-1}^{-1} (X^{\ast} - \hat{X}_{k|k-1}) + (Z_{meas} - h(X^{\ast}))^{T} R^{-1} (Z_{meas} - h(X^{\ast}))
$$

Reject if $`d^2 > \chi^2_{M}(p_{fine})`$ (tighter threshold, e.g. $`p = 0.95`$). On rejection, discard the update and keep $`\hat{X}_{k|k-1}, P_{k|k-1}`$.

> **Note - Why the MAP cost cannot be fooled:** If an outlier drags $`X^{\ast}`$ toward it, the measurement term decreases but the prior term increases. The sum remains large for an inconsistent measurement.

---

## 4. Final Update
With $`X^{\ast} = X_{n_{iter}}`$ and the matrices $`H^{\ast}, S^{\ast}, K^{\ast}`$ of the **last iteration**:

$$
\hat{X}_{k|k} = X^{\ast}
$$

$$
P_{k|k} = (I - K^{\ast} H^{\ast})P_{k|k-1}
$$

> **Note - Covariance Form:** For numerical robustness, use the Joseph form:

$$
P_{k|k} = (I - K^{\ast} H^{\ast}) P_{k|k-1} (I - K^{\ast} H^{\ast})^T + K^{\ast} R K^{\ast T}
$$

---

# Particle Filter Initialization (UKF + PF) - Equations Reference

> **Note - Core Concept:** A particle filter (PF) represents the state distribution by $`N`$ random weighted samples (particles) instead of a mean and a covariance. It makes **no Gaussian assumption** and applies Bayes' rule directly through the weights: there is no linearization, no Jacobian and no Kalman gain. Here, it is only used during the non-Gaussian phase following a partial initialization (unobserved azimuth and elevation, uniform distribution). At the first complete measurement, the particles are summarized by a Gaussian and a standard UKF takes over.

## 0. Bayesian Framework
Every filter of this document approximates the same recursion on the posterior density $`p(X_k \mid Z_{1:k})`$:

$$
\text{Prediction:} \quad p(X_k \mid Z_{1:k-1}) = \int p(X_k \mid X_{k-1}) p(X_{k-1} \mid Z_{1:k-1}) dX_{k-1}
$$

$$
\text{Update:} \quad p(X_k \mid Z_{1:k}) \propto p(Z_k \mid X_k) p(X_k \mid Z_{1:k-1})
$$

* **Kalman filters** (EKF, UKF, IEKF, CMKF) assume these densities are Gaussian: only the mean and covariance are propagated, and the update is linear ($`K_k`$).
* **The particle filter** represents the density by weighted samples:

$$
p(X_k \mid Z_{1:k}) \approx \sum_{i=1}^{N} w_k^{(i)} \delta\left(X - X_k^{(i)}\right), \qquad \sum_{i=1}^{N} w_k^{(i)} = 1
$$

The prediction moves the particles, the update changes their weights.

## 1. Models & Notation

**PF Parameters:**
* $`X^{(i)}`$, $`w^{(i)}`$: state and weight of particle $`i`$ ($`i = 1, \dots, N`$)
* $`N`$: number of particles (the Monte Carlo samples of the partial initialization)
* $`ESS`$: effective sample size (Section 5)
* $`r_{ESS}`$: resampling ratio (e.g. 0.5)
* $`ESS_{min}`$: minimal effective sample size at handover (e.g. 20)

---

## 2. Initialization
The particles are the Monte Carlo samples already generated by the partial initialization (range and radial velocity Gaussian, azimuth and elevation uniform over the field of view, mapped to the cartesian state):

$$
X_0^{(i)} = f_{map}\left(r^{(i)}, \theta^{(i)}, \phi^{(i)}, v_u^{(i)}, v_v^{(i)}, v_w^{(i)}\right), \qquad w_0^{(i)} = \frac{1}{N}
$$

The exported state and covariance are the moments of the particles (Section 4).

---

## 3. Prediction (Particle Propagation)
Each particle follows the constant velocity model with its own random acceleration $`a^{(i)} \sim \mathcal{N}(0, \sigma_a^2 I_3)`$:

$$
X_{k|k-1}^{(i)} = F X_{k-1}^{(i)} + G a^{(i)}, \qquad G = \begin{bmatrix} \frac{\Delta t^2}{2} I_3 & \Delta t I_3 \end{bmatrix}^T
$$

The weights are unchanged. Since $`Q = \sigma_a^2 G G^T`$, this is the sampled equivalent of $`P_{k|k-1} = F P F^T + Q`$.

---

## 4. Gaussian Summary (Exported State)

**Moments of the particles** (exported at each step, used by the gating of the next filters and by the metrics):

$$
\hat{X}_{k|k} = \sum_{i=1}^{N} w^{(i)} X^{(i)}, \qquad P_{k|k} = \sum_{i=1}^{N} w^{(i)} \left(X^{(i)} - \hat{X}_{k|k}\right)\left(X^{(i)} - \hat{X}_{k|k}\right)^T
$$

The individual particles are only an internal representation: the output of the filter at each time step is this state and covariance. How it is obtained for each outcome of the update is specified at the end of each outcome (Section 5).

---

## 5. Update

**Measurement Projection** (true non-linear function, applied to every particle):

$$
\mathcal{Z}^{(i)} = h\left(X_{k|k-1}^{(i)}\right)
$$

**Gating** (Mahalanobis distance):

$$
\hat{Z}_k = \sum_{i=1}^{N} w^{(i)} \mathcal{Z}^{(i)}, \qquad S_k = \sum_{i=1}^{N} w^{(i)} \left(\mathcal{Z}^{(i)} - \hat{Z}_k\right)\left(\mathcal{Z}^{(i)} - \hat{Z}_k\right)^T + R
$$

$$
d^2 = (Z_{meas} - \hat{Z}_k)^T S_k^{-1} (Z_{meas} - \hat{Z}_k)
$$

The gate tests the measurement against the **whole cloud**, not each particle.

> **Note - Link with the UKF:** $`\hat{Z}_k`$ and $`S_k`$ are computed exactly as in the UKF, but with $`N`$ random particles instead of $`2N+1`$ deterministic sigma points.

### Outcome 1 - Measurement Rejected: $`d^2 > \chi^2_{M}(p)`$

No update: the particles and their weights are unchanged, $`X_{k|k}^{(i)} = X_{k|k-1}^{(i)}`$. They will be propagated again at the next prediction.

**State at time $`k`$:** Gaussian summary (Section 4) of the predicted particles. Since the propagation is the sampled equivalent of the Kalman prediction (Section 3), it is the predicted state and covariance: $`\hat{X}_{k|k} = \hat{X}_{k|k-1}`$, $`P_{k|k} = P_{k|k-1}`$ (directly given by the standard prediction step in the implementation).

### Outcome 2 - Measurement Accepted: $`d^2 \leq \chi^2_{M}(p)`$

**Likelihood of each particle** (truncated to the available components, as for partial updates):

$$
p\left(Z_{meas} \mid X^{(i)}\right) \propto \exp\left(-\frac{1}{2} \left(Z_{meas} - \mathcal{Z}^{(i)}\right)^T R^{-1} \left(Z_{meas} - \mathcal{Z}^{(i)}\right)\right)
$$

It only involves $`R`$: a particle is likely if its predicted measurement (which takes into account process noise) is close to the measurement, relative to the **sensor accuracy**.

**Weight Update (Bayes' rule) & Normalization:**

$$
\tilde{w}^{(i)} = w^{(i)} p\left(Z_{meas} \mid X^{(i)}\right), \qquad w^{(i)} \leftarrow \frac{\tilde{w}^{(i)}}{\sum_{j=1}^{N} \tilde{w}^{(j)}}
$$

> **Note - Log Domain:** The likelihoods can underflow to zero ($`e^{-500}`$). The update is computed on $`\log \tilde{w}^{(i)} = \log w^{(i)} + \log p(Z_{meas} \mid X^{(i)})`$, and the maximum is subtracted before the exponential. This constant disappears with the normalization.

**Effective Sample Size:**

$$
ESS = \frac{1}{\sum_{i=1}^{N} \left(w^{(i)}\right)^2}
$$

$`ESS = N`$ for uniform weights and $`ESS = 1`$ if a single particle carries all the weight: it is the number of particles actually representing the distribution.

The next step depends on the type of measurement.

#### Case 2a - Partial Measurement: Resampling

**Resampling condition:**

$$
ESS < r_{ESS} N
$$

If the condition is not met, the weights are kept as they are. Otherwise, a new set of $`N`$ particles is drawn among the current ones, each particle being selected with probability $`w^{(i)}`$, and the weights are reset to $`1/N`$. Likely particles are duplicated, unlikely ones are removed.

**Systematic Resampling Algorithm:**

1. Cumulative weights: particle $`i`$ owns the interval $`[C_{i-1}, C_i)`$ of length $`w^{(i)}`$ on the segment $`[0, 1]`$:

$$
C_0 = 0, \qquad C_i = \sum_{j=1}^{i} w^{(j)}, \qquad C_N = 1
$$

2. A single random offset $`U \sim \mathcal{U}[0, 1)`$ defines $`N`$ equally spaced pointers:

$$
u_j = \frac{U + j}{N}, \qquad j = 0, \dots, N-1
$$

3. Each pointer selects the particle whose interval contains it, and all weights are reset:

$$
X_{new}^{(j)} = X^{(i)} \quad \text{such that} \quad C_{i-1} \leq u_j < C_i, \qquad w_{new}^{(j)} = \frac{1}{N}
$$

Particle $`i`$ is copied $`\lfloor N w^{(i)} \rfloor`$ or $`\lceil N w^{(i)} \rceil`$ times.

> **Note - What Resampling Changes:** The represented distribution is unchanged (in expectation): only its representation changes, from few heavy particles to many particles with equal weights. The ESS returns to $`N`$, but no information is created: the copies are identical, and only diverge at the next prediction through their independent accelerations $`a^{(i)}`$.

> **Note - Degeneracy:** Without resampling, after a few updates almost all the weight concentrates on a few particles and the others are wasted. Resampling refocuses the computation on the likely regions of the state space.

**State at time $`k`$ (order of operations):**
1. Weight update (Outcome 2).
2. Gaussian summary (Section 4) computed with the updated weights: $`\hat{X}_{k|k}, P_{k|k}`$.
3. Resampling, if the condition is met.

The summary is computed **before** resampling: resampling does not change the represented distribution but adds random noise to its representation. It only prepares the particles for the next time step.

#### Case 2b - Complete Measurement: Handover

The angles are measured: the state becomes Gaussian again, and the particle phase ends (no resampling):
* If $`ESS \geq ESS_{min}`$: $`\hat{X}_{k|k}, P_{k|k}`$ are taken from the particles (Section 4), which are discarded. The track continues with the standard UKF.
* If $`ESS < ESS_{min}`$: the covariance estimated from too few particles is unreliable. Fallback: Gaussian initialization from the complete measurement (equivalent to a reset).

> **Note - Number of Particles:** A precise measurement only selects the particles falling inside its likelihood region. For uniform angles over the field of view, the number of selected particles is roughly $`N \cdot \frac{\text{likelihood area}}{\text{field of view area}}`$ (e.g. $`\approx 36 \text{ deg}^2 / 8100 \text{ deg}^2`$ for $`\sigma = 3^{\circ}`$ over $`90^{\circ} \times 90^{\circ}`$). The more informative the measurement compared with the prior, the more particles are needed.

---

## 6. Decision Summary

| Measurement | Weights | Then |
|---|---|---|
| Rejected by the gate (Outcome 1) | unchanged | particles propagated only |
| Partial, accepted (Case 2a) | updated | resampling if $`ESS < r_{ESS} N`$ |
| Complete, accepted (Case 2b) | updated | handover, end of the particle phase |

> **Note - Combination with Gaussian Filters:** The particle phase is independent of the filter taking over: the handover only provides $`\hat{X}, P`$, so the same mechanism can precede an EKF, a UKF or an IEKF. The particle filter is used only where the Gaussian assumption fails, and the cheaper Gaussian filter everywhere else.

---
