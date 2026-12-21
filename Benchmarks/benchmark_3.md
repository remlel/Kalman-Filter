# Benchmark 3 — Converted Measurement Kalman Filter

## 1. Objective

The objective of this benchmark is to evaluate the performance of the Converted Measurement Kalman Filter (CMKF).

The previous benchmarks showed that the standard EKF can handle partial updates relatively well, while partial initialization can lead to degraded tracking performance. A heuristic reset strategy was previously introduced, with a reset threshold of 1.2, and was identified as the most effective overall configuration for handling partial initialization while maintaining the standard EKF's performance on full measurements.

The CMKF provides an alternative approach by performing the position update directly in Cartesian coordinates. This avoids the position measurement Jacobian used by the standard EKF and provides a different formulation for incorporating position measurements and their associated uncertainty.

---

## 2. Experimental Configurations

The benchmark uses the same dataset and evaluation methodology as the previous benchmarks. Values are given as mean / 95th percentile.

The following configurations are used as references:

- Standard EKF without partial initialization and without partial updates.
- Standard EKF without partial initialization and with partial updates.
- Standard EKF with partial initialization and without partial updates.
- Full Restart Heuristic (threshold 1.2) with partial initialization and with partial updates.

---

## 3. Global Evaluation of the CMKF

### 3.1 Without Partial Initialization and Without Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **CMKF** | **91.43%** | **1.66 / 4.98** | **2.43 / 7.85** | **7.75 / 26.67** | **8.18 / 18.09** |
| Standard EKF | 92.98% | 1.70 / 4.96 | 2.55 / 8.46 | 9.09 / 34.65 | 8.81 / 21.99 |

First, the CMKF clearly achieves lower estimation errors than the standard EKF across all evaluated metrics, with the exception of the 95th-percentile position error, which is marginally higher (4.98 m versus 4.96 m).

The improvement is particularly visible for the Mahalanobis and NLL errors, indicating that the CMKF produces estimates that are not only more accurate in position and velocity, but also better aligned with its estimated uncertainty.

However, the CMKF exhibits a lower track availability than the standard EKF, with 91.43% compared with 92.98%.

The combined lower track availability with consistently lower estimation errors, suggest that the gating of the CMKF is more selective and that it preferentially rejects measurements that are more difficult to accommodate. However, this difference in survival rates introduces a selection bias: the standard EKF evaluates a larger set of measurements, potentially including more challenging cases that can degrade its overall error metrics. Therefore, these global results indicate a more selective and well-behaved filtering process for the CMKF, but they are not sufficient on their own to conclude that it provides superior estimation accuracy.

---

### 3.2 Without Partial Initialization and With Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **CMKF** | **92.42%** | **1.68 / 5.05** | **2.44 / 7.93** | **8.44 / 26.88** | **8.52 / 18.23** |
| Standard EKF | 93.88% | 1.72 / 5.00 | 2.56 / 8.50 | 9.98 / 34.85 | 9.25 / 22.14 |
| CMKF — No Partial Inits & Updates | 91.43% | 1.66 / 4.98 | 2.43 / 7.85 | 7.75 / 26.67 | 8.18 / 18.09 |

With partial updates enabled, the CMKF again provides lower errors than the standard EKF for all evaluated metrics, except again the 95th-percentile position error (5.05 m versus 5.00 m).

The CMKF nevertheless maintains a lower global availability than the standard EKF.

With partial updates enabled, the CMKF increases track availability from 91.43% to 92.42%, corresponding to a **0.99 percentage-point increase**, compared with **0.90 percentage points for the standard EKF**. The two gains are very close, the CMKF even obtaining a slightly higher gain. This is consistent with the fact that partial updates are processed by the EKF fallback, with a single gating stage, and indicates that the CMKF is able to effectively exploit partial updates. At the same time, the estimation errors remain very close to those obtained without partial updates, with only a small and non-significant increase across the considered metrics.
 
---

### 3.3 With Partial Initialization and Without Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **CMKF** | **92.06%** | **1.82 / 5.27** | **2.49 / 8.10** | **9.14 / 26.82** | **8.96 / 18.78** |
| Standard EKF | 91.92% | 1.96 / 5.57 | 2.74 / 8.93 | 11.74 / 39.61 | 10.26 / 25.03 |
| CMKF — No Partial Inits & Updates | 91.43% | 1.66 / 4.98 | 2.43 / 7.85 | 7.75 / 26.67 | 8.18 / 18.09 |

The standard EKF, as observed in the previous configuration, is unable to effectively exploit partial initialization, with a clear degradation in track availability compared with simply discarding these measurements. 

In contrast, enabling partial initialization in the CMKF increases track availability from 91.43% to 92.06%, corresponding to a **0.63 percentage points** increase. It indicates that the filter is able to exploit these measurements and maintain longer track survival. Moreover, the availability gain from partial initialization **almost exactly matches** that obtained with the Full Restart Heuristic (0.64 percentage points), indicating that the CMKF successfully exploits essentially all partial initializations to maintain the track.

The associated increase in estimation errors is expected, as partial initialization provides less information about the initial state than a full initialization and therefore introduces greater initial uncertainty. Overall, these results indicate that the CMKF can effectively exploit partial initialization without the substantial degradation observed with the standard EKF.

This behaviour is consistent with the CMKF formulation, where the approximation is performed on the measurement rather than on the highly uncertain state prediction. This allows the filter to properly initialize the track even when the initial prediction carries a large uncertainty.

| <strong>Successful Partial Initialization with CMKF</strong> | <strong>Failed Partial Initialization with Standard EKF</strong> |
|:---:|:---:|
| <img src="../Upload/CMKF_partial_init.png" height="700"> | <img src="../Upload/Standard_EKF_partial_init.png" height="700"> |

---

### 3.4 With Partial Initialization and Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **CMKF** | **92.87%** | **1.81 / 5.27** | **2.50 / 8.16** | **9.91 / 27.07** | **9.32 / 18.77** |
| Full Restart Heuristic (1.2) | 94.33% | 1.84 / 5.22 | 2.59 / 8.65 | 11.36 / 35.02 | 10.01 / 22.32 |

The combination of partial initialization and partial updates confirms that the CMKF can successfully handle both types of partial measurements simultaneously. The resulting estimation metrics remain consistent with the behaviour observed when partial initialization and partial updates were evaluated separately, with no unexpected degradation.

Compared with the Full Restart Heuristic (1.2), the CMKF achieves lower estimation errors across all considered metrics except the 95th-percentile position error (5.27 m versus 5.22 m), while exhibiting lower track availability (92.87% versus 94.33%). This combination of lower errors and lower availability is consistent with the hypothesis that the CMKF employs a more selective gating strategy, preferentially retaining measurements that are better aligned with its prediction.

However, this global comparison alone cannot determine whether the CMKF is intrinsically more accurate, since the two filters do not evaluate exactly the same set of measurements. A common-survival benchmark is therefore required to compare their estimation performance on the same retained states.

---

## 4. Analysis of Track Availability and Measurement Selectivity

### 4.1 The Double-Gating Mechanism

The CMKF uses two measurement updates:

1. a position update performed in Cartesian coordinates;
2. a radial-velocity update performed in the measurement space.

Each update performs its own measurement validation through a Mahalanobis-based gating mechanism.

As a result, a measurement must pass two successive validation stages before the complete update is accepted.

This creates a more selective overall acceptance mechanism than a single gating operation.

The effect becomes particularly relevant because the first position update modifies the state estimate and its covariance before the radial-velocity update is performed.

After the position update, the state covariance can become significantly smaller. The subsequent Doppler innovation is therefore evaluated with a potentially smaller innovation covariance.

Consequently, a Doppler measurement that is compatible with the target motion but differs sufficiently from the prediction can be rejected by the second gating stage.

This behaviour is not necessarily an indication of poor estimation. Instead, it reflects the fact that the CMKF has become more selective about the consistency between the measurements and the predicted state.

---

### 4.2 Interaction with the Constant-Velocity Model

The selectivity of the Doppler gating becomes particularly important for highly manoeuvring targets.

The current prediction model assumes constant velocity. This model is only an approximation of the actual target dynamics.

For moderate target motion, the prediction remains sufficiently close to the actual state for the Doppler measurement to pass the validation gate.

For strong accelerations or abrupt manoeuvres, however, the predicted velocity can differ significantly from the actual velocity.

The CMKF can then identify the measured radial velocity as inconsistent with the predicted state and reject it.

This behaviour can reduce track availability even though accepting the measurement could allow the filter to continue following the target.

The global results therefore suggest that the availability limitation is more likely related to the interaction between the CMKF's selective gating and the current motion model than to an inability to process partial measurements.

---

### 4.3 Diagnostic Experiment: Doppler Gating Disabled

To investigate the origin of the availability limitation, the Doppler gating was disabled while retaining the position gating.

The resulting global performance is:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **CMKF — Position Gating Only** | **97.36%** | 2.15 / 6.58 | 2.95 / 10.07 | 16.55 / 58.33 | 12.45 / 33.85 |
| CMKF — Double Gating | 92.87% | **1.81 / 5.27** | **2.50 / 8.16** | **9.91 / 27.07** | **9.32 / 18.77** |

Removing the Doppler gating produces a substantial increase in track availability, from 92.87% to 97.36%.

This confirms that the Doppler validation stage is responsible for a significant part of the rejected measurements.

However, the increase in availability comes at a substantial cost in estimation quality.

The mean position error increases from 1.81 m to 2.15 m, while the 95th-percentile position error increases from 5.27 m to 6.58 m.

The degradation is even more significant for the uncertainty-related metrics. The mean Mahalanobis error increases from 9.91 to 16.55, and its 95th percentile increases from 27.07 to 58.33.

The same behaviour is observed for the NLL metric.

This experiment demonstrates that the Doppler gating is not simply preventing the filter from tracking difficult targets. It also acts as an effective protection mechanism against measurements that are inconsistent with the current state estimate.

The CMKF therefore exhibits a clear trade-off between track availability and estimation quality:

- retaining the Doppler gate results in lower availability but substantially better estimation quality;
- removing the Doppler gate increases availability but allows inconsistent measurements to influence the filter, degrading the resulting state estimates.

---

## 5. Benchmark Mode Comparison

Global evaluation alone does not provide a complete comparison between the CMKF and the standard EKF.

The two filters do not maintain exactly the same tracks. A filter can therefore obtain a better global error simply because the difficult portions of the dataset are no longer included in its evaluation after a track is lost.

Benchmark mode provides a direct comparison of the estimation quality produced by the two filters under the same surviving tracking conditions.

---

### 5.1 CMKF vs Standard EKF

The comparison is performed between:

- Run 1: CMKF without partial initialization and without partial updates;
- Run 2: Standard EKF without partial initialization and without partial updates.

#### Track Survival Intersection

| Metric | Value |
|---|---:|
| Total survived updates — CMKF | 18,286 |
| Total survived updates — Standard EKF | 18,597 |
| **Common survival** | **18,082** |
| CMKF life shared with Standard EKF | **98.9%** |
| Standard EKF life shared with CMKF | **97.2%** |
| Unique CMKF updates | 204 |
| Unique Standard EKF updates | 515 |

The overlap is very high, making the common-survival comparison representative of almost the entire tracking period of both filters.

#### Estimation Performance on Common States

| Configuration | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL |
|---|---:|---:|---:|---:|
| **CMKF** | **1.63 / 4.89** | **2.33 / 7.47** | **7.64 / 26.42** | **8.07 / 17.76** |
| Standard EKF | 1.64 / 4.79 | 2.38 / 7.76 | 8.35 / 31.05 | 8.39 / 19.90 |

The common-survival benchmark provides a direct comparison of the estimation accuracy of the two filters on the same retained states. Since these common states are evaluated without partial initialization or partial updates, the comparison reflects the intrinsic estimation performance of the two filtering formulations without the additional effects introduced by partial measurements. And as seen previously, the comparison is based on a highly overlapping set of states.

The CMKF achieves lower errors across all mean accuracy metrics: position error decreases from 1.64 m to 1.63 m, velocity error from 2.38 m/s to 2.33 m/s, Mahalanobis error from 8.35 to 7.64, and NLL from 8.39 to 8.07. The same trend is observed for the 95th-percentile metrics, except for position, where the standard EKF is slightly better (4.79 m versus 4.89 m). Overall, the CMKF therefore demonstrates a modest but consistent improvement in estimation accuracy on the common-survival set.

This result confirms that the lower global availability observed with the CMKF is not due to poorer estimation accuracy. Rather, when both filters retain the same states, the CMKF provides better overall estimation performance. The common-survival benchmark therefore supports the conclusion that the CMKF is more accurate than the standard EKF, independently of its more selective track acceptance behaviour.

---

## 6. Final Interpretation and Conclusion

Overall, the benchmark shows that the CMKF provides a promising alternative to the standard EKF, with a modest but consistent improvement in estimation accuracy on common-survival states. 

A possible explanation lies in the location of the approximation introduced by the nonlinear measurement model. By transforming the measured polar position and its associated uncertainty into Cartesian space, the CMKF avoids linearizing the measurement function around a highly uncertain predicted state. Since the radar measurements are relatively precise, introducing this approximation on the measurement side appears to be more favourable than applying it to the prediction side, particularly when the state uncertainty is large during initialization.

The results on partial measurements should however be distinguished between partial updates and partial initialization. 

Partial updates are not handled intrinsically by the CMKF formulation: when a measurement is incomplete during an update, the corresponding update is performed using the standard EKF formulation. This is not a limitation in practice, since the standard EKF already handles partial updates effectively, as demonstrated by the first benchmark. Partial initialization is fundamentally different. 

The CMKF is able to incorporate incomplete measurements directly into the initialization process, whereas the standard EKF cannot effectively exploit them. Moreover, unlike the heuristic restart strategy, the CMKF does not discard the previous track and restart it when the initial uncertainty becomes large. Instead, it naturally retains the available state information and its associated uncertainty, allowing the Kalman filter to preserve the system's estimated inertia while appropriately reducing the influence of the uncertain initialization measurements.

The main remaining limitation of the CMKF is related to measurement acceptance. Its successive position and radial-velocity updates result in a more selective gating mechanism, since the covariance is already reduced after the first update when the radial-velocity measurement is evaluated. This can lead to measurement rejection when the constant-velocity prediction becomes inaccurate, particularly in high-dynamics scenarios. The heuristic restart strategy therefore remains advantageous in terms of overall track availability, while the CMKF provides better estimation accuracy on commonly retained states. Improving the transition model beyond the current constant-velocity assumption could therefore reduce these prediction errors and potentially make the CMKF substantially more competitive with the heuristic restart strategy.

