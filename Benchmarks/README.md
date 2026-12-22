# Benchmark

## 1. Objective

The objective of the benchmarks is to evaluate and progressively improve the performance and robustness of the tracking solution.

The performance of a tracking filter is assessed using several complementary metrics:

- **Track availability**
- **Position estimation error**
- **Velocity estimation error**
- **Mahalanobis error**, to assess the consistency between the estimated state and the actual state with respect to the estimated uncertainty
- **Negative Log-Likelihood (NLL)**, to assess the quality of the uncertainty estimation and whether the model is overly confident or overly conservative

The objective is therefore to identify the tracking solution providing the **best overall balance between availability, estimation accuracy, and probabilistic consistency**.

A key working hypothesis explored throughout these benchmarks is that **valid partial measurements can provide useful information even when they carry a high level of uncertainty**. A partial measurement may still constrain the possible state and can therefore, in principle, provide more useful information than performing a pure prediction without any measurement update.

However, effectively exploiting partial measurements is not necessarily possible with a standard EKF without further adaptation. As investigated in the subsequent benchmarks, the use of partial measurements may require specific modifications to the tracking pipeline in order to fully benefit from the available information without degrading the overall tracking performance.

The benchmarks therefore progressively investigate whether and how the exploitation of partial measurements can contribute to improving the overall performance of the tracking solution.

---

## 2. Dataset

The benchmarks are performed on a dataset containing **100 scenarios** of 20 seconds each, with an update rate of 10Hz.

The dataset contains **97.63% complete measurements** (no missing values). Including partial measurements, **98.76% of the expected measurements contain usable information**.
Partial measurements, defined here as measurements containing range and Doppler information but missing azimuth and elevation, account for **1.13% of all measurements**. The remaining 1.24% are empty measurements (no information at all). As a consequence, naturally occurring partial initializations are relatively limited.

To obtain sufficient statistical coverage for evaluating partial initialization, the first measurement of each scenario is deliberately degraded to create a controlled set of partial-initialization cases.

This artificial degradation is intended to provide a representative and controlled evaluation of the initialization mechanism rather than reproduce the exact natural distribution of measurement losses.

> **Note:** These figures characterize the measurement availability in the dataset and should not be interpreted as theoretical upper bounds on tracking availability.

> **Process noise:** The constant-velocity model uses a data-driven acceleration standard deviation σ_acc = 6.79 m/s² (square root of the trace of the 3D acceleration covariance), shared equally among the three axes: the variance injected in Q on each axis is σ_acc²/3 ≈ 15.4 m²/s⁴. This value is not perfectly consistent: the filters remain overconfident (mean Mahalanobis error of about 9 instead of 6 for the standard EKF). It is nevertheless kept identical for all filters throughout the benchmarks, which keeps the comparisons between filters relevant. A better-suited tuning of the process noise is analyzed in Benchmark 7.

---

## 3. Evaluation Modes

Two complementary evaluation modes are used throughout the benchmarks.

### 3.1 Evaluation Mode

In **Evaluation Mode**, each configuration is evaluated using **all states estimated by that configuration**.

This mode characterizes the overall behavior of each configuration, including its own track availability.

Because configurations may estimate different sets of states, the resulting error metrics are not necessarily directly comparable between configurations.

Evaluation Mode is therefore primarily used to assess the **global behavior of an individual configuration**.

### 3.2 Benchmark Mode

In **Benchmark Mode**, configurations are compared only on the **states commonly estimated by the configurations being compared**.

This provides a controlled comparison of estimation quality, independently of differences in track availability.

Benchmark Mode is therefore used for **fair quantitative comparisons between tracking solutions**.

In summary:

| Mode | Purpose |
|---|---|
| **Evaluation Mode** | Characterize the global performance of each configuration |
| **Benchmark Mode** | Fairly compare different configurations on common estimated states |

> **Reproducibility:** Monte Carlo partial initializations use 1,000 samples and a fixed random seed. The variability due to the random draw was evaluated by running the different filters with several seeds: the track availability varies by at most about ±0.05 percentage points.

---

## 4. Benchmark Structure

The benchmarks are organized as follows:

### Benchmark 1 — Standard EKF Reference

Initial characterization of the current standard EKF and the impact of partial initialization and partial updates.

### Benchmark 2 — Robust Partial Initialization with Restart

Restart strategies for the EKF to recover from unreliable partial initializations: Full Restart (full state re-initialization) and Hybrid Restart (position re-initialized, predicted velocity preserved), with different covariance-based restart thresholds.

### Benchmark 3 — Converted Measurement Kalman Filter

Converted Measurement Kalman Filter (CMKF): the radar measurement is converted into Cartesian coordinates to perform a linear position update, combined with a Doppler gating. Analysis of its measurement selectivity and of its interaction with the constant-velocity model.

### Benchmark 4 — Unscented Kalman Filter

Standard Unscented Kalman Filter (UKF), which propagates sigma points through the nonlinear measurement model instead of linearizing it. Identification of its limitation on partial initializations, where the state distribution is far from Gaussian.

### Benchmark 5 — Tuned Unscented Kalman Filter

Extensions of the UKF addressing partial initializations: UKF with Heuristic Reset, and UKF with Particle Initialization (a particle filter used during the partial-initialization phase, before a handover to the UKF). The Gaussian Mixture UKF is discussed as an alternative.

### Benchmark 6 — Iterated Extended Kalman Filter

Iterated Extended Kalman Filter (IEKF), which iteratively re-linearizes the measurement model around the updated state, with a two-stage gating (permissive entry gate, nominal final gate).

### Benchmark 7 — Transition Model: Adaptive Q

Adaptive process noise for the constant-velocity model: the covariance is inflated when the innovation indicates a maneuver. Tuning of the mechanism and evaluation on the best configuration of each filter family.
