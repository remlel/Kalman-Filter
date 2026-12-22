# Radar Target Tracking with Kalman Filters

This project implements and benchmarks several Kalman-filter-based solutions for tracking a 3D target with a single radar. The radar measures the **range**, the **radial velocity (Doppler)**, the **azimuth** and the **elevation** of the target, while the filters estimate its Cartesian position and velocity with a constant-velocity motion model.

A specific difficulty is addressed throughout the project: **partial measurements**. When the angle estimation fails, the radar only provides the range and the Doppler, and the position of the target is only known to lie on a spherical shell around the radar. The project investigates whether, and how, these incomplete measurements can be exploited, both for track updates and for track initialization.

<p align="center">
  <img src="Upload/Ellipsoids_plot.png" width="850">
</p>

The following solutions are implemented and compared:

* **Kalman filters**
  * Extended Kalman Filter (EKF)
  * Converted Measurement Kalman Filter (CMKF)
  * Unscented Kalman Filter (UKF)
  * Iterated Extended Kalman Filter (IEKF)
* **Strategies built on top of the filters**
  * Partial updates and partial initialization (Monte Carlo initialization from range and Doppler only)
  * Heuristic Reset: re-initialization of the track at the first complete measurement when the predicted uncertainty is too large (EKF and UKF), and its Hybrid variant preserving the predicted velocity (EKF)
  * Particle initialization: a particle filter handles the partially initialized phase, before a handover to the UKF
* **Transition model**
  * Adaptive process noise (Adaptive Q), inflating the uncertainty during maneuvers

All configurations are evaluated on the same dataset (100 scenarios), in terms of **track availability**, **position and velocity errors**, and **statistical consistency** (Mahalanobis error and Negative Log-Likelihood).

---

## Key Results

The detailed numerical results are given in the [benchmarks](Benchmarks/README.md). They depend on the tuning of the filters, in particular on the process noise, which is known to be overconfident (see below): they should be read as a comparison between solutions under common conditions rather than as absolute performance levels. The methodology and equations are described in the [documentation](#documentation).

### Main Findings

* **Partial updates are always beneficial.** Exploiting range and Doppler alone increases the availability of every filter, without degrading the accuracy.

<p align="center">
  <img src="Upload/Partial_updates.png" width="900">
</p>

<p align="center"><i>EKF on a scenario of the dataset with 27 consecutive partial measurements (2.7 s). 

(a) Without partial updates, the track is only predicted: its uncertainty grows in every direction, and it is lost after 10 missed detections (1 s). These predictions (in yellow) are erased from the evaluation, and the track is re-initialized at the next complete measurement. The dashed ellipses show, for comparison only, how the prediction would continue without track deletion. 

(b) With partial updates, at the same instants (bold ellipses, up to t = 0.9 s after the first partial measurement), the range and the Doppler keep the uncertainty along the line of sight bounded, and only the cross-range uncertainty grows. The track is maintained over the whole sequence, and at the next complete measurement, it is 0.3 m away from the target, versus 1.2 m for the re-initialized track.</i></p>

* **Partial initialization degrades the standard EKF and UKF.** After a range-and-Doppler initialization, the state is distributed over a spherical shell, and its single-Gaussian approximation is centered far from the target. The first complete measurement is then processed with a linearization around a meaningless point. Partial initialization becomes beneficial in two ways:
  * **strategies built on top of the filter:** the **Heuristic Reset** (EKF and UKF), which re-initializes the track when a threshold on the uncertainty is exceeded, or the **particle initialization** (UKF), which keeps the non-Gaussian distribution until the first complete measurement. Both reach equivalent performance on this dataset, where a partial initialization is almost always directly followed by a complete measurement;
  * **filters handling it intrinsically:** the **CMKF**, which places the approximation on the measurement side, and the **IEKF**, which re-linearizes around the updated state. Without any threshold, the prediction remains weighted against the measurement, preserving the information of the past estimates.

<p align="center">
  <img src="Upload/Particle_init.png" width="900">
</p>

<p align="center"><i>Particle initialization on a scenario of the dataset. (a) After a partial initialization, the single Gaussian is centered 17.6 m away from the target. (b) At the first complete measurement, the weighted particles provide a Gaussian summary 1.3 m away from the target, handed over to the UKF.</i></p>

<p align="center">
  <img src="Upload/CMKF_update.png" width="900">
</p>

<p align="center"><i>CMKF on the same scenario. The measured position is converted into Cartesian coordinates, so the position update is linear and is not linearized around the predicted state: in a single update, the CMKF estimate lies 1.3 m away from the target.</i></p>

<p align="center">
  <img src="Upload/IEKF_iterations.png" width="900">
</p>

<p align="center"><i>IEKF on the same scenario. The EKF update (iteration 1), linearized at the predicted state, remains 6.5 m away from the target. By re-linearizing around the updated state, the IEKF converges within 1.3 m of the target after 3 iterations.</i></p>

* **Strengths and weaknesses of the filters:**
  * the **CMKF** provides the best accuracy and consistency on common states, but its successive position and Doppler gates make it the most selective filter, with the lowest availability;
  * the **UKF** brings a slight improvement over the EKF, although its parameters were not tuned (its sigma points remain very close to a linearization);
  * the **IEKF** handles nominal tracking and partial initialization with a single mechanism, at a moderate computational cost (2 iterations are sufficient).
* **The constant-velocity model is overconfident.** The process noise, derived from the dataset, underestimates the maneuvers (mean Mahalanobis error of about 9 instead of 6), mainly because maneuvers are correlated over several time steps. It is kept identical for all filters to preserve fair comparisons. The Adaptive Q only partially compensates this limitation, and a fixed process noise three times larger makes the filter consistent and improves all metrics. The Adaptive Q is mainly beneficial with the IEKF, where the inflation takes place between its permissive entry gate and its nominal gate and can rescue measurements during maneuvers.

### Recommended Configurations

| Priority | Configuration |
| --- | --- |
| Best balance between availability and accuracy | UKF + Heuristic Reset (+ Adaptive Q) |
| Highest availability | IEKF + Adaptive Q |
| Best accuracy and consistency on retained states | CMKF |
| Simplest robust solution | EKF + Heuristic Reset, or IEKF without any additional mechanism |

### Future Work

* Tuning of the process noise, and of the UKF parameters.
* Estimating the acceleration within the state: Constant Acceleration or Singer models, or an Interacting Multiple Model (IMM) filter switching between constant-velocity and maneuvering models.
* Gaussian Mixture UKF, as an alternative to the particle initialization.

---

## Documentation

* [Benchmarks/README.md](Benchmarks/README.md): dataset, evaluation methodology and structure of the 7 benchmarks.
* [Benchmarks/](Benchmarks/): detailed results and analyses of each benchmark.
* [formulas.md](formulas.md): equations of the implemented filters and strategies.

---

## Getting Started

**Requirements:** Python 3, NumPy, SciPy, Matplotlib.

**Dataset:** the datasets are generated with a dedicated MATLAB radar dataset generator ([Radar Dataset Generator](https://github.com/remlel/Radar-Dataset-Generator)). They are not included in this repository: the generated `.mat` files must be placed in the `Dataset/` folder, and their paths listed in `main.py`.

**Configuration:** all parameters are defined in [config.py](config.py) (`TrackerConfig`), in particular:

* `update_strategy`: `"ekf"`, `"ekf_heuristic_reset"`, `"ekf_hybrid_reset"`, `"cmkf"`, `"ukf"`, `"ukf_heuristic_reset"`, `"ukf_particle_init"` or `"iekf"`;
* `transition_model`: `"CV_CQ"` (static process noise) or `"CV_AQ"` (Adaptive Q);
* `allow_partial_init`, `allow_partial_update`, `force_degraded_init`: handling of partial measurements.

**Execution:** run `python main.py`. Three modes are selected by switches at the top of the main block:

* `DO_EVALUATION`: evaluation of the configuration on the whole dataset;
* `DO_VISUALIZATION`: 3D trajectory, position error over time, and confidence ellipsoids of a random scenario;
* `DO_BENCHMARK`: comparison of two configurations, on all their states and on their common states.

---

## Appendix: Code Structure

```
Kalman Filter/
├── main.py                 # Entry point: evaluation, visualization and benchmark modes
├── config.py               # TrackerConfig: all parameters (noises, strategies, gating levels...)
├── pipeline.py             # Runs a scenario: track initialization, tracking, track loss and re-initialization
├── tracker.py              # RadarTracker: prediction and update cycle for one measurement
├── kalmanfilter.py         # KalmanFilter: state, covariance, prediction, and selection of the update strategy
├── update_strategies.py    # Update strategies: EKF, CMKF, UKF, IEKF and their variants (see below)
├── models.py               # Motion and measurement models, Jacobians, conversions, (Monte Carlo) initialization
├── display_perf.py         # Metrics, evaluation and benchmark modes, plots
├── formulas.md             # Equations reference
├── Benchmarks/             # Benchmark reports
├── Dataset/                # Radar datasets (.mat, not versioned)
└── Upload/                 # Figures
```

**Execution flow:**

```
main.py ── run_full_estimation()
             └── pipeline.run_single_scenario()          for each scenario
                   ├── models.get_initial_state()        complete or partial (Monte Carlo) initialization
                   └── tracker.process_measurement()     for each time step
                         ├── kalmanfilter.predict()      constant-velocity prediction
                         └── updater.apply()             strategy-specific gating and update
           display_perf.evaluate_tracker_performance()
```

**Update strategies** ([update_strategies.py](update_strategies.py)): every filter is an `UpdateStrategy`, which provides the shared tools (EKF update, gating thresholds, Adaptive Q inflation, prediction hook). Its `apply()` method performs the gating and the update, and returns whether the measurement was accepted.

```
UpdateStrategy (abstract)
├── EKF_Gating                      EKF gating and update
│   ├── EKF                         "ekf"
│   ├── EKF_HeuristicReset          "ekf_heuristic_reset"
│   ├── EKF_HybridReset             "ekf_hybrid_reset"
│   └── IEKF                        "iekf"   (iterated update, permissive entry gate)
├── CMKF                            "cmkf"   (uses an EKF for partial measurements)
├── UKF_Gating                      unscented transform, UKF gating and update
│   ├── UKF                         "ukf"
│   └── UKF_HeuristicReset          "ukf_heuristic_reset"
└── UKF_ParticleInit                "ukf_particle_init"   (particle phase, then uses a UKF)
```
