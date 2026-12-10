# Experiment protocol and interpretation

## Comparison design

The main controller comparison uses the **right arm**: a position PID controller with torso feedback, MPC without future torso-motion preview, and MPC with preview. The two MPC cases share weights, bounds, task timing, payload model, locomotion controller, and execution settings. Their future torso-motion input differs.

The **left arm** is a fixed-joint-angle reference, with zero target joint angles. In all three supplied simulation configurations its five joints have nominal `Kp = 20` and `Kd = 1`. Those gains are identical across the three cases. The left arm does not actively align its target with the world vertical and is not an independently optimized task-space controller. It is therefore a reference for fixed-joint behavior, not the primary competitor used to establish the benefit of MPC.

The simulation configurations retain the right-arm execution gains as recorded: `Kp = [80, 80, 60, 80, 30]` and `Kd = [5, 5, 3, 2, 1]`. Equal left/right gains are not assumed. Conclusions about controller choice use the right-arm comparisons rather than attributing every left/right difference to the planning method.

## Task and data

- Forward speed request: 0.5 m/s for 10 s, followed by a zero-speed request and 3 s observation.
- Nominal modeled payload: 250 g, with the documented geometry and attachment in the robot model.
- Simulation physics step: 2 ms. MPC update period: 6 ms, with nine control intervals.
- Simulation template: eleven modeling trajectories; four separate trajectories used to check prediction.
- Hardware forecast: frozen recorded-walk data matched to current leg and torso states. It is not a recording of future samples from the ongoing test run.
- Each published controller row describes one selected complete run. It is not a multi-run mean or a statistical significance test. Prediction-bank construction/checking runs are separate from controller evaluation runs.

Simulation uses the supplied learned locomotion policy; hardware uses the existing robot locomotion program. Their gait and torso motion are not assumed identical. Simulation also uses forward-dynamics torque refinement, whereas hardware uses its measured-moving-base arm model. Compare methods within each setting.

## Metrics

Mean tilt is the mean angle between the hand's local positive Z axis and world-up. Swing RMS is the root-mean-square angle relative to that run's normalized mean direction; it separates direction variation from persistent tilt. Acceleration and angular-velocity RMS use the three-dimensional vector norm over the evaluation window.

Simulation metrics use recorded model states. Hardware metrics are reconstructed from joint and torso IMU feedback; they are not independent end-effector motion-capture ground truth. Better tilt and swing do not imply lower linear acceleration. The main README reports this tradeoff explicitly.

The saved simulation states and metrics are distributed here. Hardware controller-trial results are provided as summaries; the complete raw hardware trial logs are not included in this package, so those rows cannot be independently recomputed from this repository alone. The frozen hardware prediction bank is a separate artifact, not a substitute for evaluation logs.

The supplied trajectories and template are immutable numerical artifacts identified by SHA-256. Metadata paths can be made portable without changing the artifact bytes. Acquisition-time source hashes identify the programs used during data collection; they must not be interpreted as proof that later packaging edits were executed in those experiments.

## Video and replay

The video is a qualitative illustration, separate from numerical evaluation. The three simulation views use the same camera and render saved states. Gray guides show world vertical; displayed direction angles are computed from the saved pose, not from the visual appearance of a tube.

The hardware camera was fixed. Its three clips use fixed crops of the same size, placed separately to retain the robot. The second and third hardware views have a one-degree counterclockwise camera correction. These are display adjustments, not calibrated measurements. They are not used to recompute the reported orientation metrics. The physical tubes are visual aids and are not precisely calibrated to the hand frame.

All clips preserve their original playback speed and selected starting point. Simulation is 50 fps; hardware source frames are repeated by timestamp for the 50 fps composite, without motion interpolation. A shared video start does not establish gait-phase alignment or an independently verified match to a particular numerical log.

## Execution and reproducibility status

The saved simulations completed without falls or non-finite states. The two MPC runs contain QP fallback events and fail the separately defined zero-fallback acceptance criterion. Counts and status remain in the [simulation report](simulation/experiments/20261117_walk10_stop3/README.md); the metrics cover the complete window, including fallback behavior.

Replay verification checks data integrity and model compatibility. It does not rerun optimization or establish hardware safety. Hardware execution requires appropriate calibration, physical supervision, and the separate output-enabling conditions in the implementation.
