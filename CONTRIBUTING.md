# Contributing

Start with saved-state replay and offline tests. Do not connect to a robot as part of automated tests.

Changes to controller weights, gains, bounds, payload properties, locomotion, or prediction inputs must record the changed configuration. Keep numerical artifacts and acquisition-time hashes intact; store a new run instead of modifying saved trajectories or replacing measurements with predictions.

For comparisons, identify the controlled arm, baseline, evaluation window, data source, and any failed acceptance checks. Keep camera and playback settings consistent between methods. Describe display-only video corrections separately from quantitative results.

Useful checks from the repository root:

```bash
python tools/verify_artifacts.py
python -m unittest discover -s tests -p 'test_replay_presentation.py'
```

Build and test native components using the scripts under `cpp/`. Hardware integration tests require their documented dependencies; offline and recorded-sink checks are not evidence of physical robot validation.
