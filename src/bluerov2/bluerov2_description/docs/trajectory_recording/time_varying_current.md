# Time-varying current experiment

The integrated runner supports a reproducible sinusoidal world-frame current:

`v(t) = mean + amplitude * sin(2π * frequency * t + phase)`

Here `t` is Gazebo simulation time received from ROS `/clock`. The publisher sends the vector to ROS `/current`, which the world launch bridges into Gazebo. The default profile remains `constant` for compatibility with previous trials.

Example for a current in the world +Y direction oscillating from 0.05 to 0.15 m/s with a 10 s period:

```bash
--water-current-xyz 0 0.10 0 \
--water-current-profile sine \
--water-current-amplitude-xyz 0 0.05 0 \
--water-current-frequency-hz 0.1
```

Append these options to the full command in `docs/trajectory_recording/README.md`. Each trial saves the requested waveform in `configuration.json`, actual published values and simulation timestamps in `current_samples.jsonl`, and the observed range and delivery gate in `current_delivery_summary.json`. Batch grouping includes the waveform parameters so constant and varying currents are not mixed.

The sinusoid is a controlled time-varying **uniform** current, not a spatially varying or measured ocean flow. This experiment can test sensitivity to changing current but cannot establish real-sea performance. Compare fixed target, camera noise, controller and placement criteria across constant and varying-current groups; report failures by stage, vehicle hold error, grasp success and placement error.
