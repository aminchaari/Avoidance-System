# Eurobot Avoidance System — Tuning Guide

Practical tuning cheat sheet for `/home/amin/Lidar/src/Lidar_Euro/Lidar_Euro/core/config.py` and the RShow dashboard.

---

## 1. Safety & Braking Dynamics (The Core Reaction)

| Variable | Default | What It Controls | Increase (▲) If... | Decrease (▼) If... |
|---|---|---|---|---|
| `A_BRAKE` | `1.5` m/s² | Deceleration capability assumed for emergency stop | Robot stops too far away / too early (robot brakes harder in real life than 1.5). | Robot skids, wheels lock, or robot still drifts and touches enemy. |
| `T_LAT` | `0.08` s | Actuation lag (Pi compute + serial/CAN send + motor driver response) | Robot overshoots or touches enemy at high speeds before brakes engage. | Robot slows down too early at high speeds when communication is already very fast. |
| `MARGIN` | `0.03` m | Frontal safety buffer between robot box and adversary body | Robot stops too close to opponent's bumper (want more breathing room). | Robot is overly cautious and stops too far away from the obstacle. |
| `SIDE_MARGIN`| `0.01` m | Lateral side clearance when passing an adversary on flank | Robot brushes and scrapes enemy while overtaking sideways. | Robot slows down unnecessarily when driving alongside an enemy. |
| `RISE_RATE` | `3.0` m/s² | How quickly allowable speed limit can increase after path clears | Robot accelerates out of an avoidance stop too sluggishly. | Robot jerks or wheel-spins when opponent suddenly steps out of the way. |
| `STALE_LIMIT`| `0.5` m/s | Safe default speed when tracker or lidar drops messages | Robot creeps too slow during brief wireless or scan dropouts. | Robot moves too fast when vision/tracking is lost. |
| `STALE_TIMEOUT`| `0.3` s | Time without tracker updates before falling back to `STALE_LIMIT` | Robot frequently drops into stale mode due to minor jitter in 10 Hz scan. | Ghost obstacles persist too long after adversary has vanished. |

---

## 2. Balise Lidar Physical Mount (Coordinate Alignment)

| Variable | Default | What It Controls | Increase (▲) If... | Decrease (▼) If... |
|---|---|---|---|---|
| `LIDAR_X` | `1.75` m | Fixed mount X position on table map | Measured beacon position is shifted along table X axis. | Measured beacon position is shifted along table -X axis. |
| `LIDAR_Y` | `-0.07` m| Fixed mount Y position on table map | Measured beacon position is shifted along table Y axis. | Measured beacon position is shifted along table -Y axis. |
| `LIDAR_YAW` | `3.60` rad| Lidar 0° beam orientation relative to field axis | Detected objects appear rotated counter-clockwise around the balise. | Detected objects appear rotated clockwise around the balise. |
| `ANGLE_SIGN` | `-1.0` | Scan direction multiplier (`+1.0` or `-1.0`) | Set to `+1.0` if moving adversary right causes detection to move left. | Set to `-1.0` if scan counter-clockwise rotation matches inverted convention. |

---

## 3. Beacon Detection & Filtering (`beacon.py`)

| Variable | Default | What It Controls | Increase (▲) If... | Decrease (▼) If... |
|---|---|---|---|---|
| `MIN_POINTS` | `7` | Minimum laser points required to form a candidate | Referee legs, wires, or isolated noise dots create ghost beacons. | Beacon fails to detect at the far end of the field (fewer beams hit at 2.5m). |
| `CLUSTER_GAP`| `0.10` m | Max distance between adjacent points in the same cluster | Beacon cylinder gets split into 2 separate clusters at close range. | Two nearby objects get merged into one giant invalid cluster. |
| `MIN_CHORD` | `0.05` m | Minimum apparent width of the beacon cluster | Small noise specks are being accepted as beacons. | Beacon detection drops out when only a few edge beams hit it. |
| `MAX_CHORD` | `0.15` m | Maximum apparent width of the beacon cluster | Real beacon cylinder has wider jacket/cover and gets rejected. | Border walls or large robot bodies get mistakenly identified as the beacon. |
| `WALL_MASK_MARGIN`| `0.05` m | Table border exclusion zone | Wall reflections leak through and trigger false obstacles near edges. | Opponents driving right along the border wall get masked out. |

---

## 4. Alpha-Beta Opponent Tracker (`tracker.py`)

| Variable | Default | What It Controls | Increase (▲) If... | Decrease (▼) If... |
|---|---|---|---|---|
| `ALPHA` | `0.5` | Position correction gain | Position updates feel laggy or lag behind rapid adversary motions. | Estimated position jumps and jitters around raw noisy lidar dots. |
| `BETA` | `0.1` | Velocity estimation gain | Velocity vector `vx, vy` reacts too slowly to sudden acceleration/stops. | Velocity estimates fluctuate wildly on stationary or slow opponents. |
| `GATE_BASE` | `0.20` m | Maximum search radius for measurement association | Fast-moving opponent breaks track and is dropped as "lost". | Noise spikes or reflections hijack the active track. |
| `A_UNC` | `0.5` m/s²| Rate of uncertainty expansion between 10 Hz scans | Want system to be safer/more defensive if a lidar scan is dropped. | Clearance zone blows up too large between scan ticks. |
| `TRACK_TIMEOUT`| `1.5` s | Seconds before discarding track if no scans match | Fast re-acquisition is needed when enemy reappears. | Ghost tracks linger in empty space after opponent drives away. |

---

## 5. Visual Symptom Quick Reference

| What You See on the Field / RShow | What Is Wrong | Exact Action to Take |
|---|---|---|
| **Robot hits or touches the enemy before stopping.** | Deceleration model is too optimistic, or margin too small. | 1. Decrease `A_BRAKE` (e.g. `2.0` → `1.5`).<br>2. Increase `T_LAT` (e.g. `0.08` → `0.12`).<br>3. Increase `MARGIN`. |
| **Robot stops prematurely, far away from the enemy.** | Deceleration assumed is too weak. | 1. Increase `A_BRAKE` (e.g. `1.5` → `2.0`).<br>2. Decrease `MARGIN`. |
| **Robot freezes when enemy is on its side or behind it.** | Lateral margin too large or escape rule not tripping. | 1. Decrease `SIDE_MARGIN` (e.g. `0.01` or `0.0`).<br>2. Check `ROBOT_HALF_W`. |
| **Adversary coordinate $(x,y)$ on screen is rotated or translated.** | Balise calibration is off. | Tune `LIDAR_X`, `LIDAR_Y`, and rotate `LIDAR_YAW` in `config.py`. |
| **Adversary velocity jumps around even when enemy is stopped.** | Tracker velocity gain is too sensitive. | Decrease `BETA` (e.g. `0.1` → `0.05`). |
| **Robot won't accelerate quickly after opponent moves away.** | Speed limit rise rate is throttling acceleration. | Increase `RISE_RATE` (e.g. `3.0` → `5.0`). |
