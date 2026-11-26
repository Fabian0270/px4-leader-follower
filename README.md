# PX4 Leader-Follower (C++ / MAVSDK)

Two quadcopters in PX4 SITL. The **leader** flies a 20 × 20 m square. The **follower** runs in **offboard mode** and holds a fixed slot relative to the leader by sending velocity setpoints at 20 Hz. It reacts to how the leader actually moves, and gets no copy of the leader's commands.

Written in C++20 against MAVSDK v4, with a small Python script for analysing the tracking logs.

![Tracking error, KP 3.5 with lead compensation](results/kp35_lead03.png)

## Results

Same square, same leader speed (3 m/s). One run per setting, except KP 2.5 / τ 0.3 s, which was flown twice to check repeatability. Error is the follower's horizontal distance from its slot.

| KP | Lead τ | RMS error | Max error | Time within 1 m |
|---:|---:|---:|---:|---:|
| 0.8 | 0 | 0.67 m | 1.99 m | 88 % |
| 0.8 | 0.3 s | 0.59 m | 1.75 m | 90 % |
| 1.5 | 0 | 0.55 m | 1.68 m | 91 % |
| 1.5 | 0.3 s | 0.42 m | 1.44 m | 94 % |
| 2.5 | 0.3 s | 0.37 m | 1.10 m | ~100 % |
| 2.5 (repeat) | 0.3 s | 0.36 m | 1.15 m | 99 % |
| 2.5 | 0.5 s | 0.34 m | 1.13 m | 99 % |
| **3.5** | **0.3 s** | **0.30 m** | **1.05 m** | **~100 %** |

Compared with the baseline (KP 0.8, no lead), KP 3.5 with lead compensation cuts the RMS error by 55 % and the maximum error by 47 %. The repeated run at KP 2.5 landed within 0.01 m RMS and 0.05 m max of the first, so these improvements are far larger than the run-to-run variation.

Two further observations:

- **The maximum error stops improving at about 1.05–1.15 m** once the gain is high, whatever KP and τ are. The peak always comes when the leader accelerates out of a corner. It is the floor set by delay and the follower's own response, which more gain cannot remove.
- **No oscillation up to KP 3.5**, so the stability limit in SITL lies higher. The code still defaults to **KP 2.5**: on real hardware, GPS and estimator noise is multiplied by KP straight into velocity commands, so a gain that is best in a clean simulation is not automatically best in the air.

**What the logs show.** While the leader cruises at a steady speed, the follower stays within 0.1–0.3 m of its slot. Almost all of the error comes when the leader **accelerates or brakes** at the corners. Two things cause it: telemetry arrives slightly late, and the follower's own velocity controller needs time to reach the commanded speed. A higher gain closes the gap faster. The lead term (below) reacts to the speed difference between the two drones directly, before a position error has had time to build up.

Baseline (KP 0.8, no lead) for comparison:

![Tracking error, baseline](results/kp08_lead0.png)

## How it works

### Control law

```
e     = (p_leader + offset) - p_follower            slot error (NED, metres)
v_cmd = v_leader + KP * ( e + τ * (v_leader - v_follower) )
```

- **`v_leader` (feed-forward)** makes the follower move with the leader without waiting for an error to build up.
- **`KP * e` (proportional)** pulls the follower back onto its slot.
- **`τ * (v_leader - v_follower)` (lead)** predicts both drones τ seconds ahead. Because `v_leader - v_follower` is the rate of change of `e`, this is a derivative term with `Kd = KP * τ`. It is zero at steady cruise, so it adds no offset, and it acts only during speed changes.

The commanded velocity is limited to 8 m/s horizontally and 2 m/s vertically. The follower's yaw tracks the leader's heading.

### Why GPS and not local NED

Each PX4 instance's local NED origin is its own spawn point, so the two drones' local positions are in different frames. Relative position is therefore computed from global position (lat/lon/alt), using a flat-earth approximation, which is accurate over a few hundred metres.

### Threads

- **MAVSDK callback thread:** position, velocity and heading for both drones are written into a mutex-protected `Track`, one per drone. The control loop reads consistent copies of these.
- **Leader thread:** flies the square with `goto_location` and waits until it is within 1 m of each corner.
- **Main thread:** runs the control loop at a fixed 20 Hz using `sleep_until`, and logs every step to CSV.

### Safety behaviour

- **Leader data older than 1 s:** the follower hovers.
- **Drones closer than 2 m:** the follower backs away.
- **Ctrl+C:** both drones land. A second Ctrl+C kills the program.

## Running it

Tested on Ubuntu 24.04 (WSL2), PX4 SITL with Gazebo (`gz_x500`), MAVSDK C++ v4.2.1 and GCC 13.

### Build

Install MAVSDK from the `libmavsdk-dev_<version>_ubuntu24.04_amd64.deb` package on the [MAVSDK releases page](https://github.com/mavlink/MAVSDK/releases). Then:

```bash
cmake -B build
cmake --build build
```

### Start the simulation

**Terminal 1: Gazebo and drone 1 (leader)**
```bash
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 1
```

**Terminal 2: drone 2 (follower), 5 m from the leader**
```bash
cd ~/PX4-Autopilot
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_POSE="0,5" PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 2
```

**Terminal 3:** start QGroundControl. PX4 needs a ground-station connection before it will arm.

**MAVLink links for the program.** In this setup, PX4's default onboard link (UDP 14580+i) has no partner IP, so it never sends anything. I found this with `mavlink status` and `tcpdump`. As a workaround, add a link with an explicit partner at each `pxh>` prompt:

```
# terminal 1 (pxh>)
mavlink start -x -u 14691 -r 4000000 -f -m onboard -o 14641 -t 127.0.0.1
# terminal 2 (pxh>)
mavlink start -x -u 14692 -r 4000000 -f -m onboard -o 14642 -t 127.0.0.1
```

### Run

```bash
./build/leader_follower [log.csv] [KP] [LEAD_S]
./build/leader_follower kp25_lead03.csv 2.5 0.3
```

Without arguments the program uses `cfg::KP` = 2.5 and `cfg::LEAD_S` = 0.3, and logs to `follow_log.csv`.

The two drones are identified by system ID: PX4 instance 1 is ID 2 (leader) and instance 2 is ID 3 (follower). The follower keeps the offset it had at takeoff, unless `USE_FIXED_OFFSET` is set in `cfg`.

### Analyse

```bash
pip install matplotlib
python plot_follow.py kp25_lead03.csv
```

This prints RMS, maximum and time-within-1-m, and saves `kp25_lead03.png`.

## Limitations

- **Simulation only.** In SITL, GPS is close to perfect. On real hardware, GPS error of 1–3 m between two independent receivers would swamp these numbers. Close formation flight would need RTK or direct relative sensing (vision, UWB).
- **Few runs.** Only KP 2.5 / τ 0.3 s was repeated (RMS 0.37 / 0.36 m). Small differences between neighbouring settings in the table, such as τ 0.3 vs 0.5 s, may be partly noise.
- **Fixed NED slot.** The offset does not rotate with the leader's heading.
- **No wind or disturbances** in the simulation.

## Next steps

- A slot defined in the leader's body frame (for example "5 m behind"), so the formation turns with the leader.
- Find the stability limit (KP above 3.5), add wind in Gazebo, and repeat runs to get proper statistics per setting.
- More than one follower.
- Running the follower logic on a companion computer instead of the ground station.

## Files

| File | Purpose |
|---|---|
| `leader_follower.cpp` | Connection, telemetry, leader mission, control loop, logging |
| `CMakeLists.txt` | Build (`MAVSDK::mavsdk`, C++20) |
| `plot_follow.py` | Turns a log into tracking statistics and a plot |
| `results/` | CSV logs and plots for the runs in the table |
