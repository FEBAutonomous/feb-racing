# Field test plan: cone racer and wall racer on the car

Written 2026-12-07 for the UAB session. Everything below is typed on a phone or laptop; nothing needs
the PC at home. The car is synced (feb-racing 81be1ca, two-venue model, the wall racer in
`~/FEB/feb-racing/stack`).

## 0. Before leaving

- Pack charged above 11.6 V (floor 11.1 V: below it the car refuses to start; stop the day at 11.3 V resting).
- Cones: gate two big oranges a side, blue on the left, yellow on the right, every cone half a metre or
  more from any wall, bollard, bag or person. Start the car one to two metres before the gate, facing the track.
- Phone hotspot ON first, then power the Jetson. It only joins the hotspot it sees at boot; forty-five seconds
  without one and it starts its own (`feb-car`, the usual hotspot password, car at 10.42.0.1).

## 1. Connect

1. Phone: hotspot's connected-devices list shows `feb-car`. Its address is usually `172.20.10.2`
   (iPhone) or `192.168.43.x` (Android). On its own hotspot it is `10.42.0.1`.
2. SSH app on the phone (Termius, Blink, JuiceSSH): `ssh feb@<address>` with the car's login.
3. Dash in the phone browser: `http://<address>:8780` (only after step 2 below starts it).

## 2. Cone racer, inspection mode (0.8 m/s cap)

In the SSH session:

```
cd ~/FEB/feb-racing && ./feb up --car --driver feb_cone_cnn_racer --mode-name inspection --headless --no-foxglove
```

Wait for `feb logs` to show `racer up: mapping lap first, then MPC` (about 60 s the first time, it builds).

### 2a. Ready check (dash > Tune)

| step | do | expect |
|---|---|---|
| 1 | tap **Daylight** | "camera set" |
| 2 | point the car at a few cones of each colour | top line **ready** (or "ready (no X seen yet)") |
| 3 | tap **← dash** | map panel, car arrow, `IDLE: boot` top right |

If the verdict stays "no detections from the racer": `./feb logs | grep perception` must show
`detector .../cones_n416.onnx`. If it stays "no camera frame": `./feb logs | grep -i camera`.

### 2b. Mapping lap, driven by you

| step | do | expect |
|---|---|---|
| 1 | hold the **manual** button, drive one lap at walking pace, finish at the start facing the same way | cones appear behind you with sighting counts; grey until the colour settles |
| 2 | on the straight after the gate | `feb logs` line `loop closure: ... mapping 1.0 m more for the gate` |
| 3 | one metre later | `map closed after N s: K cones`, then `track ready ... raceline X m` |
| 4 | look at the dash | both lines, four oranges at the gate, raceline loop; status `racing on MPC` |
| 5 | within a second | `map match confirmed: N of M cones` |

Decisions:

- `map closed` never comes: you did not return within 2 m of the start facing the start heading,
  or the path encloses less than 20 m². Drive on to the start again; it closes on arrival.
- `map match lost` in the status and `0 matched` in `feb logs | grep racing:`: do not press
  autonomous. Note it, save the log (`./feb logs --tail 400 > ~/FEB/bags/conelap_$(date +%H%M).log`),
  `./feb stop`, and run 2b again. This was the 5 December failure; it is fixed, so a repeat is news.
- raceline through a cone line: still try 2c slowly; note which section.

### 2c. First autonomous laps

| step | do | expect |
|---|---|---|
| 1 | hold **autonomous**, thumb ready | car rolls at up to 0.8 m/s on the line |
| 2 | let it do three laps | `lap 1: N s`, `lap 2: ...` in `feb logs`; `LAP` counts on the dash |
| 3 | release to stop | `AUTONOMOUS -> IDLE (released)` |

Decisions: it stops with `stopped, map match lost`: release, `feb logs | grep -E "racing:|halt"`,
save the log, tell me the section. It clips a cone: release; `./feb stop`; `./feb up` again with
`--mode-name inspection` is already the slow mode, so send me the log instead of trying faster.

### 2d. Autonomous first lap (the follower)

```
./feb stop && ./feb up --car --driver feb_cone_cnn_racer --mode-name inspection --headless --no-foxglove
```

Start the lap holding **autonomous** instead of manual. If it hesitates or heads for a cone: release,
hold **manual**, drive that section, release, hold **autonomous** again. The map comes out the same.
After closure the log says `lap one N% on the team's local path`: that N is the number we improve.

## 3. Wall racer (needs walls or barriers around the track)

`feb_wall_racer` maps on slam_toolbox (pose-graph SLAM with loop closure). It needs the devkit image
of 2026-12-07 or later on the car: `./feb update` on the car, on good Wi-Fi (a 6 GB pull), once.

```
./feb stop && ./feb up --car --driver feb_wall_racer --mode-name inspection --ws /home/feb/FEB/feb-racing/stack --headless --no-foxglove
```

| step | do | expect |
|---|---|---|
| 1 | hold **autonomous** | car drives the warm-up lap on the gap follower; dash shows the wall map growing |
| 2 | watch `feb logs` | `WARMUP pose (...) ... slam 0.1s` every 2 s: slam_toolbox is publishing map->odom |
| 3 | back at the start | `lap closed after N m: waiting for slam_toolbox's map`, then `RACE: raceline ...` |
| 4 | dash | the raceline loop coloured by speed; status `racing the raceline | ... | 0.1 m off` |

Decisions: `slam: no map->odom yet` for more than 5 s while moving: slam_toolbox is not running
(`./feb logs | grep slam_toolbox`). `off the raceline: the gap follower drives`: the pose jumped;
it comes back by itself when the line is near again, note the spot. `raceline build failed`: it
stays on the warm-up law and tries again next lap. The old `feb_racer` (own scan matcher) is kept
for the simulator only.

## 4. After each test

```
./feb logs --tail 600 > ~/FEB/bags/<test>_$(date +%H%M).log
./feb stop
```

The logs are what I need afterwards. A bag (Tune page > Record) is better when the place allows it.

## 5. Quick fixes

| symptom | fix |
|---|---|
| pad does nothing, top right `IDLE: battery ... charge it` | pack under 11.1 V resting: charge |
| pad does nothing, state stays `IDLE: boot` | pad off or not paired: `ls /dev/input/js0`; power-cycle the pad |
| no dash | wrong address: `ip -4 addr show wlP1p1s0` in SSH |
| `feb up` says already running | `./feb stop` first |
| car moved by hand mid-lap | the log says `the car was moved by hand: the map starts over here`; drive the lap again |
| Jetson not on the hotspot | hotspot on first, then power-cycle the Jetson |
