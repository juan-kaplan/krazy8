# The lab flights of 14 December 2026

We had one slot in the lab: 12 tries with real Crazyflies (cf1, cf2, cf3), levels 1 to 3. The lab ran Crazyswarm2 and the
motion capture; everything else in the loop (mission, planner, follower, commander, safety) was our nodes. Levels 1, 2
and 3 each reached `DONE`: level 1 in try 6, level 2 in try 8, level 3 in tries 10 and 12. The other eight did not fly to
the end: three stalls of our own setpoint stream, four takeoffs the firmware refused, and two tries with goals the planner
refused (one of them, try 1, also stalled).

The data are the recorded ROS 2 topics of each try (mocap `/poses`, our `/krazy8/*` topics and `/cfN/cmd_full_state`)
and the lab's overhead camera. Nothing here is from the simulator. Every number below comes from
[`lab/numbers.md`](lab/numbers.md), written by the script in [How to make the plots again](#how-to-make-the-plots-again).
The bags, logs and raw videos are not in the repository.

![The 12 tries of the slot, one bar each, coloured by mission phase](lab/overview.png)

## The 12 tries

| Try | Level (drones) | Outcome | What happened |
| --- | --- | --- | --- |
| 1 | 1 (cf1) | `setpoints_lost` | Three goal clicks were refused by the planner (outside the room, behind the wall, outside the room). Then a takeoff, and 1.8 s into the stream a gap of 0.38 s between setpoints (limit 0.3 s) landed the drone. |
| 2 | 1 (cf1) | `setpoints_lost` | One goal refused (outside the room). Then a gap of 0.56 s, 1.5 s into the stream. |
| 3 | 1 (cf1) | takeoff timeout | The firmware refused the takeoff (`EBUSY`: not armed or not ready). |
| 4 | 1 (cf1) | takeoff timeout | The firmware refused `arm(1)`; our commander logged the drone as armed. |
| 5 | 1 (cf1) | takeoff timeout | Same as try 4. |
| 6 | 1 (cf1) | **`DONE`** | Level 1, 22.8 s from takeoff to `DONE`. |
| 7 | 2 (cf1, cf2) | takeoff timeout | The firmware refused cf2's takeoff (`EBUSY`). The notes taken in the lab say a cf2 propeller; the bag only shows the refusal. |
| 8 | 2 (cf1, cf2) | **`DONE`** | Level 2, 35.1 s. |
| 9 | 3 | `setpoints_lost` | A gap of 0.40 s, 9 s into the stream, just after the three drones had crossed the window. |
| 10 | 3 | **`DONE`** | Level 3, 43.3 s. No video. Flown with `setpoint_timeout` 0.6 s (see below). |
| 11 | 3 | no flight | Both goal clicks were refused: the formation would have left the room by 6 to 37 cm. |
| 12 | 3 | **`DONE`** | Level 3, 42.7 s. Flown with `setpoint_timeout` 0.6 s. |

After try 9 the commander's `setpoint_timeout` was raised from 0.3 s to 0.6 s for tries 10 and 12, according to the notes
taken in the lab; the bags do not record the value (see [the gaps](#the-setpoint-stream-stalled)).

## The flights that reached `DONE`

Heights are in the mocap's frame, where the floor is z = 0 and the pads sit about 0.07 m above it. "Above the pad" is the
height above the drone's own starting pose.

### Level 3: try 12

![Overhead camera and the mocap top view, side by side, running in sync](lab/try12-side-by-side.webp)

The camera clock burnt into the video and the bag's mocap stamps agree to about half a second (checked on a takeoff, see
the end of this page); the right half is drawn from the bag at the camera's time. Left: the overhead camera, cropped to the
mat; the goal is just outside its left edge. Right: the mocap top view (dots: mocap, crosses: setpoint sent), with the x axis
flipped because the camera image is a mirror image of the mocap frame (the start pads are at its bottom left, at x of about
+1 m in the mocap).

![Try 12, plan, setpoints sent and mocap path: top, side and 3D views](lab/flight_try12.png)

- The three drones took off to 0.50 to 0.51 m above their pads, crossed the window within 3.5 cm
  of its centre (window radius 0.30 m), held the goal for 3.0 s with the group centre 1.5 cm from it, and came back.
- Closest approach between two drones: 0.175 m (cf2 and cf3), against the 0.15 m minimum.
- Lowest flying height: 0.563 m above the floor (0.487 m above the pad, in the first seconds after the stream starts, when the takeoff hover sags).
- Landing: cf1 and cf2 within 1.6 cm of where they started, cf3 within 8.6 cm.

![Try 12, cf1: x, y and z against time, setpoint and mocap, phases shaded](lab/timeseries_try12.png)

### Level 2: try 8

![Try 8 from above, from the side and in 3D](lab/flight_try8.png)

![Level 2, overhead camera](lab/try8-level2.webp)

Both drones crossed the window within 2.1 cm of its centre, held the goal for 2.7 s (centre 2.1 cm off), and landed
within 3.4 cm of their pads. Closest approach 0.214 m; lowest flying height 0.561 m (0.486 m above the pad).

### Level 1: try 6

![Try 6 from above, from the side and in 3D](lab/flight_try6.png)

![Level 1, overhead camera](lab/try6-level1.webp)

cf1 crossed within 3.4 cm of the window's centre, held 2.6 s (2.7 cm off the goal) and landed 2.7 cm from its pad. Lowest
flying height 0.583 m (0.507 m above the pad). The camera does not show the whole mat: the drone starts at its left edge.

### Try 10

Level 3 again, with no video. Window misses 0.5 to 2.7 cm, closest pair 0.195 m, hold 2.6 s, landings within 3.2 cm
except cf3 at 8.5 cm.

## How well did it follow the plan?

![Setpoint sent against mocap, 3-D error over time, for tries 6, 8 and 12](lab/tracking.png)

"Sent" is what our follower published and the commander forwarded: `/cfN/cmd_full_state` holds the same positions as
`/krazy8/setpoints` (largest difference 0.0000 m, same stamps). "Reported" is the mocap pose.

- Straight comparison, at each setpoint while the stream ran: median 3.4 to 7.9 cm, 95th percentile 13 to 21 cm, largest
  16 to 28 cm, over tries 6, 8, 9, 10 and 12 (one figure per drone).
- Part of that is a delay: the drone is behind its setpoint. Reading the mocap 105 to 235 ms later (typically 140 to
  170 ms; the shift that minimises the median) brings the median to 1.6 to 5.0 cm and the largest to 7.6 to 14.5 cm. The delay
  adds up the follower's tick, the radio, the firmware's controller and the drone's own response; this data cannot split it.
- Constraint margins for the three flights:

![Height, distance between drones and window crossing for tries 6, 8 and 12](lab/margins.png)

The formation band (0.25 to 0.30 m) only applies during the formation segments of the plan, and these bags were not
run through the requirements checker, so the plot shows the distances but does not judge the band.

## What went wrong, and what we know

### The setpoint stream stalled

![Gaps between consecutive setpoints in every try that streamed](lab/gaps.png)

- The stream was recorded at 20 to 28 Hz (26 Hz in try 12), not at the 50 Hz it was meant to be. Setpoints come in a
  mix of 20 ms and longer steps: in tries 6, 8, 10 and 12, 6 to 8 % of the gaps are over 0.1 s.
- Tries 1, 2 and 9 were landed by the 0.3 s watchdog after gaps of 0.38, 0.56 and 0.40 s. The stall that aborts a try is
  the last gap in the plot, up to the first setpoint after the stop.
- Try 6 survived a 0.348 s gap, and tries 10 and 12 had none over 0.336 s while streaming. So with this data alone we cannot say whether the
  0.6 s timeout was what let them fly: the commander measures gaps on its own clock when the message arrives, and the bags
  only hold the publisher's stamps.
- A bench test without drones, run after the slot, put the cause in the follower's multi-threaded executor (95 % CPU, stalls up to
  0.9 s) and showed a single-threaded one without gaps over 0.1 s. That version is merged and was tested in the simulator
  only; it has not flown on real drones.

### The stream after landing

`/krazy8/setpoints` keeps publishing the last hover point after the mission ends: in try 12 the stream to the drones
(`cmd_full_state`) stops at 100.2 s, when the landing starts, and `/krazy8/setpoints` goes on until 198.9 s, about 99 s later. It
does not matter for the drones, because the commander only forwards setpoints while it is streaming, but it is wasted
traffic and makes the recorded stream look longer than the flight.

### Takeoffs that did not happen

Tries 3, 4, 5 and 7 never left the ground. The lab server's log shows the firmware refusing: `EBUSY` for a takeoff in tries
3 and 7, and `arm(1)` refused in tries 4 and 5. Our commander trusts the arm service's answer and logged the drone as armed,
so the mission waited for the 20 s takeoff timeout each time.

### Refused goals

Tries 1, 2 and 11 included goal clicks the planner refused (room, wall): a refusal is by design, nothing takes off, and the
mission waits for another goal. Try 11 spent its 89 s on two refusals only.

### Not flown yet

The single-threaded follower on real drones, level 3 with the 0.3 s watchdog, and a requirements check of a real flight.
The requirements checker runs on the simulator only.

## How to make the plots again

From a shell with the workspace environment (`source scripts/env.sh`; `rosbags` and `matplotlib` come from
`requirements.txt`), with the bags of a slot in `<bag folder>/try1-bag` to `try12-bag`:

```bash
python scripts/plot_lab_flights.py <bag folder>
```

It writes every figure and `numbers.md` into `docs/lab/` (a second argument picks another folder).

- **How the numbers are computed.** Mocap and setpoint times are the message header stamps. A setpoint's error is the 3-D
  distance to the mocap position interpolated at its stamp, over the time between the first and last forwarded
  `cmd_full_state`. The best lag is the mocap shift in 5 ms steps from 0 to 400 ms that minimises the median. Window miss is
  the distance from the window's centre, in its plane, at the moment each drone crosses the plane (the window is the
  `Ventana1` body of `/poses`, median pose over the flight; its normal is the body's x axis). Pad pose is the mean of the
  last 120 mocap samples before takeoff, and the landing offset is the mean pose over the half second before `DONE`.
- **Videos.** The camera stamps each frame with its clock, and the overlay shows it. On try 6 the drone is lifted in the
  video about 0.5 s after the mocap shows it, and crosses the window at the time the bag says, so the clocks differ by less
  than that. The clips are cuts of the overhead camera, cropped to the mat (this removes the clock overlay and the wall
  screen), with single corrupt frames dropped and the area where a person stood blurred, resampled to 10 frames per second.
