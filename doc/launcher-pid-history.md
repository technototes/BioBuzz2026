### AI Generated

# 16750 launcher PID: every change and why

This is every change to the launcher's velocity controller gains on `main`, from
the first version (10/03) to the autotuned values (11/24). The gains live in
`TurretSubsystem.java` (`launchPID`, `kStaticFriction`, `kDynamicFriction`,
`kVelocityConstant`, `LAUNCHER_I_ZONE`).

## How the controller works

The motor power each loop is

```
power = P·error + I·∫error + D·d(error)/dt          (feedback)
      + (kFriction + kV · target) / batteryVolts    (feed-forward)
```

where `error = target − measured velocity`, in ticks per second (t/s), and
`kFriction` is `kStaticFriction` when the flywheel is stopped and
`kDynamicFriction` when it is spinning.

- **Feed-forward** guesses the voltage the flywheel needs at that speed. When it
  is right, the flywheel sits near target even with P, I and D at zero. Dividing
  by battery voltage keeps it right as the battery drains.
- **P** pushes harder the further off target you are. Too low and the flywheel
  sags under load; too high and it buzzes and overshoots.
- **I** slowly removes the error P leaves behind. Too high and it winds up and
  overshoots, worst on spin-up from rest.
- **D** damps fast changes. It's noisy on a flywheel encoder.

This code has not changed since 10/03, so gains from different dates can be
compared directly. (If the motor, gearing or wheel changed, the right gains
changed with it, and the commit log doesn't record hardware changes.)

## P and I history

![P and I gain on main over time](images/launcher-pid/1-gain-history.png)

| Date  | Commit    | P       | I          | Reason                                                                                                                                                                                                     |
| ----- | --------- | ------- | ---------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 10/03 | `46a082d` | 0.015   | 0          | First version, "so we could test pid values and velocity". Comment: "added a p value seems pretty decent".                                                                                                 |
| 10/08 | `ed4a42c` | 0.012   | 0          | Added manual control commands "to make tuning a lot easier"; P lowered a little. No reason recorded.                                                                                                       |
| 10/09 | `1099c95` | 0.003   | 0.00015    | First I term; P cut 4×. Message: "yay", so it probably looked better on the robot. No data saved.                                                                                                          |
| 10/13 | `bf8c6f2` | 0.00012 | 0.000003   | P cut 25×, I cut 50×. Message: "still not working". This was debugging, not tuning: the gains were nearly zero, so the flywheel ran on feed-forward alone.                                                 |
| 10/20 | `ee5de77` | 0.0003  | 0.000004   | "tested on bot new pid regression and ff". Small raise from near-zero.                                                                                                                                     |
| 10/22 | `8634865` | 0.006   | 0.000019   | "fixed pid and ff again". P raised 20×, back near the 10/09 value.                                                                                                                                         |
| 10/31 | `19e4b8a` | 0.0059  | 0.00002    | Pulled from one student's laptop onto the repaired main. Basically the same values.                                                                                                                        |
| 11/07 | `44acaf1` | 0.0034  | 0.00000125 | Changed together with turret/SOTM constants; I almost removed. No reason recorded for the launcher.                                                                                                        |
| 11/13 | `1980f1a` | 0.0012  | 0.0002     | P cut 3×, I raised 160×. That swaps P for I: the flywheel slowly integrates its way to target instead of pushing. No reason recorded. This is the setup with the most lag (see the old-gains chart below). |
| 11/21 | `e6b6708` | 0.002   | 0.0002     | Before LM2. P raised.                                                                                                                                                                                      |
| 11/22 | `a129478` | 0.0024  | 0.00013    | "Changes from LM2". P up, I down. These were the gains the 11/24 autotune started from.                                                                                                                    |
| 11/24 | `1decdf4` | 0.00384 | 0.000208   | **Autotuned on the robot** (#52), details below. P ×1.6, I ×1.6.                                                                                                                                           |

The pattern before 11/24: P and I moved by 3–50× at a time, usually in opposite
directions, and with no log of what the flywheel did. P and I were also covering
for a feed-forward that was too low (next section). The gains were tuned to hide
that, so every battery or load change needed a re-tune.

## Feed-forward history

![Feed-forward voltage over time vs the 7–8 V the flywheel needed](images/launcher-pid/2-feedforward.png)

At a typical 1200 t/s target, the feed-forward supplied about 5.3–5.9 V for
seven weeks. On 11/24 the tuner measured that the flywheel actually needs **7–8
V** with balls feeding. P and I were making up the missing ~2 V. That is why the
flywheel always ran under target and why P and I kept getting retuned.

| Date        | Change                                                        | Reason                                                                                                 |
| ----------- | ------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------ |
| 10/03       | kS 0.183, kD 0.168, kV 0.0043                                 | First version.                                                                                         |
| 10/05       | kS 0.364, kD 0.360                                            | "measured 10/3" (the comment in the code).                                                             |
| 10/12       | kS 0.4938, kD 0.4934                                          | "measured 10/12".                                                                                      |
| 10/13–10/22 | kS 0.45 → 0.72 → 0.47, kD 0.45 → 0.72 → 0.46                  | Same commits as the P/I debugging above ("new pid regression and ff", "fixed pid and ff").             |
| 11/07       | kS 0.67, kD 0.476, kV 0.0042                                  | No reason recorded.                                                                                    |
| 11/13–11/22 | kD 0.55 → 0.53 → 0.49 → 0.47 → 0.35 → 0.45, kV back to 0.0043 | Small steps around scrimmages and LM2. No data recorded. The code comment still says "measured 10/12". |
| 11/24       | **kV 0.0043 → 0.0055**                                        | The tuner fit the feed-forward from logged data and found 7–8 V was needed. See below.                 |

kD (in-motion friction) moved from 0.35 to 0.72, but at 1200 t/s it is only
0.35–0.7 V of the total. kV × target is the big term, and kV barely changed
until 11/24.

## The 11/24 autotune (#52)

The tuner (`bun run launcher tune`, see [experiments.md](experiments.md)) ran
the real launcher controller. It swept the target on a 1100–1300 t/s sine wave
while feeding balls, in ~11 s trials, and scored each trial on overall error,
error after each shot, recovery time and power chatter. Lower is better.

![Score of each autotune trial](images/launcher-pid/3-tune-trials.png)

The first bar is high mostly because it includes spinning up from rest. The fair
comparison is the last two bars. Those ran back to back on the same battery:
**old gains 75, new gains 51.**

What each step showed:

- **P 0.0024 → 0.00384 (kept).** The biggest single improvement. With the old P
  the flywheel couldn't keep up with the sweep.
- **P 0.00614 (rejected, tried twice).** Overall error went a bit lower, but
  each ball knocked the speed down further (dip 59 → 88 t/s) and recovery took
  0.9–1.5 s instead of 0.3 s. The power also chattered twice as much. Too
  aggressive.
- **I 0.00013 → 0.000208 (kept).** Best score of the run. Shot dip went 59 → 36
  t/s and recovery 0.3 → 0.07 s.
- **I 0.000333 (rejected).** Worse score. Starts to wind up.
- **Any D (rejected).** D 0.0000384 made it worse on every measure (dip 109 t/s,
  more chatter). The encoder velocity is too noisy for D. D stays 0.
- **P back down to 0.0024 with the new I (rejected).** Score 101, the worst
  apart from spin-up. This confirms P was too low before.

Before and after, same battery, same sweep, balls feeding:

![Flywheel speed vs target, old and new gains](images/launcher-pid/4-before-after.png)

With the old gains the flywheel lags the target by ~0.9 s and sits low. With the
new P and I it follows the shape much better, and RMS error drops from 183 to
143 RPM. Neither one reaches the top of the sweep (~2780 RPM). There the motor
was at 100% power on a 10.9–11.9 V battery, so that's a limit of the battery or
motor, not of the gains.

### Two more changes that went in with #52

- **kV 0.0043 → 0.0055.** The tuner fit the feed-forward from the logged data
  and found 7–8 V needed, while the old kV gave ~5.6 V. A separate run with kV
  0.006 got the error down to **87 RPM RMS** (from 190 with the old gains). The
  value committed was 0.0055, between the old value and that run. Why 0.0055 and
  not 0.006 isn't recorded. **0.0055 itself has not been measured on the robot
  yet.**
- **`LAUNCHER_I_ZONE = 150` (new).** On spin-up from rest the flywheel overshot
  to ~1380 t/s on a 1200 target, because I builds up during the whole spin-up.
  With the zone, I only accumulates within 150 t/s of target. **Also not
  measured since it went in.**

## Open items

1. Run `bun run launcher run` with the current `main` gains (kV 0.0055 + I zone)
   on a **charged** battery. This confirms the two unmeasured changes and checks
   spin-up overshoot.
2. If it still runs low, rerun `bun run launcher tune`. It fits kV itself.
3. When you change a gain, write down why in the commit message and keep the
   `launcher-logs/` CSV. Most of the history above has no reason recorded.
