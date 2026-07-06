# ANALYSIS.md

## Q1 — The Conflict

Before writing any code, I would first ask the AI team if the 150 ms delay is always about the same or if it changes over time. I would also ask whether the ±0.8 m error is consistent or if there are occasional large jumps caused by things like occlusions or poor detections. If the delay is mostly constant, I can compensate for it more easily. If it changes a lot, I would need to rely on timestamps and prediction. Similarly, if the position measurements occasionally contain large errors, I would need to reject those before using them for control.

For the control team, I would ask why they need updates every 50 ms. Is it because the controller becomes unstable without frequent updates, or do they simply want smoother motion? If the controller truly needs 50 ms updates, I would separate the perception and control rates. The camera would publish whenever it has new data, while another node would estimate the car's position between measurements and provide updates to the controller every 50 ms. If smoother motion is the only goal, then a simpler prediction approach would probably be enough.

## Q2 — The Bug

I fix it and tell someone immediately — not fix-silently, and not report-and-wait. Fixing silently means nobody else who touched that coordinate frame assumption (anyone consuming `/car/position` downstream, anyone writing tests against it) knows their prior results might've been wrong, which is worse than the bug itself. Reporting and waiting for permission on a 10-minute fix just burns time for no real benefit — this isn't a design decision that needs sign-off, it's a bug.

Two hours before a demo, I'd still fix it, but I'd be more careful about *how* — test it in isolation first if there's any time, and have a clear one-line explanation ready ("found and fixed a frame convention bug in car position bridging, verified against known circle path") in case anyone asks why something changed right before showing it. What I wouldn't do is leave a known-wrong coordinate frame in a live demo just because touching code feels riskier close to showtime — a system that's visibly wrong is a worse look than a last-minute fix that visibly works.

## Q3 — Weaknesses

**1. The local-frame origin is hardcoded, not derived.** I originally tried deriving it from PX4's actual home position topic, but PX4 only publishes `HomePosition` on arm or when home changes — not continuously — so I reverted to hardcoding lat0/lon0 to hit the deadline. This works for this specific world file and spawn point, but if you respawn the drone/car somewhere else without updating those two numbers, the system won't error — it'll just silently compute wrong positions, since nothing checks the hardcoded value against reality.

**2. The jump-rejection outlier filter is a fixed-radius heuristic, not a principled one, and it has a real failure mode I found myself.** During testing I hit a case where a single rejected message permanently froze the reference position, causing every subsequent real update to be rejected forever (since the car kept moving away from the stale reference) — this cascaded into the drone hovering indefinitely instead of following. I patched it with a resync-after-timeout mechanism, but the fix is still a heuristic layered on a heuristic: at the current car speed (2 m/s) and update rate, the 5m threshold has roughly 70x margin, but if the car's speed or the feed's update rate changes meaningfully, legitimate motion could start tripping the same "jump" logic and cause visible stutter.

**3. Velocity estimation is finite-difference plus EMA smoothing, not a real filter, so there's a hard tradeoff between lag and jitter I haven't fully tuned out.** With the current smoothing constants and a 0.5m per-tick waypoint cap at 20Hz, the follower's max effective response speed is capped around 10 m/s of lateral correction — on the default circle/figure-8 paths this is fine, but I haven't quantified tracking error against faster or tighter maneuvers than what I tested with, since there's no automated metric currently computing actual drone-to-ideal-offset error over a run.

## Q4 — One More Week

I'd replace the finite-difference-plus-heuristics velocity/outlier pipeline with a real constant-velocity EKF. This one change addresses all three weaknesses above at once, not just the jitter: a proper filter gives principled outlier rejection (innovation/Mahalanobis gating instead of a fixed-radius guess), removes the fragile jump-threshold-plus-resync-timeout logic that caused the lockout bug I found during testing, and gives smoother, better-justified velocity estimates for extrapolation between car updates — which is also exactly the tool needed for the Q1 latency/noise scenario if this ever moved to a real noisy sensor instead of simulated GPS.
