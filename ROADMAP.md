# Roadmap

## Pending (decided, not done)
- Speed during a gear shift: the car decelerates (drag) instead of keeping a constant speed; the shifting distance is
  then longer, and there is a minimum distance below which shifting is worse than staying at the cut.
- A free gear change while holding the cornering speed (a plateau of the speed limit inside a rise): today the same
  gear continues.

## Ideas (parked)
- Circuit data quality check: measure the curvature noise when a circuit is loaded and warn (or suggest smoothing).
  Noisy centre lines can cost several per cent of lap time without any visible sign.
- Pacejka tyre model, imported from a tyre file (format to be studied; the user supplies their own coefficients).
- Limiter map: which factor limits the car at each point of the lap (power, grip, drag, braking, corner).
- Balance versus speed (which axle saturates first, depending on aerodynamic balance).
- Ideal braking curve (optimal brake bias against the real one).
- "Improvement budget": how much mass to remove / power to add to gain one second on this circuit.
- Guidance on which input data deserve a more careful measurement (from the sensitivity ranking).
- Export of pages as images or reports, and of chart data as tables.
- Optimiser (e.g. final drive or brake bias that minimises lap time).
- Force-versus-slip chart (needs a Pacejka tyre).
- User-configurable "what if" parameters and percentages (the page already has the place for the size).
- Several cars open at once, drawn in different colours.

## Much later
- Upload telemetry or a real lap to overlay on the simulated one; mobile app to record it.
- Differential model.

## Done
- Gear selection in the lap (v2): the lap works by acceleration segments. Where the speed limit rises the car starts
  in the gear that accelerates best, or in one of the next two, and upshifts (constant speed during the shift) at the
  rev limit or earlier, as soon as the next gear accelerates more (the crossing of the acceleration curves, as in the
  straight-line run). The start gear and shift rule with the least time at the end of the segment are kept. Braking
  and holding the cornering speed have no gear (grey in the charts).
- Shift point at the crossing of the acceleration curves. It only matters for cars with a falling torque curve (the
  example car shifts at the rev limit either way). Moving the point away from the crossing changes the lap time by
  less than 0.01 s with a 0.5 s shift, so a better rule is not needed.
- A note for the user on the hypotheses (quasi-steady-state, perfect driver, how a shift is simulated), on the start
  page.
- Ways of driving an acceleration segment compared where they all have the same speed (the limit of a corner they all
  reach), by time only: no estimate of the time to catch up.
- Curvature smoothing: by default twice the distance between the points of the file (at least 6 m), and a slider on
  the circuit page to change it. The circuit page draws the map large, with marks every kilometre, and beside it the
  curvature (from the points and smoothed), height and bank along the lap, linked to the map by the cursor.

## Discarded
- Single-screen layout, full g-g-v map, side-by-side two-car comparison, built-in competition circuits.
- Friction ellipse chart of each axle: the g-g diagrams show the same coupling for the whole car, against speed.
- A smoothing window of exactly `smooth_m` metres (with weights): the window stays an odd number of points. On the
  example circuit (10 m, 5 points with points every 2 m) each extra metre of window near 10 m takes about 0.016 s off
  the lap, more than the error of the 2 m spacing (about 0.02 s against the converged value).
