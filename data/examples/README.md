# Example car

`mx5_nd2.json` is a Mazda MX-5 ND2 (2.0 litre) put together in the first project (the MX-5 simulator this program grew
from) with the little published data that could be found, and many values estimated. It is not a measured car: it is
there so that anyone looking at the page has a sensible car to try it with.

Only three things have a known origin: the torque curve (a published dyno run), the tyre coefficients (calibrated to
the results of the first project) and the shift time (the program default). The lateral load transfer share was
estimated for this program. "First project" marks the rest.

| Datum | Value | Origin |
| --- | --- | --- |
| Mass | 1138 kg | First project |
| Front weight fraction | 0.53 | First project |
| Centre of gravity height | 0.46 m | First project |
| Wheelbase | 2.309 m | First project |
| Track, front / rear | 1.496 / 1.506 m | First project |
| Drive | RWD | The car. |
| Front brake force share | 0.75 | First project |
| Front lateral load transfer share (LLTD) | 0.58 | Estimated for this program (the reference car of the tests leaves it empty, so it follows the weight distribution) |
| Torque curve | 2733-7221 rpm, at the wheels | Grassroots Motorsports, Dynojet chassis dyno test (Z Car Garage), run in 5th gear (RunFile_003), digitised by hand with WebPlotDigitizer and converted from ft-lb to N·m. One run on one dyno. Details in the comment lines of `tests/data/mx5_nd2_torque_curve.csv`. |
| Torque curve measured at | wheel_inertial | Follows from the dyno type above. |
| Gear ratios | 5.087, 2.991, 2.035, 1.594, 1.286, 1.000 | First project |
| Final drive | 2.866 | First project |
| Drivetrain efficiency | 0.93 | First project (also the program default). With a curve measured at the wheels it only scales the engine inertia term. |
| Engine inertia | 0.17 kg·m² | First project |
| Wheels inertia (all four) | 3.0 kg·m² | First project (also the program default) |
| Shift time | 0.5 s | Program default (the first project used 0.35 s). |
| Wheel radius | 0.308 m | First project |
| Rolling resistance coefficient | 0.012 | First project |
| Tyres, longitudinal: mu_x0 / c_x | 1.346 / 0.08 per kN | Calibrated, not measured: chosen so the car keeps the reference results of the first project (70-0 mph in 48.77 m, 0.89 g on a 300 ft skidpad) while showing the effect of load transfer. At the static load this gives a friction of about 1.11 (front) and 1.14 (rear). Checked by `tests/test_example_car.py`. |
| Tyres, lateral: mu_y0 / c_y | 1.292 / 0.10 per kN | Calibrated in the same way. About 1.00 (front) and 1.03 (rear) at the static load. |
| Drag coefficient | 0.38 | First project |
| Lift coefficient | 0 | No aerodynamic load assumed. |
| Frontal area | 1.79 m² | First project |
| Aerodynamic balance | empty | Follows the weight distribution (no aerodynamic load anyway). |

The circuit `data/circuits/example_circuit.csv` is invented: it is not a real track.
