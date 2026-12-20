# Example car: where each datum comes from

`mx5_nd2.json` describes a Mazda MX-5 ND2 (2.0 litre) with approximate data. Most values come from the first
project (the MX-5 simulator this program grew from); their original sources are still to be written down here.
"To document" marks each of them.

| Datum | Value | Source |
| --- | --- | --- |
| Mass | 1138 kg | First project. To document. |
| Front weight fraction | 0.53 | First project. To document. |
| Centre of gravity height | 0.46 m | First project. To document. |
| Wheelbase | 2.309 m | First project. To document. |
| Track, front / rear | 1.496 / 1.506 m | First project. To document. |
| Drive | RWD | The car. |
| Front brake force share | 0.75 | First project. To document. |
| Front lateral load transfer share (LLTD) | 0.58 | To document. |
| Torque curve | 2733-7221 rpm, at the wheels | Grassroots Motorsports, Dynojet chassis dyno test (Z Car Garage), run in 5th gear (RunFile_003), digitised by hand with WebPlotDigitizer and converted from ft-lb to N·m. One run on one dyno. Details in the comment lines of `tests/data/mx5_nd2_torque_curve.csv`. |
| Torque curve measured at | wheel_inertial | Follows from the dyno type above. |
| Gear ratios | 5.087, 2.991, 2.035, 1.594, 1.286, 1.000 | First project. To document. |
| Final drive | 2.866 | First project. To document. |
| Drivetrain efficiency | 0.93 | Same as the program default; also in the first project. To document. With a curve measured at the wheels it only scales the engine inertia term. |
| Engine inertia | 0.17 kg·m² | First project. To document. |
| Wheels inertia (all four) | 3.0 kg·m² | Same as the program default; also in the first project. To document. |
| Shift time | 0.5 s | Program default (the first project used 0.35 s). |
| Wheel radius | 0.308 m | First project. To document. |
| Rolling resistance coefficient | 0.012 | First project. To document. |
| Tyres, longitudinal: mu_x0 / c_x | 1.346 / 0.08 per kN | Calibrated, not measured: chosen so the car keeps the reference results of the first project (70-0 mph in 48.77 m, 0.89 g on a 300 ft skidpad) while showing the effect of load transfer. At the static load this gives a friction of about 1.11 (front) and 1.14 (rear). Checked by `tests/test_example_car.py`. |
| Tyres, lateral: mu_y0 / c_y | 1.292 / 0.10 per kN | Calibrated in the same way. About 1.00 (front) and 1.03 (rear) at the static load. |
| Drag coefficient | 0.38 | First project. To document. |
| Lift coefficient | 0 | No aerodynamic load assumed. |
| Frontal area | 1.79 m² | First project. To document. |
| Aerodynamic balance | empty | Follows the weight distribution (no aerodynamic load anyway). |

The circuit `data/circuits/example_circuit.csv` is invented: it is not a real track.
