# Order verification

These records use direct tray-to-next-pickup transfers, with one return home
after each complete order.

Run each scenario in a fresh cell. The verifier sends a real ROS order, looks
for a MoveIt attached collision body at shelf retreat, and measures physical
carton positions in Gazebo during lift and after release. Only the verifier
reads these poses and changes stock for test setup.

| File | Scenario |
|---|---|
| [nominal.json](nominal.json) | Cereal, tea, then juice. Includes suction rejection while distant and paused, unknown and duplicate products, missing stock, a concurrent order, and replay. The demo shows the successful order from this run. |
| [shifted.json](shifted.json) | Tea moved on the lower shelf, then an order for tea, juice, and cereal. Includes concurrent order and replay checks. |
| [split.json](split.json) | A single juice order followed by a two-carton order on the same tray. Includes rejection of a previously placed product. |
| [runtime.json](runtime.json) | Runtime versions on the laptop. |

The current runs placed all nine cartons successfully. Each order had one
return-home phase after its final placement; the split scenario contains two
separate orders.

| Scenario | Simulated duration (s) | Maximum placement error (mm) |
|---|---:|---:|
| Nominal | 73.388 | 1.886 |
| Shifted | 77.907 | 1.891 |
| Split, both orders | 81.058 | 1.885 |

Times run from acceptance through completion, including the final return. They
are measurements of these runs; OMPL paths and simulation load can vary.

The expected center error limit is 20 mm in 3D and 5 mm in height. The
verifier checks the final upright, axis-aligned rotation within 0.09 rad
and measures less than 2 mm drift between two Gazebo samples. It computes
the expected positions from tray geometry, slots and carton heights.
The order node records expected tray occupancy from its placement commands.
