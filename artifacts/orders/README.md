# Order verification

Run each scenario in a fresh cell. The verifier sends a real ROS order, looks
for a MoveIt attached collision body at shelf retreat, and measures physical
carton positions in Gazebo during lift and after release. Only the verifier
reads these poses and changes stock for test setup.

| File | Scenario |
|---|---|
| [nominal.json](nominal.json) | Cereal, tea, then juice. Includes rejection of a distant seal, unknown and duplicate products, missing stock, a concurrent order, and replay. The demo shows the successful order from this run. |
| [shifted.json](shifted.json) | Tea moved on the lower shelf, then an order for tea, juice, and cereal. Includes concurrent order and replay checks. |
| [runtime.json](runtime.json) | Runtime versions on the laptop. |

The expected center error limit is 20 mm in 3D and 5 mm in height. The
verifier checks the final upright, axis-aligned rotation within 0.09 rad
and measures less than 2 mm drift between two Gazebo samples. The values
in the records are actual measured errors. The order node records expected
tray occupancy from its placement commands.
