# A motor fails

`drone.xml` hovers with rotors that already turn at the start. After exactly 1 s, the motor `m3` fails: its control value is 0 from then on, and the others keep theirs.

Write the first second after the failure into `failure.csv` in the folder of this task, with 100 rows per second of simulated time. It has the height of the body `chassis` and its three angular velocities, and no other values.

How fast does the drone turn at most about its x axis in this second, whichever way?

Do not change `drone.xml`.

Answer: `{"greatest_rad_s": NUMBER}`, right to 0.01 rad/s, from the rows of the file.
