Node v22.23.5, full run, dt=1/60, 8 velocity + 3 position iterations

All times are milliseconds per physics step (mean unless noted).

| scenario               |     N |  mean  |  worst |  broad | narrow |  solve |  integ |  pairs | cntcts | awake | step/s |
|------------------------|-------|--------|--------|--------|--------|--------|--------|--------|--------|-------|--------|
| pile, all awake        |   500 |   1.06 |   2.40 |   0.07 |   0.43 |   0.46 |   0.10 |   1107 |   1126 |   500 |    946 |
| pile, settled (sleep on) |   500 |   0.03 |   0.05 |   0.01 |   0.01 |   0.00 |   0.01 |      0 |      0 |     0 |  35737 |
| pile, all awake        |  1000 |   3.19 |   6.22 |   0.17 |   1.01 |   1.74 |   0.26 |   2283 |   2335 |  1000 |    313 |
| pile, settled (sleep on) |  1000 |   0.15 |   0.73 |   0.10 |   0.03 |   0.00 |   0.02 |      0 |      0 |     0 |   6557 |
| pile, all awake        |  2000 |   6.82 |  13.04 |   0.40 |   1.85 |   4.16 |   0.37 |   4535 |   4627 |  2000 |    147 |
| pile, settled (sleep on) |  2000 |   8.50 |  10.49 |   0.48 |   2.43 |   4.60 |   0.95 |   4779 |   4950 |  2000 |    118 |
| pile, all awake        |  4000 |  15.26 |  23.98 |   0.94 |   4.07 |   8.97 |   1.21 |   9010 |   9328 |  4000 |     66 |
| pile, settled (sleep on) |  4000 |  19.46 |  29.36 |   1.04 |   4.76 |  11.54 |   2.06 |   9962 |  10548 |  3999 |     51 |
| 25 ropes (1000 joints) |  1001 |   0.61 |   2.57 |   0.05 |   0.05 |   0.35 |   0.15 |    178 |    143 |  1000 |   1653 |

Broadphase at N=2003: 4772 candidate pairs vs 2,005,003 brute-force pairs (0.238%), 4891 contact points.
