FSAE Steering and Ackermann Analysis
====================================

Key Findings
------------
Target Ackermann (Tight Hairpin limit peaks at 1.410G around 55% Ackermann with a 7.5% spread across the sweep, and induced drag stays near its minimum across 50-85% Ackermann.
Under the current inputs, the outer rear tire exceeds the .tir file's FZMAX (1110N) bound above 1.10G (clamped under MFeval usemode 111). Combined with 46/54 weight split and the given LLTD, this makes skidpad and fast sweeper rear limited, which is why front Ackermann has < 0.15% effect on their peak G and why fixed steer sweeps at 14-18m/s hit an oversteer stability limit below the peak tire G.

Assumptions
-----------
Mass -> 280kg
Wheelbase -> 1.525m
Front Track -> 1.227m
Rear Track -> 1.270m
LLTD -> 44.93%

CG Height -> 0.28m
Static camber -> -1.5 deg front / -1.0 deg rear
Roll camber -> 1.2 deg/G front / 1.0 deg/G rear
Static toe -> 0.0 deg front and rear


Further points to note
----------------------
The hardpoints file states: The rear sprung points are not accurate to what they will be on the chassis.
Furthermore, the new hardpoints do not have coordinates for all tie inner and outer hardpoints, so these were imported from the old hardpoints file and marked as 'old' in the hardpoints dictionary.

Hardpoints are not used in the current analysis code because of this. I've written two methods (solve_from_rack, required_rack_for_corner) that should work with the hardpoints once they are finalized.