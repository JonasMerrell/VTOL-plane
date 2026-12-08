; foamcut: fuselage_ring_10_lid -- fuselage ring 10: avionics hatch split at z = 6
; FOAMCUT_META {"name":"fuselage_ring_10_lid","za":507.0,"zb":507.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":true,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=507, plane b (tip) at z=507 from left tower
; block: X 40.0..157.6  Y 49.5..166.1  Z 507.0..557.0 (mm, Z from left tower)  = 118 x 117 x 50
; leave the cut ring in its offcut and run this straight pass; the part above the line is the lid
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y176.089 Z0 A176.089 F600
G1 X35 Y176.089 Z35 A176.089 F600
G1 X35 Y137.568 Z35 A137.568 F600
M3 S30
G4 P3.00
G93
G1 X40 Y137.568 Z40 A137.568 F50
G1 X157.598 Y137.568 Z157.598 A137.568 F2.12589
G1 X162.598 Y137.568 Z162.598 A137.568 F50
G94
M5
G1 X162.598 Y176.089 Z162.598 A176.089 F600
G1 X0 Y176.089 Z0 A176.089 F600
G1 X0 Y0 Z0 A0 F600
M2
