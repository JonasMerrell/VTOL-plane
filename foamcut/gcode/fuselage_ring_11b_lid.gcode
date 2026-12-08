; foamcut: fuselage_ring_11b_lid -- fuselage ring 11b: avionics hatch split at z = 6
; FOAMCUT_META {"name":"fuselage_ring_11b_lid","za":519.5,"zb":519.5,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":true,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=519.5, plane b (tip) at z=519.5 from left tower
; block: X 40.0..152.1  Y 10.0..114.2  Z 519.5..544.5 (mm, Z from left tower)  = 112 x 104 x 25
; leave the cut ring in its offcut and run this straight pass; the part above the line is the lid
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y124.202 Z0 A124.202 F600
G1 X35 Y124.202 Z35 A124.202 F600
G1 X35 Y89.148 Z35 A89.148 F600
M3 S30
G4 P3.00
G93
G1 X40 Y89.148 Z40 A89.148 F50
G1 X152.107 Y89.148 Z152.107 A89.148 F2.23001
G1 X157.107 Y89.148 Z157.107 A89.148 F50
G94
M5
G1 X157.107 Y124.202 Z157.107 A124.202 F600
G1 X0 Y124.202 Z0 A124.202 F600
G1 X0 Y0 Z0 A0 F600
M2
