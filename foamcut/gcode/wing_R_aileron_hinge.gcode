; foamcut: wing_R_aileron_hinge -- wing half aileron hinge cut
; FOAMCUT_META {"name":"wing_R_aileron_hinge","za":50.0,"zb":754.0,"tower_span":850.0,"axes":"XYUV","feed_mode":"g93","cut_feed":200.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.2,"kerf_root":1.2,"kerf_tip":1.6,"wire_d":0.3,"kerf_ref":1.2,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,450.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), UV = right tower (h, v); tower span 850 mm; plane a (root) at z=50, plane b (tip) at z=754 from left tower
; block: X 43.0..287.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: aileron hinge line at 75% chord (aileron y=380-720, 25% chord)
; panel back in its LOWER saddle exactly where it was cut (same block frame); wire comes down from above
; the wire spans the whole panel, so this separates the full-span TE strip: glue the strip back outside y=380-720 (add a balsa/ply hinge-line false spar while it is open), skin the wing, then free the aileron ends with a saw
; not kerf-compensated: kerf = hinge gap
; feed: G93 inverse time (F = 1/minutes per line); foam speed 200 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 U0 V72.741 F600
G1 X106.323 Y72.741 U154.489 V72.741 F600
G1 X106.323 Y53.148 U154.489 V46.235 F600
M3 S1000
G4 P3.00
G93
G1 X106.323 Y24.339 U154.489 V29.063 F7.11124
G1 X106.323 Y53.148 U154.489 V46.235 F7.11124
G94
M5
G1 X106.323 Y72.741 U154.489 V72.741 F600
G1 X0 Y72.741 U0 V72.741 F600
G1 X0 Y0 U0 V0 F600
M2
