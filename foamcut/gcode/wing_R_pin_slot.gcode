; foamcut: wing_R_pin_slot -- wing half locating-pin slot
; FOAMCUT_META {"name":"wing_R_pin_slot","za":50.0,"zb":754.0,"tower_span":850.0,"axes":"XYUV","feed_mode":"g93","cut_feed":200.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.2,"kerf_root":1.2,"kerf_tip":1.6,"wire_d":0.3,"kerf_ref":1.2,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,450.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), UV = right tower (h, v); tower span 850 mm; plane a (root) at z=50, plane b (tip) at z=754 from left tower
; block: X 43.0..287.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: locating-pin slot: slot 4.6 mm wide at x=165 for a 4 mm tube/pin, axis z=0.62 (same as CAD), needed |y|=46-130
; panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position
; a straight wire cannot stop a slot: depth line tilted (2.55 mm deeper at |y|=46, tube-top at |y|=130); outboard it runs out through the lower surface at |y|~332.6
; glue the 4 mm pin in with filled epoxy and cap the slot with a foam/balsa strip; min foam left above the slot 1.03 mm
; feed: G93 inverse time (F = 1/minutes per line); foam speed 200 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 U0 V72.741 F600
G1 X214.98 Y72.741 U214.98 V72.741 F600
G1 X214.98 Y49.625 U214.98 V64.401 F600
M3 S1000
G4 P3.00
G93
G1 X214.98 Y33.443 U214.98 V59.246 F12.8755
G4 P0.50
G1 X218.38 Y33.443 U218.38 V59.246 F58.8235
G4 P0.50
G1 X218.38 Y49.625 U218.38 V64.401 F12.8755
G94
M5
G1 X218.38 Y72.741 U218.38 V72.741 F600
G1 X0 Y72.741 U0 V72.741 F600
G1 X0 Y0 U0 V0 F600
M2
