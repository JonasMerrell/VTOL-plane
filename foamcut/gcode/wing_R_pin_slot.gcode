; foamcut: wing_R_pin_slot -- wing half locating-pin slot
; FOAMCUT_META {"name":"wing_R_pin_slot","za":50.0,"zb":754.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=50, plane b (tip) at z=754 from left tower
; block: X 116.0..360.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: locating-pin slot: slot 4.6 mm wide at x=165 for a 4 mm tube/pin, axis z=0.62 (same as CAD), needed |y|=46-130
; panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position
; a straight wire cannot stop a slot: depth line tilted (2.55 mm deeper at |y|=46, tube-top at |y|=130); outboard it runs out through the lower surface at |y|~332.6
; glue the 4 mm pin in with filled epoxy and cap the slot with a foam/balsa strip; min foam left above the slot 1.03 mm
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 Z0 A72.741 F600
G1 X287.88 Y72.741 Z287.88 A72.741 F600
G1 X287.88 Y49.625 Z287.88 A68.121 F600
M3 S30
G4 P3.00
G93
G1 X287.88 Y33.343 Z287.88 A65.643 F15.9915
G4 P0.50
G1 X291.48 Y33.343 Z291.48 A65.643 F69.4444
G4 P0.50
G1 X291.48 Y49.625 Z291.48 A68.121 F15.9915
G94
M5
G1 X291.48 Y72.741 Z291.48 A72.741 F600
G1 X0 Y72.741 Z0 A72.741 F600
G1 X0 Y0 Z0 A0 F600
M2
