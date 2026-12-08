; foamcut: wing_L_tunnel_front_slot -- wing half front wire tunnel (8 mm): ESC power, ESC signal, tilt servo, airspeed
; FOAMCUT_META {"name":"wing_L_tunnel_front_slot","za":754.0,"zb":50.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=754, plane b (tip) at z=50 from left tower
; block: X 116.0..360.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: front wire tunnel (8 mm): ESC power, ESC signal, tilt servo, airspeed: slot 8.6 mm wide at x=44 for a 8 mm tube/pin, axis z=2.00 (same as CAD), needed |y|=46-432
; panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position
; a straight wire cannot stop a slot: depth line tilted (0.30 mm deeper at |y|=46, tube-top at |y|=432); outboard it runs out through the lower surface
; pull a draw string through, then cap the slot with a foam strip before skinning; it carries the nacelle harness to y = 270 and the airspeed cable to y = 430 on the starboard panel; min foam left above the slot 1.04 mm
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 Z0 A72.741 F600
G1 X164.88 Y72.741 Z164.88 A72.741 F600
G1 X164.88 Y48.607 Z164.88 A53.341 F600
M3 S30
G4 P3.00
G93
G1 X164.88 Y34.316 Z164.88 A33.49 F13.7129
G4 P0.50
G1 X172.48 Y34.316 Z172.48 A33.49 F32.8947
G4 P0.50
G1 X172.48 Y48.607 Z172.48 A53.341 F13.7129
G94
M5
G1 X172.48 Y72.741 Z172.48 A72.741 F600
G1 X0 Y72.741 Z0 A72.741 F600
G1 X0 Y0 Z0 A0 F600
M2
