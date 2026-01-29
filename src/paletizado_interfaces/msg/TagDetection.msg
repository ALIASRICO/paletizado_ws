# Detección individual de un AprilTag
int32 id

# Centro en pixeles
float64 center_u
float64 center_v

# 3D del centro en frame camara (metros)
float64 x
float64 y
float64 z

# Esquinas en pixeles (orden: TL, TR, BR, BL)
float64[4] corners_u
float64[4] corners_v
