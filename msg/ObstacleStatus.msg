# Status rintangan terdekat dari /scan (dipublish oleh safety_monitor)
Header header
float32 min_distance   # jarak rintangan terdekat [m]
float32 angle          # sudut rintangan terdekat relatif ke depan robot [rad], CCW positif
bool    is_danger      # true jika min_distance < ambang bahaya
