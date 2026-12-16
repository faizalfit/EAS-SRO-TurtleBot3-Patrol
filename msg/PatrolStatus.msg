# Status misi patroli (dipublish oleh mission_manager ke /patrol_status)
Header header
string  mission_state   # IDLE, RUNNING, DONE, ABORTED
int32   index           # nomor titik yang sedang/baru diproses (1..total), 0 jika belum ada
int32   total           # jumlah seluruh titik (termasuk kembali ke titik awal)
string  point_name      # nama titik, mis. "P1" atau "HOME"
string  room            # nama ruangan titik tersebut
string  goal_state      # ACTIVE, REACHED, FAILED, TIMEOUT
geometry_msgs/Pose2D target   # koordinat titik (x, y, theta) di frame map
