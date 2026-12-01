# 测距管理节点发布的顶部和前向测距健康状态，供决策和诊断使用。
# 默认话题：/sensor/health。距离读数通过各自的 sensor_msgs/Range 话题传输。
std_msgs/Header header

# 顶部和前向测距当前是否有效。
bool ceiling_valid
bool front_valid

# Age of the last valid sample as measured at this node. Infinity means that
# no valid sample has been received since startup.
# 两路最近有效样本距今的时间，单位 s。收到首个有效样本前为无穷大。
float32 ceiling_age_s
float32 front_age_s

# Monotonic counters allow consumers and tests to distinguish real samples
# from repeated status publications.
# 有效样本序号和无效样本计数，用来区分新采样与重复发布的状态。
uint32 ceiling_sequence
uint32 front_sequence
uint32 ceiling_invalid_count
uint32 front_invalid_count

# 0=valid; positive=L1 device error (e.g. 255); negative=local input error.
# -1 timeout, -2 no data, -3 nonfinite, -4 out of range, -5 parse,
# -6 configuration, -7 driver dependency, -8 serial, -9 diagnostic format.
# 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。
int32 ceiling_error_code
int32 front_error_code
string ceiling_error_type
string front_error_type
string ceiling_error_reason
string front_error_reason
