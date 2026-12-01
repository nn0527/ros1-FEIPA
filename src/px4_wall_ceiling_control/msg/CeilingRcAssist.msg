# Feedback for an actually published ceiling candidate; never a flight command.
# 输出 mux 在发布吸顶飞行设定值后回传遥控修正反馈，供吸顶运动控制使用。
# 默认话题：/attachment/ceiling_rc_assist。
std_msgs/Header header
# 对应候选的生成时间、动作标识、控制序号和阶段，用于匹配这一帧。
time candidate_stamp
string maneuver_id
uint64 control_sequence
uint8 control_phase
# 遥控输入是否有效，以及拨杆是否处于活动状态。
bool input_valid
bool stick_active
# Body roll/pitch trim before the final combined attitude envelope, radians.
# 最终姿态限幅前的机体滚转和俯仰修正量，单位 rad。
float32 roll_trim_rad
float32 pitch_trim_rad
