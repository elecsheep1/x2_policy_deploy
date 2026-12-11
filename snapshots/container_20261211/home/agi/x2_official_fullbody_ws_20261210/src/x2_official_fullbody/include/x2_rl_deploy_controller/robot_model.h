#pragma once
#include <map>
#include <string>
#include <vector>
enum class JointArea { HEAD, ARM, WAIST, LEG };
struct JointInfo {std::string name;double lower_limit, upper_limit,kp,kd;};
inline std::map<JointArea,std::vector<JointInfo>> robot_model={
{JointArea::ARM, {
{"left_shoulder_pitch_joint",-3.080506,2.033309,0.,0.},
{"left_shoulder_roll_joint",-0.061087,3.045600,0.,0.},
{"left_shoulder_yaw_joint",-2.556907,2.556907,0.,0.},
{"left_elbow_joint",-2.356194,0.000000,0.,0.},
{"left_wrist_yaw_joint",-2.556907,2.556907,0.,0.},
{"left_wrist_pitch_joint",-0.523599,0.523599,0.,0.},
{"left_wrist_roll_joint",-1.509710,0.724312,0.,0.},
{"right_shoulder_pitch_joint",-3.080506,2.033309,0.,0.},
{"right_shoulder_roll_joint",-3.045600,0.061087,0.,0.},
{"right_shoulder_yaw_joint",-2.556907,2.556907,0.,0.},
{"right_elbow_joint",-2.356194,0.000000,0.,0.},
{"right_wrist_yaw_joint",-2.556907,2.556907,0.,0.},
{"right_wrist_pitch_joint",-0.523599,0.523599,0.,0.},
{"right_wrist_roll_joint",-0.724312,1.509710,0.,0.},
}},
{JointArea::LEG, {
{"left_hip_pitch_joint",-2.705260,2.556907,0.,0.},
{"left_hip_roll_joint",-0.235619,2.905973,0.,0.},
{"left_hip_yaw_joint",-1.858775925,3.604104925,0.,0.},
{"left_knee_joint",0.000000,2.408554,0.,0.},
{"left_ankle_pitch_joint",-0.802851,0.453786,0.,0.},
{"left_ankle_roll_joint",-0.2967059728,0.2967059728,0.,0.},
{"right_hip_pitch_joint",-2.705260,2.556907,0.,0.},
{"right_hip_roll_joint",-2.905973,0.235619,0.,0.},
{"right_hip_yaw_joint",-3.604104925,1.858775925,0.,0.},
{"right_knee_joint",0.000000,2.408554,0.,0.},
{"right_ankle_pitch_joint",-0.802851,0.453786,0.,0.},
{"right_ankle_roll_joint",-0.2967059728,0.2967059728,0.,0.},
}},
{JointArea::HEAD, {
{"head_yaw_joint",-0.488692,0.488692,0.,0.},
{"head_pitch_joint",-0.401425,0.488692,0.,0.},
}},
{JointArea::WAIST, {
{"waist_yaw_joint",-3.429572,2.120575,0.,0.},
{"waist_pitch_joint",-0.314159,0.314159,0.,0.},
{"waist_roll_joint",-0.488692,0.488692,0.,0.},
}},
};
