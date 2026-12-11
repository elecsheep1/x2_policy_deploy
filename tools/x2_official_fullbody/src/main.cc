#include "x2_rl_deploy_controller/motion_control_node.h"
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<MotionControlNode>());}catch(const std::exception&e){fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 2;}rclcpp::shutdown();}
