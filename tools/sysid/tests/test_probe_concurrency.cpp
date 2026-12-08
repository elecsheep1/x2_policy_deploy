// LOCAL MOCK ONLY. This harness intentionally blocks the control executor.
#define main x2_sysid_original_probe_main
#include "../src/joint_probe.cpp"
#undef main

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int code=1;
    try {
        auto node=std::make_shared<Probe>();
        rclcpp::TimerBase::SharedPtr blocker;
        blocker=node->create_wall_timer(std::chrono::seconds(1), [&]{
            blocker->cancel();
            std::this_thread::sleep_for(std::chrono::milliseconds(350));
        });
        rclcpp::spin(node);
        code=node->failed()?2:0;
    } catch (const std::exception& error) {
        std::cerr<<error.what()<<"\n";
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return code;
}
