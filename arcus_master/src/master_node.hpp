#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "arcus_msgs/msg/error_code.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include <algorithm>
#include <array>
#include <string>
#include <vector>

class MasterNode : public rclcpp::Node
{
    static constexpr std::size_t SOURCE_COUNT = 10U;

  public:
    MasterNode();

  private:
    struct DriveSource
    {
        std::string name;
        uint16_t id;
        int priority;
        ackermann_msgs::msg::AckermannDriveStamped command;
        rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr subscriber;
    };

    void addDriveSource(const std::string& name, uint16_t id);
    void mainLoop();
    void refreshOnlineStatus();
    void publishErrorCodes();
    void errorCodeCallback(const arcus_msgs::msg::ErrorCode::SharedPtr msg);
    void deadmanCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void tryPublishDriveCommand();
    void initParamCallbackHandle();

    const DriveSource* selectDriveSource() const;
    bool isReady(const DriveSource& source) const;
    static bool hasCommand(const ackermann_msgs::msg::AckermannDriveStamped& cmd);

    std::vector<DriveSource> _driveSources;

    std::array<uint32_t, SOURCE_COUNT> _errorCodeLatch{};
    std::array<uint32_t, SOURCE_COUNT> _lastPublishedErrorCode{};
    std::array<uint64_t, SOURCE_COUNT> _lastHeartbeatNs{};
    std::array<bool, SOURCE_COUNT> _nodeOnline{};
    bool _lastPublishedNoErrors = false;
    bool _deadmanActive = false;
    bool _deadmanRequired = true;
    uint64_t _heartbeatTimeoutNs = 300000000ULL;

    rclcpp::TimerBase::SharedPtr _mainLoopTimer;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _drivePublisher;
    rclcpp::Publisher<arcus_msgs::msg::ErrorCode>::SharedPtr _errorPublisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _masterHeartbeatPublisher;
    rclcpp::Subscription<arcus_msgs::msg::ErrorCode>::SharedPtr _errorSubscriber;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr _deadmanSubscriber;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr _paramCallbackHandle;
};
