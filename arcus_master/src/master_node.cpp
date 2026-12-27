#include "master_node.hpp"

using arcus_msgs::msg::ErrorCode;

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MasterNode>());
    rclcpp::shutdown();
    return 0;
}

MasterNode::MasterNode():
    Node("master_node")
{
    _errorCodeLatch.fill(ErrorCode::OK);
    _lastPublishedErrorCode.fill(ErrorCode::OK);

    // Lowest priority value wins; set per source in config/master_node.yaml.
    addDriveSource("controller", ErrorCode::CONTROLLER);
    addDriveSource("pure_pursuit", ErrorCode::PURE_PURSUIT);

    const auto driveTopic = this->declare_parameter<std::string>("drive_topic", "/drive");
    const auto deadmanTopic = this->declare_parameter<std::string>("deadman_topic", "/deadman_active");
    const auto nodeErrorTopic = this->declare_parameter<std::string>("node_error_topic", "/node_error_code");
    const auto masterErrorTopic = this->declare_parameter<std::string>("master_error_topic", "/master_error_code");
    const auto heartbeatTopic = this->declare_parameter<std::string>("master_heartbeat_topic", "/master_heartbeat");
    _deadmanRequired = this->declare_parameter<bool>("deadman_required", true);
    if (!_deadmanRequired)
    {
        RCLCPP_WARN(this->get_logger(), "Deadman disabled: drive commands are forwarded without the deadman held");
    }
    const auto heartbeatTimeoutMs = this->declare_parameter<int>("heartbeat_timeout_ms", 300);
    _heartbeatTimeoutNs = static_cast<uint64_t>(std::max<int64_t>(heartbeatTimeoutMs, 0)) * 1000000ULL;

    _drivePublisher = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(driveTopic, 10);
    _errorPublisher = this->create_publisher<ErrorCode>(masterErrorTopic, 10);
    _masterHeartbeatPublisher = this->create_publisher<std_msgs::msg::Bool>(heartbeatTopic, 10);

    _errorSubscriber
        = this->create_subscription<ErrorCode>(nodeErrorTopic,
                                               10,
                                               std::bind(&MasterNode::errorCodeCallback, this, std::placeholders::_1));
    _deadmanSubscriber
        = this->create_subscription<std_msgs::msg::Bool>(deadmanTopic,
                                                         10,
                                                         std::bind(&MasterNode::deadmanCallback, this, std::placeholders::_1));

    _mainLoopTimer = this->create_wall_timer(std::chrono::milliseconds(20), std::bind(&MasterNode::mainLoop, this));

    this->initParamCallbackHandle();
}

void MasterNode::addDriveSource(const std::string& name, uint16_t id)
{
    const std::size_t index = _driveSources.size();
    DriveSource source;
    source.name = name;
    source.id = id;
    source.priority = this->declare_parameter<int>(name + ".priority", static_cast<int>(index));
    const auto topic = this->declare_parameter<std::string>(name + ".drive_topic", "/" + name + "/drive");
    source.subscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        topic,
        10,
        [this, index](const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
        {
            _driveSources[index].command = *msg;
            this->tryPublishDriveCommand();
        });
    _driveSources.push_back(std::move(source));
}

void MasterNode::errorCodeCallback(const ErrorCode::SharedPtr msg)
{
    if (msg->source >= SOURCE_COUNT)
    {
        RCLCPP_ERROR(this->get_logger(), "Received error code from invalid source: %d", msg->source);
        return;
    }

    _lastHeartbeatNs[msg->source] = static_cast<uint64_t>(this->now().nanoseconds());
    _nodeOnline[msg->source] = msg->error_code != ErrorCode::OFFLINE;
    _errorCodeLatch[msg->source] = msg->error_code;

    this->tryPublishDriveCommand();
}

void MasterNode::deadmanCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    _deadmanActive = msg->data;
}

bool MasterNode::hasCommand(const ackermann_msgs::msg::AckermannDriveStamped& cmd)
{
    return cmd.drive.speed != 0.0 || cmd.drive.steering_angle != 0.0;
}

bool MasterNode::isReady(const DriveSource& source) const
{
    return _nodeOnline[source.id] && hasCommand(source.command);
}

const MasterNode::DriveSource* MasterNode::selectDriveSource() const
{
    if (_deadmanRequired && !_deadmanActive)
    {
        return nullptr;
    }

    const DriveSource* best = nullptr;
    for (const auto& source : _driveSources)
    {
        if (isReady(source) && (best == nullptr || source.priority < best->priority))
        {
            best = &source;
        }
    }
    return best;
}

void MasterNode::tryPublishDriveCommand()
{
    const DriveSource* source = this->selectDriveSource();
    _drivePublisher->publish(source != nullptr ? source->command : ackermann_msgs::msg::AckermannDriveStamped());
}

void MasterNode::refreshOnlineStatus()
{
    const uint64_t now_ns = static_cast<uint64_t>(this->now().nanoseconds());
    for (std::size_t i = 0; i < _nodeOnline.size(); ++i)
    {
        if ((now_ns - _lastHeartbeatNs[i]) > _heartbeatTimeoutNs)
        {
            _nodeOnline[i] = false;
        }
    }
}

void MasterNode::publishErrorCodes()
{
    bool noErrors = true;

    for (std::size_t i = 0; i < _errorCodeLatch.size(); ++i)
    {
        const uint32_t latched = _errorCodeLatch[i];
        if (latched == ErrorCode::OK)
        {
            _lastPublishedErrorCode[i] = ErrorCode::OK;
            continue;
        }

        noErrors = false;
        if (_lastPublishedErrorCode[i] != latched)
        {
            ErrorCode msg;
            msg.source = i;
            msg.header.stamp = this->now();
            msg.error_code = latched;
            _errorPublisher->publish(msg);
            _lastPublishedErrorCode[i] = latched;
        }
    }

    if (noErrors && !_lastPublishedNoErrors)
    {
        ErrorCode msg;
        msg.source = ErrorCode::MASTER;
        msg.header.stamp = this->now();
        msg.error_code = ErrorCode::OK;
        _errorPublisher->publish(msg);
    }
    _lastPublishedNoErrors = noErrors;
}

void MasterNode::mainLoop()
{
    this->refreshOnlineStatus();

    if (this->selectDriveSource() == nullptr)
    {
        this->tryPublishDriveCommand();
    }

    this->publishErrorCodes();
    _masterHeartbeatPublisher->publish(std_msgs::msg::Bool().set__data(true));
}

void MasterNode::initParamCallbackHandle()
{
    _paramCallbackHandle = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for (const auto& param : params)
            {
                for (auto& source : _driveSources)
                {
                    if (param.get_name() == source.name + ".priority")
                    {
                        source.priority = static_cast<int>(param.as_int());
                        RCLCPP_INFO(this->get_logger(), "%s priority set to %d", source.name.c_str(), source.priority);
                    }
                }
            }

            return result;
        });
}
