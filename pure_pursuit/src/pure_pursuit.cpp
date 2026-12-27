#include "pure_pursuit.hpp"
#include "tf2/exceptions.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PurePursuit>());
    rclcpp::shutdown();
    return 0;
}

PurePursuit::PurePursuit():
    Node("pure_pursuit"),
    _tfBuffer(this->get_clock()),
    _tfListener(_tfBuffer)
{
    this->handleRosParam();
    this->initRosElements();
    this->initParamCallbackHandle();
    this->loadWaypointsFromCSV();
    this->calculateSpeed();
}

bool PurePursuit::updatePoseFromTf(void)
{
    geometry_msgs::msg::TransformStamped transform;
    try
    {
        transform = _tfBuffer.lookupTransform(_waypointsFrame, _baseFrame, tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(),
                             *this->get_clock(),
                             2000,
                             "TF lookup failed (%s -> %s): %s",
                             _waypointsFrame.c_str(),
                             _baseFrame.c_str(),
                             ex.what());
        return false;
    }

    const double age = (this->now() - rclcpp::Time(transform.header.stamp, this->get_clock()->get_clock_type())).seconds();
    if (age > POSE_TIMEOUT_S)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(),
                             *this->get_clock(),
                             2000,
                             "Pose is %.2f s old (%s -> %s)",
                             age,
                             _waypointsFrame.c_str(),
                             _baseFrame.c_str());
        return false;
    }

    _currentX = transform.transform.translation.x;
    _currentY = transform.transform.translation.y;
    const auto& q = transform.transform.rotation;
    _currentYaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return true;
}

void PurePursuit::publishStop(void)
{
    ackermann_msgs::msg::AckermannDriveStamped driveCmd;
    driveCmd.header.stamp = this->now();
    driveCmd.header.frame_id = _baseFrame;
    _driveCmdPublisher->publish(driveCmd);
}

void PurePursuit::CB_publishDriveCmd(void)
{
    _poseValid = this->updatePoseFromTf();

    if (_waypoints.empty() || !_poseValid)
    {
        if (_waypoints.empty())
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(),
                                  *this->get_clock(),
                                  2000,
                                  "No waypoints loaded. Cannot publish drive command.");
        }
        this->publishStop();
        return;
    }

    double lookAheadDistance = LOOKAHEAD_GAIN * _currentSpeed;
    double clippedLookAheadDistance = this->clipLookaheadDistance(lookAheadDistance);

    Waypoint lookaheadPoint = this->getLookaheadPoint(clippedLookAheadDistance);
    this->CB_publishTargetWaypoint(lookaheadPoint.point);

    float targetSpeed = lookaheadPoint.speed;

    double dx = lookaheadPoint.point.pose.position.x - _currentX;
    double dy = lookaheadPoint.point.pose.position.y - _currentY;
    double lookaheadDistanceActual = std::sqrt(dx * dx + dy * dy);

    double localX = std::cos(-_currentYaw) * dx - std::sin(-_currentYaw) * dy;
    double localY = std::sin(-_currentYaw) * dx + std::cos(-_currentYaw) * dy;

    double alpha = std::atan2(localY, localX);
    double steeringAngle = std::atan2(2.0 * WHEELBASE_M * std::sin(alpha), lookaheadDistanceActual);

    ackermann_msgs::msg::AckermannDriveStamped driveCmd;
    driveCmd.header.stamp = this->now();
    driveCmd.header.frame_id = _baseFrame;
    driveCmd.drive.steering_angle = steeringAngle;

    if (_recoveryActive)
    {
        if (std::abs(steeringAngle) < RECOVERY_DISENGAGE_STEER_RAD)
        {
            _recoveryActive = false;
            RCLCPP_INFO(this->get_logger(), "Recovery Mode DISENGAGED: steering angle now below threshold");
        }
        else
        {
            driveCmd.drive.steering_angle = -_recoverySteeringAngle;
            driveCmd.drive.speed = -RECOVERY_REVERSE_SPEED_MS;
            _driveCmdPublisher->publish(driveCmd);
            return;
        }
    }

    if (_recoveryArmed && (_currentSpeed < RECOVERY_TRIGGER_SPEED_MS))
    {
        RCLCPP_WARN(this->get_logger(),
                    "Recovery Mode ACTIVATED: currentSpeed=%.4f, triggerSpeed=%.4f",
                    _currentSpeed,
                    RECOVERY_TRIGGER_SPEED_MS);
        _recoveryActive = true;
        _recoveryArmed = false;
        _recoverySteeringAngle = steeringAngle;

        driveCmd.drive.steering_angle = _recoverySteeringAngle;
        driveCmd.drive.speed = -RECOVERY_REVERSE_SPEED_MS;
        _driveCmdPublisher->publish(driveCmd);
        return;
    }

    driveCmd.drive.speed = targetSpeed;
    _driveCmdPublisher->publish(driveCmd);
}

void PurePursuit::CB_odomSubscriber(const nav_msgs::msg::Odometry& msg)
{
    _currentSpeed = msg.twist.twist.linear.x;

    if (_currentSpeed > 0.0 && !_carHasEverMoved)
    {
        _carHasEverMoved = true;
        RCLCPP_INFO(this->get_logger(), "Car has started moving for the first time! Speed: %.4f m/s", _currentSpeed);
    }

    if (_carHasEverMoved && (_currentSpeed > RECOVERY_REARM_SPEED_MS) && !_recoveryArmed)
    {
        _recoveryArmed = true;
    }
}

void PurePursuit::CB_publishTargetWaypoint(const geometry_msgs::msg::PoseStamped& msg)
{
    geometry_msgs::msg::PointStamped newMsg;
    newMsg.point = msg.pose.position;
    newMsg.header.frame_id = _waypointsFrame;
    newMsg.header.stamp = this->get_clock()->now();
    _targetWaypointPublisher->publish(newMsg);
}

void PurePursuit::handleRosParam(void)
{
    _waypointsFilePath = this->declare_parameter<std::string>("waypoints_file_path", DEFAULT_WAYPOINTS_CSV_FILE_NAME);
    _waypointsFrame = this->declare_parameter<std::string>("waypoints_frame", DEFAULT_WAYPOINTS_FRAME);
    _baseFrame = this->declare_parameter<std::string>("base_frame", DEFAULT_BASE_FRAME);
    _odomTopic = this->declare_parameter<std::string>("odom_topic", DEFAULT_ODOM_TOPIC);
    _driveCmdTopic = this->declare_parameter<std::string>("drive_command_topic", DEFAULT_DRIVE_CMD_TOPIC);
    _targetWaypointTopic = this->declare_parameter<std::string>("target_waypoint_topic", TARGET_WAYPOINT_TOPIC);
    _errorTopic = this->declare_parameter<std::string>("error_topic", DEFAULT_ERROR_TOPIC);
    _debug = this->declare_parameter("debug", _debug);

    MAX_LOOKAHEAD_M = this->declare_parameter("max_lookahead_distance_m", MAX_LOOKAHEAD_M);
    MIN_LOOKAHEAD_M = this->declare_parameter("min_lookahead_distance_m", MIN_LOOKAHEAD_M);
    LOOKAHEAD_GAIN = this->declare_parameter("lookahead_distance_gain", LOOKAHEAD_GAIN);
    RELOCALIZE_DISTANCE_M = this->declare_parameter("reloc_distance_m", RELOCALIZE_DISTANCE_M);
    POSE_TIMEOUT_S = this->declare_parameter("pose_timeout_s", POSE_TIMEOUT_S);
    MAX_LOOKAHEAD_FRACTION = this->declare_parameter("max_lookahead_fraction_of_path", MAX_LOOKAHEAD_FRACTION);
    LOOP_FREQUENCY_HZ = this->declare_parameter("loop_frequency_hz", LOOP_FREQUENCY_HZ);
    WHEELBASE_M = this->declare_parameter("wheelbase_m", WHEELBASE_M);
    SPEED_MIN = this->declare_parameter("speed_min", SPEED_MIN);
    SPEED_MAX = this->declare_parameter("speed_max", SPEED_MAX);
    A_LAT_MAX = this->declare_parameter("a_lat_max", A_LAT_MAX);
    A_ACCEL_MAX = this->declare_parameter("a_accel_max", A_ACCEL_MAX);
    A_BRAKE_MAX = this->declare_parameter("a_brake_max", A_BRAKE_MAX);
    SPEED_EPS = this->declare_parameter("speed_eps", SPEED_EPS);

    RCLCPP_INFO(this->get_logger(),
                "Waypoints: %s (frame %s), base frame: %s, odom: %s",
                _waypointsFilePath.c_str(),
                _waypointsFrame.c_str(),
                _baseFrame.c_str(),
                _odomTopic.c_str());
}

void PurePursuit::loadWaypointsFromCSV(void)
{
    std::ifstream inputFile(_waypointsFilePath);

    if (!inputFile.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Could not open specified file for waypoints : '%s'", _waypointsFilePath.c_str());
        return;
    }

    std::string line;
    while (std::getline(inputFile, line))
    {
        std::stringstream ss(line);
        std::string field;
        std::vector<double> values;
        try
        {
            while (std::getline(ss, field, ',') && values.size() < 3)
            {
                values.push_back(std::stod(field));
            }
        }
        catch (const std::exception&)
        {
            continue;
        }
        if (values.size() < 2)
        {
            continue;
        }

        geometry_msgs::msg::PoseStamped poseStamped;
        poseStamped.pose.position.x = values[0];
        poseStamped.pose.position.y = values[1];
        poseStamped.pose.position.z = values.size() > 2 ? values[2] : 0.0;
        poseStamped.pose.orientation.w = 1.0;
        poseStamped.header.frame_id = _waypointsFrame;
        poseStamped.header.stamp = this->now();

        _waypoints.push_back({poseStamped, 0.0});
    }

    if (_waypoints.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "No waypoints found in '%s'", _waypointsFilePath.c_str());
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu waypoints", _waypoints.size());
}

void PurePursuit::calculateSpeed(void)
{
    size_t n = _waypoints.size();

    if (n == 0)
        return;

    std::vector<double> x(n), y(n);
    std::vector<double> ds(n), dx(n), dy(n), ddx(n), ddy(n), kappa(n);
    std::vector<double> v_curve(n), v(n);

    auto wrap = [&](int i)
    {
        return (i + n) % n;
    };

    for (size_t i = 0; i < n; i++)
    {
        x[i] = _waypoints[i].point.pose.position.x;
        y[i] = _waypoints[i].point.pose.position.y;
    }

    if (n < 100)
    {
        for (size_t i = 0; i < n; i++)
        {
            _waypoints[i].speed = SPEED_MIN;
        }
        return;
    }

    for (size_t i = 0; i < n; i++)
    {
        double dx_ = x[wrap(i + 1)] - x[i];
        double dy_ = y[wrap(i + 1)] - y[i];
        ds[i] = std::max(std::hypot(dx_, dy_), SPEED_EPS);
    }

    for (size_t i = 0; i < n; i++)
    {
        dx[i] = 0.5 * (x[wrap(i + 1)] - x[wrap(i - 1)]);
        dy[i] = 0.5 * (y[wrap(i + 1)] - y[wrap(i - 1)]);
        ddx[i] = x[wrap(i + 1)] - 2.0 * x[i] + x[wrap(i - 1)];
        ddy[i] = y[wrap(i + 1)] - 2.0 * y[i] + y[wrap(i - 1)];

        double num = std::abs(dx[i] * ddy[i] - dy[i] * ddx[i]);

        double tmp = dx[i] * dx[i] + dy[i] * dy[i];
        double den = tmp * std::sqrt(tmp) + SPEED_EPS;

        kappa[i] = num / den;
    }

    for (size_t i = 0; i < n; i++)
    {
        double vtmp = std::sqrt(A_LAT_MAX / std::max(kappa[i], SPEED_EPS));
        v_curve[i] = std::clamp(vtmp, (double)SPEED_MIN, (double)SPEED_MAX);
    }

    size_t anchor = std::min_element(v_curve.begin(), v_curve.end()) - v_curve.begin();

    std::vector<double> v_roll(n), ds_roll(n);
    for (size_t i = 0; i < n; i++)
    {
        v_roll[i] = v_curve[(i + anchor) % n];
        ds_roll[i] = ds[(i + anchor) % n];
    }

    v = v_roll;

    for (size_t i = 1; i < n; i++)
    {
        double v_allow = std::sqrt(std::max(v[i - 1] * v[i - 1] + 2.0 * A_ACCEL_MAX * ds_roll[i - 1], 0.0));
        v[i] = std::min(v[i], v_allow);
    }

    for (int i = n - 2; i >= 0; i--)
    {
        double v_allow = std::sqrt(std::max(v[i + 1] * v[i + 1] + 2.0 * A_BRAKE_MAX * ds_roll[i], 0.0));
        v[i] = std::min(v[i], v_allow);
    }

    for (size_t i = 0; i < n; i++)
    {
        double v_final = std::clamp(v[i], (double)SPEED_MIN, (double)SPEED_MAX);
        size_t idx = (i + anchor) % n;
        _waypoints[idx].speed = static_cast<float>(v_final);
    }
}

void PurePursuit::initRosElements(void)
{
    const auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(DEFAULT_QOS)).best_effort();

    _loopTimer = this->create_wall_timer(std::chrono::milliseconds(static_cast<size_t>(1000 / LOOP_FREQUENCY_HZ)),
                                         [this](void)
                                         {
                                             this->CB_publishDriveCmd();
                                         });

    _odomSubscriber = this->create_subscription<nav_msgs::msg::Odometry>(_odomTopic,
                                                                         odom_qos,
                                                                         [this](const nav_msgs::msg::Odometry& msg)
                                                                         {
                                                                             this->CB_odomSubscriber(msg);
                                                                         });

    _driveCmdPublisher = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(_driveCmdTopic, DEFAULT_QOS);
    _targetWaypointPublisher = this->create_publisher<geometry_msgs::msg::PointStamped>(_targetWaypointTopic, DEFAULT_QOS);
    _errorPublisher = this->create_publisher<arcus_msgs::msg::ErrorCode>(_errorTopic, 10);

    _heartbeatTimer = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&PurePursuit::heartbeat, this));
}

void PurePursuit::initParamCallbackHandle(void)
{
    _paramCallbackHandle = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            bool needsSpeedRecalc = false;

            for (const auto& param : params)
            {
                const std::string& name = param.get_name();

                if (name == "max_lookahead_distance_m")
                    MAX_LOOKAHEAD_M = param.as_double();
                else if (name == "min_lookahead_distance_m")
                    MIN_LOOKAHEAD_M = param.as_double();
                else if (name == "lookahead_distance_gain")
                    LOOKAHEAD_GAIN = param.as_double();
                else if (name == "reloc_distance_m")
                    RELOCALIZE_DISTANCE_M = param.as_double();
                else if (name == "pose_timeout_s")
                    POSE_TIMEOUT_S = param.as_double();
                else if (name == "max_lookahead_fraction_of_path")
                    MAX_LOOKAHEAD_FRACTION = param.as_double();
                else if (name == "wheelbase_m")
                    WHEELBASE_M = param.as_double();
                else if (name == "speed_min")
                {
                    SPEED_MIN = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "speed_max")
                {
                    SPEED_MAX = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "a_lat_max")
                {
                    A_LAT_MAX = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "a_accel_max")
                {
                    A_ACCEL_MAX = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "a_brake_max")
                {
                    A_BRAKE_MAX = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "speed_eps")
                {
                    SPEED_EPS = param.as_double();
                    needsSpeedRecalc = true;
                }
                else if (name == "debug")
                {
                    _debug = param.as_bool();
                }

                RCLCPP_INFO(this->get_logger(), "Parameter updated: %s", name.c_str());
            }

            if (needsSpeedRecalc)
            {
                this->calculateSpeed();
            }

            return result;
        });
}

void PurePursuit::heartbeat()
{
    arcus_msgs::msg::ErrorCode error_msg;
    error_msg.source = arcus_msgs::msg::ErrorCode::PURE_PURSUIT;
    error_msg.header.stamp = this->now();
    if (!_poseValid)
    {
        error_msg.error_code = arcus_msgs::msg::ErrorCode::TIMEOUT;
    }
    else if (_recoveryActive)
    {
        error_msg.error_code = arcus_msgs::msg::ErrorCode::EMERGENCY_BRAKE;
    }
    else
    {
        error_msg.error_code = arcus_msgs::msg::ErrorCode::OK;
    }
    this->_errorPublisher->publish(error_msg);
}

double PurePursuit::clipLookaheadDistance(double lookAheadDistance_) const
{
    return std::clamp(lookAheadDistance_, MIN_LOOKAHEAD_M, MAX_LOOKAHEAD_M);
}

PurePursuit::Waypoint PurePursuit::getLookaheadPoint(const double lookAheadDistance_)
{
    double minDistanceDifference = std::numeric_limits<double>::max();
    double minDistance = std::numeric_limits<double>::max();
    size_t bestIndex = 0;

    size_t maxIterationCount = static_cast<size_t>(_waypoints.size() * MAX_LOOKAHEAD_FRACTION);

    if (!_firstTargetWaypointLocked)
    {
        maxIterationCount = _waypoints.size();
        _firstTargetWaypointLocked = true;
    }

    for (size_t i = 0; i < maxIterationCount; i++)
    {
        size_t wrappingIndex = (i + _previousWaypointIndex) % _waypoints.size();

        double dx = _waypoints[wrappingIndex].point.pose.position.x - _currentX;
        double dy = _waypoints[wrappingIndex].point.pose.position.y - _currentY;
        double distance = std::sqrt(dx * dx + dy * dy);
        double distanceDifference = std::abs(distance - lookAheadDistance_);

        if (distance < minDistance)
        {
            minDistance = distance;
        }

        if (distanceDifference <= minDistanceDifference)
        {
            minDistanceDifference = distanceDifference;
            bestIndex = wrappingIndex;
        }
    }

    if (minDistance > RELOCALIZE_DISTANCE_M)
    {
        minDistanceDifference = std::numeric_limits<double>::max();
        bestIndex = 0;
        for (size_t i = 0; i < _waypoints.size(); i++)
        {
            double dx = _waypoints[i].point.pose.position.x - _currentX;
            double dy = _waypoints[i].point.pose.position.y - _currentY;
            double distance = std::sqrt(dx * dx + dy * dy);
            double distanceDifference = std::abs(distance - lookAheadDistance_);

            if (distanceDifference <= minDistanceDifference)
            {
                minDistanceDifference = distanceDifference;
                bestIndex = i;
            }
        }
    }

    _previousWaypointIndex = bestIndex;
    return _waypoints.at(bestIndex);
}
