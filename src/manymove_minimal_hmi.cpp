#include <QApplication>
#include <QCoreApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QStyle>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <action_msgs/msg/goal_status_array.hpp>
#include <control_msgs/msg/interface_value.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace manymove_minimal_hmi
{

enum class FeedbackState
{
  kUnknown = 0,
  kExecuting,
  kPaused,
  kPausing,
  kResuming,
  kCanceling,
  kAborting
};

enum class UiRunState
{
  kUnknown = 0,
  kRunning,
  kStopped
};

enum class SoftStopState
{
  kInactive = 0,
  kStopping,
  kStopped,
  kResuming,
  kFailed
};

enum class CommandMode
{
  kService = 0,
  kSignalTopic,
  kSoftStop
};

enum class AckCommand
{
  kNone = 0,
  kStart,
  kStop,
  kReset
};

class MinimalHmiNode : public rclcpp::Node
{
public:
  MinimalHmiNode()
  : rclcpp::Node("manymove_minimal_hmi")
  {
    execute_action_name_ = this->declare_parameter<std::string>(
      "execute_action_name", "execution_manager");
    command_mode_ = parse_command_mode(this->declare_parameter<std::string>(
      "command_mode", "service"));
    start_service_ = this->declare_parameter<std::string>(
      "start_service", "/execution_manager/start");
    stop_service_ = this->declare_parameter<std::string>(
      "stop_service", "/execution_manager/stop");
    reset_service_ = this->declare_parameter<std::string>(
      "reset_service", "/execution_manager/reset");
    signal_topic_ = this->declare_parameter<std::string>(
      "signal_topic", "/execution_manager/signal");
    signal_ack_topic_ = this->declare_parameter<std::string>(
      "signal_ack_topic", "/execution_manager/signal_ack");
    signal_ack_timeout_ms_ = this->declare_parameter<int>(
      "signal_ack_timeout_ms", 1200);
    soft_stop_topic_ = this->declare_parameter<std::string>(
      "soft_stop_topic", "/joint_trajectory_controller/soft_stop");
    soft_stop_state_topic_ = this->declare_parameter<std::string>(
      "soft_stop_state_topic", "/joint_trajectory_controller/soft_stop_state");
    soft_stop_duration_ = this->declare_parameter<double>(
      "soft_stop_duration", 0.5);

    if (command_mode_ == CommandMode::kService) {
      start_client_ = this->create_client<std_srvs::srv::Trigger>(start_service_);
      stop_client_ = this->create_client<std_srvs::srv::Trigger>(stop_service_);
      reset_client_ = this->create_client<std_srvs::srv::Trigger>(reset_service_);
    } else if (command_mode_ == CommandMode::kSignalTopic) {
      signal_pub_ = this->create_publisher<std_msgs::msg::String>(signal_topic_, rclcpp::QoS(1));
    } else {
      auto soft_stop_qos = rclcpp::SystemDefaultsQoS();
      soft_stop_qos.transient_local();
      soft_stop_pub_ = this->create_publisher<control_msgs::msg::InterfaceValue>(
        soft_stop_topic_, soft_stop_qos);
      if (!soft_stop_state_topic_.empty()) {
        soft_stop_state_sub_ = this->create_subscription<control_msgs::msg::InterfaceValue>(
          soft_stop_state_topic_, soft_stop_qos,
          std::bind(&MinimalHmiNode::soft_stop_state_callback, this, std::placeholders::_1));
      }
    }

    const std::string feedback_topic = action_topic(execute_action_name_, "feedback");
    const std::string status_topic = action_topic(execute_action_name_, "status");

    feedback_sub_ = this->create_subscription<
      moveit_msgs::action::ExecuteTrajectory_FeedbackMessage>(
      feedback_topic, rclcpp::QoS(10),
      std::bind(&MinimalHmiNode::feedback_callback, this, std::placeholders::_1));

    status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
      status_topic, rclcpp::QoS(10),
      std::bind(&MinimalHmiNode::status_callback, this, std::placeholders::_1));

    if (command_mode_ == CommandMode::kSignalTopic && !signal_ack_topic_.empty()) {
      signal_ack_sub_ = this->create_subscription<std_msgs::msg::String>(
        signal_ack_topic_, rclcpp::QoS(10),
        std::bind(&MinimalHmiNode::signal_ack_callback, this, std::placeholders::_1));
    }
  }

  void request_start()
  {
    if (command_mode_ == CommandMode::kService) {
      send_trigger(start_client_, "Start");
    } else if (command_mode_ == CommandMode::kSignalTopic) {
      publish_signal(AckCommand::kStart, "start");
    } else {
      publish_soft_stop_command(1.0, soft_stop_duration_);
    }
  }

  void request_stop()
  {
    if (command_mode_ == CommandMode::kService) {
      send_trigger(stop_client_, "Stop");
    } else if (command_mode_ == CommandMode::kSignalTopic) {
      publish_signal(AckCommand::kStop, "stop");
    } else {
      publish_soft_stop_command(0.0, soft_stop_duration_);
    }
  }

  void request_reset()
  {
    if (command_mode_ == CommandMode::kService) {
      send_trigger(reset_client_, "Reset");
    } else if (command_mode_ == CommandMode::kSignalTopic) {
      publish_signal(AckCommand::kReset, "reset");
    } else {
      set_status_message("Reset not supported in soft stop mode");
    }
  }

  bool is_running() const
  {
    if (command_mode_ == CommandMode::kSoftStop &&
      has_soft_stop_state_.load(std::memory_order_relaxed)) {
      const auto state = static_cast<SoftStopState>(
        soft_stop_state_.load(std::memory_order_relaxed));
      return state != SoftStopState::kStopped;
    }

    if (has_action_info()) {
      const bool active_goal = has_active_goal_.load(std::memory_order_relaxed);
      if (!active_goal) {
        return false;
      }

      const auto feedback = static_cast<FeedbackState>(
        feedback_state_.load(std::memory_order_relaxed));

      if (feedback == FeedbackState::kPaused) {
        return false;
      }

      return true;
    }

    const auto ack = static_cast<AckCommand>(
      last_ack_command_.load(std::memory_order_relaxed));
    if (ack == AckCommand::kStart) {
      return true;
    }
    if (ack == AckCommand::kStop || ack == AckCommand::kReset) {
      return false;
    }

    return false;
  }

  UiRunState ui_state() const
  {
    if (!has_action_info()) {
      if (command_mode_ == CommandMode::kSoftStop &&
        has_soft_stop_state_.load(std::memory_order_relaxed)) {
        return is_running() ? UiRunState::kRunning : UiRunState::kStopped;
      }
      const auto ack = static_cast<AckCommand>(
        last_ack_command_.load(std::memory_order_relaxed));
      if (ack != AckCommand::kNone) {
        return (ack == AckCommand::kStart) ? UiRunState::kRunning : UiRunState::kStopped;
      }
      if (start_ready() && stop_ready() && (!supports_reset() || reset_ready())) {
        return UiRunState::kStopped;
      }
      return UiRunState::kUnknown;
    }

    return is_running() ? UiRunState::kRunning : UiRunState::kStopped;
  }

  bool is_busy() const
  {
    return busy_.load(std::memory_order_relaxed);
  }

  bool start_ready() const
  {
    if (command_mode_ == CommandMode::kSignalTopic) {
      return static_cast<bool>(signal_pub_);
    }
    if (command_mode_ == CommandMode::kSoftStop) {
      return static_cast<bool>(soft_stop_pub_);
    }
    return start_client_ && start_client_->service_is_ready();
  }

  bool stop_ready() const
  {
    if (command_mode_ == CommandMode::kSignalTopic) {
      return static_cast<bool>(signal_pub_);
    }
    if (command_mode_ == CommandMode::kSoftStop) {
      return static_cast<bool>(soft_stop_pub_);
    }
    return stop_client_ && stop_client_->service_is_ready();
  }

  bool reset_ready() const
  {
    if (command_mode_ == CommandMode::kSignalTopic) {
      return static_cast<bool>(signal_pub_);
    }
    if (command_mode_ == CommandMode::kSoftStop) {
      return false;
    }
    return reset_client_ && reset_client_->service_is_ready();
  }

  bool supports_reset() const
  {
    return command_mode_ != CommandMode::kSoftStop;
  }

  bool uses_signal_topic() const
  {
    return command_mode_ == CommandMode::kSignalTopic;
  }

  bool uses_soft_stop_topic() const
  {
    return command_mode_ == CommandMode::kSoftStop;
  }

  bool has_ack() const
  {
    return has_ack_.load(std::memory_order_relaxed);
  }

  bool has_soft_stop_state() const
  {
    return has_soft_stop_state_.load(std::memory_order_relaxed);
  }

  SoftStopState soft_stop_state() const
  {
    return static_cast<SoftStopState>(soft_stop_state_.load(std::memory_order_relaxed));
  }

  bool has_action_info() const
  {
    return has_status_.load(std::memory_order_relaxed) ||
      has_feedback_.load(std::memory_order_relaxed);
  }

  void check_pending_timeout()
  {
    if (command_mode_ != CommandMode::kSignalTopic) {
      return;
    }
    if (!busy_.load(std::memory_order_relaxed)) {
      return;
    }
    AckCommand pending = static_cast<AckCommand>(
      pending_command_.load(std::memory_order_relaxed));
    if (pending == AckCommand::kNone) {
      return;
    }

    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      if (std::chrono::steady_clock::now() >= pending_deadline_) {
        timed_out = true;
      }
    }
    if (timed_out) {
      clear_pending();
      set_status_message("No signal_ack received yet");
    }
  }

  bool consume_status_message(std::string & message)
  {
    if (!status_dirty_.exchange(false, std::memory_order_acq_rel)) {
      return false;
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    message = status_message_;
    return true;
  }

private:
  static std::string normalize_action_name(const std::string & name)
  {
    if (name.empty()) {
      return name;
    }
    if (name.front() == '/') {
      return name;
    }
    return "/" + name;
  }

  static std::string action_topic(const std::string & action_name, const std::string & suffix)
  {
    return normalize_action_name(action_name) + "/_action/" + suffix;
  }

  static std::string to_lower(const std::string & input)
  {
    std::string output = input;
    std::transform(output.begin(), output.end(), output.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    return output;
  }

  static FeedbackState parse_feedback_state(const std::string & state)
  {
    const std::string lower = to_lower(state);
    if (lower == "paused") {
      return FeedbackState::kPaused;
    }
    if (lower == "executing") {
      return FeedbackState::kExecuting;
    }
    if (lower == "pausing") {
      return FeedbackState::kPausing;
    }
    if (lower == "resuming") {
      return FeedbackState::kResuming;
    }
    if (lower == "canceling") {
      return FeedbackState::kCanceling;
    }
    if (lower == "aborting") {
      return FeedbackState::kAborting;
    }
    return FeedbackState::kUnknown;
  }

  static CommandMode parse_command_mode(const std::string & mode)
  {
    const std::string lower = to_lower(mode);
    if (lower == "signal" || lower == "topic" || lower == "signal_topic") {
      return CommandMode::kSignalTopic;
    }
    if (lower == "soft_stop" || lower == "soft_stop_topic") {
      return CommandMode::kSoftStop;
    }
    return CommandMode::kService;
  }

  static AckCommand parse_ack_command(const std::string & command)
  {
    if (command == "start") {
      return AckCommand::kStart;
    }
    if (command == "stop") {
      return AckCommand::kStop;
    }
    if (command == "reset") {
      return AckCommand::kReset;
    }
    return AckCommand::kNone;
  }

  static bool extract_interface_value(
    const control_msgs::msg::InterfaceValue & msg,
    const std::string & interface_name,
    double & value)
  {
    const size_t limit = std::min(msg.interface_names.size(), msg.values.size());
    for (size_t index = 0; index < limit; ++index) {
      if (msg.interface_names[index] == interface_name) {
        value = msg.values[index];
        return true;
      }
    }
    return false;
  }

  void set_pending_command(AckCommand command)
  {
    pending_command_.store(static_cast<int>(command), std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(std::max(0, signal_ack_timeout_ms_));
  }

  void clear_pending()
  {
    pending_command_.store(static_cast<int>(AckCommand::kNone), std::memory_order_relaxed);
    busy_.store(false, std::memory_order_relaxed);
  }

  void publish_signal(AckCommand command, const std::string & label)
  {
    if (!signal_pub_) {
      set_status_message("Signal topic not available");
      return;
    }

    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      set_status_message("Command already in progress");
      return;
    }

    set_pending_command(command);
    std_msgs::msg::String msg;
    msg.data = label;
    signal_pub_->publish(msg);
    set_status_message("Sent " + label + " signal");
  }

  void publish_soft_stop_command(double target_factor, double duration)
  {
    if (!soft_stop_pub_) {
      set_status_message("Soft stop topic not available");
      return;
    }

    control_msgs::msg::InterfaceValue msg;
    msg.interface_names = {"target_factor", "duration"};
    msg.values = {target_factor, duration};
    soft_stop_pub_->publish(msg);
    set_status_message("Sent soft stop command");
  }

  void send_trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const std::string & label)
  {
    if (!client->service_is_ready()) {
      set_status_message(label + " service not available");
      return;
    }

    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      set_status_message("Command already in progress");
      return;
    }

    set_status_message("Sending " + label + "...");

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    client->async_send_request(
      request,
      [this, label](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        try {
          const auto response = future.get();
          std::string message = label + (response->success ? " OK" : " failed");
          if (!response->message.empty()) {
            message += ": " + response->message;
          }
          set_status_message(message);
        } catch (const std::exception & ex) {
          set_status_message(label + " failed: " + std::string(ex.what()));
        }
        busy_.store(false, std::memory_order_relaxed);
      });
  }

  void feedback_callback(
    const moveit_msgs::action::ExecuteTrajectory_FeedbackMessage::SharedPtr msg)
  {
    feedback_state_.store(
      static_cast<int>(parse_feedback_state(msg->feedback.state)),
      std::memory_order_relaxed);
    has_feedback_.store(true, std::memory_order_relaxed);

    const std::string state_text = msg->feedback.state;
    if (!state_text.empty()) {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      if (state_text != last_feedback_state_) {
        last_feedback_state_ = state_text;
        set_status_message("State: " + state_text);
      }
    }
  }

  void status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
  {
    bool active = false;
    for (const auto & status : msg->status_list) {
      if (status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
        status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
        status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING) {
        active = true;
        break;
      }
    }

    has_active_goal_.store(active, std::memory_order_relaxed);
    has_status_.store(true, std::memory_order_relaxed);
  }

  void signal_ack_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string ack_text = to_lower(msg->data);
    const AckCommand ack = parse_ack_command(ack_text);

    if (ack != AckCommand::kNone) {
      last_ack_command_.store(static_cast<int>(ack), std::memory_order_relaxed);
      has_ack_.store(true, std::memory_order_relaxed);
    }

    if (!ack_text.empty()) {
      set_status_message("Ack: " + ack_text);
    }

    if (command_mode_ == CommandMode::kSignalTopic) {
      const AckCommand pending = static_cast<AckCommand>(
        pending_command_.load(std::memory_order_relaxed));
      if (pending != AckCommand::kNone && pending == ack) {
        clear_pending();
      }
    }
  }

  void soft_stop_state_callback(const control_msgs::msg::InterfaceValue::SharedPtr msg)
  {
    double state_value = 0.0;
    if (!extract_interface_value(*msg, "state", state_value)) {
      return;
    }
    if (!std::isfinite(state_value)) {
      return;
    }
    soft_stop_state_.store(static_cast<int>(state_value), std::memory_order_relaxed);
    has_soft_stop_state_.store(true, std::memory_order_relaxed);
  }

  void set_status_message(const std::string & message)
  {
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_message_ = message;
    }
    status_dirty_.store(true, std::memory_order_release);
  }

  std::string execute_action_name_;
  CommandMode command_mode_{CommandMode::kService};
  std::string start_service_;
  std::string stop_service_;
  std::string reset_service_;
  std::string signal_topic_;
  std::string signal_ack_topic_;
  int signal_ack_timeout_ms_{1200};
  std::string soft_stop_topic_;
  std::string soft_stop_state_topic_;
  double soft_stop_duration_{0.5};

  std::atomic<bool> has_active_goal_{false};
  std::atomic<bool> has_feedback_{false};
  std::atomic<bool> has_status_{false};
  std::atomic<bool> has_ack_{false};
  std::atomic<bool> has_soft_stop_state_{false};
  std::atomic<int> feedback_state_{static_cast<int>(FeedbackState::kUnknown)};
  std::atomic<int> soft_stop_state_{static_cast<int>(SoftStopState::kInactive)};
  std::atomic<int> last_ack_command_{static_cast<int>(AckCommand::kNone)};
  std::atomic<int> pending_command_{static_cast<int>(AckCommand::kNone)};
  std::atomic<bool> busy_{false};

  std::mutex pending_mutex_;
  std::chrono::steady_clock::time_point pending_deadline_{std::chrono::steady_clock::time_point::min()};
  std::mutex feedback_mutex_;
  std::string last_feedback_state_;

  std::mutex status_mutex_;
  std::string status_message_;
  std::atomic<bool> status_dirty_{false};

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr signal_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr signal_ack_sub_;
  rclcpp::Publisher<control_msgs::msg::InterfaceValue>::SharedPtr soft_stop_pub_;
  rclcpp::Subscription<control_msgs::msg::InterfaceValue>::SharedPtr soft_stop_state_sub_;

  rclcpp::Subscription<moveit_msgs::action::ExecuteTrajectory_FeedbackMessage>::SharedPtr
    feedback_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_sub_;
};

class HmiWindow : public QWidget
{
  Q_OBJECT

  enum class PendingAction
  {
    kNone = 0,
    kStart,
    kStop,
    kReset
  };

public:
  explicit HmiWindow(std::shared_ptr<MinimalHmiNode> node, QWidget * parent = nullptr)
  : QWidget(parent), node_(std::move(node))
  {
    setWindowTitle("Manymove Minimal HMI");
    setMinimumSize(420, 220);

    auto * title = new QLabel("Manymove Execution Manager");
    title->setObjectName("title");

    state_badge_ = new QLabel("Unknown");
    state_badge_->setObjectName("stateBadge");
    state_badge_->setProperty("state", "unknown");

    auto * header_layout = new QHBoxLayout();
    header_layout->addWidget(title);
    header_layout->addStretch();
    header_layout->addWidget(state_badge_);

    start_button_ = new QPushButton("Start");
    start_button_->setObjectName("startButton");
    stop_button_ = new QPushButton("Stop");
    stop_button_->setObjectName("stopButton");
    reset_button_ = new QPushButton("Reset");
    reset_button_->setObjectName("resetButton");
    start_label_ = start_button_->text();
    stop_label_ = stop_button_->text();
    reset_label_ = reset_button_->text();

    auto * buttons_layout = new QHBoxLayout();
    buttons_layout->setSpacing(12);
    buttons_layout->addWidget(start_button_);
    buttons_layout->addWidget(stop_button_);
    buttons_layout->addWidget(reset_button_);

    status_label_ = new QLabel();
    status_label_->setObjectName("status");
    status_label_->setWordWrap(true);

    auto * root_layout = new QVBoxLayout();
    root_layout->addLayout(header_layout);
    root_layout->addSpacing(12);
    root_layout->addLayout(buttons_layout);
    root_layout->addSpacing(10);
    root_layout->addWidget(status_label_);
    root_layout->addStretch();
    setLayout(root_layout);

    setStyleSheet(
      "QWidget {"
      "  background: qlineargradient(x1:0, y1:0, x2:1, y2:1, "
      "    stop:0 #0f172a, stop:1 #1e293b);"
      "  color: #e5e7eb;"
      "}"
      "QLabel#title { font-size: 20px; font-weight: 600; }"
      "QLabel#stateBadge {"
      "  padding: 4px 10px;"
      "  border-radius: 8px;"
      "  font-size: 12px;"
      "  font-weight: 600;"
      "}"
      "QLabel#stateBadge[state=\"running\"] { background: #7f1d1d; color: #fecaca; }"
      "QLabel#stateBadge[state=\"stopped\"] { background: #14532d; color: #bbf7d0; }"
      "QLabel#stateBadge[state=\"unknown\"] { background: #334155; color: #e2e8f0; }"
      "QPushButton {"
      "  border: 1px solid rgba(255, 255, 255, 0.08);"
      "  border-radius: 10px;"
      "  padding: 12px 18px;"
      "  font-size: 15px;"
      "  font-weight: 600;"
      "  min-height: 44px;"
      "}"
      "QPushButton#startButton { background: #16a34a; color: #0b1f12; }"
      "QPushButton#stopButton { background: #dc2626; color: #1f0b0b; }"
      "QPushButton#resetButton { background: #f97316; color: #1f140a; }"
      "QPushButton:hover { border: 1px solid rgba(255, 255, 255, 0.3); }"
      "QPushButton:pressed { border: 1px solid rgba(255, 255, 255, 0.6); }"
      "QPushButton:pressed#startButton { background: #22c55e; }"
      "QPushButton:pressed#stopButton { background: #ef4444; }"
      "QPushButton:pressed#resetButton { background: #fb923c; }"
      "QPushButton:disabled { background: #334155; color: #94a3b8; }"
      "QLabel#status { color: #94a3b8; font-size: 12px; }"
    );

    connect(start_button_, &QPushButton::clicked, this, [this]() {
      set_pending_action(PendingAction::kStart, "Starting...");
      node_->request_start();
    });
    connect(stop_button_, &QPushButton::clicked, this, [this]() {
      set_pending_action(PendingAction::kStop, "Stopping...");
      node_->request_stop();
    });
    connect(reset_button_, &QPushButton::clicked, this, [this]() {
      set_pending_action(PendingAction::kReset, "Resetting...");
      node_->request_reset();
    });

    refresh_timer_ = new QTimer(this);
    refresh_timer_->setInterval(150);
    connect(refresh_timer_, &QTimer::timeout, this, [this]() {
      refresh_ui();
    });
    refresh_timer_->start();

    refresh_ui();
  }

private:
  void refresh_ui()
  {
    node_->check_pending_timeout();
    const bool busy = node_->is_busy();
    const bool start_ready = node_->start_ready();
    const bool stop_ready = node_->stop_ready();
    const bool reset_ready = node_->reset_ready();
    const bool reset_supported = node_->supports_reset();

    const UiRunState state = node_->ui_state();
    if (state == UiRunState::kRunning) {
      update_state_badge("Running", "running");
    } else if (state == UiRunState::kStopped) {
      update_state_badge("Stopped", "stopped");
    } else {
      update_state_badge("Unknown", "unknown");
    }

    const bool running = node_->is_running();
    if (node_->uses_soft_stop_topic() && node_->has_soft_stop_state()) {
      const SoftStopState state = node_->soft_stop_state();
      const bool allow_start = start_ready && !busy &&
        (state == SoftStopState::kStopped ||
          state == SoftStopState::kStopping ||
          state == SoftStopState::kFailed);
      const bool allow_stop = stop_ready && !busy &&
        (state == SoftStopState::kInactive ||
          state == SoftStopState::kStopping ||
          state == SoftStopState::kResuming ||
          state == SoftStopState::kFailed);
      start_button_->setEnabled(allow_start);
      stop_button_->setEnabled(allow_stop);
      reset_button_->setEnabled(false);
    } else {
      start_button_->setEnabled(!running && start_ready && !busy);
      reset_button_->setEnabled(reset_supported && !running && reset_ready && !busy);
      stop_button_->setEnabled(running && stop_ready && !busy);
    }
    if (!busy) {
      reset_pending_action();
    }

    std::string message;
    if (node_->consume_status_message(message)) {
      last_status_ = QString::fromStdString(message);
      status_label_->setText(last_status_);
    } else if (last_status_.isEmpty()) {
      const bool commands_ready = start_ready && stop_ready && (!reset_supported || reset_ready);
      if (!commands_ready) {
        if (node_->uses_signal_topic()) {
          status_label_->setText("Waiting for signal topic...");
        } else if (node_->uses_soft_stop_topic()) {
          status_label_->setText("Waiting for soft_stop topic...");
        } else {
          status_label_->setText("Waiting for command interface...");
        }
      } else if (node_->uses_signal_topic() && !node_->has_ack() && !node_->has_action_info()) {
        status_label_->setText("Waiting for signal_ack...");
      } else if (node_->uses_soft_stop_topic() && !node_->has_soft_stop_state() &&
        !node_->has_action_info()) {
        status_label_->setText("Waiting for soft_stop_state...");
      } else {
        status_label_->setText("Ready.");
      }
    }
  }

  void update_state_badge(const QString & text, const char * state_value)
  {
    if (state_badge_->text() != text) {
      state_badge_->setText(text);
    }
    if (state_badge_->property("state").toString() != state_value) {
      state_badge_->setProperty("state", state_value);
      state_badge_->style()->unpolish(state_badge_);
      state_badge_->style()->polish(state_badge_);
    }
  }

  void set_pending_action(PendingAction action, const QString & label)
  {
    pending_action_ = action;
    if (action == PendingAction::kStart) {
      start_button_->setText(label);
    } else if (action == PendingAction::kStop) {
      stop_button_->setText(label);
    } else if (action == PendingAction::kReset) {
      reset_button_->setText(label);
    }
  }

  void reset_pending_action()
  {
    if (pending_action_ == PendingAction::kNone) {
      return;
    }
    pending_action_ = PendingAction::kNone;
    start_button_->setText(start_label_);
    stop_button_->setText(stop_label_);
    reset_button_->setText(reset_label_);
  }

  std::shared_ptr<MinimalHmiNode> node_;
  QLabel * state_badge_{nullptr};
  QLabel * status_label_{nullptr};
  QPushButton * start_button_{nullptr};
  QPushButton * stop_button_{nullptr};
  QPushButton * reset_button_{nullptr};
  QTimer * refresh_timer_{nullptr};
  QString last_status_;
  QString start_label_;
  QString stop_label_;
  QString reset_label_;
  PendingAction pending_action_{PendingAction::kNone};
};

}  // namespace manymove_minimal_hmi

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  QApplication app(argc, argv);

  rclcpp::on_shutdown([]() {
    if (auto * instance = QCoreApplication::instance()) {
      QMetaObject::invokeMethod(instance, "quit", Qt::QueuedConnection);
    }
  });

  auto node = std::make_shared<manymove_minimal_hmi::MinimalHmiNode>();
  manymove_minimal_hmi::HmiWindow window(node);
  window.show();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std::thread ros_thread([&executor]() {
    executor.spin();
  });

  const int result = app.exec();

  executor.cancel();
  rclcpp::shutdown();
  if (ros_thread.joinable()) {
    ros_thread.join();
  }

  return result;
}

#include "manymove_minimal_hmi.moc"
