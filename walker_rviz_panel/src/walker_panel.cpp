// ============================================================================
// WalkerPanel — the whole operator surface RViz needs, in one dock.
//
// WHY THIS REPLACES V1's PANELS
// -----------------------------
// Version 1 shipped several RViz panels. Each held its own subscriptions to raw
// wrapper topics, parsed them itself, and repainted from the ROS callback --
// which, on topics arriving at 50 Hz, meant repainting a Qt widget tree fifty
// times a second to show numbers a person reads about twice. They also dragged
// a Qt5 toolchain into the image for their own sake.
//
// This one is built on a deliberately cheap contract:
//
//   ONE subscription   /walker/state   std_msgs/String, one JSON doc at 5 Hz,
//                                      already digested by walkerd
//   ONE publisher      /walker/control std_msgs/String, one verb per message
//
// The ROS callback does nothing but copy a string under a mutex. A QTimer
// repaints at 5 Hz from that cached copy, on the Qt thread where it is legal to
// touch widgets. The widget tree is built once and only ever has its text
// replaced -- no widgets are created or destroyed while it runs.
//
// The panel owns no service clients and no policy. A button sends a verb;
// walkerd decides what "land" means, exactly as it does for walker's own keys.
// One place to change behaviour, one place to get it wrong.
//
// SCOPE IS FIXED: Takeoff, land, E-STOP and the four camera profile shortcuts
// are the things worth having without leaving the 3D view. Anything more
// belongs in walker, which is where the keyboard already is -- and growing this
// panel into a second control surface is exactly how V1's became
// unmaintainable.
// ============================================================================

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <std_msgs/msg/string.hpp>

namespace walker_rviz_panel
{

// A tiny JSON reader. Deliberately not a dependency: the document is written by
// walkerd, its shape is fixed, and pulling in a JSON library to read a handful
// of flat values would be the heaviest thing in this package.
static std::string jsonStr(const std::string & doc, const std::string & key,
                           const std::string & fallback = "?")
{
  const std::string needle = "\"" + key + "\":";
  auto at = doc.find(needle);
  if (at == std::string::npos) { return fallback; }
  at += needle.size();
  if (at >= doc.size()) { return fallback; }
  if (doc[at] == '"') {
    auto end = doc.find('"', at + 1);
    return end == std::string::npos ? fallback : doc.substr(at + 1, end - at - 1);
  }
  auto end = doc.find_first_of(",}", at);
  return end == std::string::npos ? fallback : doc.substr(at, end - at);
}

static bool jsonBool(const std::string & doc, const std::string & key,
                     bool fallback = false)
{
  const std::string value = jsonStr(doc, key, fallback ? "true" : "false");
  return value == "true" || value == "1" || value == "True";
}

static double jsonNum(const std::string & doc, const std::string & key,
                      double fallback = 0.0)
{
  const std::string value = jsonStr(doc, key, "");
  if (value.empty() || value == "null") { return fallback; }
  try {
    return std::stod(value);
  } catch (...) {
    return fallback;
  }
}

class WalkerPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit WalkerPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * root = new QVBoxLayout;

    aircraft_ = new QLabel("—");
    aircraft_->setStyleSheet("font-weight: bold;");
    state_    = new QLabel("waiting for walkerd…");
    height_   = new QLabel("height —   battery —");
    cameras_  = new QLabel("cameras —");
    lock_     = new QLabel("");

    QFont bold = state_->font();
    bold.setBold(true);
    state_->setFont(bold);

    root->addWidget(aircraft_);
    root->addWidget(state_);
    root->addWidget(height_);
    root->addWidget(cameras_);
    root->addWidget(lock_);

    auto * buttons = new QHBoxLayout;
    takeoff_ = new QPushButton("Takeoff");
    land_    = new QPushButton("Land");
    estop_   = new QPushButton("E-STOP");
    // The one button that must never be pressed by accident, and must always
    // be findable at a glance.
    estop_->setStyleSheet("QPushButton { color: white; background: #b3261e; "
                          "font-weight: bold; }");
    estop_->setToolTip("Force landing now (wrapper start_force_landing)");
    takeoff_->setToolTip("Request takeoff through the wrapper takeoff service");
    land_->setToolTip("Request landing through the wrapper land service");
    buttons->addWidget(takeoff_);
    buttons->addWidget(land_);
    buttons->addWidget(estop_);
    root->addLayout(buttons);

    auto * cams = new QHBoxLayout;
    static const std::array<const char *, 4> profiles = {"none", "fisheye", "payload", "all"};
    static const std::array<const char *, 4> tips = {
      "render no cameras",
      "FRONT perception pair (~20 MP/s)",
      "wide payload lens at FHD (~62 MP/s)",
      "FRONT perception pair + wide payload FHD (~82 MP/s)",
    };
    for (std::size_t i = 0; i < profiles.size(); ++i) {
      auto * b = new QPushButton(QString::fromStdString(profiles[i]));
      b->setCheckable(true);
      b->setToolTip(QString::fromStdString(tips[i]));
      const std::string verb = std::string("cameras ") + profiles[i];
      connect(b, &QPushButton::clicked, this, [this, verb]() { send(verb); });
      profile_buttons_[i] = b;
      cams->addWidget(b);
    }
    root->addLayout(cams);
    root->addStretch();
    setLayout(root);

    connect(takeoff_, &QPushButton::clicked, this, [this]() { send("takeoff"); });
    connect(land_,    &QPushButton::clicked, this, [this]() { send("land"); });
    connect(estop_,   &QPushButton::clicked, this, [this]() { send("estop"); });

    // 5 Hz, on the Qt thread. Touching widgets from the ROS executor thread is
    // undefined behaviour that usually looks like it works.
    timer_ = new QTimer(this);
    connect(timer_, &QTimer::timeout, this, &WalkerPanel::refresh);
    timer_->start(200);
  }

  void onInitialize() override
  {
    node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

    rclcpp::QoS latched(1);
    latched.transient_local().reliable();
    sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/walker/state", latched,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        // The ONLY work done on the ROS thread: copy a string and note its age.
        std::lock_guard<std::mutex> guard(mutex_);
        doc_ = msg->data;
        last_rx_ = std::chrono::steady_clock::now();
      });

    pub_ = node_->create_publisher<std_msgs::msg::String>("/walker/control", 10);
  }

private Q_SLOTS:
  void refresh()
  {
    std::string doc;
    bool stale = false;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      doc = doc_;
      if (last_rx_.time_since_epoch().count() != 0) {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - last_rx_).count();
        stale = age > 2000;
      }
    }

    if (doc.empty()) {
      aircraft_->setText("—");
      state_->setText("waiting for walkerd…");
      state_->setStyleSheet("color: #888888;");
      height_->setText("height —   battery —");
      cameras_->setText("cameras —");
      lock_->setText("");
      lock_->setStyleSheet("");
      setFlightButtonsEnabled(false);
      clearProfileChecks();
      return;
    }

    aircraft_->setText(QString("%1 in %2")
        .arg(QString::fromStdString(jsonStr(doc, "drone")))
        .arg(QString::fromStdString(jsonStr(doc, "world"))));

    const bool fresh = jsonBool(doc, "fresh", false) && !stale;
    const bool armed = jsonBool(doc, "armed", false);
    const std::string mode = jsonStr(doc, "mode", "");
    const double telemetry = jsonNum(doc, "telemetry", 0.0);
    if (stale) {
      state_->setText("WALKERD NOT RESPONDING");
      state_->setStyleSheet("color: #e2a03f;");
    } else if (!fresh) {
      state_->setText("NO TELEMETRY");
      state_->setStyleSheet("color: #888888;");
    } else {
      state_->setText(QString("%1  %2  (%3 Hz)")
          .arg(armed ? "ARMED" : "DISARMED")
          .arg(QString::fromStdString(mode.empty() ? "?" : mode))
          .arg(telemetry, 0, 'f', 1));
      state_->setStyleSheet(armed ? "color: #d9534f;" : "color: #45a045;");
    }

    const std::string battery_raw = jsonStr(doc, "battery", "null");
    const QString battery_text =
      (battery_raw.empty() || battery_raw == "null")
      ? QString("—")
      : QString("%1%").arg(jsonNum(doc, "battery", 0.0), 0, 'f', 0);
    height_->setText(QString("height %1 m   battery %2")
        .arg(jsonNum(doc, "height", 0.0), 0, 'f', 1)
        .arg(battery_text));

    const std::string profile = jsonStr(doc, "cameras", "none");
    const int cameras_on = static_cast<int>(jsonNum(doc, "cameras_on", 0.0));
    cameras_->setText(QString("cameras %1  (%2 rendering)")
        .arg(QString::fromStdString(profile))
        .arg(cameras_on));
    syncProfileChecks(profile);

    const std::string holder = jsonStr(doc, "flight_lock", "");
    const bool guard_locked = jsonBool(doc, "guard_locked", false);
    QStringList lock_parts;
    if (!holder.empty()) {
      lock_parts << QString("flight lock held by %1 — QGC is an observer")
                      .arg(QString::fromStdString(holder));
    }
    lock_parts << QString("MAVLink guard %1")
                    .arg(guard_locked ? "LOCKED" : "open");
    lock_->setText(lock_parts.join("   ·   "));
    const bool held = !holder.empty() || guard_locked;
    lock_->setStyleSheet(held ? "color: #e2a03f;" : "color: #888888;");

    // A mission owns the aircraft while it flies, and a button with no
    // telemetry has nothing safe to act on; E-STOP stays available regardless.
    setFlightButtonsEnabled(holder.empty() && fresh);
    estop_->setEnabled(true);
  }

private:
  void send(const std::string & verb)
  {
    if (!pub_) { return; }
    std_msgs::msg::String msg;
    msg.data = verb;
    pub_->publish(msg);
  }

  void setFlightButtonsEnabled(bool enabled)
  {
    takeoff_->setEnabled(enabled);
    land_->setEnabled(enabled);
  }

  void clearProfileChecks()
  {
    for (auto * button : profile_buttons_) {
      if (button) { button->setChecked(false); }
    }
  }

  void syncProfileChecks(const std::string & profile)
  {
    static const std::array<const char *, 4> names = {"none", "fisheye", "payload", "all"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      profile_buttons_[i]->setChecked(profile == names[i]);
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;

  QLabel * aircraft_; QLabel * state_; QLabel * height_;
  QLabel * lock_; QLabel * cameras_;
  QPushButton * takeoff_; QPushButton * land_; QPushButton * estop_;
  std::array<QPushButton *, 4> profile_buttons_{};
  QTimer * timer_;

  std::mutex mutex_;
  std::string doc_;
  std::chrono::steady_clock::time_point last_rx_{};
};

}  // namespace walker_rviz_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(walker_rviz_panel::WalkerPanel, rviz_common::Panel)

#include "walker_panel.moc"
