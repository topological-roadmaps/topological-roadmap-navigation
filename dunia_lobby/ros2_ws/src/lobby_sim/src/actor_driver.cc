// Penggerak aktor manusia Gazebo dari topik ROS 2.
// Aktor "aktor_0..N-1" digerakkan ke pose di /aktor_pose (PoseArray: x, y, yaw lewat orientasi z/w); fase animasi jalan
// (walk.dae) maju sebanding jarak tempuh, jadi kaki melangkah sinkron dengan kecepatan. Animasi berhenti saat diam.
// Pose diinterpolasi antar pesan (render tertunda `tunda` detik) supaya gerakan halus walau pesan datang hanya ±20 Hz.
// Pola mengikuti contoh ActorPlugin Gazebo (SetCustomTrajectory + SetWorldPose + SetScriptTime), tetapi pose dari ROS.
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <ignition/math/Pose3.hh>
#include <cmath>
#include <deque>
#include <mutex>

namespace gazebo {
class ActorDriver : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf);
    prefix_ = sdf->HasElement("prefix") ? sdf->Get<std::string>("prefix") : "aktor_";
    topic_ = sdf->HasElement("topic") ? sdf->Get<std::string>("topic") : "/aktor_pose";
    faktor_ = sdf->HasElement("faktor") ? sdf->Get<double>("faktor") : 4.5;
    tinggi_ = sdf->HasElement("tinggi") ? sdf->Get<double>("tinggi") : 1.0138;
    tunda_ = sdf->HasElement("tunda") ? sdf->Get<double>("tunda") : 0.12;
    sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
        topic_, rclcpp::QoS(5), [this](geometry_msgs::msg::PoseArray::SharedPtr m) {
          const double t = world_->SimTime().Double();     // cap waktu = waktu sim saat pesan tiba
          std::lock_guard<std::mutex> l(mu_);
          if (buf_.size() < m->poses.size()) buf_.resize(m->poses.size());
          for (size_t i = 0; i < m->poses.size(); ++i) {
            const auto &p = m->poses[i];
            buf_[i].push_back({t, p.position.x, p.position.y, 2.0 * std::atan2(p.orientation.z, p.orientation.w)});
            while (buf_[i].size() > 8) buf_[i].pop_front();
          }
        });
    update_ = event::Events::ConnectWorldUpdateBegin(std::bind(&ActorDriver::OnUpdate, this, std::placeholders::_1));
  }

 private:
  void Cari() {
    for (int i = 0;; ++i) {
      auto a = boost::dynamic_pointer_cast<physics::Actor>(world_->EntityByName(prefix_ + std::to_string(i)));
      if (!a) break;
      physics::TrajectoryInfoPtr ti(new physics::TrajectoryInfo());
      ti->type = "walking";
      ti->duration = 1.0;
      a->SetCustomTrajectory(ti);                 // jadwal skrip aktor dimatikan; hanya pose + waktu animasi dari kita
      actors_.push_back(a);
      terakhir_.emplace_back(NAN, NAN);
      berhenti_.push_back(0.0);
    }
    cari_ = true;
  }

  struct Cap { double t, x, y, yaw; };

  static double Sudut(double a) { return std::atan2(std::sin(a), std::cos(a)); }

  // pose pada waktu render tr: interpolasi antar dua cap yang mengapit; setelah cap terakhir, ekstrapolasi singkat (maks 0,1 s)
  bool Pose(const std::deque<Cap> &b, double tr, double *x, double *y, double *yaw) {
    if (b.empty()) return false;
    if (tr <= b.front().t) { *x = b.front().x; *y = b.front().y; *yaw = b.front().yaw; return true; }
    for (size_t k = b.size() - 1; k > 0; --k) {
      const Cap &a = b[k - 1], &c = b[k];
      if (tr >= a.t && tr <= c.t) {
        const double u = (c.t > a.t) ? (tr - a.t) / (c.t - a.t) : 1.0;
        *x = a.x + (c.x - a.x) * u; *y = a.y + (c.y - a.y) * u; *yaw = a.yaw + Sudut(c.yaw - a.yaw) * u;
        return true;
      }
    }
    const Cap &c = b.back();
    double dt = std::min(tr - c.t, 0.1), vx = 0, vy = 0, vw = 0;
    if (b.size() >= 2) {
      const Cap &a = b[b.size() - 2];
      const double d = c.t - a.t;
      if (d > 1e-6) { vx = (c.x - a.x) / d; vy = (c.y - a.y) / d; vw = Sudut(c.yaw - a.yaw) / d; }
    }
    *x = c.x + vx * dt; *y = c.y + vy * dt; *yaw = c.yaw + vw * dt;
    return true;
  }

  void OnUpdate(const common::UpdateInfo &info) {
    if (!cari_) Cari();
    const double now = info.simTime.Double(), tr = now - tunda_;
    const double dt = std::isnan(t_lalu_) ? 0.0 : now - t_lalu_;
    t_lalu_ = now;
    std::lock_guard<std::mutex> l(mu_);
    for (size_t i = 0; i < actors_.size() && i < buf_.size(); ++i) {
      double x, y, yaw;
      if (!Pose(buf_[i], tr, &x, &y, &yaw)) continue;
      double jarak = 0.0;
      if (!std::isnan(terakhir_[i].first)) jarak = std::hypot(x - terakhir_[i].first, y - terakhir_[i].second);
      terakhir_[i] = {x, y};
      actors_[i]->SetWorldPose(ignition::math::Pose3d(x, y, tinggi_, 1.5707, 0, yaw + 1.5707), false, false);
      berhenti_[i] = (dt > 0 && jarak / dt < 0.04) ? berhenti_[i] + dt : 0.0;
      double st = actors_[i]->ScriptTime();
      if (berhenti_[i] > 0.2) {
        // diam: kaki dihentikan di fase "kaki berdampingan" (terukur dari walk.dae: 2,17 s dan 5,08 s dari siklus 5,79 s), bukan
        // membeku di tengah langkah
        const double ph = std::fmod(st, kSiklus);
        const double tujuan = ph <= kDiam1 ? kDiam1 : (ph <= kDiam2 ? kDiam2 : kDiam1 + kSiklus);
        st += std::min(tujuan - ph, 4.0 * dt);
      } else {
        st += jarak * faktor_;
      }
      actors_[i]->SetScriptTime(st);
    }
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub_;
  event::ConnectionPtr update_;
  std::mutex mu_;
  std::vector<std::deque<Cap>> buf_;
  std::vector<physics::ActorPtr> actors_;
  std::vector<std::pair<double, double>> terakhir_;
  std::vector<double> berhenti_;
  double t_lalu_ = NAN;
  static constexpr double kSiklus = 5.7917, kDiam1 = 2.17, kDiam2 = 5.08;
  std::string prefix_, topic_;
  double faktor_, tinggi_, tunda_;
  bool cari_ = false;
};
GZ_REGISTER_WORLD_PLUGIN(ActorDriver)
}  // namespace gazebo
