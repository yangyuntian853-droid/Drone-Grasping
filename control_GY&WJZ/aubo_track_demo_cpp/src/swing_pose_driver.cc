// swing_pose_driver.cc —— 在物理步里直接驱动摆动目标，绕开 ROS/服务往返。
//
// ============================================================================
// 一、这个插件解决什么问题
// ============================================================================
// 用 ROS 侧的 /world/empty/set_pose 服务搬方块，一次往返约 55 ms，
// 驱动频率只能到约 17 Hz，且受 rclpy 执行器与 GIL 影响，抖动明显。
//
// 本插件不走 ROS：每个物理步（PreUpdate）按仿真时间算出方块应在的位置，
// 直接写位姿指令。频率 = 物理步频（1 ms 世界实测 1000 Hz，4 ms 世界 250 Hz）。
//
// 借鉴自 control 仓库的 plugins/kin_joint_driver.cc —— 同样是"跳过控制器栈，
// 把指令直接写进仿真实体"。
//
// ============================================================================
// 二、Gazebo 系统插件的关键概念
// ============================================================================
//   gz::sim::System        插件基类，与下面的接口一起实现
//   ISystemConfigure       加载时调用一次，读 <plugin> 里的参数
//   ISystemPreUpdate       每物理步、求解器之前调用（此时改位姿本步即生效）
//   EntityComponentManager 仿真实体的数据库，读写组件都通过它
//   gz::sim::Model         把 Entity 包成模型对象，提供 SetWorldPoseCmd
//   components::PoseCmd    位姿指令组件，物理引擎在本步应用
//
//   参数来自 SDF 的 <plugin> 标签，例如：
//     <plugin filename="libswing_pose_driver.so" name="swing::PoseDriver">
//       <pivot>0.59 0 1.15</pivot>
//       <length>0.65</length>
//       <amplitude_deg>5.0</amplitude_deg>
//     </plugin>
//
// ============================================================================
// 三、include 说明
// ============================================================================
//   gz/math/Pose3.hh             位姿类型（位置 + 四元数）
//   gz/plugin/Register.hh        注册插件的宏 GZ_ADD_PLUGIN
//   gz/sim/Model.hh              模型对象，SetWorldPoseCmd 在这里
//   gz/sim/System.hh             插件基类与回调接口
//   gz/sim/Util.hh               通用工具
//   gz/sim/components/PoseCmd.hh 位姿指令组件
//   <cmath> <fstream> <memory> <string>
//                                数学、写频率日志、智能指针、字符串
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <cmath>
#include <fstream>
#include <memory>
#include <string>

namespace swing
{
class PoseDriver : public gz::sim::System,
                   public gz::sim::ISystemConfigure,
                   public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager & /*_eventMgr*/) override
  {
    this->model = gz::sim::Model(_entity);
    if (!this->model.Valid(_ecm))
    {
      gzerr << "[swing::PoseDriver] 必须挂在 model 上" << std::endl;
      return;
    }

    if (_sdf->HasElement("pivot"))
      this->pivot = _sdf->Get<gz::math::Vector3d>("pivot");
    if (_sdf->HasElement("length"))
      this->length = _sdf->Get<double>("length");
    if (_sdf->HasElement("amplitude_deg"))
      this->amp = _sdf->Get<double>("amplitude_deg") * M_PI / 180.0;
    if (_sdf->HasElement("phase"))
      this->phase = _sdf->Get<double>("phase");
    if (_sdf->HasElement("rotate_with_rod"))
      this->rotate = _sdf->Get<bool>("rotate_with_rod");

    this->period = 2.0 * M_PI * std::sqrt(this->length / this->gravity);

    this->logFile.open("/tmp/swing_rate.txt", std::ios::trunc);
    truthFile.open("/tmp/swing_truth.csv", std::ios::trunc);
    truthFile.precision(12);truthFile<<"t,x,y,z,cmd_x,cmd_y,cmd_z\n";

    gzmsg << "[swing::PoseDriver] pivot=[" << this->pivot << "] L=" << this->length
          << " A=" << this->amp * 180.0 / M_PI << "deg  T=" << this->period
          << "s" << std::endl;
    this->ready = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;

    const double t = std::chrono::duration<double>(_info.simTime).count();
    const double theta =
        this->amp * std::sin(2.0 * M_PI * t / this->period + this->phase);

    gz::math::Pose3d pose;
    pose.Pos().Set(
        this->pivot.X() + this->length * std::sin(theta),
        this->pivot.Y(),
        this->pivot.Z() - this->length * std::cos(theta));

    if (this->rotate)
    {
      // 绕 y 轴转 −θ，让方块跟着摆杆一起倾斜
      pose.Rot() = gz::math::Quaterniond(std::cos(-theta / 2.0), 0.0,
                                         std::sin(-theta / 2.0), 0.0);
    }

    this->model.SetWorldPoseCmd(_ecm, pose);
    if(t-lastTruth>=.02){
      auto actual=gz::sim::worldPose(this->model.Entity(),_ecm).Pos();
      truthFile<<t<<','<<actual.X()<<','<<actual.Y()<<','<<actual.Z()<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Pos().Z()<<'\n';
      lastTruth=t;
    }

    // 每秒报告一次驱动次数，用来验证"跟随物理步长"而不是服务往返
    ++this->ticks;
    if (t - this->lastReport >= 1.0)
    {
      gzmsg << "[swing::PoseDriver] 驱动频率 = " << this->ticks / (t - this->lastReport)
            << " Hz（近 "
            << static_cast<int>(std::lround(this->ticks)) << " 次 / "
            << (t - this->lastReport) << " s）" << std::endl;
      // 同时写文件：ros2 launch 不一定能捕获 gz 的 stdout
      if (this->logFile.is_open())
      {
        this->logFile << t << " " << (this->ticks / (t - this->lastReport))
                      << std::endl;
        this->logFile.flush();
      }
      this->ticks = 0;
      truthFile.flush();
      this->lastReport = t;
    }

    if (this->firstTick)
    {
      this->firstTick = false;
      gzmsg << "[swing::PoseDriver] 开始驱动（simTime 起算，T=" << this->period
            << "s）" << std::endl;
    }
  }

private:
  gz::sim::Model model{gz::sim::kNullEntity};
  gz::math::Vector3d pivot{0.45, 0.0, 1.15};
  double length{0.65};
  double amp{5.0 * M_PI / 180.0};
  double phase{0.0};
  double period{1.62};
  double gravity{9.81};
  bool rotate{true};
  bool ready{false};
  bool firstTick{true};
  long ticks{0};
  double lastReport{0.0};
  std::ofstream logFile;
  std::ofstream truthFile;double lastTruth=-1.;
};
}  // namespace swing

GZ_ADD_PLUGIN(swing::PoseDriver, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
