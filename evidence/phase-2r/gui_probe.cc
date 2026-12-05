// Gazebo 9 GUI-only instrumentation. No ROS or world state changes.
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <string>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <gazebo/rendering/Scene.hh>

namespace gazebo {
class PlayroomGuiProbe : public SystemPlugin {
  using Clock = std::chrono::steady_clock;
  public: void Load(int, char **) override {
    const char *path = std::getenv("PHASE2R_GUI_PROBE");
    if (!path) return;
    directory = path;
    rows.open(directory + "/frames.csv");
    rows << "monotonic_s,frames,ogre_avg_fps,width,height\n";
    start = Clock::now();
    pre = event::Events::ConnectPreRender(std::bind(&PlayroomGuiProbe::Before, this));
    post = event::Events::ConnectPostRender(std::bind(&PlayroomGuiProbe::After, this));
  }
  private: void Before() {
    auto camera = gui::get_active_camera();
    if (!camera || frameCount < 12 || waitFrames != 0 || frameCount % 12 != 0) return;
    std::ifstream command(directory + "/view.txt");
    std::string name;
    double x, y, z, roll, pitch, yaw;
    if (command >> name >> x >> y >> z >> roll >> pitch >> yaw && name != last) {
      last = name;
      camera->GetScene()->ShowOrigin(false);
      camera->SetWorldPose(ignition::math::Pose3d(x,y,z,roll,pitch,yaw));
      waitFrames = 8;
    }
  }
  private: void After() {
    auto camera = gui::get_active_camera();
    if (!camera) return;
    ++frameCount;
    const double elapsed = std::chrono::duration<double>(Clock::now()-start).count();
    if (elapsed-lastSample >= 1.0) {
      const double monotonic = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
      rows.precision(10);
      rows << monotonic << ',' << frameCount << ',' << camera->AvgFPS() << ','
           << camera->ImageWidth() << ',' << camera->ImageHeight() << std::endl;
      lastSample = elapsed;
    }
    if (waitFrames == 2) camera->SetCaptureDataOnce();
    if (waitFrames && --waitFrames == 0)
      camera->SaveFrame(directory + "/" + last + ".png");
  }
  private: std::string directory, last;
  private: std::ofstream rows;
  private: event::ConnectionPtr pre, post;
  private: Clock::time_point start;
  private: double lastSample = 0;
  private: unsigned frameCount = 0, waitFrames = 0;
};
GZ_REGISTER_SYSTEM_PLUGIN(PlayroomGuiProbe)
}
