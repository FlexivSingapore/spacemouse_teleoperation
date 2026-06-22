#ifndef MAINWINDOW_HPP
#define MAINWINDOW_HPP

/**
 * @file mainwindow.hpp
 * @date Oct 11, 2022
 * @author Zhan Fan Quek
 */

#include <memory>
#include <thread>
#include <QMainWindow>
#include <QTimer>
#include <QString>
#include <spdlog/spdlog.h>

#include <flexiv/rdk/data.hpp>
#include <flexiv/rdk/robot.hpp>

#include "flexiv/teleoperation/data_types.hpp"
#include <flexiv/teleoperation/devices/HapticDeviceHandler.hpp>
#include <flexiv/teleoperation/devices/GenericHapticDevice.hpp>

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

namespace flexiv {
namespace teleoperation {

/** State machine states */
enum StateMachine
{
  SM_DISCONNECT,
  SM_IDLE, ///< Idle mode, waiting for command

  SM_FREEDRIVE_INIT,
  SM_FREEDRIVE_CALISENSOR,     ///< Run force sensor calibration
  SM_FREEDRIVE_WAITCALISENSOR, ///< Wait for force sensor calibration to finish
  SM_FREEDRIVE,
  SM_FREEDRIVE_EXIT, ///< Exiting freedrive

  SM_TELEOP_INIT,
  SM_TELEOP_CALIFORCESENSOR,
  SM_TELEOP_WAITCALISENSOR,
  SM_TELEOP_PREPROCESS,
  SM_TELEOP,
  SM_TELEOP_EXIT,

  SM_MOVEHOME_INIT,
  SM_MOVEHOME_RUNPLAN_WAITFORFINISH,
  SM_MOVEHOME_EXIT,

  SM_MOVEPOSE_INIT,
  SM_MOVEPOSE_RUNPLAN_WAITFORFINISH,
  SM_MOVEPOSE_EXIT,

  SM_MOVEELBOW_INIT,
  SM_MOVEELBOW_RUNPLAN_WAITFORFINISH,
  SM_MOVEELBOW_EXIT,
};

class MainWindow : public QMainWindow
{
  Q_OBJECT

public:
  MainWindow(QWidget* parent = nullptr);
  ~MainWindow();

private slots:
  void update();

  void on_connect_rdk_button_clicked();
  void on_set_idle_button_clicked();
  void on_set_move_home_button_clicked();
  void on_set_move_pose_1_button_clicked();
  void on_set_freedrive_button_clicked();
  void on_set_teleoperation_button_clicked();

  void on_get_lockx_button_checked();
  void on_get_locky_button_checked();
  void on_get_lockz_button_checked();
  void on_get_lockrx_button_checked();
  void on_get_lockry_button_checked();
  void on_get_lockrz_button_checked();

  void on_set_move_elbow_1_button_clicked();
  void on_set_move_elbow_2_button_clicked();
  void on_set_move_elbow_3_button_clicked();

  void on_spacemouse_rbutton_selected();
  void on_omega3_rbutton_selected();


private:
  // User interface
  Ui::MainWindow* ui_;

  // Timer for periodic update
  QTimer timer_;

  // ================== Haptic device ========================
  // Handler for haptic devices
  HapticDeviceHandler device_handler_;

  // Shared pointer to haptic device interface managed by m_deviceHandle
  GenericHapticDevicePtr device_;

  // Haptic device specs
  HapticDeviceInfo device_info_;

  // Number of haptic device
  unsigned int device_count_ = 0;

  // Haptic device pose
  Pose device_pose_;

  // Haptic device velocity
  Vec6d device_velocity_ = Vec6d::Zero();

  // Haptic device linear velocity after filter
  Vec6d device_velocity_filtered_ = Vec6d::Zero();

  // ========================= Teleoperation =======================
  // Robot pointer
  std::shared_ptr<flexiv::rdk::Robot> robot_ptr_ = nullptr;

  // State machine for robot
  StateMachine state_machine_ = SM_DISCONNECT;

  // Teleoperation target TCP pose
  Pose teleoperation_target_pose_;

  // Teleoperation start TCP pose
  Pose teleoperation_start_pose_;

  // Teleoperation TCP pose offset
  Pose teleoperation_offset_pose;

  // Teleoperation recorded pose for Omega3
  Pose teleoperation_omega3_recorded_pose_;

  // Maximum and minimum offset position
  Eigen::Vector3d teleoperation_offset_max_;
  Eigen::Vector3d teleoperation_offset_min_;

  // Translational and rotational Cartesian stiffness
  double translational_stiffness_ = 400;
  double rotational_stiffness_ = 100;

  // Maximum contact force
  double max_contact_force_x_ = 5.0;
  double max_contact_force_y_ = 5.0;
  double max_contact_force_z_ = 5.0;

  // Translation and rotational scaling
  double translational_scaling_ = 1.0;
  double rotational_scaling_ = 1.0;

  // Translation and rotational velocity limit
  double m_translationVelLimit = 0.5;
  double m_rotationVelLimit = 0.6;

  // Display forces information
  int display_force_percentage_ = 0;
  double display_force_norm_ = 0;

  //Lock & Unlock Translation and Rotation
  bool lock_x = false;
  bool lock_y = false;
  bool lock_z = false;
  bool lock_rx = false;
  bool lock_ry = false;
  bool lock_rz = false;
  QString lock_status;

  //Elbow pose
  int elbow_config = 0;

  //Device Type Selected by User
  int selected_device_type = 0;

  // Thread for teleoperation
  std::unique_ptr<std::thread> thread_teleoperation_;

  void InitUI();

  void InitRdkClient();

  void EnableRobot();

  void UpdateRobotStatus(bool flag_connected, bool flag_operational);

  void RunTeleoperation();
};

} /* namespace teleoperation */
} /* namespace flexiv */

#endif // MAINWINDOW_HPP
