/**
 * @file mainwindow.cpp
 * @date Oct 11, 2022
 * @author Zhan Fan Quek
 */

#include <spdlog/spdlog.h>

#include "flexiv/teleoperation/gui/mainwindow.hpp"
#include "./ui_mainwindow.h"

namespace {

constexpr double kDefaultTcpOffsetMaxX = 0.2;
constexpr double kDefaultTcpOffsetMinX = -0.2;
constexpr double kDefaultTcpOffsetMaxY = 0.2;
constexpr double kDefaultTcpOffsetMinY = -0.2;
constexpr double kDefaultTcpOffsetMaxZ = 0.2;
constexpr double kDefaultTcpOffsetMinZ = -0.2;

constexpr double kDisplayForceMaxValue = 50;
constexpr double kTranslationalDefaultScalingFactor = 0.1;
constexpr double kRotationalDefaultScalingFactor = 0.2;
}

namespace flexiv {
namespace teleoperation {

MainWindow::MainWindow(QWidget* parent)
: QMainWindow(parent)
, ui_(new Ui::MainWindow)
{
  ui_->setupUi(this);

  // Start time for state machine and status update
  connect(&timer_, SIGNAL(timeout()), this, SLOT(update()));
  timer_.start(30);

  // Haptic Device Initialization
  //=============================================================================
  // Check if device is connected
  device_count_ = device_handler_.getNumDevices();
  if (device_count_ == 0) {
    spdlog::info("No haptic device detected\n");
  } else if (device_count_ != 1) {
    spdlog::info("More than 1 haptic device detected\n");
  }

  // Print information of detected haptic devices
  for (unsigned int i = 0; i < device_count_; i++) {
    device_handler_.getDeviceSpecifications(device_info_, 0);
  }

  // Access the first device
  if (device_count_ > 0) {
    device_handler_.getDevice(device_, 0);

    device_->open();

    if (!device_->calibrate(true)) {
      spdlog::info("Haptic device calibration failed\n");
    }
  }

  // Initialize UI
  InitUI();

  // Set default parameters
  teleoperation_offset_max_.x() = kDefaultTcpOffsetMaxX;
  teleoperation_offset_max_.y() = kDefaultTcpOffsetMaxY;
  teleoperation_offset_max_.z() = kDefaultTcpOffsetMaxZ;
  teleoperation_offset_min_.x() = kDefaultTcpOffsetMinX;
  teleoperation_offset_min_.y() = kDefaultTcpOffsetMinY;
  teleoperation_offset_min_.z() = kDefaultTcpOffsetMinZ;
}

MainWindow::~MainWindow()
{
  delete ui_;
}

void MainWindow::update()
{
  // Run state machine
  switch (state_machine_) {

    case SM_DISCONNECT: {

      if (robot_ptr_ != nullptr) {
        if (robot_ptr_->connected()) {
          state_machine_ = SM_IDLE;
        }
      }

      break;
    }

    case SM_IDLE: {
      break;
    }

    case SM_FREEDRIVE_INIT: {

      // Set operation mode to primitive execution mode
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      state_machine_ = SM_FREEDRIVE_CALISENSOR;

      break;
    }

    case SM_FREEDRIVE_CALISENSOR: {

      // Execute primitive
      robot_ptr_->ExecutePrimitive("ZeroFTSensor", {
                                                       {"dataCollectionTime", 0.1},
                                                       {"enableStaticCheck", false},
                                                   });
      state_machine_ = SM_FREEDRIVE_WAITCALISENSOR;
      break;
    }

    case SM_FREEDRIVE_WAITCALISENSOR: {
      if (std::get<int>(robot_ptr_->primitive_states()["terminated"])) {
        robot_ptr_->ExecutePrimitive("FloatingJoint",
            {{"floatingJoint", std::vector<double> {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0}},
                {"dampingLevel", std::vector<double> {20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
                {"responseTorque", std::vector<double> {2.0, 2.0, 2.0, 2.0, 1.0, 1.0, 0.5}}});

        state_machine_ = SM_FREEDRIVE;
      }

      break;
    }

    case SM_FREEDRIVE: {
      break;
    }

    case SM_FREEDRIVE_EXIT: {
      // Set operation mode to Idle
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);
      state_machine_ = SM_IDLE;
      break;
    }

    case SM_TELEOP_INIT: {
      // Set operation mode to primitive execution mode
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      state_machine_ = SM_TELEOP_CALIFORCESENSOR;

      on_get_lockx_button_checked();
      on_get_locky_button_checked();
      on_get_lockz_button_checked();
      on_get_lockrx_button_checked();
      on_get_lockry_button_checked();
      on_get_lockrz_button_checked();
      on_spacemouse_rbutton_selected();
      on_omega3_rbutton_selected();
      
      // Lock Axis settings
      // =============================================================================
      lock_status = "Lock Status: ";
      
      if (lock_x) {
        lock_status.append("X Locked, "); 
      }
      if (lock_y) {
        lock_status.append("Y Locked, ");
      }
      if (lock_z) {
        lock_status.append("Z Locked, ");
      }
      if (lock_rx) {
        lock_status.append("RX Locked, ");
      }
      if (lock_ry) {
        lock_status.append("RY Locked, ");
      }
      if (lock_rz) {
        lock_status.append("RZ Locked, ");
      }

      ui_->testlabel->setText(lock_status);

      if (selected_device_type == 0) {
        ui_->testlabel1->setText("Selected Control Device: SpaceMouse");
      } else if (selected_device_type == 1) {
        ui_->testlabel1->setText("Selected Control Device: Omega3");
      }

      spdlog::info("Moving to state SM_TELEOP_CALIFORCESENSOR");
      break;
    }

    case SM_TELEOP_CALIFORCESENSOR: {
      // Execute primitive
      robot_ptr_->ExecutePrimitive("ZeroFTSensor", {
                                                       {"dataCollectionTime", 0.1},
                                                       {"enableStaticCheck", false},
                                                   });
      state_machine_ = SM_TELEOP_WAITCALISENSOR;
      spdlog::info("Moving to state SM_TELEOP_WAITCALISENSOR");
      break;
    }

    case SM_TELEOP_WAITCALISENSOR: {
      if (std::get<int>(robot_ptr_->primitive_states()["terminated"])) {
        state_machine_ = SM_TELEOP_PREPROCESS;
        spdlog::info("Moving to state SM_TELEOP_PREPROCESS");
      }

      break;
    }

    case SM_TELEOP_PREPROCESS: {

      // Update teleoperation pose command to the current pose
      flexiv::rdk::RobotStates robot_states = robot_ptr_->states();

      // ==== Pre-processing before running teleoperation ====
      // Initial Reference Pose
      //=============================================================================
      // Save current robot TCP position and rotation as the first reference position and rotation
      for (size_t i = 0; i < k_cartPositionDofs; i++) {
        teleoperation_target_pose_.pos[i] = robot_states.tcp_pose[i];
        teleoperation_start_pose_.pos[i] = robot_states.tcp_pose[i];
      }
      Eigen::Quaterniond q(robot_states.tcp_pose[3], robot_states.tcp_pose[4],
          robot_states.tcp_pose[5], robot_states.tcp_pose[6]);
      teleoperation_target_pose_.rot = q.toRotationMatrix();
      teleoperation_start_pose_.rot = q.toRotationMatrix();

      // Set the offset pose to identity
      teleoperation_offset_pose.pos = Eigen::Vector3d::Zero();
      teleoperation_offset_pose.rot = Eigen::Matrix3d::Identity();

      // Cartesian stiffness
      //=============================================================================
      // Set operation mode to NRT
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_CARTESIAN_MOTION_FORCE);

      // Set slave Cartesian stiffness
      translational_stiffness_ = ui_->teleop_translational_stiffness_doubleSpinBox->value();
      rotational_stiffness_ = ui_->teleop_rotational_stiffness_doubleSpinBox->value();
      std::array<double, flexiv::rdk::kCartDoF> cartesian_stiffness
          = {translational_stiffness_, translational_stiffness_, translational_stiffness_,
              rotational_stiffness_, rotational_stiffness_, rotational_stiffness_};
      robot_ptr_->SetCartesianImpedance(cartesian_stiffness);

      // Workspace offset
      //=============================================================================
      teleoperation_offset_max_.x() = ui_->max_x_offset_doubleSpinBox->value();
      teleoperation_offset_max_.y() = ui_->max_y_offset_doubleSpinBox->value();
      teleoperation_offset_max_.z() = ui_->max_z_offset_doubleSpinBox->value();

      teleoperation_offset_min_.x() = ui_->min_x_offset_doubleSpinBox->value();
      teleoperation_offset_min_.y() = ui_->min_y_offset_doubleSpinBox->value();
      teleoperation_offset_min_.z() = ui_->min_z_offset_doubleSpinBox->value();

      // Translation and rotation scaling
      //=============================================================================
      translational_scaling_ = ui_->motion_translation_scale_doubleSpinBox->value();
      rotational_scaling_ = ui_->motion_rotation_scale_doubleSpinBox->value();

      // Max contact wrench
      //=============================================================================
      max_contact_force_x_ = ui_->max_tcp_force_x_doubleSpinBox->value();
      max_contact_force_y_ = ui_->max_tcp_force_y_doubleSpinBox->value();
      max_contact_force_z_ = ui_->max_tcp_force_z_doubleSpinBox->value();
      std::array<double, flexiv::rdk::kCartDoF> max_contact_wrench
          = {max_contact_force_x_, max_contact_force_y_, max_contact_force_y_, 40, 40, 40};
      robot_ptr_->SetMaxContactWrench(max_contact_wrench);

      state_machine_ = SM_TELEOP;
      spdlog::info("Starting teleoperation");
      spdlog::info("Number of Devices: {}", device_count_);
      spdlog::info("Device Model: {}", device_info_.m_modelName);

      // Record Current Device Pose if user selected Omega3 button
      if (selected_device_type == 1) {
        // Omega3 records current device position
        device_->getPosition(teleoperation_omega3_recorded_pose_.pos);
        device_->getRotation(teleoperation_omega3_recorded_pose_.rot);
      }

      // Setup thread for teleoperation
      thread_teleoperation_
          = std::make_unique<std::thread>(std::bind(&MainWindow::RunTeleoperation, this));

      break;
    }

    case SM_TELEOP: {
      // Update display forces
      ui_->force_lcdNumber->display(display_force_norm_);
      ui_->force_progressBar->setValue(display_force_percentage_);
      break;
    }

    case SM_TELEOP_EXIT: {

      // Wait for thread to join
      thread_teleoperation_->join();

      // Set operation mode to Idle
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);

      state_machine_ = SM_IDLE;
      break;
    }

    case SM_MOVEHOME_INIT: {
      // Set operation mode to plan execution mode
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);

      if (elbow_config == 1 || elbow_config == 3) {
        spdlog::error("Invalid elbow configuration");
        state_machine_ = SM_MOVEHOME_EXIT;
        break;
      } 

      // Robot run free drive
      try {
        robot_ptr_->ExecutePlan(ui_->home_plan_name_lineEdit->text().toStdString());
      } catch (const std::exception& e) {
        spdlog::error(e.what());
      }

      state_machine_ = SM_MOVEHOME_RUNPLAN_WAITFORFINISH;
      break;
    }

    case SM_MOVEHOME_RUNPLAN_WAITFORFINISH: {
      if (!robot_ptr_->busy()) {
        state_machine_ = SM_MOVEHOME_EXIT;
      }
      break;
    }

    case SM_MOVEHOME_EXIT: {

      ui_->set_idle_button->setEnabled(false);
      ui_->set_freedrive_button->setEnabled(true);
      ui_->set_move_home_button->setEnabled(true);
      ui_->set_move_pose_1_button->setEnabled(true);
      ui_->set_teleoperation_button->setEnabled(true);

      // Set operation mode to Idle
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);
      state_machine_ = SM_IDLE;
      break;
    }

    case SM_MOVEPOSE_INIT: {
       // Set operation mode to plan execution mode
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);

      if (elbow_config == 1 || elbow_config == 3) {
          spdlog::error("Invalid elbow configuration");
          state_machine_ = SM_MOVEPOSE_EXIT;
          break;
      } 

      // Robot run free drive
      try {
        robot_ptr_->ExecutePlan(ui_->pose1_plan_name_lineEdit->text().toStdString());
      } catch (const std::exception& e) {
        spdlog::error(e.what());
      }

      state_machine_ = SM_MOVEPOSE_RUNPLAN_WAITFORFINISH;
      break;
    }

    case SM_MOVEPOSE_RUNPLAN_WAITFORFINISH:
    {
      if (!robot_ptr_->busy()) {
        state_machine_ = SM_MOVEPOSE_EXIT;
      }
      break;
    }

    case SM_MOVEPOSE_EXIT:
    {
      ui_->set_idle_button->setEnabled(false);
      ui_->set_freedrive_button->setEnabled(true);
      ui_->set_move_home_button->setEnabled(true);
      ui_->set_move_pose_1_button->setEnabled(true);
      ui_->set_teleoperation_button->setEnabled(true);

      // Set operation mode to Idle
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);
      state_machine_ = SM_IDLE;
      break;
    }

    case SM_MOVEELBOW_INIT: {
      // Set operation mode to plan execution mode
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);

      // Robot run elbow motion 
      try {
        if (elbow_config == 1) {
          robot_ptr_->ExecutePlan(ui_->elbow1_plan_name_lineEdit->text().toStdString());
        } else if (elbow_config == 2) {
          robot_ptr_->ExecutePlan(ui_->elbow2_plan_name_lineEdit->text().toStdString());
        } else if (elbow_config == 3) {
          robot_ptr_->ExecutePlan(ui_->elbow3_plan_name_lineEdit->text().toStdString());
        } else {
          spdlog::error("Invalid elbow configuration");
        }
      } catch (const std::exception& e) {
        spdlog::error(e.what());
      }

      state_machine_ = SM_MOVEELBOW_RUNPLAN_WAITFORFINISH;
      break;
    }

    case SM_MOVEELBOW_RUNPLAN_WAITFORFINISH: {
      if (!robot_ptr_->busy()) {
        state_machine_ = SM_MOVEELBOW_EXIT;
      }
      break;
    }

    case SM_MOVEELBOW_EXIT: {
      ui_->set_idle_button->setEnabled(false);
      ui_->set_freedrive_button->setEnabled(true);
      ui_->set_teleoperation_button->setEnabled(true);
      ui_->set_move_elbow_1_button->setEnabled(true);
      ui_->set_move_elbow_2_button->setEnabled(true);
      ui_->set_move_elbow_3_button->setEnabled(true);
      ui_->set_move_home_button->setEnabled(true);
      ui_->set_move_pose_1_button->setEnabled(true);

      // Set operation mode to Idle
      robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);
      state_machine_ = SM_IDLE;
      break;
    }

    default: {
      break;
    }
  }

  // Update the robot state and connection status
  if (robot_ptr_ != nullptr && robot_ptr_->connected()) {
    // Check whether E - stop is engaged if (m_rdkClient->isEstopReleased() == false)
    {
      UpdateRobotStatus(true, false);
    }

    // Check robot status
    if (robot_ptr_->operational()) {
      ui_->rdk_operational_status_label->setText("Ready");
      ui_->rdk_operational_status_label->setStyleSheet(
          QStringLiteral("QLabel{color: rgb(0, 255, 0);}"));
      UpdateRobotStatus(true, true);
    } else if (robot_ptr_->busy()) {
      ui_->rdk_operational_status_label->setText("Busy");
      ui_->rdk_operational_status_label->setStyleSheet(
          QStringLiteral("QLabel{color: rgb(255, 165, 0);}"));
    } else if (robot_ptr_->fault()) {
      ui_->rdk_operational_status_label->setText("Fault");
      ui_->rdk_operational_status_label->setStyleSheet(
          QStringLiteral("QLabel{color: rgb(255, 0, 0);}"));
      state_machine_ = SM_DISCONNECT;
      ui_->robot_mode_groupBox->setEnabled(false);
    } else if (robot_ptr_->recovery()) {
      ui_->rdk_operational_status_label->setText("Recovery");
      ui_->rdk_operational_status_label->setStyleSheet(
          QStringLiteral("QLabel{color: rgb(0, 0, 255);}"));
    } else {
      ui_->rdk_operational_status_label->setText("Not Enabled");
      ui_->rdk_operational_status_label->setStyleSheet(
          QStringLiteral("QLabel{color: rgb(211, 211, 211);}"));
      state_machine_ = SM_DISCONNECT;
      ui_->robot_mode_groupBox->setEnabled(false);
      UpdateRobotStatus(true, false);
    }
  } else {
    UpdateRobotStatus(false, false);
  }
}

void MainWindow::on_connect_rdk_button_clicked()
{
  // Check whether
  auto robot_sn = ui_->robot_sn_lineEdit->text().toStdString();

  if (robot_sn == "") {
    spdlog::error("Robot serial is empty");
  }

  InitRdkClient();
}

void MainWindow::on_set_idle_button_clicked()
{
  if (state_machine_ == SM_FREEDRIVE) {
    state_machine_ = SM_FREEDRIVE_EXIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(true);
    ui_->set_move_home_button->setEnabled(true);
    ui_->set_move_pose_1_button->setEnabled(true);
    ui_->set_teleoperation_button->setEnabled(true);
  } else if (state_machine_ == SM_TELEOP) {
    state_machine_ = SM_TELEOP_EXIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(true);
    ui_->set_move_home_button->setEnabled(true);
    ui_->set_move_pose_1_button->setEnabled(true);
    ui_->set_teleoperation_button->setEnabled(true);
    ui_->testlabel->setText("Lock Status: ");
  }
}

void MainWindow::on_set_move_home_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    state_machine_ = SM_MOVEHOME_INIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
  }
}

void MainWindow::on_set_move_pose_1_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    state_machine_ = SM_MOVEPOSE_INIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
  }
}

void MainWindow::on_set_freedrive_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    state_machine_ = SM_FREEDRIVE_INIT;

    ui_->set_idle_button->setEnabled(true);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
  }
}

void MainWindow::on_set_teleoperation_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    if (device_count_ > 0) {
      state_machine_ = SM_TELEOP_INIT;
      ui_->set_idle_button->setEnabled(true);
      ui_->set_freedrive_button->setEnabled(false);
      ui_->set_move_home_button->setEnabled(false);
      ui_->set_move_pose_1_button->setEnabled(false);
      ui_->set_teleoperation_button->setEnabled(false);
    } else {
      spdlog::error("No haptic device available. Unable to run teleoperation");
    }
  }
}

void MainWindow::on_get_lockx_button_checked()
{
  if (ui_->get_lockx_button->isChecked()) {
    lock_x = true;
  } else {
    lock_x = false;
  }
}

void MainWindow::on_get_locky_button_checked()
{
  if (ui_->get_locky_button->isChecked()) {
    lock_y = true;
  } else {
    lock_y = false;
  }
}

void MainWindow::on_get_lockz_button_checked()
{
  if (ui_->get_lockz_button->isChecked()) {
    lock_z = true;
  } else {
    lock_z = false;
  }
}

void MainWindow::on_get_lockrx_button_checked()
{
  if (ui_->get_lockrx_button->isChecked()) {
    lock_rx = true;
  } else {
    lock_rx = false;
  }
}

void MainWindow::on_get_lockry_button_checked()
{
  if (ui_->get_lockry_button->isChecked()) {
    lock_ry = true;
  } else {
    lock_ry = false;
  }
}

void MainWindow::on_get_lockrz_button_checked()
{
  if (ui_->get_lockrz_button->isChecked()) {
    lock_rz = true;
  } else {
    lock_rz = false;
  }
}

void MainWindow::on_set_move_elbow_1_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    elbow_config = 1;
    state_machine_ = SM_MOVEELBOW_INIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
    ui_->set_move_elbow_1_button->setEnabled(false);
    ui_->set_move_elbow_2_button->setEnabled(false);
    ui_->set_move_elbow_3_button->setEnabled(false);
  }
}

void MainWindow::on_set_move_elbow_2_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    elbow_config = 2;
    state_machine_ = SM_MOVEELBOW_INIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
    ui_->set_move_elbow_1_button->setEnabled(false);
    ui_->set_move_elbow_2_button->setEnabled(false);
    ui_->set_move_elbow_3_button->setEnabled(false);
  }
}

void MainWindow::on_set_move_elbow_3_button_clicked()
{
  if (state_machine_ == SM_IDLE) {
    elbow_config = 3;
    state_machine_ = SM_MOVEELBOW_INIT;

    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(false);
    ui_->set_move_home_button->setEnabled(false);
    ui_->set_move_pose_1_button->setEnabled(false);
    ui_->set_teleoperation_button->setEnabled(false);
    ui_->set_move_elbow_1_button->setEnabled(false);
    ui_->set_move_elbow_2_button->setEnabled(false);
    ui_->set_move_elbow_3_button->setEnabled(false);
  }
}

void MainWindow::on_spacemouse_rbutton_selected()
{
  if (ui_->spacemouse_rbutton_selected->isChecked()) {
    selected_device_type = 0;
  }
}

void MainWindow::on_omega3_rbutton_selected()
{
    if (ui_->omega3_rbutton_selected->isChecked()) {
    selected_device_type = 1;
  }
}

void MainWindow::InitUI()
{
  ui_->max_x_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMaxX);
  ui_->max_y_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMaxY);
  ui_->max_z_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMaxZ);
  ui_->min_x_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMinX);
  ui_->min_y_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMinY);
  ui_->min_z_offset_doubleSpinBox->setValue(kDefaultTcpOffsetMinZ);
}

void MainWindow::InitRdkClient()
{
  // Start RDK client
  try {
    // Instantiate robot interface
    robot_ptr_ = std::make_shared<flexiv::rdk::Robot>(ui_->robot_sn_lineEdit->text().toStdString());

    // Enable the robot
    EnableRobot();

  } catch (const std::exception& e) {
    spdlog::error(e.what());
  }
}

void MainWindow::EnableRobot()
{
  if (robot_ptr_ != nullptr) {
    try {
      // Clear fault on robot server if any
      if (robot_ptr_->fault()) {
        spdlog::warn("[RDK warning]: Fault occurred on robot server, trying to clear ...\n");
        // Try to clear the fault
        robot_ptr_->ClearFault();
        std::this_thread::sleep_for(std::chrono::seconds(2));
        // Check again
        if (robot_ptr_->fault()) {
          spdlog::error("[RDK error]: Fault cannot be cleared, exiting ...\n");
          return;
        }
        spdlog::info("[RDK info]: Fault on robot server is cleared\n");
      }

      // Enable robot server
      robot_ptr_->Enable();

      // Wait for the robot to become operational
      int seconds_waited = 0;
      do {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        if (++seconds_waited == 10) {
          spdlog::error(
              "[RDK error]: Robot is not operational. Please check that the E-stop is released, "
              "the robot is in Auto Remote mode and has no fault.\n");
          break;
        }
      } while (!robot_ptr_->operational());

      if (robot_ptr_->operational()) {
        spdlog::info("[RDK info]: Robot is operational\n");
      }

    } catch (const std::exception& e) {
      spdlog::error(e.what());
    }

    // Set control mode for robot
    robot_ptr_->SwitchMode(flexiv::rdk::Mode::IDLE);
    state_machine_ = SM_IDLE;

    // Set the UI
    ui_->robot_mode_groupBox->setEnabled(true);
    ui_->set_idle_button->setEnabled(false);
    ui_->set_freedrive_button->setEnabled(true);
    ui_->set_move_home_button->setEnabled(true);
    ui_->set_move_pose_1_button->setEnabled(true);
    ui_->set_teleoperation_button->setEnabled(true);
  }
}

void MainWindow::UpdateRobotStatus(bool flag_connected, bool flag_operational)
{
  if (flag_connected) {
    ui_->rdk_connection_status_label->setText("Connected");
    ui_->rdk_connection_status_label->setStyleSheet(
        QStringLiteral("QLabel{color: rgb(0, 255, 0);}"));
    if (flag_operational) {
      ui_->connect_rdk_button->setText("RDK Connected/Enabled");
      ui_->connect_rdk_button->setEnabled(false);
    } else {
      ui_->connect_rdk_button->setText("Enable Robot");
      ui_->connect_rdk_button->setEnabled(true);
    }
  } else {
    ui_->rdk_connection_status_label->setText("Disconnected");
    ui_->rdk_connection_status_label->setStyleSheet(
        QStringLiteral("QLabel{color: rgb(255, 0, 0);}"));
    ui_->connect_rdk_button->setText("Connect");
    ui_->connect_rdk_button->setEnabled(true);

    ui_->robot_mode_groupBox->setEnabled(false);
    ui_->set_idle_button->setEnabled(false);
  }
}

void MainWindow::RunTeleoperation()
{
  while ((state_machine_ == SM_TELEOP)) {
    // ============================
    // Display force value
    // ============================
    // Read current robot state
    auto robot_states = robot_ptr_->states();

    Eigen::Vector3d force_in_base(robot_states.ext_wrench_in_world[0],
        robot_states.ext_wrench_in_world[1], robot_states.ext_wrench_in_world[2]);

    display_force_norm_ = force_in_base.norm();

    double percentage_force_max = force_in_base.norm() / kDisplayForceMaxValue * 100;
    if (percentage_force_max > 100) {
      percentage_force_max = 100;
    }
    display_force_percentage_ = static_cast<int>(percentage_force_max);

    // ==================================
    // Haptic device input
    // ==================================
      // Read input from haptic device
    device_->getPosition(device_pose_.pos);
    device_->getRotation(device_pose_.rot);
    device_->getLinearVelocity(device_velocity_.head(k_cartPositionDofs));
    device_->getAngularVelocity(device_velocity_.tail(k_cartOrientationDofs));

    // Filter device velocity
    for (size_t i = 0; i < k_cartPoseDofs; i++) {
      device_velocity_filtered_[i] = 0.8 * device_velocity_filtered_[i] + 0.2 * device_velocity_[i];
    }

    auto linear_velocity_filtered = device_velocity_filtered_.head(k_cartPositionDofs);
    auto angular_velocity_filtered = device_velocity_filtered_.tail(k_cartOrientationDofs);

    //=============================
    // Lock axis if needed
    //=============================
      if (lock_x) {
        linear_velocity_filtered[0] = 0.0; 
      }
      if (lock_y) {
        linear_velocity_filtered[1] = 0.0; 
      }
      if (lock_z) {
        linear_velocity_filtered[2] = 0.0; 
      }
      if (lock_rx) {
        angular_velocity_filtered[0] = 0.0;
      }
      if (lock_ry) {
        angular_velocity_filtered[1] = 0.0;
      }
      if (lock_rz) {
        angular_velocity_filtered[2] = 0.0;
      }

    // ============================
    // Limit velocity due to force
    // ============================
    // Get the current robot position
    Eigen::Vector3d robot_current_position(
        robot_states.tcp_pose[0], robot_states.tcp_pose[1], robot_states.tcp_pose[2]);

    // Get the difference between target position and current position
    Eigen::Vector3d robot_target_position(teleoperation_target_pose_.pos.x(),
        teleoperation_target_pose_.pos.y(), teleoperation_target_pose_.pos.z());
    Eigen::Vector3d position_difference = robot_current_position - robot_target_position;

    double position_difference_norm = position_difference.norm();
    double boundary_norm = kDisplayForceMaxValue / translational_stiffness_;

    if (position_difference_norm >= boundary_norm) {
      Eigen::Vector3d position_difference_direction_vector
          = position_difference / position_difference.norm();

      // Only accept linear velocity that is pointing to the robot actual position
      double norm_in_direction_towards_robot
          = linear_velocity_filtered.dot(position_difference_direction_vector);

      if (norm_in_direction_towards_robot > 0) {
        linear_velocity_filtered
            = norm_in_direction_towards_robot * position_difference_direction_vector;
      } else {
        linear_velocity_filtered.setZero();
      }
    }

    // ============================
    // Integrate linear velocity
    // ============================
    // Integrate linear velocity to get new TCP position
    if (selected_device_type == 0) {
      teleoperation_offset_pose.pos.x() += linear_velocity_filtered(0) * k_loopPeriod * -1.0
                                          * kTranslationalDefaultScalingFactor
                                          * translational_scaling_;
      teleoperation_offset_pose.pos.y() += linear_velocity_filtered(1) * k_loopPeriod * -1.0
                                          * kRotationalDefaultScalingFactor * translational_scaling_;
      teleoperation_offset_pose.pos.z()
          += linear_velocity_filtered(2) * k_loopPeriod * 0.1 * translational_scaling_;

      // Limit slave Tcp pose offset to within a bound
      if (teleoperation_offset_pose.pos.x() >= teleoperation_offset_max_.x()) {
        teleoperation_offset_pose.pos.x() = teleoperation_offset_max_.x();
      } else if (teleoperation_offset_pose.pos.x() <= teleoperation_offset_min_.x()) {
        teleoperation_offset_pose.pos.x() = teleoperation_offset_min_.x();
      }

      if (teleoperation_offset_pose.pos.y() >= teleoperation_offset_max_.y()) {
        teleoperation_offset_pose.pos.y() = teleoperation_offset_max_.y();
      } else if (teleoperation_offset_pose.pos.y() <= teleoperation_offset_min_.y()) {
        teleoperation_offset_pose.pos.y() = teleoperation_offset_min_.y();
      }

      if (teleoperation_offset_pose.pos.z() >= teleoperation_offset_max_.z()) {
        teleoperation_offset_pose.pos.z() = teleoperation_offset_max_.z();
      } else if (teleoperation_offset_pose.pos.z() <= teleoperation_offset_min_.z()) {
        teleoperation_offset_pose.pos.z() = teleoperation_offset_min_.z();
      }
    } else if (selected_device_type == 1) {
      // For Omega3, we treat the device position as the teleoperation offset directly
      teleoperation_offset_pose.pos = device_pose_.pos - teleoperation_omega3_recorded_pose_.pos;
    }

    // ============================
    // Integrate angular velocity
    // ============================
    // Integrate angular velocity to get new TCP orientation
    if (selected_device_type == 0) {
      Eigen::AngleAxisd angle_axis;
      double angular_velocity_norm = angular_velocity_filtered.norm();
      if (angular_velocity_norm <= k_epsilon) {
        angle_axis.angle() = 0;
        angle_axis.axis() = {0, 0, 1};
      } else {
        angle_axis.angle() = angular_velocity_norm * k_loopPeriod * 0.1 * rotational_scaling_;
        Eigen::Vector3d axis = angular_velocity_filtered / angular_velocity_norm;
        angle_axis.axis().x() = axis.x() * -1.0;
        angle_axis.axis().y() = axis.y() * -1.0;
        angle_axis.axis().z() = axis.z();
      }
      teleoperation_offset_pose.rot = angle_axis.toRotationMatrix() * teleoperation_offset_pose.rot;

      // Limit slave rotation
      Eigen::AngleAxisd slave_rotation_angle_axis;
      slave_rotation_angle_axis.fromRotationMatrix(teleoperation_offset_pose.rot);

      if (slave_rotation_angle_axis.angle() >= M_PI / 4) {
        slave_rotation_angle_axis.angle() = M_PI / 4;
      }
      teleoperation_offset_pose.rot = slave_rotation_angle_axis.toRotationMatrix();
    } else if (selected_device_type == 1) {
      // For Omega3, we treat the device rotation as the teleoperation offset directly
      teleoperation_offset_pose.rot = device_pose_.rot * teleoperation_omega3_recorded_pose_.rot.inverse();
    }

    // ============================
    // Calculate the target pose
    // ============================
    // Set target TCP pose
    teleoperation_target_pose_.pos = teleoperation_start_pose_.pos + teleoperation_offset_pose.pos;
    teleoperation_target_pose_.rot = teleoperation_offset_pose.rot * teleoperation_start_pose_.rot;

    // ============================
    // Send target tcp pose to robot
    // ============================
    // Form pose vector
    std::array<double, flexiv::rdk::kPoseSize> target_tcp_pose;
    for (size_t i = 0; i < 3; i++) {
      target_tcp_pose[i] = teleoperation_target_pose_.pos[i];
    }
    Eigen::Quaterniond target_quat(teleoperation_target_pose_.rot);
    target_tcp_pose[3] = target_quat.w();
    target_tcp_pose[4] = target_quat.x();
    target_tcp_pose[5] = target_quat.y();
    target_tcp_pose[6] = target_quat.z();

    // ==================================
    // Teleoperation
    // ==================================
    robot_ptr_->SendCartesianMotionForce(
        target_tcp_pose, {}, {}, m_translationVelLimit, m_rotationVelLimit);
    
    if (selected_device_type == 0) {
      // For SpaceMouse, we send zero force back to the device
      device_->setForceAndTorqueAndGripperForce(
          Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), 0);
    } else if (selected_device_type == 1) {
      // For Omega3, we can send the detected TCP Force to the device. Moments not supported for device.
      device_->setForceAndTorqueAndGripperForce(
          Eigen::Vector3d(force_in_base(0), force_in_base(1), force_in_base(2)), Eigen::Vector3d(0, 0, 0), 0);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  spdlog::info("Exiting teleoperation");
}

} /* namespace teleoperation */
} /* namespace flexiv */
