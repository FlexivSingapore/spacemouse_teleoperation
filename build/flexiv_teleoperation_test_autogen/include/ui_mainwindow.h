/********************************************************************************
** Form generated from reading UI file 'mainwindow.ui'
**
** Created by: Qt User Interface Compiler version 5.15.3
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef UI_MAINWINDOW_H
#define UI_MAINWINDOW_H

#include <QtCore/QVariant>
#include <QtWidgets/QApplication>
#include <QtWidgets/QCheckBox>
#include <QtWidgets/QDoubleSpinBox>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QGroupBox>
#include <QtWidgets/QHBoxLayout>
#include <QtWidgets/QLCDNumber>
#include <QtWidgets/QLabel>
#include <QtWidgets/QLineEdit>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QProgressBar>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QRadioButton>
#include <QtWidgets/QSpacerItem>
#include <QtWidgets/QStatusBar>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QWidget>

QT_BEGIN_NAMESPACE

class Ui_MainWindow
{
public:
    QWidget *centralwidget;
    QGridLayout *gridLayout_2;
    QTabWidget *tabWidget_2;
    QWidget *tab_8;
    QVBoxLayout *verticalLayout_8;
    QWidget *widget;
    QVBoxLayout *verticalLayout_3;
    QGroupBox *groupBox_5;
    QVBoxLayout *verticalLayout;
    QGridLayout *gridLayout_24;
    QLabel *label_72;
    QLabel *rdk_operational_status_label;
    QLabel *rdk_connection_status_label;
    QLabel *label_71;
    QLabel *label_73;
    QLabel *robotMode_label;
    QGroupBox *groupBox_2;
    QGridLayout *gridLayout;
    QLabel *label;
    QPushButton *connect_rdk_button;
    QLineEdit *robot_sn_lineEdit;
    QRadioButton *omega3_rbutton_selected;
    QRadioButton *spacemouse_rbutton_selected;
    QGroupBox *robot_mode_groupBox;
    QVBoxLayout *verticalLayout_2;
    QPushButton *set_idle_button;
    QPushButton *set_freedrive_button;
    QPushButton *set_move_home_button;
    QPushButton *set_move_pose_1_button;
    QPushButton *set_teleoperation_button;
    QLabel *testlabel1;
    QGroupBox *groupBox;
    QHBoxLayout *horizontalLayout_2;
    QHBoxLayout *horizontalLayout;
    QPushButton *set_move_elbow_1_button;
    QPushButton *set_move_elbow_2_button;
    QPushButton *set_move_elbow_3_button;
    QGroupBox *groupBox_3;
    QGridLayout *gridLayout_10;
    QLCDNumber *force_lcdNumber;
    QProgressBar *force_progressBar;
    QLabel *label_29;
    QLabel *label_30;
    QGroupBox *groupBox_6;
    QGridLayout *gridLayout_8;
    QLabel *label_36;
    QLabel *label_37;
    QCheckBox *get_lockx_button;
    QCheckBox *get_lockrx_button;
    QCheckBox *get_locky_button;
    QCheckBox *get_lockry_button;
    QCheckBox *get_lockz_button;
    QCheckBox *get_lockrz_button;
    QLabel *testlabel;
    QWidget *tab_9;
    QVBoxLayout *verticalLayout_9;
    QGroupBox *groupBox_4;
    QVBoxLayout *verticalLayout_4;
    QTabWidget *tabWidget;
    QWidget *tab_6;
    QGridLayout *gridLayout_5;
    QLineEdit *home_plan_name_lineEdit;
    QLabel *label_39;
    QLineEdit *elbow1_plan_name_lineEdit;
    QSpacerItem *verticalSpacer_8;
    QLabel *label_40;
    QLabel *label_2;
    QLineEdit *pose1_plan_name_lineEdit;
    QLabel *label_38;
    QLabel *label_35;
    QLineEdit *elbow2_plan_name_lineEdit;
    QLineEdit *elbow3_plan_name_lineEdit;
    QWidget *tabCartesianStiffness;
    QGridLayout *gridLayout_6;
    QLabel *label_3;
    QDoubleSpinBox *teleop_translational_stiffness_doubleSpinBox;
    QLabel *label_6;
    QLabel *label_4;
    QLabel *label_5;
    QDoubleSpinBox *teleop_rotational_stiffness_doubleSpinBox;
    QSpacerItem *verticalSpacer_3;
    QWidget *tabWorkspace;
    QVBoxLayout *verticalLayout_5;
    QTabWidget *workspace_tabWidget;
    QWidget *tab_3;
    QGridLayout *gridLayout_3;
    QDoubleSpinBox *max_x_offset_doubleSpinBox;
    QLabel *label_11;
    QDoubleSpinBox *min_y_offset_doubleSpinBox;
    QLabel *label_13;
    QLabel *label_10;
    QLabel *label_8;
    QDoubleSpinBox *max_y_offset_doubleSpinBox;
    QLabel *label_15;
    QDoubleSpinBox *max_z_offset_doubleSpinBox;
    QLabel *label_17;
    QLabel *label_9;
    QLabel *label_12;
    QLabel *label_7;
    QLabel *label_16;
    QDoubleSpinBox *min_x_offset_doubleSpinBox;
    QLabel *label_14;
    QDoubleSpinBox *min_z_offset_doubleSpinBox;
    QLabel *label_18;
    QWidget *tab_4;
    QGridLayout *gridLayout_4;
    QLabel *label_24;
    QLabel *label_19;
    QDoubleSpinBox *maxRotXOffset_doubleSpinBox;
    QSpacerItem *verticalSpacer_2;
    QWidget *tab;
    QGridLayout *gridLayout_7;
    QLabel *label_21;
    QLabel *label_31;
    QDoubleSpinBox *max_tcp_force_y_doubleSpinBox;
    QSpacerItem *verticalSpacer_4;
    QLabel *label_32;
    QDoubleSpinBox *max_tcp_force_x_doubleSpinBox;
    QLabel *label_20;
    QLabel *label_33;
    QDoubleSpinBox *max_tcp_force_z_doubleSpinBox;
    QLabel *label_34;
    QWidget *tab_5;
    QGridLayout *gridLayout_9;
    QLabel *label_25;
    QLabel *label_22;
    QDoubleSpinBox *motion_rotation_scale_doubleSpinBox;
    QSpacerItem *verticalSpacer_5;
    QDoubleSpinBox *motion_translation_scale_doubleSpinBox;
    QLabel *label_23;
    QLabel *label_26;
    QDoubleSpinBox *motionTranslationLimit_doubleSpinBox;
    QLabel *label_27;
    QDoubleSpinBox *motionRotationLimit_doubleSpinBox;
    QLabel *label_28;
    QSpacerItem *verticalSpacer_6;
    QMenuBar *menubar;
    QStatusBar *statusbar;

    void setupUi(QMainWindow *MainWindow)
    {
        if (MainWindow->objectName().isEmpty())
            MainWindow->setObjectName(QString::fromUtf8("MainWindow"));
        MainWindow->resize(590, 923);
        MainWindow->setStyleSheet(QString::fromUtf8("*{\n"
"    color: rgb(40, 87, 128);\n"
"    background:none;\n"
"    background-color: rgb(235, 242, 248);\n"
"    font-family: \"Helvetica\";\n"
"    font-size: 10pt;\n"
"}\n"
"#MidContainer{\n"
"}\n"
"QFrame, QLabel {\n"
"}\n"
"\n"
"/* Set settings for line edit inputs*/\n"
"QLineEdit{\n"
"    border: 1px solid rgb(40, 87, 128);\n"
"    border-radius: 10px;\n"
"    background-color: rgb(255, 255, 255);\n"
"    padding-left: 20px;\n"
"    padding-right: 20px;\n"
"    color: rgb(40, 87, 128);\n"
"    font: bold;\n"
"    qproperty-alignment: AlignCenter;\n"
"}\n"
"QLineEdit:hover{\n"
"    border: 2px solid rgb(85,170,255);\n"
"}\n"
"QLineEdit:focus {\n"
"    border: 2px solid rgb(85,170,255);\n"
"}\n"
"\n"
"/* Set settings for push buttons*/\n"
"QPushButton{\n"
"    border: 1px solid;\n"
"    border-color: rgb(46, 103, 156);\n"
"    border-left: 1px solid;\n"
"    border-radius: 10px;\n"
"    padding-right: 20px;\n"
"    padding-left: 20px;\n"
"    padding-top: 5px;\n"
"    padding-bottom: 5px;\n"
"    margin: "
                        "1px;\n"
"    background-color: rgb(202, 222, 237);\n"
"    font: bold;\n"
"}\n"
"QPushButton:hover {\n"
"    border: 2px solid rgb(85,170,255);\n"
"}\n"
"QPushButton:focus {\n"
"    border: 2px solid rgb(85,170,255);\n"
"}\n"
"QPushButton:pressed{\n"
"    background-color: rgb(52, 113, 173);\n"
"}\n"
"QPushButton:disabled {\n"
"    color: grey;\n"
"    border-color: grey;\n"
"    background-color: none;\n"
"}\n"
"/* Set settings for treeview*/\n"
"QTreeView{\n"
"    border: 1px solid rgb(40, 87, 128);\n"
"    border-radius: 10px;\n"
"    background-color: rgb(255, 255, 255);\n"
"}\n"
""));
        centralwidget = new QWidget(MainWindow);
        centralwidget->setObjectName(QString::fromUtf8("centralwidget"));
        gridLayout_2 = new QGridLayout(centralwidget);
        gridLayout_2->setObjectName(QString::fromUtf8("gridLayout_2"));
        tabWidget_2 = new QTabWidget(centralwidget);
        tabWidget_2->setObjectName(QString::fromUtf8("tabWidget_2"));
        tab_8 = new QWidget();
        tab_8->setObjectName(QString::fromUtf8("tab_8"));
        verticalLayout_8 = new QVBoxLayout(tab_8);
        verticalLayout_8->setObjectName(QString::fromUtf8("verticalLayout_8"));
        widget = new QWidget(tab_8);
        widget->setObjectName(QString::fromUtf8("widget"));
        QSizePolicy sizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy.setHorizontalStretch(2);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(widget->sizePolicy().hasHeightForWidth());
        widget->setSizePolicy(sizePolicy);
        widget->setMinimumSize(QSize(550, 0));
        verticalLayout_3 = new QVBoxLayout(widget);
        verticalLayout_3->setObjectName(QString::fromUtf8("verticalLayout_3"));
        groupBox_5 = new QGroupBox(widget);
        groupBox_5->setObjectName(QString::fromUtf8("groupBox_5"));
        verticalLayout = new QVBoxLayout(groupBox_5);
        verticalLayout->setObjectName(QString::fromUtf8("verticalLayout"));
        gridLayout_24 = new QGridLayout();
        gridLayout_24->setObjectName(QString::fromUtf8("gridLayout_24"));
        gridLayout_24->setContentsMargins(6, 6, 6, 6);
        label_72 = new QLabel(groupBox_5);
        label_72->setObjectName(QString::fromUtf8("label_72"));
        QFont font;
        font.setFamily(QString::fromUtf8("Helvetica"));
        font.setPointSize(10);
        font.setBold(false);
        font.setWeight(50);
        label_72->setFont(font);

        gridLayout_24->addWidget(label_72, 1, 0, 1, 1);

        rdk_operational_status_label = new QLabel(groupBox_5);
        rdk_operational_status_label->setObjectName(QString::fromUtf8("rdk_operational_status_label"));
        rdk_operational_status_label->setFont(font);

        gridLayout_24->addWidget(rdk_operational_status_label, 1, 1, 1, 1);

        rdk_connection_status_label = new QLabel(groupBox_5);
        rdk_connection_status_label->setObjectName(QString::fromUtf8("rdk_connection_status_label"));
        rdk_connection_status_label->setFont(font);

        gridLayout_24->addWidget(rdk_connection_status_label, 0, 1, 1, 1);

        label_71 = new QLabel(groupBox_5);
        label_71->setObjectName(QString::fromUtf8("label_71"));
        label_71->setFont(font);

        gridLayout_24->addWidget(label_71, 0, 0, 1, 1);

        label_73 = new QLabel(groupBox_5);
        label_73->setObjectName(QString::fromUtf8("label_73"));
        label_73->setFont(font);

        gridLayout_24->addWidget(label_73, 2, 0, 1, 1);

        robotMode_label = new QLabel(groupBox_5);
        robotMode_label->setObjectName(QString::fromUtf8("robotMode_label"));
        robotMode_label->setFont(font);

        gridLayout_24->addWidget(robotMode_label, 2, 1, 1, 1);


        verticalLayout->addLayout(gridLayout_24);


        verticalLayout_3->addWidget(groupBox_5);

        groupBox_2 = new QGroupBox(widget);
        groupBox_2->setObjectName(QString::fromUtf8("groupBox_2"));
        gridLayout = new QGridLayout(groupBox_2);
        gridLayout->setObjectName(QString::fromUtf8("gridLayout"));
        label = new QLabel(groupBox_2);
        label->setObjectName(QString::fromUtf8("label"));

        gridLayout->addWidget(label, 0, 0, 1, 1);

        connect_rdk_button = new QPushButton(groupBox_2);
        connect_rdk_button->setObjectName(QString::fromUtf8("connect_rdk_button"));

        gridLayout->addWidget(connect_rdk_button, 2, 0, 1, 2);

        robot_sn_lineEdit = new QLineEdit(groupBox_2);
        robot_sn_lineEdit->setObjectName(QString::fromUtf8("robot_sn_lineEdit"));

        gridLayout->addWidget(robot_sn_lineEdit, 0, 1, 1, 1);

        omega3_rbutton_selected = new QRadioButton(groupBox_2);
        omega3_rbutton_selected->setObjectName(QString::fromUtf8("omega3_rbutton_selected"));
        omega3_rbutton_selected->setChecked(false);

        gridLayout->addWidget(omega3_rbutton_selected, 1, 1, 1, 1);

        spacemouse_rbutton_selected = new QRadioButton(groupBox_2);
        spacemouse_rbutton_selected->setObjectName(QString::fromUtf8("spacemouse_rbutton_selected"));
        spacemouse_rbutton_selected->setChecked(true);

        gridLayout->addWidget(spacemouse_rbutton_selected, 1, 0, 1, 1);


        verticalLayout_3->addWidget(groupBox_2);

        robot_mode_groupBox = new QGroupBox(widget);
        robot_mode_groupBox->setObjectName(QString::fromUtf8("robot_mode_groupBox"));
        robot_mode_groupBox->setEnabled(true);
        QSizePolicy sizePolicy1(QSizePolicy::Preferred, QSizePolicy::Expanding);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(robot_mode_groupBox->sizePolicy().hasHeightForWidth());
        robot_mode_groupBox->setSizePolicy(sizePolicy1);
        verticalLayout_2 = new QVBoxLayout(robot_mode_groupBox);
        verticalLayout_2->setObjectName(QString::fromUtf8("verticalLayout_2"));
        set_idle_button = new QPushButton(robot_mode_groupBox);
        set_idle_button->setObjectName(QString::fromUtf8("set_idle_button"));

        verticalLayout_2->addWidget(set_idle_button);

        set_freedrive_button = new QPushButton(robot_mode_groupBox);
        set_freedrive_button->setObjectName(QString::fromUtf8("set_freedrive_button"));

        verticalLayout_2->addWidget(set_freedrive_button);

        set_move_home_button = new QPushButton(robot_mode_groupBox);
        set_move_home_button->setObjectName(QString::fromUtf8("set_move_home_button"));

        verticalLayout_2->addWidget(set_move_home_button);

        set_move_pose_1_button = new QPushButton(robot_mode_groupBox);
        set_move_pose_1_button->setObjectName(QString::fromUtf8("set_move_pose_1_button"));

        verticalLayout_2->addWidget(set_move_pose_1_button);

        set_teleoperation_button = new QPushButton(robot_mode_groupBox);
        set_teleoperation_button->setObjectName(QString::fromUtf8("set_teleoperation_button"));
        set_teleoperation_button->setEnabled(true);

        verticalLayout_2->addWidget(set_teleoperation_button);

        testlabel1 = new QLabel(robot_mode_groupBox);
        testlabel1->setObjectName(QString::fromUtf8("testlabel1"));

        verticalLayout_2->addWidget(testlabel1);


        verticalLayout_3->addWidget(robot_mode_groupBox);

        groupBox = new QGroupBox(widget);
        groupBox->setObjectName(QString::fromUtf8("groupBox"));
        QSizePolicy sizePolicy2(QSizePolicy::Preferred, QSizePolicy::Maximum);
        sizePolicy2.setHorizontalStretch(0);
        sizePolicy2.setVerticalStretch(0);
        sizePolicy2.setHeightForWidth(groupBox->sizePolicy().hasHeightForWidth());
        groupBox->setSizePolicy(sizePolicy2);
        horizontalLayout_2 = new QHBoxLayout(groupBox);
        horizontalLayout_2->setObjectName(QString::fromUtf8("horizontalLayout_2"));
        horizontalLayout = new QHBoxLayout();
        horizontalLayout->setObjectName(QString::fromUtf8("horizontalLayout"));
        set_move_elbow_1_button = new QPushButton(groupBox);
        set_move_elbow_1_button->setObjectName(QString::fromUtf8("set_move_elbow_1_button"));

        horizontalLayout->addWidget(set_move_elbow_1_button);

        set_move_elbow_2_button = new QPushButton(groupBox);
        set_move_elbow_2_button->setObjectName(QString::fromUtf8("set_move_elbow_2_button"));

        horizontalLayout->addWidget(set_move_elbow_2_button);

        set_move_elbow_3_button = new QPushButton(groupBox);
        set_move_elbow_3_button->setObjectName(QString::fromUtf8("set_move_elbow_3_button"));

        horizontalLayout->addWidget(set_move_elbow_3_button);


        horizontalLayout_2->addLayout(horizontalLayout);


        verticalLayout_3->addWidget(groupBox);

        groupBox_3 = new QGroupBox(widget);
        groupBox_3->setObjectName(QString::fromUtf8("groupBox_3"));
        gridLayout_10 = new QGridLayout(groupBox_3);
        gridLayout_10->setObjectName(QString::fromUtf8("gridLayout_10"));
        force_lcdNumber = new QLCDNumber(groupBox_3);
        force_lcdNumber->setObjectName(QString::fromUtf8("force_lcdNumber"));
        force_lcdNumber->setDigitCount(4);

        gridLayout_10->addWidget(force_lcdNumber, 0, 2, 1, 1);

        force_progressBar = new QProgressBar(groupBox_3);
        force_progressBar->setObjectName(QString::fromUtf8("force_progressBar"));
        force_progressBar->setValue(24);

        gridLayout_10->addWidget(force_progressBar, 0, 1, 1, 1);

        label_29 = new QLabel(groupBox_3);
        label_29->setObjectName(QString::fromUtf8("label_29"));

        gridLayout_10->addWidget(label_29, 0, 0, 1, 1);

        label_30 = new QLabel(groupBox_3);
        label_30->setObjectName(QString::fromUtf8("label_30"));

        gridLayout_10->addWidget(label_30, 0, 3, 1, 1);


        verticalLayout_3->addWidget(groupBox_3);

        groupBox_6 = new QGroupBox(widget);
        groupBox_6->setObjectName(QString::fromUtf8("groupBox_6"));
        groupBox_6->setEnabled(true);
        QSizePolicy sizePolicy3(QSizePolicy::Expanding, QSizePolicy::Expanding);
        sizePolicy3.setHorizontalStretch(0);
        sizePolicy3.setVerticalStretch(0);
        sizePolicy3.setHeightForWidth(groupBox_6->sizePolicy().hasHeightForWidth());
        groupBox_6->setSizePolicy(sizePolicy3);
        gridLayout_8 = new QGridLayout(groupBox_6);
        gridLayout_8->setObjectName(QString::fromUtf8("gridLayout_8"));
        label_36 = new QLabel(groupBox_6);
        label_36->setObjectName(QString::fromUtf8("label_36"));

        gridLayout_8->addWidget(label_36, 0, 0, 1, 1);

        label_37 = new QLabel(groupBox_6);
        label_37->setObjectName(QString::fromUtf8("label_37"));

        gridLayout_8->addWidget(label_37, 1, 0, 1, 1);

        get_lockx_button = new QCheckBox(groupBox_6);
        get_lockx_button->setObjectName(QString::fromUtf8("get_lockx_button"));

        gridLayout_8->addWidget(get_lockx_button, 0, 1, 1, 1);

        get_lockrx_button = new QCheckBox(groupBox_6);
        get_lockrx_button->setObjectName(QString::fromUtf8("get_lockrx_button"));

        gridLayout_8->addWidget(get_lockrx_button, 1, 1, 1, 1);

        get_locky_button = new QCheckBox(groupBox_6);
        get_locky_button->setObjectName(QString::fromUtf8("get_locky_button"));

        gridLayout_8->addWidget(get_locky_button, 0, 2, 1, 1);

        get_lockry_button = new QCheckBox(groupBox_6);
        get_lockry_button->setObjectName(QString::fromUtf8("get_lockry_button"));

        gridLayout_8->addWidget(get_lockry_button, 1, 2, 1, 1);

        get_lockz_button = new QCheckBox(groupBox_6);
        get_lockz_button->setObjectName(QString::fromUtf8("get_lockz_button"));

        gridLayout_8->addWidget(get_lockz_button, 0, 3, 1, 1);

        get_lockrz_button = new QCheckBox(groupBox_6);
        get_lockrz_button->setObjectName(QString::fromUtf8("get_lockrz_button"));

        gridLayout_8->addWidget(get_lockrz_button, 1, 3, 1, 1);


        verticalLayout_3->addWidget(groupBox_6);

        testlabel = new QLabel(widget);
        testlabel->setObjectName(QString::fromUtf8("testlabel"));

        verticalLayout_3->addWidget(testlabel);


        verticalLayout_8->addWidget(widget);

        tabWidget_2->addTab(tab_8, QString());
        tab_9 = new QWidget();
        tab_9->setObjectName(QString::fromUtf8("tab_9"));
        verticalLayout_9 = new QVBoxLayout(tab_9);
        verticalLayout_9->setObjectName(QString::fromUtf8("verticalLayout_9"));
        groupBox_4 = new QGroupBox(tab_9);
        groupBox_4->setObjectName(QString::fromUtf8("groupBox_4"));
        verticalLayout_4 = new QVBoxLayout(groupBox_4);
        verticalLayout_4->setObjectName(QString::fromUtf8("verticalLayout_4"));
        tabWidget = new QTabWidget(groupBox_4);
        tabWidget->setObjectName(QString::fromUtf8("tabWidget"));
        tab_6 = new QWidget();
        tab_6->setObjectName(QString::fromUtf8("tab_6"));
        gridLayout_5 = new QGridLayout(tab_6);
        gridLayout_5->setObjectName(QString::fromUtf8("gridLayout_5"));
        home_plan_name_lineEdit = new QLineEdit(tab_6);
        home_plan_name_lineEdit->setObjectName(QString::fromUtf8("home_plan_name_lineEdit"));

        gridLayout_5->addWidget(home_plan_name_lineEdit, 0, 1, 1, 1);

        label_39 = new QLabel(tab_6);
        label_39->setObjectName(QString::fromUtf8("label_39"));

        gridLayout_5->addWidget(label_39, 3, 0, 1, 1);

        elbow1_plan_name_lineEdit = new QLineEdit(tab_6);
        elbow1_plan_name_lineEdit->setObjectName(QString::fromUtf8("elbow1_plan_name_lineEdit"));

        gridLayout_5->addWidget(elbow1_plan_name_lineEdit, 2, 1, 1, 1);

        verticalSpacer_8 = new QSpacerItem(20, 40, QSizePolicy::Minimum, QSizePolicy::Expanding);

        gridLayout_5->addItem(verticalSpacer_8, 5, 0, 1, 1);

        label_40 = new QLabel(tab_6);
        label_40->setObjectName(QString::fromUtf8("label_40"));

        gridLayout_5->addWidget(label_40, 4, 0, 1, 1);

        label_2 = new QLabel(tab_6);
        label_2->setObjectName(QString::fromUtf8("label_2"));

        gridLayout_5->addWidget(label_2, 0, 0, 1, 1);

        pose1_plan_name_lineEdit = new QLineEdit(tab_6);
        pose1_plan_name_lineEdit->setObjectName(QString::fromUtf8("pose1_plan_name_lineEdit"));

        gridLayout_5->addWidget(pose1_plan_name_lineEdit, 1, 1, 1, 1);

        label_38 = new QLabel(tab_6);
        label_38->setObjectName(QString::fromUtf8("label_38"));

        gridLayout_5->addWidget(label_38, 2, 0, 1, 1);

        label_35 = new QLabel(tab_6);
        label_35->setObjectName(QString::fromUtf8("label_35"));

        gridLayout_5->addWidget(label_35, 1, 0, 1, 1);

        elbow2_plan_name_lineEdit = new QLineEdit(tab_6);
        elbow2_plan_name_lineEdit->setObjectName(QString::fromUtf8("elbow2_plan_name_lineEdit"));

        gridLayout_5->addWidget(elbow2_plan_name_lineEdit, 3, 1, 1, 1);

        elbow3_plan_name_lineEdit = new QLineEdit(tab_6);
        elbow3_plan_name_lineEdit->setObjectName(QString::fromUtf8("elbow3_plan_name_lineEdit"));

        gridLayout_5->addWidget(elbow3_plan_name_lineEdit, 4, 1, 1, 1);

        tabWidget->addTab(tab_6, QString());
        tabCartesianStiffness = new QWidget();
        tabCartesianStiffness->setObjectName(QString::fromUtf8("tabCartesianStiffness"));
        gridLayout_6 = new QGridLayout(tabCartesianStiffness);
        gridLayout_6->setObjectName(QString::fromUtf8("gridLayout_6"));
        label_3 = new QLabel(tabCartesianStiffness);
        label_3->setObjectName(QString::fromUtf8("label_3"));

        gridLayout_6->addWidget(label_3, 0, 0, 1, 1);

        teleop_translational_stiffness_doubleSpinBox = new QDoubleSpinBox(tabCartesianStiffness);
        teleop_translational_stiffness_doubleSpinBox->setObjectName(QString::fromUtf8("teleop_translational_stiffness_doubleSpinBox"));
        teleop_translational_stiffness_doubleSpinBox->setDecimals(1);
        teleop_translational_stiffness_doubleSpinBox->setMinimum(400.000000000000000);
        teleop_translational_stiffness_doubleSpinBox->setMaximum(2000.000000000000000);

        gridLayout_6->addWidget(teleop_translational_stiffness_doubleSpinBox, 0, 1, 1, 1);

        label_6 = new QLabel(tabCartesianStiffness);
        label_6->setObjectName(QString::fromUtf8("label_6"));

        gridLayout_6->addWidget(label_6, 1, 2, 1, 1);

        label_4 = new QLabel(tabCartesianStiffness);
        label_4->setObjectName(QString::fromUtf8("label_4"));

        gridLayout_6->addWidget(label_4, 0, 2, 1, 1);

        label_5 = new QLabel(tabCartesianStiffness);
        label_5->setObjectName(QString::fromUtf8("label_5"));

        gridLayout_6->addWidget(label_5, 1, 0, 1, 1);

        teleop_rotational_stiffness_doubleSpinBox = new QDoubleSpinBox(tabCartesianStiffness);
        teleop_rotational_stiffness_doubleSpinBox->setObjectName(QString::fromUtf8("teleop_rotational_stiffness_doubleSpinBox"));
        teleop_rotational_stiffness_doubleSpinBox->setDecimals(1);
        teleop_rotational_stiffness_doubleSpinBox->setMinimum(100.000000000000000);
        teleop_rotational_stiffness_doubleSpinBox->setMaximum(400.000000000000000);

        gridLayout_6->addWidget(teleop_rotational_stiffness_doubleSpinBox, 1, 1, 1, 1);

        verticalSpacer_3 = new QSpacerItem(20, 40, QSizePolicy::Minimum, QSizePolicy::Expanding);

        gridLayout_6->addItem(verticalSpacer_3, 2, 1, 1, 1);

        tabWidget->addTab(tabCartesianStiffness, QString());
        tabWorkspace = new QWidget();
        tabWorkspace->setObjectName(QString::fromUtf8("tabWorkspace"));
        verticalLayout_5 = new QVBoxLayout(tabWorkspace);
        verticalLayout_5->setObjectName(QString::fromUtf8("verticalLayout_5"));
        workspace_tabWidget = new QTabWidget(tabWorkspace);
        workspace_tabWidget->setObjectName(QString::fromUtf8("workspace_tabWidget"));
        tab_3 = new QWidget();
        tab_3->setObjectName(QString::fromUtf8("tab_3"));
        gridLayout_3 = new QGridLayout(tab_3);
        gridLayout_3->setObjectName(QString::fromUtf8("gridLayout_3"));
        max_x_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        max_x_offset_doubleSpinBox->setObjectName(QString::fromUtf8("max_x_offset_doubleSpinBox"));
        QSizePolicy sizePolicy4(QSizePolicy::Expanding, QSizePolicy::Fixed);
        sizePolicy4.setHorizontalStretch(0);
        sizePolicy4.setVerticalStretch(0);
        sizePolicy4.setHeightForWidth(max_x_offset_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_x_offset_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_x_offset_doubleSpinBox->setDecimals(3);
        max_x_offset_doubleSpinBox->setMaximum(0.400000000000000);
        max_x_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        max_x_offset_doubleSpinBox->setValue(0.300000000000000);

        gridLayout_3->addWidget(max_x_offset_doubleSpinBox, 0, 1, 1, 1);

        label_11 = new QLabel(tab_3);
        label_11->setObjectName(QString::fromUtf8("label_11"));

        gridLayout_3->addWidget(label_11, 2, 0, 1, 1);

        min_y_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        min_y_offset_doubleSpinBox->setObjectName(QString::fromUtf8("min_y_offset_doubleSpinBox"));
        min_y_offset_doubleSpinBox->setDecimals(3);
        min_y_offset_doubleSpinBox->setMinimum(-0.400000000000000);
        min_y_offset_doubleSpinBox->setMaximum(0.000000000000000);
        min_y_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        min_y_offset_doubleSpinBox->setValue(-0.300000000000000);

        gridLayout_3->addWidget(min_y_offset_doubleSpinBox, 3, 1, 1, 1);

        label_13 = new QLabel(tab_3);
        label_13->setObjectName(QString::fromUtf8("label_13"));

        gridLayout_3->addWidget(label_13, 4, 0, 1, 1);

        label_10 = new QLabel(tab_3);
        label_10->setObjectName(QString::fromUtf8("label_10"));

        gridLayout_3->addWidget(label_10, 1, 2, 1, 1);

        label_8 = new QLabel(tab_3);
        label_8->setObjectName(QString::fromUtf8("label_8"));

        gridLayout_3->addWidget(label_8, 1, 0, 1, 1);

        max_y_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        max_y_offset_doubleSpinBox->setObjectName(QString::fromUtf8("max_y_offset_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(max_y_offset_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_y_offset_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_y_offset_doubleSpinBox->setDecimals(3);
        max_y_offset_doubleSpinBox->setMaximum(0.400000000000000);
        max_y_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        max_y_offset_doubleSpinBox->setValue(0.300000000000000);

        gridLayout_3->addWidget(max_y_offset_doubleSpinBox, 2, 1, 1, 1);

        label_15 = new QLabel(tab_3);
        label_15->setObjectName(QString::fromUtf8("label_15"));

        gridLayout_3->addWidget(label_15, 2, 2, 1, 1);

        max_z_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        max_z_offset_doubleSpinBox->setObjectName(QString::fromUtf8("max_z_offset_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(max_z_offset_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_z_offset_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_z_offset_doubleSpinBox->setDecimals(3);
        max_z_offset_doubleSpinBox->setMaximum(0.400000000000000);
        max_z_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        max_z_offset_doubleSpinBox->setValue(0.300000000000000);

        gridLayout_3->addWidget(max_z_offset_doubleSpinBox, 4, 1, 1, 1);

        label_17 = new QLabel(tab_3);
        label_17->setObjectName(QString::fromUtf8("label_17"));

        gridLayout_3->addWidget(label_17, 4, 2, 1, 1);

        label_9 = new QLabel(tab_3);
        label_9->setObjectName(QString::fromUtf8("label_9"));

        gridLayout_3->addWidget(label_9, 0, 2, 1, 1);

        label_12 = new QLabel(tab_3);
        label_12->setObjectName(QString::fromUtf8("label_12"));

        gridLayout_3->addWidget(label_12, 3, 0, 1, 1);

        label_7 = new QLabel(tab_3);
        label_7->setObjectName(QString::fromUtf8("label_7"));

        gridLayout_3->addWidget(label_7, 0, 0, 1, 1);

        label_16 = new QLabel(tab_3);
        label_16->setObjectName(QString::fromUtf8("label_16"));

        gridLayout_3->addWidget(label_16, 3, 2, 1, 1);

        min_x_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        min_x_offset_doubleSpinBox->setObjectName(QString::fromUtf8("min_x_offset_doubleSpinBox"));
        min_x_offset_doubleSpinBox->setDecimals(3);
        min_x_offset_doubleSpinBox->setMinimum(-0.400000000000000);
        min_x_offset_doubleSpinBox->setMaximum(0.000000000000000);
        min_x_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        min_x_offset_doubleSpinBox->setValue(-0.300000000000000);

        gridLayout_3->addWidget(min_x_offset_doubleSpinBox, 1, 1, 1, 1);

        label_14 = new QLabel(tab_3);
        label_14->setObjectName(QString::fromUtf8("label_14"));

        gridLayout_3->addWidget(label_14, 5, 0, 1, 1);

        min_z_offset_doubleSpinBox = new QDoubleSpinBox(tab_3);
        min_z_offset_doubleSpinBox->setObjectName(QString::fromUtf8("min_z_offset_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(min_z_offset_doubleSpinBox->sizePolicy().hasHeightForWidth());
        min_z_offset_doubleSpinBox->setSizePolicy(sizePolicy4);
        min_z_offset_doubleSpinBox->setDecimals(3);
        min_z_offset_doubleSpinBox->setMinimum(-0.400000000000000);
        min_z_offset_doubleSpinBox->setMaximum(0.000000000000000);
        min_z_offset_doubleSpinBox->setSingleStep(0.001000000000000);
        min_z_offset_doubleSpinBox->setValue(-0.300000000000000);

        gridLayout_3->addWidget(min_z_offset_doubleSpinBox, 5, 1, 1, 1);

        label_18 = new QLabel(tab_3);
        label_18->setObjectName(QString::fromUtf8("label_18"));

        gridLayout_3->addWidget(label_18, 5, 2, 1, 1);

        workspace_tabWidget->addTab(tab_3, QString());
        tab_4 = new QWidget();
        tab_4->setObjectName(QString::fromUtf8("tab_4"));
        gridLayout_4 = new QGridLayout(tab_4);
        gridLayout_4->setObjectName(QString::fromUtf8("gridLayout_4"));
        label_24 = new QLabel(tab_4);
        label_24->setObjectName(QString::fromUtf8("label_24"));

        gridLayout_4->addWidget(label_24, 0, 0, 1, 1);

        label_19 = new QLabel(tab_4);
        label_19->setObjectName(QString::fromUtf8("label_19"));

        gridLayout_4->addWidget(label_19, 0, 2, 1, 1);

        maxRotXOffset_doubleSpinBox = new QDoubleSpinBox(tab_4);
        maxRotXOffset_doubleSpinBox->setObjectName(QString::fromUtf8("maxRotXOffset_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(maxRotXOffset_doubleSpinBox->sizePolicy().hasHeightForWidth());
        maxRotXOffset_doubleSpinBox->setSizePolicy(sizePolicy4);
        maxRotXOffset_doubleSpinBox->setDecimals(3);
        maxRotXOffset_doubleSpinBox->setMaximum(60.000000000000000);
        maxRotXOffset_doubleSpinBox->setSingleStep(0.001000000000000);
        maxRotXOffset_doubleSpinBox->setValue(45.000000000000000);

        gridLayout_4->addWidget(maxRotXOffset_doubleSpinBox, 0, 1, 1, 1);

        verticalSpacer_2 = new QSpacerItem(20, 40, QSizePolicy::Minimum, QSizePolicy::Expanding);

        gridLayout_4->addItem(verticalSpacer_2, 1, 1, 1, 1);

        workspace_tabWidget->addTab(tab_4, QString());

        verticalLayout_5->addWidget(workspace_tabWidget);

        tabWidget->addTab(tabWorkspace, QString());
        tab = new QWidget();
        tab->setObjectName(QString::fromUtf8("tab"));
        gridLayout_7 = new QGridLayout(tab);
        gridLayout_7->setObjectName(QString::fromUtf8("gridLayout_7"));
        label_21 = new QLabel(tab);
        label_21->setObjectName(QString::fromUtf8("label_21"));

        gridLayout_7->addWidget(label_21, 0, 2, 1, 1);

        label_31 = new QLabel(tab);
        label_31->setObjectName(QString::fromUtf8("label_31"));

        gridLayout_7->addWidget(label_31, 1, 0, 1, 1);

        max_tcp_force_y_doubleSpinBox = new QDoubleSpinBox(tab);
        max_tcp_force_y_doubleSpinBox->setObjectName(QString::fromUtf8("max_tcp_force_y_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(max_tcp_force_y_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_tcp_force_y_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_tcp_force_y_doubleSpinBox->setMinimum(5.000000000000000);
        max_tcp_force_y_doubleSpinBox->setMaximum(30.000000000000000);
        max_tcp_force_y_doubleSpinBox->setValue(20.000000000000000);

        gridLayout_7->addWidget(max_tcp_force_y_doubleSpinBox, 1, 1, 1, 1);

        verticalSpacer_4 = new QSpacerItem(20, 40, QSizePolicy::Minimum, QSizePolicy::Expanding);

        gridLayout_7->addItem(verticalSpacer_4, 3, 0, 1, 1);

        label_32 = new QLabel(tab);
        label_32->setObjectName(QString::fromUtf8("label_32"));

        gridLayout_7->addWidget(label_32, 1, 2, 1, 1);

        max_tcp_force_x_doubleSpinBox = new QDoubleSpinBox(tab);
        max_tcp_force_x_doubleSpinBox->setObjectName(QString::fromUtf8("max_tcp_force_x_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(max_tcp_force_x_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_tcp_force_x_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_tcp_force_x_doubleSpinBox->setMinimum(5.000000000000000);
        max_tcp_force_x_doubleSpinBox->setMaximum(30.000000000000000);
        max_tcp_force_x_doubleSpinBox->setValue(20.000000000000000);

        gridLayout_7->addWidget(max_tcp_force_x_doubleSpinBox, 0, 1, 1, 1);

        label_20 = new QLabel(tab);
        label_20->setObjectName(QString::fromUtf8("label_20"));

        gridLayout_7->addWidget(label_20, 0, 0, 1, 1);

        label_33 = new QLabel(tab);
        label_33->setObjectName(QString::fromUtf8("label_33"));

        gridLayout_7->addWidget(label_33, 2, 0, 1, 1);

        max_tcp_force_z_doubleSpinBox = new QDoubleSpinBox(tab);
        max_tcp_force_z_doubleSpinBox->setObjectName(QString::fromUtf8("max_tcp_force_z_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(max_tcp_force_z_doubleSpinBox->sizePolicy().hasHeightForWidth());
        max_tcp_force_z_doubleSpinBox->setSizePolicy(sizePolicy4);
        max_tcp_force_z_doubleSpinBox->setMinimum(5.000000000000000);
        max_tcp_force_z_doubleSpinBox->setMaximum(30.000000000000000);
        max_tcp_force_z_doubleSpinBox->setValue(20.000000000000000);

        gridLayout_7->addWidget(max_tcp_force_z_doubleSpinBox, 2, 1, 1, 1);

        label_34 = new QLabel(tab);
        label_34->setObjectName(QString::fromUtf8("label_34"));

        gridLayout_7->addWidget(label_34, 2, 2, 1, 1);

        tabWidget->addTab(tab, QString());
        tab_5 = new QWidget();
        tab_5->setObjectName(QString::fromUtf8("tab_5"));
        gridLayout_9 = new QGridLayout(tab_5);
        gridLayout_9->setObjectName(QString::fromUtf8("gridLayout_9"));
        label_25 = new QLabel(tab_5);
        label_25->setObjectName(QString::fromUtf8("label_25"));

        gridLayout_9->addWidget(label_25, 2, 0, 1, 1);

        label_22 = new QLabel(tab_5);
        label_22->setObjectName(QString::fromUtf8("label_22"));

        gridLayout_9->addWidget(label_22, 0, 0, 1, 1);

        motion_rotation_scale_doubleSpinBox = new QDoubleSpinBox(tab_5);
        motion_rotation_scale_doubleSpinBox->setObjectName(QString::fromUtf8("motion_rotation_scale_doubleSpinBox"));
        motion_rotation_scale_doubleSpinBox->setMaximum(4.000000000000000);
        motion_rotation_scale_doubleSpinBox->setValue(1.000000000000000);

        gridLayout_9->addWidget(motion_rotation_scale_doubleSpinBox, 1, 1, 1, 1);

        verticalSpacer_5 = new QSpacerItem(20, 40, QSizePolicy::Minimum, QSizePolicy::Expanding);

        gridLayout_9->addItem(verticalSpacer_5, 4, 1, 1, 1);

        motion_translation_scale_doubleSpinBox = new QDoubleSpinBox(tab_5);
        motion_translation_scale_doubleSpinBox->setObjectName(QString::fromUtf8("motion_translation_scale_doubleSpinBox"));
        sizePolicy4.setHeightForWidth(motion_translation_scale_doubleSpinBox->sizePolicy().hasHeightForWidth());
        motion_translation_scale_doubleSpinBox->setSizePolicy(sizePolicy4);
        motion_translation_scale_doubleSpinBox->setMaximum(4.000000000000000);
        motion_translation_scale_doubleSpinBox->setValue(1.000000000000000);

        gridLayout_9->addWidget(motion_translation_scale_doubleSpinBox, 0, 1, 1, 1);

        label_23 = new QLabel(tab_5);
        label_23->setObjectName(QString::fromUtf8("label_23"));

        gridLayout_9->addWidget(label_23, 1, 0, 1, 1);

        label_26 = new QLabel(tab_5);
        label_26->setObjectName(QString::fromUtf8("label_26"));

        gridLayout_9->addWidget(label_26, 2, 2, 1, 1);

        motionTranslationLimit_doubleSpinBox = new QDoubleSpinBox(tab_5);
        motionTranslationLimit_doubleSpinBox->setObjectName(QString::fromUtf8("motionTranslationLimit_doubleSpinBox"));
        motionTranslationLimit_doubleSpinBox->setMinimum(0.100000000000000);
        motionTranslationLimit_doubleSpinBox->setMaximum(1.200000000000000);
        motionTranslationLimit_doubleSpinBox->setValue(0.500000000000000);

        gridLayout_9->addWidget(motionTranslationLimit_doubleSpinBox, 2, 1, 1, 1);

        label_27 = new QLabel(tab_5);
        label_27->setObjectName(QString::fromUtf8("label_27"));

        gridLayout_9->addWidget(label_27, 3, 0, 1, 1);

        motionRotationLimit_doubleSpinBox = new QDoubleSpinBox(tab_5);
        motionRotationLimit_doubleSpinBox->setObjectName(QString::fromUtf8("motionRotationLimit_doubleSpinBox"));
        motionRotationLimit_doubleSpinBox->setMinimum(0.100000000000000);
        motionRotationLimit_doubleSpinBox->setMaximum(1.200000000000000);
        motionRotationLimit_doubleSpinBox->setValue(0.600000000000000);

        gridLayout_9->addWidget(motionRotationLimit_doubleSpinBox, 3, 1, 1, 1);

        label_28 = new QLabel(tab_5);
        label_28->setObjectName(QString::fromUtf8("label_28"));

        gridLayout_9->addWidget(label_28, 3, 2, 1, 1);

        tabWidget->addTab(tab_5, QString());

        verticalLayout_4->addWidget(tabWidget);


        verticalLayout_9->addWidget(groupBox_4);

        verticalSpacer_6 = new QSpacerItem(20, 467, QSizePolicy::Minimum, QSizePolicy::Expanding);

        verticalLayout_9->addItem(verticalSpacer_6);

        tabWidget_2->addTab(tab_9, QString());

        gridLayout_2->addWidget(tabWidget_2, 0, 0, 2, 1);

        MainWindow->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MainWindow);
        menubar->setObjectName(QString::fromUtf8("menubar"));
        menubar->setGeometry(QRect(0, 0, 590, 23));
        MainWindow->setMenuBar(menubar);
        statusbar = new QStatusBar(MainWindow);
        statusbar->setObjectName(QString::fromUtf8("statusbar"));
        MainWindow->setStatusBar(statusbar);
        QWidget::setTabOrder(tabWidget_2, robot_sn_lineEdit);
        QWidget::setTabOrder(robot_sn_lineEdit, connect_rdk_button);
        QWidget::setTabOrder(connect_rdk_button, set_idle_button);
        QWidget::setTabOrder(set_idle_button, set_freedrive_button);
        QWidget::setTabOrder(set_freedrive_button, set_move_home_button);
        QWidget::setTabOrder(set_move_home_button, set_teleoperation_button);
        QWidget::setTabOrder(set_teleoperation_button, tabWidget);
        QWidget::setTabOrder(tabWidget, home_plan_name_lineEdit);
        QWidget::setTabOrder(home_plan_name_lineEdit, pose1_plan_name_lineEdit);
        QWidget::setTabOrder(pose1_plan_name_lineEdit, teleop_translational_stiffness_doubleSpinBox);
        QWidget::setTabOrder(teleop_translational_stiffness_doubleSpinBox, teleop_rotational_stiffness_doubleSpinBox);
        QWidget::setTabOrder(teleop_rotational_stiffness_doubleSpinBox, workspace_tabWidget);
        QWidget::setTabOrder(workspace_tabWidget, max_x_offset_doubleSpinBox);
        QWidget::setTabOrder(max_x_offset_doubleSpinBox, min_x_offset_doubleSpinBox);
        QWidget::setTabOrder(min_x_offset_doubleSpinBox, max_y_offset_doubleSpinBox);
        QWidget::setTabOrder(max_y_offset_doubleSpinBox, min_y_offset_doubleSpinBox);
        QWidget::setTabOrder(min_y_offset_doubleSpinBox, max_z_offset_doubleSpinBox);
        QWidget::setTabOrder(max_z_offset_doubleSpinBox, min_z_offset_doubleSpinBox);
        QWidget::setTabOrder(min_z_offset_doubleSpinBox, maxRotXOffset_doubleSpinBox);
        QWidget::setTabOrder(maxRotXOffset_doubleSpinBox, max_tcp_force_x_doubleSpinBox);
        QWidget::setTabOrder(max_tcp_force_x_doubleSpinBox, max_tcp_force_y_doubleSpinBox);
        QWidget::setTabOrder(max_tcp_force_y_doubleSpinBox, max_tcp_force_z_doubleSpinBox);
        QWidget::setTabOrder(max_tcp_force_z_doubleSpinBox, motion_translation_scale_doubleSpinBox);
        QWidget::setTabOrder(motion_translation_scale_doubleSpinBox, motion_rotation_scale_doubleSpinBox);
        QWidget::setTabOrder(motion_rotation_scale_doubleSpinBox, motionTranslationLimit_doubleSpinBox);
        QWidget::setTabOrder(motionTranslationLimit_doubleSpinBox, motionRotationLimit_doubleSpinBox);

        retranslateUi(MainWindow);

        tabWidget_2->setCurrentIndex(0);
        tabWidget->setCurrentIndex(0);
        workspace_tabWidget->setCurrentIndex(0);


        QMetaObject::connectSlotsByName(MainWindow);
    } // setupUi

    void retranslateUi(QMainWindow *MainWindow)
    {
        MainWindow->setWindowTitle(QCoreApplication::translate("MainWindow", "Flexiv Spacemouse Teleoperation", nullptr));
        groupBox_5->setTitle(QCoreApplication::translate("MainWindow", "Robot Status", nullptr));
        label_72->setText(QCoreApplication::translate("MainWindow", "Operational Status", nullptr));
        rdk_operational_status_label->setText(QCoreApplication::translate("MainWindow", "-", nullptr));
        rdk_connection_status_label->setText(QCoreApplication::translate("MainWindow", "Disconnected", nullptr));
        label_71->setText(QCoreApplication::translate("MainWindow", "Connection status", nullptr));
        label_73->setText(QCoreApplication::translate("MainWindow", "Mode", nullptr));
        robotMode_label->setText(QCoreApplication::translate("MainWindow", "-", nullptr));
        groupBox_2->setTitle(QCoreApplication::translate("MainWindow", "Robot Connection", nullptr));
        label->setText(QCoreApplication::translate("MainWindow", "Robot Serial", nullptr));
        connect_rdk_button->setText(QCoreApplication::translate("MainWindow", "Connect", nullptr));
        robot_sn_lineEdit->setInputMask(QString());
        robot_sn_lineEdit->setText(QCoreApplication::translate("MainWindow", "Rizon4M-062026", nullptr));
        omega3_rbutton_selected->setText(QCoreApplication::translate("MainWindow", "Omega3", nullptr));
        spacemouse_rbutton_selected->setText(QCoreApplication::translate("MainWindow", "Spacemouse", nullptr));
        robot_mode_groupBox->setTitle(QCoreApplication::translate("MainWindow", "Mode option", nullptr));
        set_idle_button->setText(QCoreApplication::translate("MainWindow", "Set Idle", nullptr));
        set_freedrive_button->setText(QCoreApplication::translate("MainWindow", "Set Free Drive", nullptr));
        set_move_home_button->setText(QCoreApplication::translate("MainWindow", "Move Home", nullptr));
        set_move_pose_1_button->setText(QCoreApplication::translate("MainWindow", "Move To Pose 1", nullptr));
        set_teleoperation_button->setText(QCoreApplication::translate("MainWindow", "Set Teleoperation", nullptr));
        testlabel1->setText(QCoreApplication::translate("MainWindow", "Selected Control Device:", nullptr));
        groupBox->setTitle(QCoreApplication::translate("MainWindow", "Move Elbow", nullptr));
        set_move_elbow_1_button->setText(QCoreApplication::translate("MainWindow", "Elbow Left", nullptr));
        set_move_elbow_2_button->setText(QCoreApplication::translate("MainWindow", "Elbow Centre", nullptr));
        set_move_elbow_3_button->setText(QCoreApplication::translate("MainWindow", "Elbow Right", nullptr));
        groupBox_3->setTitle(QCoreApplication::translate("MainWindow", "Teleoperation Status", nullptr));
        force_progressBar->setFormat(QString());
        label_29->setText(QCoreApplication::translate("MainWindow", "Force", nullptr));
        label_30->setText(QCoreApplication::translate("MainWindow", "N", nullptr));
        groupBox_6->setTitle(QCoreApplication::translate("MainWindow", "Teleoperation Lock/Unlock ", nullptr));
        label_36->setText(QCoreApplication::translate("MainWindow", "Translation", nullptr));
        label_37->setText(QCoreApplication::translate("MainWindow", "Rotation", nullptr));
        get_lockx_button->setText(QCoreApplication::translate("MainWindow", "X", nullptr));
        get_lockrx_button->setText(QCoreApplication::translate("MainWindow", "RX", nullptr));
        get_locky_button->setText(QCoreApplication::translate("MainWindow", "Y", nullptr));
        get_lockry_button->setText(QCoreApplication::translate("MainWindow", "RY", nullptr));
        get_lockz_button->setText(QCoreApplication::translate("MainWindow", "Z", nullptr));
        get_lockrz_button->setText(QCoreApplication::translate("MainWindow", "RZ", nullptr));
        testlabel->setText(QCoreApplication::translate("MainWindow", "Lock Status: ", nullptr));
        tabWidget_2->setTabText(tabWidget_2->indexOf(tab_8), QCoreApplication::translate("MainWindow", "Customer view", nullptr));
        groupBox_4->setTitle(QCoreApplication::translate("MainWindow", "Teleoperation Parameters", nullptr));
        home_plan_name_lineEdit->setText(QCoreApplication::translate("MainWindow", "MoveCustomHome", nullptr));
        label_39->setText(QCoreApplication::translate("MainWindow", "Elbow 2 plan name", nullptr));
        elbow1_plan_name_lineEdit->setText(QCoreApplication::translate("MainWindow", "MoveElbow1", nullptr));
        label_40->setText(QCoreApplication::translate("MainWindow", "Elbow 3 plan name", nullptr));
        label_2->setText(QCoreApplication::translate("MainWindow", "Home plan name", nullptr));
        pose1_plan_name_lineEdit->setText(QCoreApplication::translate("MainWindow", "MovePose1", nullptr));
        label_38->setText(QCoreApplication::translate("MainWindow", "Elbow 1 plan name", nullptr));
        label_35->setText(QCoreApplication::translate("MainWindow", "Pose 1 plan name", nullptr));
        elbow2_plan_name_lineEdit->setText(QCoreApplication::translate("MainWindow", "MoveElbow2", nullptr));
        elbow3_plan_name_lineEdit->setText(QCoreApplication::translate("MainWindow", "MoveElbow3", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab_6), QCoreApplication::translate("MainWindow", "Pre-set plan", nullptr));
        label_3->setText(QCoreApplication::translate("MainWindow", "Translation", nullptr));
        label_6->setText(QCoreApplication::translate("MainWindow", "Nm/rad", nullptr));
        label_4->setText(QCoreApplication::translate("MainWindow", "N/mm", nullptr));
        label_5->setText(QCoreApplication::translate("MainWindow", "Rotation", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tabCartesianStiffness), QCoreApplication::translate("MainWindow", "Cartesian Stiffness", nullptr));
        label_11->setText(QCoreApplication::translate("MainWindow", "Max Y offset", nullptr));
        label_13->setText(QCoreApplication::translate("MainWindow", "Max Z offset", nullptr));
        label_10->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        label_8->setText(QCoreApplication::translate("MainWindow", "Min X offset", nullptr));
        label_15->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        label_17->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        label_9->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        label_12->setText(QCoreApplication::translate("MainWindow", "Min Y offset", nullptr));
        label_7->setText(QCoreApplication::translate("MainWindow", "Max X offset", nullptr));
        label_16->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        label_14->setText(QCoreApplication::translate("MainWindow", "Min Z offset", nullptr));
        label_18->setText(QCoreApplication::translate("MainWindow", "m", nullptr));
        workspace_tabWidget->setTabText(workspace_tabWidget->indexOf(tab_3), QCoreApplication::translate("MainWindow", "Translation", nullptr));
        label_24->setText(QCoreApplication::translate("MainWindow", "Max Angle", nullptr));
        label_19->setText(QCoreApplication::translate("MainWindow", "deg", nullptr));
        workspace_tabWidget->setTabText(workspace_tabWidget->indexOf(tab_4), QCoreApplication::translate("MainWindow", "Rotation", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tabWorkspace), QCoreApplication::translate("MainWindow", "Workspace", nullptr));
        label_21->setText(QCoreApplication::translate("MainWindow", "N", nullptr));
        label_31->setText(QCoreApplication::translate("MainWindow", "Max contact tcp force y", nullptr));
        label_32->setText(QCoreApplication::translate("MainWindow", "N", nullptr));
        label_20->setText(QCoreApplication::translate("MainWindow", "Max contact tcp force x", nullptr));
        label_33->setText(QCoreApplication::translate("MainWindow", "Max contact tcp force z", nullptr));
        label_34->setText(QCoreApplication::translate("MainWindow", "N", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab), QCoreApplication::translate("MainWindow", "Force Limit", nullptr));
        label_25->setText(QCoreApplication::translate("MainWindow", "Translation limit", nullptr));
        label_22->setText(QCoreApplication::translate("MainWindow", "Translation scale factor", nullptr));
        label_23->setText(QCoreApplication::translate("MainWindow", "Rotation scale factor", nullptr));
        label_26->setText(QCoreApplication::translate("MainWindow", "m/s", nullptr));
        label_27->setText(QCoreApplication::translate("MainWindow", "Rotation limit", nullptr));
        label_28->setText(QCoreApplication::translate("MainWindow", "rad/s", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab_5), QCoreApplication::translate("MainWindow", "Motion Scaling / Limits", nullptr));
        tabWidget_2->setTabText(tabWidget_2->indexOf(tab_9), QCoreApplication::translate("MainWindow", "Developer view", nullptr));
    } // retranslateUi

};

namespace Ui {
    class MainWindow: public Ui_MainWindow {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MAINWINDOW_H
