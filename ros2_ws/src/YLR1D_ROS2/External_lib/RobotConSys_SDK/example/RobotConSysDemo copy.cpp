#include "RobotConSys/RobotConSys.h"
#include "SystemOperation.h"

#include <stdio.h>
#include <chrono>
#include <thread>

using namespace std;

#define ROBOTCONSYS_IP "127.0.0.1"
#define ROBOTCONSYS_PORT 8109

int testArm(){
    // load lib
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // create robot
    rclib::RobotConSys* robot = (*createRobotConSys)();

    // init robot
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    robot->setAuthority(DevLayer::AUTHORITY_OPERATOR);

    /*User code begin*/

    robsoft::RobotParameter rParam = robot->getRobotParameter(rclib::ROBOTCONSYS_ARM_1);

    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    robsoft::Joints joint(rParam.getWholeDOF());
    for(int i=0; i<joint.getJointsDOF(); i++){
        joint[robsoft::JOINTINDEX(i)] = 5*i;
    }
    ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, joint, 0.2);
    if(ret != 0){
        printf("error: ret = %d\n", ret);
        exit(-1);
    }
    ret = robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    if(ret != 0){
        printf("error: ret = %d\n", ret);
        exit(-1);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    ret = robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    if(ret != 0){
        printf("error: ret = %d\n", ret);
        exit(-1);
    }
    ret = robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    if(ret != 0){
        printf("error: ret = %d\n", ret);
        exit(-1);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    /*User code end*/

    // close robot
    robot->close();
    printf("close\n");

    // free robot
    (*freeRobotConSys)(robot);

    return 0;
}

int testVehicle(){
    // load lib
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // create robot
    rclib::RobotConSys* robot = (*createRobotConSys)();

    // init robot
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    robot->setAuthority(DevLayer::AUTHORITY_ROOT);

    robot->setVehicleControlType(DevLayer::VEHICLE_CONTROL_TYPE::VEHICLE_CONTROL_UART);
    robot->setVehicleServoState(rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // move x 200mm/s for 5s
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 200, 0, 0) ;
    std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    // move ratate 0.314rad/s for 5s
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_ROTATE, 0, 0, 0.314) ;
    std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    // stop
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0) ;

    robot->setAuthority(DevLayer::AUTHORITY_NONE);
    freeRobotConSys(robot);
    printf("freeRobotConSys\n");
    return 0;
}

int TestArm2(){
    // load lib
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // create robot
    rclib::RobotConSys* robot = (*createRobotConSys)();

    // init robot
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    robot->setAuthority(DevLayer::AUTHORITY_OPERATOR);

    /*User code begin*/

    printf("========== TestArm2: All instructions on ARM1 ==========\n");

    // ---- 获取参数 ----
    robsoft::RobotParameter rParam = robot->getRobotParameter(rclib::ROBOTCONSYS_ARM_1);
    int dof = rParam.getWholeDOF();

    // ---- 上伺服 ----
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 检查伺服状态
    robot->updateRobotState(rclib::ROBOTCONSYS_ARM_1);
    printf("servo: %d, error: %d\n",
           robot->getServoState(rclib::ROBOTCONSYS_ARM_1),
           robot->getErrorState(rclib::ROBOTCONSYS_ARM_1));


    // ---- 封装状态打印 ----
    auto printState = [&](const char* label) {
        robot->updateRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        robsoft::RobotMotion motion = robot->getRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        {
            robsoft::Joints j = motion.getCurrentJointPosition();
            printf("  %s joints: ", label);
            for(int i=0; i<j.getJointsDOF(); i++)
                printf("%.3f ", j[robsoft::JOINTINDEX(i)]);
            printf("\n");
        }
        {
            robsoft::Terminal t = motion.getCurrentTerminal();
            printf("  %s terminal: ", label);
            for(int i=0; i<6; i++)
                printf("%.3f ", t[robsoft::TERMINALINDEX(i)]);
            printf("\n");
        }
    };

    // ==================== 1. 回零 ====================
    printf("\n[1] returnZero\n");
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    printState("after returnZero");

    // ==================== 2. 关节绝对运动 (单点 + R) ====================
    printf("\n[2] moveABSJoint (single point)\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJoint single");
    }
    printf("\n[2'] moveABSJointR\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJointR(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJointR");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 3. 关节绝对运动 (多点) ====================
    printf("\n[3] moveABSJoint (JointsList)\n");
    {
        robsoft::JointsList jl;
        robsoft::Joints j1(dof), j2(dof), j3(dof);
        for(int i=0; i<dof; i++){
            j1[robsoft::JOINTINDEX(i)] =  15.0 * i;
            j2[robsoft::JOINTINDEX(i)] = -10.0 * i;
            j3[robsoft::JOINTINDEX(i)] =   10.0 * i;
        }
        jl.push_back(j1); jl.push_back(j2); jl.push_back(j3);
        ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, jl, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        printState("after moveABSJoint list");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 4. moveJoint (逆解到末端) ====================
    printf("\n[4] moveJoint\n");
    {
        robsoft::Terminal t(240, 150, -160, 150, 30, -150);
        ret = robot->moveJoint(rclib::ROBOTCONSYS_ARM_1, t, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveJoint");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 5. moveLine (不可用) ====================
    // printf("\n[5] moveLine (unavailable)\n");
    // {
    //     robsoft::Terminal t(245.489, 137.166, -166.889, 125.187, 49.216, -147.801);
    //     ret = robot->moveLineR(rclib::ROBOTCONSYS_ARM_1, t, 5);
    //     if(ret != 0) printf("  error: %d\n", ret);
    //     robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
    //     printState("after moveLine");
    // }
    // robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    // robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    // std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 6. moveCircle (不可用) ====================
    // printf("\n[6] moveCircle (unavailable)\n");
    // {
    //     robsoft::Terminal mid(0.4, 0.0, 0.3, 3.14159, 0.0, 0.0);
    //     robsoft::Terminal end(0.3, 0.1, 0.3, 3.14159, 0.0, 0.0);
    //     ret = robot->moveCircle(rclib::ROBOTCONSYS_ARM_1, robsoft::PART_CIRCLE, mid, end, 0.1);
    //     if(ret != 0) printf("  error: %d\n", ret);
    //     robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
    //     printState("after moveCircle");
    // }
    // robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    // robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    // std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 7. moveJump (不可用) ====================
    // printf("\n[7] moveJump (unavailable)\n");
    // {
    //     robsoft::Terminal t(400, 440, 0, -90.000, 0.000, -90.000);
    //     ret = robot->moveJump(rclib::ROBOTCONSYS_ARM_1, t, 20, 0.1);
    //     if(ret != 0) printf("  error: %d\n", ret);
    //     robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
    //     printState("after moveJump");
    // }
    // robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    // robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    // std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 8. JOG测试 ====================
    printf("\n[8] jointJOG / stopJOG\n");
    ret = robot->jointJOG(rclib::ROBOTCONSYS_ARM_1, robsoft::JOINT_1, rclib::MOVE_POSITIVE, 0.1);
    if(ret != 0) printf("  jointJOG error: %d\n", ret);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after jointJOG");
    robot->stopJOG(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // terminalJOG 
    /*printf("\n[9] terminalJOG / stopJOG\n");
    ret = robot->terminalJOG(rclib::ROBOTCONSYS_ARM_1, robsoft::TERMINAL_X,
                             rclib::MOVE_POSITIVE, 10);
    if(ret != 0) printf("  terminalJOG error: %d\n", ret);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after terminalJOG");
    robot->stopJOG(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    robot->setErrorClear(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));*/

    // armAngleJOG 不可用
    // printf("\n[10] armAngleJOG (unavailable)\n");
    // ret = robot->armAngleJOG(rclib::ROBOTCONSYS_ARM_1, rclib::MOVE_POSITIVE, 0.05);
    // if(ret != 0) printf("  armAngleJOG error: %d\n", ret);
    // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // printState("after armAngleJOG");
    // robot->stopJOG(rclib::ROBOTCONSYS_ARM_1);
    // std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // ==================== 9. 步进测试 ====================
    printf("\n[11] jointStep\n");
    ret = robot->jointStep(rclib::ROBOTCONSYS_ARM_1, robsoft::JOINT_2,
                           rclib::MOVE_POSITIVE, 10, 0.5);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after jointStep");

    printf("\n[12] terminalStep\n");
    ret = robot->terminalStep(rclib::ROBOTCONSYS_ARM_1, robsoft::TERMINAL_Z,
                              rclib::MOVE_POSITIVE, 20, 0.2);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after terminalStep");

    robot->setErrorClear(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // ==================== 10. returnHome ====================
    printf("\n[13] returnHome\n");
    robot->returnHome(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    printState("after returnHome");

    // ==================== 11. 夹爪测试 ====================
    printf("\n[14] claw test\n");
    robot->setClawState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    robot->updateClawState(rclib::ROBOTCONSYS_ARM_1);
    printf("  claw state: %d\n", robot->getClawState(rclib::ROBOTCONSYS_ARM_1));
    robot->setClawState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);

    // ==================== 12. 清除错误 ====================
    printf("\n[15] setErrorClear\n");
    robot->setErrorClear(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // ---- 下伺服 ----
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    /*User code end*/

    // close robot
    robot->close();
    printf("TestArm2 close\n");

    // free robot
    (*freeRobotConSys)(robot);

    return 0;
}

int testVhicle2(){
    // load lib
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // create robot
    rclib::RobotConSys* robot = (*createRobotConSys)();

    // init robot
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    robot->setAuthority(DevLayer::AUTHORITY_ROOT);

    /*User code begin*/

    printf("========== testVhicle2: Enhanced Vehicle Control ==========\n");

    // 设置控制类型并使能伺服
    robot->setVehicleControlType(DevLayer::VEHICLE_CONTROL_TYPE::VEHICLE_CONTROL_UART);
    robot->setVehicleServoState(rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 获取车辆配置
    DevLayer::Vehicle_Config_Data vConfig = robot->getVehicleConfig();
    printf("Vehicle config - type: %d, control: %d, wheelDist: %.1f\n",
           vConfig.vehicleType, vConfig.controlType, vConfig.wheelDistance);

    // MOVE_XY模式前进
    printf("Test: MOVE_XY forward 200mm/s\n");
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_MOVE_XY, 200, 0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
        // 获取车辆状态
    robot->updateVehicleState();
    DevLayer::Vehicle_State_Data vState = robot->getVehicleState();
    printf("Vehicle state - mode: %d, servo: %d, battery: %d.%d%%\n",
           vState.vehicleMode, vState.vehicleServoState,
           vState.batterySOC / 10, vState.batterySOC % 10);

    // 获取IMU数据
    robot->updateVehicleIMUData();
    DevLayer::Vehicle_IMU_Data imu = robot->getVehicleIMUData();
    printf("IMU - acc[%.2f,%.2f,%.2f] gyr[%.2f,%.2f,%.2f] eul[%.2f,%.2f,%.2f]\n",
           imu.acc[0], imu.acc[1], imu.acc[2],
           imu.gyr[0], imu.gyr[1], imu.gyr[2],
           imu.eul[0], imu.eul[1], imu.eul[2]);
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // MOVE_Y模式侧移
    printf("Test: MOVE_Y sideways 150mm/s\n");
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_MOVE_Y, 0, 150, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    // 获取车辆状态
    robot->updateVehicleState();
    vState = robot->getVehicleState();
    printf("Vehicle state - mode: %d, servo: %d, battery: %d.%d%%\n",
           vState.vehicleMode, vState.vehicleServoState,
           vState.batterySOC / 10, vState.batterySOC % 10);

    // 获取IMU数据 仿真环境无用
    /*
    robot->updateVehicleIMUData();
    imu = robot->getVehicleIMUData();
    printf("IMU - acc[%.2f,%.2f,%.2f] gyr[%.2f,%.2f,%.2f] eul[%.2f,%.2f,%.2f]\n",
           imu.acc[0], imu.acc[1], imu.acc[2],
           imu.gyr[0], imu.gyr[1], imu.gyr[2],
           imu.eul[0], imu.eul[1], imu.eul[2]);

    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));*/

    // 摇杆控制模式
    /* 无用
    printf("Test: rocker control 50%% forward\n");
    robot->setMotionControlRocker(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0.5, 0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    robot->setMotionControlRocker(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);*/

    // 原地旋转
    printf("Test: rotate 0.5rad/s\n");
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_ROTATE, 0, 0, 0.5);
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    // 获取车辆状态
    robot->updateVehicleState();
    vState = robot->getVehicleState();
    printf("Vehicle state - mode: %d, servo: %d, battery: %d.%d%%\n",
           vState.vehicleMode, vState.vehicleServoState,
           vState.batterySOC / 10, vState.batterySOC % 10);

    // 获取IMU数据
    robot->updateVehicleIMUData();
    imu = robot->getVehicleIMUData();
    printf("IMU - acc[%.2f,%.2f,%.2f] gyr[%.2f,%.2f,%.2f] eul[%.2f,%.2f,%.2f]\n",
           imu.acc[0], imu.acc[1], imu.acc[2],
           imu.gyr[0], imu.gyr[1], imu.gyr[2],
           imu.eul[0], imu.eul[1], imu.eul[2]);

    // 驻车模式
    printf("Test: parking mode\n");
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_PARKING, 0, 0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 获取车辆状态
    robot->updateVehicleState();
    vState = robot->getVehicleState();
    printf("Vehicle state - mode: %d, servo: %d, battery: %d.%d%%\n",
           vState.vehicleMode, vState.vehicleServoState,
           vState.batterySOC / 10, vState.batterySOC % 10);

    // 获取IMU数据
    robot->updateVehicleIMUData();
    imu = robot->getVehicleIMUData();
    printf("IMU - acc[%.2f,%.2f,%.2f] gyr[%.2f,%.2f,%.2f] eul[%.2f,%.2f,%.2f]\n",
           imu.acc[0], imu.acc[1], imu.acc[2],
           imu.gyr[0], imu.gyr[1], imu.gyr[2],
           imu.eul[0], imu.eul[1], imu.eul[2]);

    // 关闭伺服
    robot->setVehicleServoState(rclib::SWITCHOFF);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    /*User code end*/

    robot->setAuthority(DevLayer::AUTHORITY_NONE);
    freeRobotConSys(robot);
    printf("testVhicle2 done\n");
    return 0;
}

int TestError(){
    // load lib
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // create robot
    rclib::RobotConSys* robot = (*createRobotConSys)();

    // init robot
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    robot->setAuthority(DevLayer::AUTHORITY_ROOT);

    /*User code begin*/

    printf("========== TestArm2: All instructions on ARM1 ==========\n");

    // ---- 获取参数 ----
    robsoft::RobotParameter rParam = robot->getRobotParameter(rclib::ROBOTCONSYS_ARM_1);
    int dof = rParam.getWholeDOF();

    // ---- 上伺服 ----
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 检查伺服状态
    robot->updateRobotState(rclib::ROBOTCONSYS_ARM_1);
    printf("servo: %d, error: %d\n",
           robot->getServoState(rclib::ROBOTCONSYS_ARM_1),
           robot->getErrorState(rclib::ROBOTCONSYS_ARM_1));


    // ---- 封装状态打印 ----
    auto printState = [&](const char* label) {
        robot->updateRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        robsoft::RobotMotion motion = robot->getRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        {
            robsoft::Joints j = motion.getCurrentJointPosition();
            printf("  %s joints: ", label);
            for(int i=0; i<j.getJointsDOF(); i++)
                printf("%.3f ", j[robsoft::JOINTINDEX(i)]);
            printf("\n");
        }
        {
            robsoft::Terminal t = motion.getCurrentTerminal();
            printf("  %s terminal: ", label);
            for(int i=0; i<6; i++)
                printf("%.3f ", t[robsoft::TERMINALINDEX(i)]);
            printf("\n");
        }
    };

    // ==================== 1. 回零 ====================
    printf("\n[1] returnZero\n");
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    printState("after returnZero");

    // ==================== 2. 关节绝对运动 (单点 + R) ====================
    printf("\n[2] moveABSJoint (single point)\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJoint single");
    }
    printf("\n[2'] moveABSJointR\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJointR(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJointR");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 8. JOG测试 ====================
    printf("\n[8] jointJOG / stopJOG\n");
    ret = robot->jointJOG(rclib::ROBOTCONSYS_ARM_1, robsoft::JOINT_1, rclib::MOVE_POSITIVE, 0.1);
    if(ret != 0) printf("  jointJOG error: %d\n", ret);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after jointJOG");
    robot->stopJOG(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // ==================== 9. 步进测试 ====================
    printf("\n[11] jointStep\n");
    ret = robot->jointStep(rclib::ROBOTCONSYS_ARM_1, robsoft::JOINT_2,
                           rclib::MOVE_POSITIVE, 10, 0.5);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after jointStep");

    printf("\n[12] terminalStep\n");
    ret = robot->terminalStep(rclib::ROBOTCONSYS_ARM_1, robsoft::TERMINAL_A,
                              rclib::MOVE_POSITIVE, 5, 0.1);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after terminalStep");

    robot->setErrorClear(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // ==================== 4. moveJoint (逆解到末端) ====================
    printf("\n[4] moveJoint\n");
    {
        robsoft::Terminal t(445.899 + 5, 358.061, -131.376, -99.600, -2.813, -106.180);
        ret = robot->moveJoint(rclib::ROBOTCONSYS_ARM_1, t, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveJoint");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 2. 关节绝对运动 (单点 + R) ====================
    printf("\n[2] moveABSJoint (single point)\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJoint single");
    }
    printf("\n[2'] moveABSJointR\n");
    {
        robsoft::Joints j(dof);
        for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
        ret = robot->moveABSJointR(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
        if(ret != 0) printf("  error: %d\n", ret);
        robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        printState("after moveABSJointR");
    }
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    // ==================== 12. 清除错误 ====================
    printf("\n[15] setErrorClear\n");
    robot->setErrorClear(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // ---- 下伺服 ----
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    /*User code end*/

    // close robot
    robot->close();
    printf("TestArm2 close\n");

    // free robot
    (*freeRobotConSys)(robot);

    return 0;
}

int Test3(){
    //==================== 初始化 ====================
    // 加载对应库文件
    SysLayer::CLoadLibrary libRobotConSys;
    int ret = libRobotConSys.open(".", "RobotConSys_Client");
    if(ret != 0){
        printf("load RobotConSys_Client failed!\n");
    }
    rclib::RobotConSys* (*createRobotConSys)();
    createRobotConSys = (rclib::RobotConSys* (*)())libRobotConSys.loadFunc("createRobotConSys_Client");
    if(createRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }
    void (*freeRobotConSys)(rclib::RobotConSys* sys);
    freeRobotConSys = (void (*)(rclib::RobotConSys*))libRobotConSys.loadFunc("freeRobotConSys_Client");
    if(freeRobotConSys == NULL){
        libRobotConSys.loadErrorPrint();
        exit(-1);
    }

    // 创建并初连接控制器
    rclib::RobotConSys* robot = (*createRobotConSys)();
    ret = robot->init(ROBOTCONSYS_IP, ROBOTCONSYS_PORT);
    if(ret != 0){
        printf("RobotConSys init failed\n");
        exit(0);
    }
    
    robot->setAuthority(DevLayer::AUTHORITY_OPERATOR);
    // 车辆控制部分初始化
    robot->setVehicleControlType(DevLayer::VEHICLE_CONTROL_TYPE::VEHICLE_CONTROL_UART);
    robot->setVehicleServoState(rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // 机械臂控制部分初始化
    robsoft::RobotParameter rParam = robot->getRobotParameter(rclib::ROBOTCONSYS_ARM_1);
    int dof = rParam.getWholeDOF();
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    
    // 封装状态打印
    auto printState = [&](const char* label) {
        robot->updateRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        robsoft::RobotMotion motion = robot->getRobotMotion(rclib::ROBOTCONSYS_ARM_1);
        {
            robsoft::Joints j = motion.getCurrentJointPosition();
            printf("  %s joints: ", label);
            for(int i=0; i<j.getJointsDOF(); i++)
                printf("%.3f ", j[robsoft::JOINTINDEX(i)]);
            printf("\n");
        }
        {
            robsoft::Terminal t = motion.getCurrentTerminal();
            printf("  %s terminal: ", label);
            for(int i=0; i<6; i++)
                printf("%.3f ", t[robsoft::TERMINALINDEX(i)]);
            printf("\n");
        }

        robot->updateVehicleState();
        DevLayer::Vehicle_State_Data vState = robot->getVehicleState();
        printf("Vehicle state - mode: %d, servo: %d, battery: %d.%d%%\n",
            vState.vehicleMode, vState.vehicleServoState,
            vState.batterySOC / 10, vState.batterySOC % 10);
    };
    
    //==================== 测试 ====================
    // 回零
    printf("\returnZero\n");
    robot->returnZero(rclib::ROBOTCONSYS_ARM_1, 0.2);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    printState("after returnZero");
    
    // MOVE_XY模式 + 机械臂运动
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_MOVE_XY, 200, 0, 0);
    robsoft::JointsList jl;
    robsoft::Joints j1(dof), j2(dof), j3(dof);
    for(int i=0; i<dof; i++){
        j1[robsoft::JOINTINDEX(i)] =  15.0 * i;
        j2[robsoft::JOINTINDEX(i)] = -10.0 * i;
        j3[robsoft::JOINTINDEX(i)] =   10.0 * i;
    }
    jl.push_back(j1); jl.push_back(j2); jl.push_back(j3);
    ret = robot->moveABSJoint(rclib::ROBOTCONSYS_ARM_1, jl, 0.2);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);
    printState("after MOVE_XY + moveABSJoint");

    // MOVE_Y模式 + 机械臂运动
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_MOVE_Y, 0, 150, 0);
    robsoft::Terminal t(240, 150, -160, 150, 30, -150);
    ret = robot->moveJoint(rclib::ROBOTCONSYS_ARM_1, t, 0.2);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);
    printState("after moveJoint + MOVE_Y");

    // MOVE_ROTATE模式 + 机械臂运动 + 夹爪控制
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_ROTATE, 0, 0, 0.5);
    robsoft::Joints j(dof);
    for(int i=0; i<dof; i++) j[robsoft::JOINTINDEX(i)] = 10.0 * i;
    ret = robot->moveABSJointR(rclib::ROBOTCONSYS_ARM_1, j, 0.2);
    if(ret != 0) printf("  error: %d\n", ret);
    robot->waitMotionCMDFinish(rclib::ROBOTCONSYS_ARM_1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot->setClawState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHON);
    robot->updateClawState(rclib::ROBOTCONSYS_ARM_1);
    robot->setMotionControl(DevLayer::VEHICLE_MODE::VEHICLE_MODE_NORMAL, 0, 0, 0);
    printf("  claw state: %d\n", robot->getClawState(rclib::ROBOTCONSYS_ARM_1));
    printState("after moveJoint");
    robot->setClawState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);

    //==================== 结束 ====================
    // 关闭伺服
    robot->setVehicleServoState(rclib::SWITCHOFF);
    robot->setServoState(rclib::ROBOTCONSYS_ARM_1, rclib::SWITCHOFF);

    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot->setAuthority(DevLayer::AUTHORITY_NONE);
    robot->close();
    printf("Test3 close\n");
    // free robot
    (*freeRobotConSys)(robot);

    return 0;
}
int main(int argc, char* argv[]){
    // 默认运行 testVhicle2，如需其他测试请修改此处
    // return testArm();
    // return testVehicle();
    // return TestArm2();
    // return testVhicle2();
    // return TestError();
    return Test3();
}
