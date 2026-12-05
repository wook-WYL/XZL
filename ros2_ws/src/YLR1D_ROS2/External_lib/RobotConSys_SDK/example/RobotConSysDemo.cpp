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

int main(int argc, char* argv[]){
    // return testArm();
     return testVehicle();
}
