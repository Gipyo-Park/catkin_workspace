#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#include <ros/ros.h>
#include <tf/tf.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/AccelStamped.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <sensor_msgs/BatteryState.h>
#include <airo_message/ReferenceStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <eigen3/Eigen/Dense>

class BASE_CONTROLLER{
protected:
    struct Param{
        bool pub_debug = false;
        bool enable_thrust_model = false;
        double hover_thrust = 0.0;
    };

    struct ThrustModel{
        float mass;
        float K1;
        float K2;
        float K3;
    };

    Param param;
    ThrustModel thrust_model;
    double g = 9.80665;
    Eigen::Vector3d ref_euler,current_euler,target_euler;
    mavros_msgs::AttitudeTarget attitude_target;
    
public:
    virtual void pub_debug() = 0;
    virtual double get_hover_thrust() = 0;
    virtual mavros_msgs::AttitudeTarget solve(const geometry_msgs::PoseStamped&, const geometry_msgs::TwistStamped&, const geometry_msgs::AccelStamped&, const airo_message::ReferenceStamped&, const sensor_msgs::BatteryState&) = 0;
    /*
        이 문법은 "이 함수는 설계도에만 존재하는 '필수 기능 목록'이다. BASE_CONTROLLER를 상속받는 모든 자식 클래스(MPC, Backstepping 등)는 반드시 이 함수를 자신만의 방식으로 구현해야 한다"는 C++의 강력한 규칙
        오버라이드 (Override): 부모 클래스에 정의된 **가상 함수(virtual)**를 자식 클래스에서 완전히 동일한 형태(이름, 인자, 반환값)로 재정의하는 것을 의미
        오버로드 (Overload): 하나의 클래스 안에서 이름은 같지만 인자의 종류나 개수가 다른 여러 함수를 정의하는 것을 의미

    */
    Eigen::Vector3d q2rpy(const geometry_msgs::Quaternion&);
    geometry_msgs::Quaternion rpy2q(const Eigen::Vector3d&);
    float inverse_thrust_model(const double& a_z,const float& voltage,const Param& param,const ThrustModel& thrust_model);

};

#endif