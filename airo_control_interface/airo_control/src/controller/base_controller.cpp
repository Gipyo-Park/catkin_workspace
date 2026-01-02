#include "airo_control/controller/base_controller.h"

Eigen::Vector3d BASE_CONTROLLER::q2rpy(const geometry_msgs::Quaternion& quaternion){
    tf::Quaternion tf_quaternion;
    Eigen::Vector3d euler;
    tf::quaternionMsgToTF(quaternion,tf_quaternion);
    tf::Matrix3x3(tf_quaternion).getRPY(euler.x(), euler.y(), euler.z());
    return euler;
}

geometry_msgs::Quaternion BASE_CONTROLLER::rpy2q(const Eigen::Vector3d& euler){
    geometry_msgs::Quaternion quaternion = tf::createQuaternionMsgFromRollPitchYaw(euler.x(), euler.y(), euler.z());
    return quaternion;
}

float BASE_CONTROLLER::inverse_thrust_model(const double& a_z,const float& voltage,const Param& param,const ThrustModel& thrust_model){
    float thrust;

    if (param.enable_thrust_model) {
        thrust = ((sqrt((thrust_model.mass*a_z)/(thrust_model.K1*pow(voltage,thrust_model.K2))+pow(((1-thrust_model.K3)/(2*sqrt(thrust_model.K3))),2))-((1-thrust_model.K3)/(2*sqrt(thrust_model.K3))))/sqrt(thrust_model.K3));
    }
    else {

        /*
            float collective_thrust = _acc_sp(2) * (_hover_thrust / CONSTANTS_ONE_G) - _hover_thrust;
            px4 에는 이렇게 되어있다
        */
        thrust = (a_z/g)*param.hover_thrust;
        ROS_INFO_THROTTLE(1.0, "a_z = %f ", a_z);
        // std::cout << "a_z:   " << a_z << std::endl;
    }

    if (thrust > 1.0) {
        // 1.0초마다 한 번씩만 에러 메시지를 출력합니다.
        ROS_ERROR_THROTTLE(1.0, "Thrust = %f ", thrust);
        // ROS_ERROR("Thrust = %f",thrust);
        thrust = 1.0;
    }
    else if (thrust < 0.0) {
        // 0.0 미만일 때도 동일하게 적용할 수 있습니다.
        ROS_ERROR_THROTTLE(1.0, "Thrust = %f ", thrust);
        thrust = 0.0;
    }

    return thrust;
}