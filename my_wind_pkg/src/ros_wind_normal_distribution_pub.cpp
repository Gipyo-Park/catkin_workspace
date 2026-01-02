// #include <ros/ros.h>
// #include <gazebo/msgs/msgs.hh>
// #include <gazebo/transport/transport.hh>
// #include <geometry_msgs/Twist.h>

// #include <stdio.h>

// #include <boost/bind.hpp>
// #include <Eigen/Eigen>
// #include <gazebo/gazebo.hh>
// #include <gazebo/physics/physics.hh>
// #include <gazebo/common/common.hh>
// #include <gazebo/common/Plugin.hh>

// #include "gazebo/transport/transport.hh"
// #include "gazebo/msgs/msgs.hh"

#include <ros/ros.h>
#include <geometry_msgs/Vector3.h>

int main(int argc, char **argv)
{
    if (!ros::isInitialized())
    {
        ros::init(argc, argv, "ros_wind_normal_distribution_pub");
    }
    ros::NodeHandle nh;
    // this->rosNode = new ros::NodeHandle(this->namespace_);
    // this->my_wind_pub_ = this->rosNode->advertise();
    ros::Publisher my_wind_normal_distribution_Mean_Max_Variance_X_pub_ = nh.advertise<geometry_msgs::Vector3>("/wind_normal_distribution_Mean_Max_Variance_X_pub", 10);
    ros::Publisher my_wind_normal_distribution_Mean_Max_Variance_Y_pub_ = nh.advertise<geometry_msgs::Vector3>("/wind_normal_distribution_Mean_Max_Variance_Y_pub", 10);
    ros::Publisher my_wind_normal_distribution_Mean_Max_Variance_Z_pub_ = nh.advertise<geometry_msgs::Vector3>("/wind_normal_distribution_Mean_Max_Variance_Z_pub", 10);
    ros::Publisher my_wind_normal_distribution_XYZ_Direction_pub_ = nh.advertise<geometry_msgs::Vector3>("/wind_normal_distribution_XYZ_Direction_pub", 10);
    ros::Rate loop_rate(100);

    while (ros::ok())
    {
        geometry_msgs::Vector3 Wind_Normal_Distribution_Mean_Max_Variance_X;
        Wind_Normal_Distribution_Mean_Max_Variance_X.x = 0.0; // windVelocityMean
        Wind_Normal_Distribution_Mean_Max_Variance_X.y = 0.0; // windVelocityMax
        Wind_Normal_Distribution_Mean_Max_Variance_X.z = 0.0; // windVelocityVariance

        geometry_msgs::Vector3 Wind_Normal_Distribution_Mean_Max_Variance_Y;
        Wind_Normal_Distribution_Mean_Max_Variance_Y.x = 0.0; // windVelocityMean
        Wind_Normal_Distribution_Mean_Max_Variance_Y.y = 0.0; // windVelocityMax
        Wind_Normal_Distribution_Mean_Max_Variance_Y.z = 0.0; // windVelocityVariance

        geometry_msgs::Vector3 Wind_Normal_Distribution_Mean_Max_Variance_Z;
        Wind_Normal_Distribution_Mean_Max_Variance_Z.x = 0.0; // windVelocityMean
        Wind_Normal_Distribution_Mean_Max_Variance_Z.y = 0.0; // windVelocityMax
        Wind_Normal_Distribution_Mean_Max_Variance_Z.z = 0.0; // windVelocityVariance

        geometry_msgs::Vector3 Wind_Normal_Distribution_XYZ_Direction;
        Wind_Normal_Distribution_XYZ_Direction.x = 0.0; // windDirectionMean x
        Wind_Normal_Distribution_XYZ_Direction.y = 0.0; // windDirectionMean y
        Wind_Normal_Distribution_XYZ_Direction.z = 0.0; // windDirectionMean z

        my_wind_normal_distribution_Mean_Max_Variance_X_pub_.publish(Wind_Normal_Distribution_Mean_Max_Variance_X);
        my_wind_normal_distribution_Mean_Max_Variance_Y_pub_.publish(Wind_Normal_Distribution_Mean_Max_Variance_Y);
        my_wind_normal_distribution_Mean_Max_Variance_Z_pub_.publish(Wind_Normal_Distribution_Mean_Max_Variance_Z);
        my_wind_normal_distribution_XYZ_Direction_pub_.publish(Wind_Normal_Distribution_XYZ_Direction);
        ros::spinOnce();
        loop_rate.sleep();
    }

    // my_wind_pub_->Publish(*my_wind)  //이거는 가제보에서 쓰는 방식
    /*
        geometry_msgs::Twist my_wind;
        my_wind.linear.x = 0.5;
        my_wind.linear.y = 0;
        my_wind.linear.z = 0;

    */

    // ignition::math::Vector3d my_wind
    /*
    gazebo::msgs::Vector3d* my_wind = new gazebo::msgs::Vector3d();
    my_wind->set_x(5);
    my_wind->set_y(5);
    my_wind->set_z(5);
    */

    /*
    gazebo::transport::NodePtr node(new gazebo::transport::Node());
    node->Init();
    gazebo::transport::PublisherPtr pub = node->Advertise<gazebo::msgs::Vector3d>("~/my_change_wind");

    while (ros::ok())
    {
        gazebo::msgs::Vector3d* my_wind = new gazebo::msgs::Vector3d();
        // 여기에 my_wind_v를 설정하는 코드 추가
        pub->Publish(*my_wind);

        ros::spinOnce();
    }
    */

    return 0;
}
