#include <ros/ros.h>

#include "airo_control/airo_control_fsm.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "airo_control_node");
    ros::NodeHandle nh;
    int FSM_FREQUENCY;
    nh.getParam("airo_control_node/fsm/fsm_frequency",FSM_FREQUENCY);
    ros::Rate loop_rate(FSM_FREQUENCY);
    AIRO_CONTROL_FSM fsm(nh);
    // fsm이 AIRO_CONTROL_FSM 클래스를 가리키는 객체가 되는 순간 초기화 작업을 해줘야하는데,
    // 그전에 :  C++ 언어에는 **"클래스의 객체를 생성할 때는, 반드시 클래스와 이름이 똑같은 특별한 함수를 호출한다"**는 매우 중요한 **약속(규칙)**이 있습니다. 이 함수를 **생성자(Constructor)**라고 부릅니다.
    // 그래서 초기화를 할때 AIRO_CONTROL_FSM::AIRO_CONTROL_FSM(ros::NodeHandle&); 이거를 해야하기 때문에 nh가 들어간다.
    // 그리고 객체를 만들때도 무조건 한번은 이렇게 초기화를 시켜줘야한다.

    
    while(ros::ok()){
        ros::spinOnce();
        fsm.process();
        loop_rate.sleep();
    }

    return 0;
}