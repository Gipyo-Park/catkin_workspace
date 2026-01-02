#include <mavros/mavros_plugin.h>
#include <pluginlib/class_list_macros.h>
#include <iostream>
#include <std_msgs/Char.h>
#include <std_msgs/Float32.h> // float32 메시지 타입 추가
#include <string.h>           // memset을 사용하기 위해 수정



namespace mavros
{
    namespace extra_plugins
    {
        class KeyboardCommandPlugin : public plugin::PluginBase
        {
        public:
            KeyboardCommandPlugin() : PluginBase(),
                                      nh("~keyboard_command") // /mavros/keyboard_command/** 라는 노드이름을 생성
            {
                // 생성자에서 기본값 지정 (예: "e")
                std::memset(kc.name.data(), 0, kc.name.size());
                kc.name[0] = 'e';  // 기본값 지정
                if (kc.name.size() > 1)
                kc.name[1] = '\0';
                kc.value = 0;
            }

            void initialize(UAS &uas_) override
            {
                PluginBase::initialize(uas_);
                keyboard_char_sub = nh.subscribe("failure_mode", 10, &KeyboardCommandPlugin::keyboard_char, this);
                keyboard_float_sub = nh.subscribe("failure_number", 10, &KeyboardCommandPlugin::keyboard_float, this);
            }

            Subscriptions get_subscriptions() override
            {
                return {}; // RX 비활성화
            }

        private:
            ros::NodeHandle nh;
            ros::Subscriber keyboard_char_sub;
            ros::Subscriber keyboard_float_sub;
            mavlink::common::msg::NAMED_VALUE_FLOAT kc;
            // mavlink::common::msg::KEY_COMMAND kc{};

            void keyboard_char(const std_msgs::Char::ConstPtr &req)
            {
                char received_char = req->data;

                // kc.name 배열 초기화 및 문자 복사
                std::memset(kc.name.data(), 0, kc.name.size()); // 배열을 0으로 초기화
                strncpy(kc.name.data(), &received_char, 1);     // 첫 번째 문자 복사
                kc.name[kc.name.size() - 1] = '\0';             // null 종결자 추가

                kc.time_boot_ms = static_cast<uint32_t>(ros::Time::now().toNSec() / 1000000); // 밀리초 변환

                std::cout << "[keyboard_command] Received Char in mavros: " << kc.name.data() << std::endl;

                UAS_FCU(m_uas)->send_message_ignore_drop(kc);
            }

            void keyboard_float(const std_msgs::Float32::ConstPtr &req)
            {
                float received_float = req->data;

                kc.value = received_float;
                kc.time_boot_ms = static_cast<uint32_t>(ros::Time::now().toNSec() / 1000000); // 밀리초 변환

                std::cout << "[keyboard_command] Received Value in mavros: " << kc.value << std::endl;

                UAS_FCU(m_uas)->send_message_ignore_drop(kc);
            }
        };
    } // namespace extra_plugins
} // namespace mavros

// 플러그인 등록
PLUGINLIB_EXPORT_CLASS(mavros::extra_plugins::KeyboardCommandPlugin, mavros::plugin::PluginBase)
