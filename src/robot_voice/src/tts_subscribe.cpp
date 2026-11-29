#include <string>
#include <cstdlib>
#include <iostream>

#include <ros/ros.h>
#include <std_msgs/String.h>

// Edge-TTS 在线合成，非常自然女声
// 返回 0 表示合成+播放正常结束；非 0 表示失败
int speak(const std::string& text)
{
    // 推荐：晓晓（温柔自然女声）
    std::string cmd =
        "edge-tts --text \"" + text + "\" "
        "--voice zh-CN-XiaoxiaoNeural "
        "--rate=+10% "          // 语速稍快一点
        "--volume=+0% "
        "2>/dev/null | mpv - --no-video --quiet";

    return std::system(cmd.c_str());
}

static ros::Publisher g_tts_done_pub;

// 播报结束（mpv 播放完）后发布完成事件，供导航/流程节点做时序衔接
void callback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("TTS 开始播报: %s", msg->data.c_str());

    int rc = speak(msg->data);

    std_msgs::String done;
    if (rc == 0)
    {
        done.data = msg->data;
        ROS_INFO("TTS 播报完成: %s", msg->data.c_str());
    }
    else
    {
        // 用 ERROR: 前缀把失败也作为完成事件上报，避免上游一直等
        done.data = std::string("ERROR:") + msg->data;
        ROS_WARN("TTS 播报失败(rc=%d): %s", rc, msg->data.c_str());
    }
    g_tts_done_pub.publish(done);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "tts_edge");
    ros::NodeHandle nh;

    g_tts_done_pub = nh.advertise<std_msgs::String>("tts_done", 10);
    ros::Subscriber sub = nh.subscribe("voiceWords", 10, callback);
    ros::spin();
    return 0;
}
