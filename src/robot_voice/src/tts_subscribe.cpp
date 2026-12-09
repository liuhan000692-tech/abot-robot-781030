#include <string>
#include <sstream>
#include <cstdlib>
#include <iostream>
#include <sys/wait.h>
#include <unistd.h>

#include <ros/ros.h>
#include <std_msgs/String.h>

// Edge-TTS 在线合成，非常自然女声。
//
// 两个必须的生产环境约束：
//  1) 整条「合成 + 播放」管道带硬超时。断网时 edge-tts 可能长时间卡在建连/重试，
//     不设上限会一直占着回调线程；上游 speak_and_wait 超时后车就开走了，之后喇叭
//     才出声 → 变成「边走边播」，按规则直接不得语音分。
//  2) 先合成到临时文件再播放。直接把 edge-tts 的输出通过管道喂给 mpv，mpv 初始化
//     音频设备期间会丢掉开头一小段（实测「比赛开始」被吞成「开始」）。落盘后 mpv
//     拿到的是完整文件，起播不会截头。
//
// 需要彻底离线时，可把 speak() 换成播放本地预录音频（edge-tts 事先合成好入库），
// 不再依赖网络。

static double g_timeout_sec = 8.0;

// 单引号包裹的 shell 转义：文本中的 ' " ` $ \ 都不会被 sh 解释
static std::string shell_quote(const std::string& s)
{
    std::string out = "'";
    for (std::string::size_type i = 0; i < s.size(); ++i)
    {
        if (s[i] == '\'')
            out += "'\\''";
        else
            out += s[i];
    }
    out += "'";
    return out;
}

// 返回 std::system 的等待状态（0 = 合成+播放正常结束）；需用 exit_code_of 取真实退出码
int speak(const std::string& text, double timeout_sec)
{
    std::ostringstream name;
    name << "/tmp/tts_edge_" << static_cast<long>(getpid()) << ".mp3";
    const std::string media = name.str();

    // 退出码必须先存下来再删临时文件：rm -f 恒返回 0，若写成「...; rm -f ...」，
    // 断网/edge-tts 失败时状态会被 rm 覆盖成 0，上层误判为播报成功。
    std::string pipeline =
        "edge-tts --text " + shell_quote(text) +
        " --voice zh-CN-XiaoxiaoNeural"
        " --rate=+10% "          // 语速稍快一点
        " --volume=+0% "
        " --write-media " + shell_quote(media) +
        " 2>/dev/null && mpv " + shell_quote(media) + " --no-video --quiet"
        "; rc=$?; rm -f " + shell_quote(media) + "; exit $rc";

    std::ostringstream cmd;
    // -k 2：先 TERM 整条管道（超时会连子进程组一起发信号），2 s 后仍不退则 KILL
    cmd << "timeout -k 2 " << timeout_sec << " sh -c " << shell_quote(pipeline);
    return std::system(cmd.str().c_str());
}

// std::system 返回的是 wait 状态，不是退出码：124 要经 WEXITSTATUS 才能看到
static int exit_code_of(int status)
{
    if (status != -1 && WIFEXITED(status))
        return WEXITSTATUS(status);
    return -1;
}

static ros::Publisher g_tts_done_pub;

// 播报结束（mpv 播放完）后发布完成事件，供导航/流程节点做时序衔接
void callback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("TTS 开始播报（硬超时 %.1f s）: %s", g_timeout_sec, msg->data.c_str());

    int status = speak(msg->data, g_timeout_sec);
    int code = exit_code_of(status);

    std_msgs::String done;
    if (status == 0)
    {
        done.data = msg->data;
        ROS_INFO("TTS 播报完成: %s", msg->data.c_str());
    }
    else
    {
        // 用 ERROR: 前缀把失败也作为完成事件上报，避免上游一直等
        done.data = std::string("ERROR:") + msg->data;
        ROS_WARN("TTS 播报失败(status=%d exit=%d, exit=124 表示硬超时): %s",
                 status, code, msg->data.c_str());
    }
    g_tts_done_pub.publish(done);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "tts_edge");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    // 与 navi.py 的 ~speech_wait_sec（默认 11 s）配套：必须满足
    // tts_timeout + kill 宽限(2 s) < speech_wait_sec，否则会出现上游已继续执行、
    // 子进程仍在出声（边走边播）
    pnh.param("tts_timeout", g_timeout_sec, 8.0);
    if (g_timeout_sec < 3.0)
    {
        ROS_WARN("tts_timeout=%.1f 过小，按 3.0 s 处理", g_timeout_sec);
        g_timeout_sec = 3.0;
    }
    ROS_INFO("TTS 硬超时: %.1f s（含 2 s SIGKILL 宽限）", g_timeout_sec);

    g_tts_done_pub = nh.advertise<std_msgs::String>("tts_done", 10);
    ros::Subscriber sub = nh.subscribe("voiceWords", 10, callback);
    ros::spin();
    return 0;
}
