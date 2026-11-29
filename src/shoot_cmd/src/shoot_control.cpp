#include "../include/shoot_cmd/shoot_control.h"

Shoot_Control::Shoot_Control(){
}

Shoot_Control::~Shoot_Control(){
    s.close();
}

bool Shoot_Control::init(const char *port_name,int baudrate){
    return s.open( port_name, baudrate, 'N', 8, 1);
} 

void Shoot_Control::mSleep(int mtime)
{
    struct timeval tv;
    unsigned long usec = static_cast<unsigned long>(mtime*1000) ;
    tv.tv_sec = usec / 1000000;
    tv.tv_usec = usec % 1000000;

    int err;
    do {
        err = select(0, NULL, NULL, NULL, &tv);
    } while(err < 0 && errno == EINTR);
}

void Shoot_Control::uSleep(int usec)
{
    struct timeval tv;
    tv.tv_sec = usec / 1000000;
    tv.tv_usec = usec % 1000000;

    int err;
    do {
        err = select(0, NULL, NULL, NULL, &tv);
    } while(err < 0 && errno == EINTR);
}

void Shoot_Control::shoot()
{
    char buf[8] = {0x55, 0x01, 0x12, 0x00, 0x00, 0x00, 0x01, 0x69};
    int n = s.send(buf, 8);
    if (n == 8)
        ROS_INFO("[炮串口] 开炮指令已下发：55 01 12 00 00 00 01 69（%d 字节）", n);
    else
        ROS_ERROR("[炮串口] 开炮指令下发不完整：%d/%d 字节", n, 8);
}

void Shoot_Control::stop_shoot()
{
    char buf[8] = {0x55, 0x01, 0x11, 0x00, 0x00, 0x00, 0x01, 0x68};
    int n = s.send(buf, 8);
    if (n == 8)
        ROS_INFO("[炮串口] 上膛指令已下发：55 01 11 00 00 00 01 68（%d 字节）", n);
    else
        ROS_ERROR("[炮串口] 上膛指令下发不完整：%d/%d 字节", n, 8);
}

Shoot_Control sc;

void shoot_cb(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("[炮串口] 收到 /shoot 指令：%s", msg->data.c_str());
    if (msg->data == "shoot")
    {
        sc.shoot();
    }
    else if (msg->data == "stopshoot")
    {
        sc.stop_shoot();
    }
    else
    {
        ROS_WARN("[炮串口] 未知 /shoot 指令：%s（仅支持 shoot / stopshoot）", msg->data.c_str());
    }
}

int main(int argc, char** argv){
    ros::init(argc, argv, "shoot_control");
    ros::NodeHandle n;
    ros::Subscriber shoot_sub = n.subscribe("/shoot", 1000, shoot_cb);;
    char portname[20];
    sprintf(portname,"/dev/shoot");
    if (!sc.init(portname, 9600))
    {
        ROS_ERROR("[炮串口] 打开 %s 失败（9600 8N1）；炮指令无法下发，节点退出。请检查设备是否存在、是否被其它节点占用、当前用户是否有读写权限", portname);
        return 1;
    }
    ROS_INFO("[炮串口] 已打开 %s（9600 8N1），等待 /shoot 指令", portname);
    ros::Rate loop_rate(200);
    while (ros::ok())
    {
        ros::spinOnce();
        loop_rate.sleep();
    }
    
}

