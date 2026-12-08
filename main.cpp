#include"pid.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <stdio.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
int main() {
    setvbuf(stdout, NULL, _IOLBF, 0);
    int s;
    struct sockaddr_can addr;
    struct ifreq ifr;
    struct can_frame tx_frame, rx_frame;
    struct can_frame fb_frame;
    // 初始化 UDP 发送端，用来给 Python 网页喂数据
    int udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in web_addr;
    web_addr.sin_family = AF_INET;
    web_addr.sin_port = htons(8080);
    web_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    // 1. 建立连接（跟之前一模一样）
    s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    strcpy(ifr.ifr_name, "can0");
    ioctl(s, SIOCGIFINDEX, &ifr);
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr));
    int loopback = 0;
    setsockopt(s, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));
    int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);
    printf("主控程序启动！开始以 100Hz 的频率发送指令并接收反馈...\n");

    PID_Controller speed_pid;
    PID_Init(&speed_pid, 5.0, 0, 0, 16384, -16384);
    int16_t target_current =0; // 我们期望的电流初始值
    speed_pid.target=385;
    int      loop_cnt    = 0;       // 100 次循环 ≈ 1 秒
    int      miss_cnt    = 0;       // 连续多少个周期没收到 0x201
    unsigned rx201_cnt   = 0;       // 1 秒内收到的 0x201 帧数
    unsigned rxother_cnt = 0;       // 1 秒内收到的其它帧数
    unsigned last_other  = 0xFFFFFFFF;
    // 2. 主循环（模拟机器人的大脑）
    while (1) {
        // ---------- 【发送部分】 ----------
        tx_frame.can_id = 0x200;
        tx_frame.can_dlc = 8;
        tx_frame.data[0] = (target_current >> 8) & 0xFF;
        tx_frame.data[1] = target_current & 0xFF;
        for(int i=2; i<8; i++) tx_frame.data[i] = 0; // 2,3,4号置零

        if (write(s, &tx_frame, sizeof(struct can_frame)) < 0)
            perror("write 0x200");

        // ---------- 【接收部分】 ----------
        int nbytes;
        int got_201 = 0;
        while ((nbytes = read(s, &rx_frame, sizeof(struct can_frame))) > 0) {
            if (rx_frame.can_id == 0x201) {
                fb_frame = rx_frame;     // 留一份最新的
                got_201 = 1;
                rx201_cnt++;
            } else {
                rxother_cnt++;
                last_other = rx_frame.can_id;
            }
        }
        if (got_201) {
            // ★ 改动：显式强转，负转速才不会出符号扩展的歧义（逻辑和原来一样）
            int16_t actual_speed = (int16_t)((fb_frame.data[2] << 8) | fb_frame.data[3]);
            //int16_t actual_current = (rx_frame.data[4] << 8) | rx_frame.data[5];
            float pid_output = PID_Calculate(&speed_pid, actual_speed);
            // ★ 改动：先按 float 限幅，再转 int16_t。
            //   原来的顺序是先 (int16_t) 再比较，一旦 max_output 被放大到 32768 以上，
            //   40000 会被截成 -25536，正扭矩瞬间变满反向扭矩。
            if (pid_output >  16384.0f) pid_output =  16384.0f;
            if (pid_output < -16384.0f) pid_output = -16384.0f;
            target_current = (int16_t)pid_output;
            // 把数据转成字符串，通过 UDP 发给 Python
            char udp_msg[20];
            snprintf(udp_msg, sizeof(udp_msg), "%d", actual_speed);   // ★ sprintf -> snprintf
            sendto(udp_sock, udp_msg, strlen(udp_msg), 0, (struct sockaddr*)&web_addr, sizeof(web_addr));
            // ★ 改动：原来这里连着两条一样的 printf，合成一条
            printf("目标: %.0f | 实际: %d | 下发电流: %d\n",
                   speed_pid.target, actual_speed, target_current);
            miss_cnt = 0;
        } else if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            // ★ 改动：原来是空分支。EAGAIN 是"暂时没数据"，正常；
            //   其它错误（ENETDOWN / ENOBUFS / EBADF）必须报出来，否则永远查不到原因。
            perror("read");
        }
        // ★ 新增：反馈超时保护。
        //   总线一断（插头松 / 电调掉电 / bus-off），target_current 会停在最后一次的值上，
        //   电机就带着这个电流一直转。连续 10 个周期（≈100ms）没有 0x201 就把电流清零。
        if (!got_201) miss_cnt++;
        if (miss_cnt > 10) {
            target_current = 0;
            speed_pid.integral = 0;
            speed_pid.last_error = 0;
            if (miss_cnt == 11)
                printf("[安全] 超过 100ms 没有收到 0x201 反馈，电流已清零。\n");
        }
        // ★ 新增：每秒打印一次"总线上到底有什么"，这是排查最关键的一条信息。
        if (++loop_cnt >= 100) {
            loop_cnt = 0;
            if (rx201_cnt == 0) {
                if (rxother_cnt == 0)
                    printf("[诊断] 1 秒内总线上一帧都没收到！检查：can0 是否 UP / "
                           "波特率是否 1000000 / 接线与 120Ω 终端电阻 / 虚拟机 USB 直通\n");
                else
                    printf("[诊断] 有帧，但没有 0x201。最近一个 ID=0x%03X "
                           "（电调 ID 不是 1？反馈 0x201~0x204 对应 ID1~4，控制帧 ID5~8 用 0x1FF）\n",
                           last_other);
            }
            rx201_cnt = 0;
            rxother_cnt = 0;
        }

        // ---------- 【延时控制】 ----------
        // 模拟 100Hz 的频率，也就是休息 10 毫秒（10000微秒）
        usleep(10000);
    }

    close(s);
    return 0;
}
