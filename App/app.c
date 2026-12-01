#include "Emm_V5.h"
#include "LED.h"
#include "PWM.h"
#include "Serial.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "disp.h"
#include "exti.h"
#include "imu.h"
#include "nailong_move.h"
#include "pid.h"
#include "switch_io.h"
#include "time_OLED.h"
#include "timer_hal.h"
#include "uart_hal.h"
#include "wit_c_sdk.h"
#include <math.h>

/* 色环定标的画面原点与像素当量。
   注释符号约定：x 变小 = 物块在车体右侧（从外侧往内看）；y 变大 = 物块往地图内侧。
   原点接近各画面的几何中心（1920×1080 → 960,540；640×480 → 320,240），差值几像素是标定残差。
   换相机 / 换安装高度 / 换分辨率都必须重标这两组数。 */
#define RING_CENTER_X   955.0f      /* 精定标 1920×1080 画面原点（像素） */
#define RING_CENTER_Y   519.0f
#define RING_PX_TO_MM   0.29239766f
#define COARSE_CENTER_X 316.0f      /* 粗定标 640×480 画面原点 */
#define COARSE_CENTER_Y 238.0f
#define COARSE_PX_TO_MM 1.1805555f

int acc[4];
float direct_x         = 0;
float direct_y         = 0;
float block_spacing_mm = 150;
float x_origin         = 0;
float y_origin         = 0;
int task[12];                       // 组1/3=抓取顺序(颜色1~6) 组2/4=放置顺序(环号1~3)
int slot_order[6];                  // 存储颜色信息
float angle = 0;

void solve_block_offset(uint8_t task_choose, float distance, uint8_t color);
void solve_ring_offset(uint8_t res_choice);
uint8_t ring_of_color(uint8_t color);

void place_ring(uint8_t ring_no);   // 色环位置放置物块
void stack_block(uint8_t task);     // 码垛位置放置物块
void pick_ring(uint8_t ring_no);    // 色环位置拿物块

void turntable_align(uint8_t task); // 圆盘位置拿物块，识别就位
void turntable_grab(uint8_t task);  // 圆盘位置拿物块，识别到物块静止，此时抓取

void wait_vision_reply(uint8_t message, uint16_t time);
void arm_reset(void);

static const int GRAB_POS_X[3] = {328, 124, 495};
static const int GRAB_POS_Y[3] = {100, 400, 413};
#define GRAB_POS_TOL 35 /* 块心离位置中心的容差(px)。0.461mm/px → 约 16mm，间距 371~384px */

/* 问一次"颜色 c 的物块看到没、停稳没"。
   视觉只在 tracker 判定该颜色已停稳时才回真实坐标（第 9 位 = 颜色号），
   没看到/还没停稳一律回 "000000000"，第 9 位是 '0'。 */
/**
 * @brief    问一次"颜色 c 的物块看到没、停稳没"
 * @param    color ：任务码口径的颜色号 1~6（1红 2黄 3蓝 4绿 5黑 6浅蓝）
 * @retval   1 = 看到且已停稳；0 = 没看到 / 还没停稳
 */
static uint8_t query_block_seen(uint8_t color) {
    Serial_GetRxFlag();                     // 丢掉上一帧残留，否则会把旧帧当成这次的回帧
    Serial_SendByte((uint8_t)(0x40 + color));
    while (Serial_GetRxFlag() == 0) {
        disp_step((uint8_t)(0x40 + color)); // 等应答时刷屏，内容不变不推 I2C
    }
    return (uint8_t)(Serial_RxPacket[8] != 0x30);
}

/**
 * @brief    从 9 字节回帧里取 4 位 ASCII 十进制坐标
 * @param    p ：回帧指针（Serial_RxPacket）
 * @param    i ：起始位，0 = x，4 = y
 * @retval   像素坐标值
 */
static int pkt_px(const uint8_t* p, int i) {
    return (p[i] - 0x30) * 1000 + (p[i + 1] - 0x30) * 100 + (p[i + 2] - 0x30) * 10
         + (p[i + 3] - 0x30);
}

/* 颜色 c 现在在 p1/p2/p3 的哪一个？返回 1/2/3；离任何位置都超过容差返回 0
   （没看到、没停稳、正转到半路，都算 0）。取最近的那个位置，抗标定误差。 */
/**
 * @brief    这块颜色现在在 p1/p2/p3 的哪一个（取最近的，容差 GRAB_POS_TOL）
 * @param    color ：颜色号 1~6
 * @retval   1/2/3 = 位置号；0 = 没看到、没停稳，或离三个位置都超过容差
 */
static uint8_t block_position(uint8_t color) {
    if (query_block_seen(color) == 0) {
        return 0;
    }
    const int x = pkt_px(Serial_RxPacket, 0);
    const int y = pkt_px(Serial_RxPacket, 4);

    uint8_t best = 0;
    int bestd    = GRAB_POS_TOL * GRAB_POS_TOL;
    for (uint8_t i = 0; i < 3; ++i) {
        const int dx = x - GRAB_POS_X[i];
        const int dy = y - GRAB_POS_Y[i];
        const int d2 = dx * dx + dy * dy;
        if (d2 <= bestd) {
            bestd = d2;
            best  = (uint8_t)(i + 1);
        }
    }
    return best;
}

/* 兜底用：颜色 c 离哪个位置最近（完全不看容差），只有"根本没看到"才返回 0。
   给 wait_block_position 用 —— 三块里总有一块死活进不了 35px 窗口时，退化成
   "最近的那个位置"照常抓，否则那块能把整局卡死在这里。 */
static uint8_t nearest_position_any(uint8_t color) {
    if (query_block_seen(color) == 0) {
        return 0;
    }
    const int x = pkt_px(Serial_RxPacket, 0);
    const int y = pkt_px(Serial_RxPacket, 4);

    uint8_t best = 1;
    int bestd    = 0x7FFFFFFF;
    for (uint8_t i = 0; i < 3; ++i) {
        const int dx = x - GRAB_POS_X[i];
        const int dy = y - GRAB_POS_Y[i];
        const int d2 = dx * dx + dy * dy;
        if (d2 < bestd) {
            bestd = d2;
            best  = (uint8_t)(i + 1);
        }
    }
    return best;
}

/* 等颜色 c 落到三个位置中的任意一个，返回位置号（1/2/3）。
   车不动、只反复问：三块都在画面里，转盘转一圈它们会依次占住 p1/p2/p3。
   兜底：对准按"任意两块"通过，所以第三块可能一直进不了 GRAB_POS_TOL 的窗口；
   等满 8s（约两个停位周期）就退化成"最近的位置、忽略容差"，直接交给那一档臂姿去抓。 */
/**
 * @brief    等这块颜色落到 p1/p2/p3 任意一处（车不动，只反复问）
 * @param    color ：颜色号 1~6
 * @retval   位置号 1/2/3
 */
static uint8_t wait_block_position(uint8_t color) {
    const uint32_t t0 = HAL_GetTick();
    while (1) {
        const uint8_t pos = block_position(color);
        if (pos) {
            return pos;
        }
        if (HAL_GetTick() - t0 > 8000u) {
            const uint8_t any = nearest_position_any(color);
            if (any) {
                return any; // 8s 还没进窗口 → 不挑位置了，最近的那个就抓
            }
        }
        delay_ms1(120);     // 一帧 11 字节 @9600 约 12ms，视觉 25ms 一帧，别问太密
    }
}

/* 按抓取位调对应的一套臂姿：pos = 1/2/3 对应 p1/p2/p3 的夹取动作。
   所以这里三个位置统一走 grab —— p1 不需要 align 预备位，它自己第一句就是张开+下探。 */
/**
 * @brief    按抓取位调对应的臂姿并抓取
 * @param    pos ：位置号 1/2/3（= p1/p2/p3）
 * @retval   无
 */
static void grab_at_position(uint8_t pos) {
    if (pos == 0x01) {
        turntable_grab(0x01);
    } else {
        turntable_align(pos); // p2/p3：先到预备位
        turntable_grab(pos);  // 再抓
    }
}

/* 上电复位：夹爪张开 + 圆台回初始角。
   只做这两样 —— 升降和推杆不做自动复位：电流/碰撞判据没法在这台上稳定复现，
   臂的上下和伸缩人工摆到位的再上电（程序内 current_pos1/current_pos 上电恒为 0，
   也就是把"上电时臂在顶/在里"当成初始位）。 */
/**
 * @brief    上电复位：夹爪张开 + 圆台回初始角（升降和推杆要人工摆到位）
 * @retval   无
 */
static void arm_home(void) {
    gripper_open();
    turntable_set_angle(77.4f, 300); // 圆台回 PWM.c 注释里的初始角
}

/* 抓完把臂退回识别位
   识别位 = 推杆 60、升降 0（顶）、圆台 tt（第一轮 200 / 第二轮 278）——
   就是流程里第一次进入识别时用的那套数值，p1/p2/p3 的像素也必须是这个臂姿下量的。 */
/**
 * @brief    把臂退回识别位（相机装在爪子上，不回位看不到料盘）
 * @param    tt ：圆台角，第一轮 200.0f、第二轮 278.0f
 * @retval   无
 */
static void arm_to_recog(float tt) {
    move_all(-50.0f, 1000, 200, 0, 2000, 200, tt, 13);
    move_all(60.0f, 1000, 200, 0, 2000, 200, tt, 13);
}

/**
 * @brief    两点之间的像素距离
 * @param    x1,y1 ：第一点
 * @param    x2,y2 ：第二点
 * @retval   距离(px)
 */
static float dist_xy(float x1, float y1, float x2, float y2) {
    const float dx = x1 - x2;
    const float dy = y1 - y2;
    return sqrtf(dx * dx + dy * dy);
}

/**
 * @brief    把车对准料盘：任意两块各对准一个位置就通过，否则一步挪到位
 * @param    tt ：圆台角（识别位姿态），第一轮 200.0f、第二轮 278.0f
 * @retval   无（对上、放弃都在函数内 return）
 */
static void align_car_to_turntable(float tt) {
    /* 比例尺：三块在 r=100mm 的圆上，标定表重心到三点的平均距离就是 100mm 的像素数 */
    const float gx = ((float)GRAB_POS_X[0] + (float)GRAB_POS_X[1] + (float)GRAB_POS_X[2]) / 3.0f;
    const float gy = ((float)GRAB_POS_Y[0] + (float)GRAB_POS_Y[1] + (float)GRAB_POS_Y[2]) / 3.0f;
    const float ar = (dist_xy((float)GRAB_POS_X[0], (float)GRAB_POS_Y[0], gx, gy)
                      + dist_xy((float)GRAB_POS_X[1], (float)GRAB_POS_Y[1], gx, gy)
                      + dist_xy((float)GRAB_POS_X[2], (float)GRAB_POS_Y[2], gx, gy))
                   / 3.0f;
    if (ar < 10.0f) {
        return; // 标定表坏了
    }
    const float mmpp = 100.0f / ar;

    // arm_to_recog(tt);           // 量之前必须站在标定时的那个臂姿上

    float scan_pos    = 0.0f;
    float last_worst  = 1e9f;   // 上一轮的残差，用来判"挪了也没变好"
    uint8_t zero_miss = 0;      // 连续"一块都没回"的次数，够了才认为车偏了
    const uint32_t t0 = HAL_GetTick();
    for (uint8_t iter = 0; iter < 20 && HAL_GetTick() - t0 < 25000u; ++iter) {
        float px[3], py[3];
        uint8_t seen = 0;
        for (uint8_t i = 0; i < 3; ++i) {
            if (query_block_seen((uint8_t)slot_order[i]) == 0) {
                delay_ms1(250);
                continue;
            }
            px[seen] = (float)pkt_px(Serial_RxPacket, 0);
            py[seen] = (float)pkt_px(Serial_RxPacket, 4);
            ++seen;
            delay_ms1(250);     // 给另外两块留静止窗口
        }

        if (seen == 0) {        // 转盘在转（三块都判不出 still）或者车偏出视野
            if (++zero_miss >= 5) {
                zero_miss          = 0;
                const float target = 20.0f * (float)(iter / 2 + 1) * ((iter % 2) ? -1.0f : 1.0f);
                car_move_distance(target - scan_pos, 0, 80, 60);
                scan_pos = target;
                delay_ms1(800);
            } else {
                delay_ms1(300); // 等转盘停到下一个 120°
            }
            continue;
        }
        if (seen == 1) {        // 只看到一块：三选一定不出方向，等下一轮
            zero_miss = 0;
            delay_ms1(300);
            continue;
        }
        zero_miss = 0;

        /* 只要"任意两个"块各对准一个位置就算对准
           这里对所有"观测点两两组合 × 位置两两组合"
           求最大残差最小的那一对，它俩都 <= GRAB_POS_TOL 就通过；否则用这一对的平均
           位移去挪车。 */
        float best_worst = 1e9f, best_dx = 0.0f, best_dy = 0.0f;
        for (uint8_t i = 0; i < seen; ++i) {
            for (uint8_t j = 0; j < seen; ++j) {
                if (j == i) {
                    continue;
                }
                for (uint8_t pi = 0; pi < 3; ++pi) {
                    for (uint8_t pj = 0; pj < 3; ++pj) {
                        if (pj == pi) {
                            continue;
                        }
                        const float d1 =
                            dist_xy(px[i], py[i], (float)GRAB_POS_X[pi], (float)GRAB_POS_Y[pi]);
                        const float d2 =
                            dist_xy(px[j], py[j], (float)GRAB_POS_X[pj], (float)GRAB_POS_Y[pj]);
                        const float w = (d1 > d2) ? d1 : d2;
                        if (w < best_worst) {
                            best_worst = w;
                            best_dx =
                                ((px[i] - (float)GRAB_POS_X[pi]) + (px[j] - (float)GRAB_POS_X[pj]))
                                * 0.5f;
                            best_dy =
                                ((py[i] - (float)GRAB_POS_Y[pi]) + (py[j] - (float)GRAB_POS_Y[pj]))
                                * 0.5f;
                        }
                    }
                }
            }
        }

        if (best_worst <= (float)GRAB_POS_TOL) {
            return; // 已经有两块各自对准了一个位置，能抓了
        }
        if (best_worst >= last_worst - 1.0f) {
            return; // 挪了也不再变好：到落位抖动的极限了，别在原地蹭
        }
        last_worst = best_worst;

        car_move_distance(-best_dx * mmpp, -best_dy * mmpp, 80, 60); // 符号反了去掉负号
        delay_ms1(800);                                              // 车动完 tracker 要重新判稳
    }
}

char message[] = "Hello, BT - 04 from STM32F407!\r\n";
/**
 * @brief    主流程：扫任务码 → 原料区抓 3 块 → 粗加工区放 → 暂存区放 → 码垛 → 回启停区
 * @retval   无（不返回）
 */
void app_run(void) {
    /*
            所有的中断：
                    1.OLED每隔500ms更新角度数据（最好不启用，里面耗时很长）（会影响delay函数的调用正确与否）
                    2.delayms1函数在启用时最好关闭所有中断
                    3.PID每间隔50ms进行一次PID计算，花25ms给所有电机发送指令（耗时中等）
                    4.IMU每次接受信息触发一次中断
                    5.树莓派给stm32发送信息时触发中断
                    6.步进电机到位时发送信息中断
                    7.舵机控制每隔20ms定时控制角度
    */
    delay_init(168);
    board_init();          // 配置can总线协议
    LED_Init();            // 配置LED指示灯
    disp_init();           // OLED: 任务码/链路/角度
    Timer5_Init();         // TIM5 500ms: imu_scan 刷角度(原来在 OLED_Init 里调)
    Timer6_Init();         // delayms1的时钟
    PWM_Init();            // 使用定时器二，开启中断，实时控制舵机角度
    Serial_Init();         // 通讯串口1初始化，用UART1
    Switch_Init();         // 开关初始化
    imu_init();            // 使用UART2
    PIDInit();             // 用定时器实现定时中断//周期为50ms//该中断最好不要被别的中断打断
    Key_EXTI_Init();       // 按键中断//向树莓派发送重启命令
    motor_move_enable = 1; // 使能电机的运动
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    arm_home();                                      // 上电先把臂收到最顶，再等开关
    //**************************测试代码***************************//
    while (switch_pressed() == 1) {
        LED_Toggle2();
        delay_ms1(50);
    } // 树莓派已经准备好，按下开关即可启动
    //*************************第一轮*************************//

    wait_vision_reply(0x35, 10000);
    //**************************指示灯闪烁，可以开始***************************//
    while (switch_pressed() == 1) {
        LED_Toggle2();
        delay_ms1(50);
    } // 树莓派已经准备好，按下开关即可启动
    mypid.integral = 0;
    WHT101_ANGLEZCali(); // 101z轴置零
    Serial_GetRxFlag();
    Serial_SendByte(0x31);
    //***************************第一部分，识别二维码并显示，大致移动到原料区*********************//
    // 扫二维码
    car_move2(150, 0, 150, 150);
    car_move1(0, -530, 150, 200);
    // 读取树莓派信息
    while (1) {
        if (Serial_GetRxFlag() == 1) { // 收到数据包
            break;
        }
    }
    task[0] = Serial_RxPacket[0] - 0x30;
    task[1] = Serial_RxPacket[1] - 0x30;
    task[2] = Serial_RxPacket[2] - 0x30;
    task[3] = Serial_RxPacket[4] - 0x30;
    task[4] = Serial_RxPacket[5] - 0x30;
    task[5] = Serial_RxPacket[6] - 0x30;

    disp_task(Serial_RxPacket);

    /* 2027 规则：一局 4 组数——组1 抓取(颜色) / 组2 放置(环号) / 组3 抓取(颜色) / 组4 放置(环号)。
       组3、组4 用 '0' 再要一帧。 */
    wait_vision_reply(0x30, 10000);
    task[6]  = Serial_RxPacket[0] - 0x30;
    task[7]  = Serial_RxPacket[1] - 0x30;
    task[8]  = Serial_RxPacket[2] - 0x30;
    task[9]  = Serial_RxPacket[4] - 0x30;
    task[10] = Serial_RxPacket[5] - 0x30;
    task[11] = Serial_RxPacket[6] - 0x30;

    block_platform_set_slot(0x01);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//
    // 复位到识别的位置
    move_all1(-120.0f, 1000, 200, 0, 2000, 200, 200, 13);
    gripper_open();

    car_move1(0, -1000 + 90, 150, 200);
    move_all1(40.0f, 1000, 200, 0, 2000, 200, 200, 13);
    // 先问"要抓的第一个颜色在哪"：opcode = 0x40 + 颜色号
    Serial_GetRxFlag();
    Serial_SendByte((uint8_t)(0x40 + task[0]));
    car_move2(-30, 0, 100, 100);

    // 抓取顺序直接取任务码组1（组3 是第二批）
    slot_order[0] = task[0];
    slot_order[1] = task[1];
    slot_order[2] = task[2];
    /* 按任务码顺序抓：等颜色 i 落到 p1/p2/p3 的哪一处，就调那一处的臂姿 */
    // 1.圆台拿走第一个物块
    block_platform_set_slot(0x01);
    align_car_to_turntable(200.0f); // 先把车对准料盘（内部会先把臂放到识别位）
    grab_at_position(wait_block_position((uint8_t)slot_order[0]));

    // 2.圆台拿走第二个物块
    block_platform_set_slot(0x02);
    arm_to_recog(200.0f);
    grab_at_position(wait_block_position((uint8_t)slot_order[1]));

    // 3.圆台拿走第三个物块
    block_platform_set_slot(0x03);
    arm_to_recog(200.0f);
    grab_at_position(wait_block_position((uint8_t)slot_order[2]));

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //***************************到下一个区域**************************//
    // 到粗加工区
    PID_move(-30, 0, 0, 400, 0, 1);   // 回倒车
    delay_ms1(200);
    car_move1(0, 400, 150, 200);

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 90, 0);   // 在原地旋转
    PID_move(0, 0, 0, 1000, 90, 3);

    car_move1(0, -1700, 150, 250);    // 快速通过

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, -180, 0); // 在粗加工区原地旋转
    PID_move(0, 0, 0, 1000, -180, 3);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第三部分，色环位置拿并放置**********************//
    while (1) {
        wait_vision_reply((uint8_t)(0x50 + task[3]), 10000); // 靶号来自组2
        solve_ring_offset(0x01);
        car_move_distance(direct_x, direct_y, 180, 150);
        if (Serial_RxPacket[8] != 0x30) {
            break;
        }
        // 如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
        // 反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
    }
    PID_move(0, 0, 0, 1000, -180.0f, 4); // 暂时按照没有角度矫正的思路调试
    // 精细定标
    {
        wait_vision_reply((uint8_t)(0x50 + task[3]), 10000); // 精定标：同一个靶再问一次
        solve_ring_offset(0x02);
        if (Serial_RxPacket[8] == 0x30) {
            car_move_distance(0, 0, 70, 50);                 // 如果没有看到颜色，那就不移动
        } else {
            car_move_distance(direct_x, direct_y, 130,
                              100);                          // 如果看到颜色，那就按照正常的方式移动
        }
    } // 至此第二次定标完成

    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 60, 1000, 200, 66, 13);
    gripper_close();
    // 色换放置第一个
    place_ring(task[3]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));
    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 60, 1000, 200, 66, 13);
    gripper_close();

    // 色环放置第二个
    place_ring(task[4]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));
    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 60, 2000, 200, 66, 13);
    gripper_close();

    // 色环放置第三个
    place_ring(task[5]);
    block_platform_set_slot(0x01);
    // 色环拿一
    pick_ring(task[3]);
    block_platform_set_slot(0x02);
    // 色环拿二
    pick_ring(task[4]);
    block_platform_set_slot(0x03);
    // 色环拿三
    pick_ring(task[5]);
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
    gripper_open();
    //*************************到下一个区域***************************//
    PID_move(-30, 0, 0, 300, -180, 1);   // 在粗加工区回退
    PID_move(0, 0, 0, 500, -180, 3);
    car_move1(140, 140 + 680, 180, 180); // 从绿色出发
    delay_ms1(100);

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 90, 0);
    PID_move(0, 0, 0, 1000, 90, 3);

    car_move1(140, 140 + 620, 180, 150);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第四部分，色环位置放置**********************//
    while (1) {
        wait_vision_reply((uint8_t)(0x50 + task[3]), 10000); // 靶号来自组2
        solve_ring_offset(0x01);
        car_move_distance(direct_x, direct_y, 180, 150);
        if (Serial_RxPacket[8] != 0x30) {
            break;
        }
        // 如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
        // 反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
    }
    PID_move(0, 0, 0, 1000, 90.0f, 4);
    // 精细定标
    {
        wait_vision_reply((uint8_t)(0x50 + task[3]), 10000); // 精定标：同一个靶再问一次
        solve_ring_offset(0x02);
        if (Serial_RxPacket[8] == 0x30) {
            car_move_distance(0, 0, 70, 50);                 // 如果没有看到颜色，那就不移动
        } else {
            car_move_distance(direct_x, direct_y, 130,
                              100);                          // 如果看到颜色，那就按照正常的方式移动
        }
    } // 至此第二次定标完成

    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13);
    gripper_close();
    // 色环放置第一个
    place_ring(task[3]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13);
    gripper_close();
    // 色环放置第二个
    place_ring(task[4]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 33, 2000, 200, 135, 13);
    gripper_close();
    // 放置第三个
    place_ring(task[5]);

    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
    gripper_open();
    //*************************第五部分，回到圆盘**********************//
    PID_move(-30, 0, 0, 300, 90, 1); // 回退
    delay_ms1(100);
    // 回到原料
    car_move1(140, 220 + 650, 180, 180); // 从绿色出发

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 0, 0);
    PID_move(0, 0, 0, 1000, 0, 3);

    car_move1(140, 370 + 20, 180, 180);
    //*****************************第二轮**************************//
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//
    move_all1(40.0f, 1000, 200, 0, 2000, 200, 278, 13);
    // 第二批第一个颜色
    Serial_GetRxFlag();
    Serial_SendByte((uint8_t)(0x40 + task[6]));
    PID_move(30, 0, 0, 300, 0, 1); // 在粗加工区往前靠
    delay_ms1(100);

    // 第二批抓取顺序直接取组3
    slot_order[0] = task[6];
    slot_order[1] = task[7];
    slot_order[2] = task[8];

    // 1.圆台拿走第一个物块
    block_platform_set_slot(0x01);
    align_car_to_turntable(278.0f); // 第二轮进原料区同样先对准料盘
    grab_at_position(wait_block_position((uint8_t)slot_order[0]));

    // 2.圆台拿走第二个物块
    block_platform_set_slot(0x02);
    arm_to_recog(278.0f);
    grab_at_position(wait_block_position((uint8_t)slot_order[1]));

    // 3.圆台拿走第三个物块
    block_platform_set_slot(0x03);
    arm_to_recog(278.0f);
    grab_at_position(wait_block_position((uint8_t)slot_order[2]));

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
    gripper_open();
    //***************************到下一个区域**************************//
    // 到粗加工区
    PID_move(-30, 0, 0, 400, 0, 1);   // 回倒车
    delay_ms1(200);
    car_move1(0, 400, 150, 200);

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 90, 0);   // 在原地旋转
    PID_move(0, 0, 0, 1000, 90, 3);

    car_move1(0, -1700, 150, 250);    // 快速通过

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, -180, 0); // 在粗加工区原地旋转
    PID_move(0, 0, 0, 1000, -180, 3);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第三部分，色环位置拿并放置**********************//
    while (1) {
        wait_vision_reply((uint8_t)(0x50 + task[9]), 20000); // 组4 靶号
        solve_ring_offset(0x01);
        car_move_distance(direct_x, direct_y, 180, 150);
        if (Serial_RxPacket[8] != 0x30) {
            break;
        }
        // 如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
        // 反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
    }
    PID_move(0, 0, 0, 1000, -180.0f, 4);
    // 精细定标
    {
        wait_vision_reply((uint8_t)(0x50 + task[9]), 20000); // 精定标
        solve_ring_offset(0x02);
        if (Serial_RxPacket[8] == 0x30) {
            car_move_distance(0, 0, 70, 50);                 // 如果没有看到颜色，那就不移动
        } else {
            car_move_distance(direct_x, direct_y, 130,
                              100);                          // 如果看到颜色，那就按照正常的方式移动
        }
    } // 至此第二次定标完成
    // 物块平台抓物块
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13);
    gripper_close();
    // 色环放置第一个
    place_ring(task[9]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13); // 物块平台抓物块
    gripper_close();

    // 色环放置第二个
    place_ring(task[10]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-48.0f, 1000, 200, 33, 2000, 200, 135, 13); // 物块平台抓物块
    gripper_close();

    // 色环放置第二个
    place_ring(task[11]);
    block_platform_set_slot(0x01);
    // 拿一
    pick_ring(task[9]);
    block_platform_set_slot(0x02);
    // 拿二
    pick_ring(task[10]);
    block_platform_set_slot(0x03);
    // 拿三
    pick_ring(task[11]);
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
    gripper_open();
    //*************************到下一个区域***************************//
    PID_move(-30, 0, 0, 300, -180, 1);   // 在粗加工区回退
    PID_move(0, 0, 0, 500, -180, 3);
    car_move1(140, 140 + 680, 180, 180); // 从绿色出发
    delay_ms1(100);

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 90, 0);
    PID_move(0, 0, 0, 1000, 90, 3);

    car_move1(140, 140 + 620, 180, 150);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //********************************码垛****************************
    while (1) {
        wait_vision_reply((uint8_t)(0x50 + ring_of_color((uint8_t)task[6])), 10000);
        solve_block_offset(0x02, 70.0f, 0x02);
        car_move_distance(direct_x, direct_y, 180, 150);     // 至此第一次定标完成
        delay_ms1(200);
        if (Serial_RxPacket[8] != 0x30) {
            break;
        }
    }
    {
        wait_vision_reply((uint8_t)(0x50 + ring_of_color((uint8_t)task[6])), 10000);
        solve_block_offset(0x02, 70.0f, 0x02);
        if (Serial_RxPacket[8] == 0x30) {
            car_move_distance(0, 0, 70, 50);
        } else {
            car_move_distance(direct_x, direct_y, 180, 150); // 至此第二次定标完成
        }
    }
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13);     // 物块平台抓物块
    gripper_close();
    // 放置第一个
    stack_block(ring_of_color((uint8_t)task[6]));
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13); // 物块平台抓物块
    gripper_close();

    // 放置第二个
    stack_block(ring_of_color((uint8_t)task[7]));
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-48.0f, 1000, 200, 33, 2000, 200, 135, 13); // 物块平台抓物块
    gripper_close();

    // 放置第三个
    stack_block(ring_of_color((uint8_t)task[8]));
    block_platform_set_slot(0x01);
    // 回到启停区
    PID_move(-30, 0, 0, 300, 90, 1);     // 回退
    car_move1(140, 220 + 650, 180, 180); // 从绿色出发
    move_all1(0.0f, 1000, 200, 0, 1000, 200, 64.8, 13);

    mypid.integral = 0;
    PID_move(0, 0, 0, 1000, 0, 0);
    PID_move(0, 0, 0, 1000, 0, 3);

    car_move1(140, 2000 - 150, 180, 180);
    car_move2(-130, 0, 150, 150);        // 在粗加工区往前靠

    arm_reset();
}

/**
 * @brief    把夹着的物块放到 1 号色环
 * @retval   无
 */
void place_ring1(void) {
    move_all(-48.0f, 1000, 200, 25, 1000, 200, 66, 13);
    move_all(3.0f + 1.0f, 1000, 200, 25, 1000, 200, 236.0f, 13);
    move_all(3.0f + 1.0f, 1000, 200, 132, 1000, 200, 236.0f, 13);

    gripper_open();
}

/**
 * @brief    把夹着的物块放到 2 号色环
 * @retval   无
 */
void place_ring2(void) {
    move_all(-48.0f, 1000, 200, 25, 1000, 200, 66, 13);
    move_all(-20.0f, 1000, 200, 25, 1000, 200, 200, 13);
    move_all(-20.0f, 1000, 200, 25, 1000, 200, 200, 13);
    move_all(-50.0f, 1000, 200, 132, 1000, 200, 200, 13);
    gripper_open();
}

/**
 * @brief    把夹着的物块放到 3 号色环
 * @retval   无
 */
void place_ring3(void) {
    move_all(-48.0f, 1000, 200, 25, 1000, 200, 66, 13);
    move_all(3.0f + 5.8f, 1000, 200, 25, 1000, 200, 150.0f + 1.4f, 13);
    move_all(3.0f + 5.8f, 1000, 200, 132, 1000, 200, 150.0f + 1.4f, 13);
    gripper_open();
}

/**
 * @brief    按靶号分派 place_ring1/2/3
 * @param    ring_no ：靶号 1~3
 * @retval   无
 */
void place_ring(uint8_t ring_no) {
    if (ring_no == 0x01) {
        place_ring1();
    } else if (ring_no == 0x02) {
        place_ring2();
    } else if (ring_no == 0x03) {
        place_ring3();
    }
}

/**
 * @brief    码垛：把物块叠到该靶号那一摞上面
 * @param    task ：靶号 1~3（由 ring_of_color 按颜色反查得到）
 * @retval   无
 */
void stack_block(uint8_t task) {
    if (task == 0x01) {
        move_all(-48.0f, 1000, 200, 25, 1000, 200, 135, 13);
        move_all(3.0f, 1000, 200, 25, 1000, 200, 236, 13);
        move_all(3.0f, 1000, 200, 130 - 70, 1000, 200, 236, 13);
        gripper_open();
    } else if (task == 0x02) {
        move_all(-48.0f, 1000, 200, 25, 1000, 200, 135, 13);
        move_all(-48.0f, 1000, 200, 25, 1000, 200, 180, 13);
        move_all(-120.0f, 1000, 200, 25, 1000, 200, 278, 13);
        move_all(-50.0f, 1000, 200, 130 - 70, 1000, 200, 278, 13);
        gripper_open();
    } else if (task == 0x03) {
        move_all(-48.0f, 1000, 200, 25, 1000, 200, 135, 13);
        move_all(-48.0f, 1000, 200, 25, 1000, 200, 180, 13);
        move_all(-120.0f, 1000, 200, 25, 1000, 200, 317, 13);
        move_all(3.0f, 1000, 200, 130 - 70, 1000, 200, 317, 13);
        gripper_open();
    }
}

/**
 * @brief    从 1 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring1(void) {
    move_all(3.0f, 1000, 200, 130, 1000, 200, 236, 13);
    gripper_close();
    move_all(-50.0f, 1000, 200, 50, 1000, 220, 236, 13);
    move_all(-48.0f, 1000, 200, 25, 1000, 220, 135, 13);
    move_all(-48.0f, 1000, 200, 33, 1000, 220, 135, 13);
    gripper_open();
}

/**
 * @brief    从 2 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring2(void) {
    move_all(-10.0f, 1000, 200, 130, 1000, 200, 278, 13);
    move_all(-50.0f, 1000, 200, 130, 1000, 200, 278, 13);
    gripper_close();
    move_all(-50.0f, 1000, 200, 50, 1000, 220, 278, 13);
    move_all(-48.0f, 1000, 200, 25, 1000, 220, 135, 13);
    move_all(-48.0f, 1000, 200, 33, 1000, 220, 135, 13);
    gripper_open();
}

/**
 * @brief    从 3 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring3(void) {
    move_all(3.0f, 1000, 200, 110, 1000, 200, 317, 13);
    move_all(3.0f, 1000, 200, 130, 1000, 200, 317, 13);
    gripper_close();
    move_all(8.0f, 1000, 200, 25, 1000, 220, 317, 13);
    move_all(-48.0f, 1000, 200, 25, 1000, 220, 135, 13);
    move_all(-48.0f, 1000, 200, 33, 1000, 220, 135, 13);
    gripper_open();
}

/**
 * @brief    按靶号分派 pick_ring1/2/3
 * @param    ring_no ：靶号 1~3
 * @retval   无
 */
void pick_ring(uint8_t ring_no) {
    if (ring_no == 0x01) {
        pick_ring1();
    } else if (ring_no == 0x02) {
        pick_ring2();
    } else if (ring_no == 0x03) {
        pick_ring3();
    }
}

/**
 * @brief    圆盘抓取的预备位：张爪 + 抬到抓取位上方，不下探
 * @param    task ：位置号 1/2/3
 * @retval   无
 */
void turntable_align(uint8_t task) {
    if (task == 0x02) {
        gripper_open();
        move_all(60.0f, 1000, 200, 0, 2000, 220, 180, 13);
    } else if (task == 0x03) {
        gripper_open();
        move_all(23.0f, 1000, 200, 0, 2000, 220, 220, 13);
    }
}

/**
 * @brief    圆盘抓取：下探 → 夹 → 抬起搬走 → 松爪
 * @param    task ：位置号 1/2/3（p1 分支内嵌了原 turntable_pick 的整套动作）
 * @retval   无
 */
void turntable_grab(uint8_t task) {
    if (task == 0x01) {
        gripper_open();
        move_all(-100.0f, 1000, 220, 100, 2000, 220, 200, 13);
        gripper_close();
        move_all(-60.0f, 1000, 200, 50, 2000, 220, 66, 13);
        delay_ms1(1000);
        gripper_open();
    } else if (task == 0x02) {
        move_all(60.0f, 1000, 200, 70, 2000, 220, 180, 13);
        gripper_close();
        move_all(40.0f, 1000, 200, 15, 2000, 220, 180, 13);
        move_all(-48.0f, 1000, 200, 35, 2000, 220, 68, 13);
        delay_ms1(1000);
        gripper_open();
    } else if (task == 0x03) {
        move_all(63.0f, 1000, 200, 80, 2000, 220, 220, 13);
        gripper_close();
        move_all(-28.0f, 1000, 200, 33, 2000, 220, 60, 13);
        delay_ms1(1000);
        gripper_open();
    }
}

// if task_choose = 0x01,则为检测转盘处的物块圆心
// if task_choose = 0x02,则为检测码垛处的物块圆心
// distance 为物块的高度
// color 为选择定标到哪一个物块的位置 为0表示任何位置都可以
/**
 * @brief    由回帧里的块心像素算出车要走的位移
 * @param    task_choose ：0x01 = 转盘处物块，0x02 = 码垛处物块
 * @param    distance ：物块高度(mm)，决定像素当量
 * @param    color ：按颜色选到三个相邻槽位中的哪一个，0 = 不限
 * @retval   无（结果写全局 direct_x / direct_y）
 */
void solve_block_offset(uint8_t task_choose, float distance, uint8_t color) {
    x_origin = (Serial_RxPacket[0] - 0x30) * 1000 + (Serial_RxPacket[1] - 0x30) * 100
             + (Serial_RxPacket[2] - 0x30) * 10 + (Serial_RxPacket[3] - 0x30);
    y_origin = (Serial_RxPacket[4] - 0x30) * 1000 + (Serial_RxPacket[5] - 0x30) * 100
             + (Serial_RxPacket[6] - 0x30) * 10 + (Serial_RxPacket[7] - 0x30);
    float px_to_mm = 0;
    if (task_choose == 0x01) {
        px_to_mm = -0.0035f * (distance + 80.0f) + 1.1967f;
        x_origin = x_origin - 322;
        y_origin = y_origin - 165;
    } else if (task_choose == 0x02) {
        px_to_mm = -0.0033f * (distance) + 1.1655f;
        x_origin = x_origin - 314;
        y_origin = y_origin - 238;
    }
    direct_x = x_origin * px_to_mm;
    direct_y = y_origin * px_to_mm;
    // 下面的代码仅和颜色有关
    if (color == 2) {
        if (Serial_RxPacket[8] == 0x32) {
        } else if (Serial_RxPacket[8] == 0x31) {
            direct_x = direct_x + block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x33) {
            direct_x = direct_x - block_spacing_mm;
        }
    } else if (color == 1) {
        if (Serial_RxPacket[8] == 0x31) {
        } else if (Serial_RxPacket[8] == 0x32) {
            direct_x = direct_x - block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x33) {
            direct_x = direct_x - 2 * block_spacing_mm;
        }
    } else if (color == 3) {
        if (Serial_RxPacket[8] == 0x33) {
        } else if (Serial_RxPacket[8] == 0x32) {
            direct_x = direct_x + block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x31) {
            direct_x = direct_x + 2 * block_spacing_mm;
        }
    }
    if (Serial_RxPacket[8] == 0x30) {
        direct_y = 5;
        direct_x = -5;
    }
}

// 与任务码相关联，定位色环位置
// res_choice
// res_choice == 0x01 则为小分辨率
// res_choice == 0x02 则为大分辨率
// task_num
// 选择移动到对应颜色的位置 为零表示与颜色无关
/* 色环靶：视觉给第 k 号环的圆心（像素），减去相机画面原点、乘像素当量，得到车要走的位移。
   环本身只有黑色，'第几号环' 靠环内数字（digitdet）识别，所以这里不再按颜色区分原点、
   也不再按固定间距外推——去年那套已废弃。 */
/**
 * @brief    由回帧里的环心像素算出车要走的位移
 * @param    res_choice ：0x01 = 粗定标(640×480)，0x02 = 精定标(1920×1080)
 * @retval   无（结果写全局 direct_x / direct_y）
 */
void solve_ring_offset(uint8_t res_choice) {
    x_origin = (Serial_RxPacket[0] - 0x30) * 1000 + (Serial_RxPacket[1] - 0x30) * 100
             + (Serial_RxPacket[2] - 0x30) * 10 + (Serial_RxPacket[3] - 0x30);
    y_origin = (Serial_RxPacket[4] - 0x30) * 1000 + (Serial_RxPacket[5] - 0x30) * 100
             + (Serial_RxPacket[6] - 0x30) * 10 + (Serial_RxPacket[7] - 0x30);

    float cx, cy, px_to_mm;
    if (res_choice == 0x01) {         /* 粗定标：640×480 画面 */
        cx       = COARSE_CENTER_X;
        cy       = COARSE_CENTER_Y;
        px_to_mm = COARSE_PX_TO_MM;
    } else {                          /* 精定标：1920×1080 画面 */
        cx       = RING_CENTER_X;
        cy       = RING_CENTER_Y;
        px_to_mm = RING_PX_TO_MM;
    }
    direct_x = (x_origin - cx) * px_to_mm;
    direct_y = (y_origin - cy) * px_to_mm;

    if (Serial_RxPacket[8] == 0x30) { /* '0' = 没看到：原地微调一下再问 */
        direct_y = 3;
        direct_x = -3;
    }
}

/* 组1 给颜色顺序、组2 给环号：按颜色反查它第一轮被放到了几号环（后两轮取物块用） */
/**
 * @brief    按颜色反查它第一轮被放到了几号环
 * @param    color ：颜色号 1~6
 * @retval   靶号 1~3（查不到返回 1）
 */
uint8_t ring_of_color(uint8_t color) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (task[i] == color) {
            return (uint8_t)task[3 + i];
        }
    }
    return 1;
}

/**
 * @brief    收尾：等开关按下 → 松爪收臂 → 打开 IMU 中断 → 死循环停机
 * @retval   无（不返回）
 */
void arm_reset(void) {
    while (switch_pressed() == 1) {
        LED_Toggle2();
        delay_ms1(50);
    }

    gripper_open();
    move_all(0.0f, 1000, 200, 0, 1000, 200, 68.4, 13);
    block_platform_set_angle(20.0f, 300);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
    __HAL_TIM_ENABLE(&htim5);
    while (1) {}
}

/*
        先发送命令，等待一段时间如果还没有返回
        则继续发送，直到收到信息，立刻退出
*/
/**
 * @brief    发一条单字节指令并等回帧（等到就返回，不判内容）
 * @param    message ：opcode
 * @param    time ：保留参数，目前没用
 * @retval   无（回帧在 Serial_RxPacket 里）
 */
void wait_vision_reply(uint8_t message, uint16_t time) {
    Serial_GetRxFlag();     // 清空标志位
    Serial_SendByte(message);
    while (1) {
        disp_step(message); // 等应答的空档刷屏，内容不变不推 I2C
        if (Serial_GetRxFlag() == 1) {
            break;
        }
    }
}

/**
 * @brief    TIM5 500ms 回调：刷一次 IMU 角度
 * @retval   无
 */
void imu_PeriodElapsed(void) {
    if ((__HAL_TIM_GET_FLAG(&htim5, TIM_FLAG_UPDATE) != RESET)
        && (__HAL_TIM_GET_IT_SOURCE(&htim5, TIM_IT_UPDATE) != RESET)) {
        imu_scan(fAcc, fGyro, fAngle);
        __HAL_TIM_CLEAR_IT(&htim5, TIM_IT_UPDATE);
    }
}
