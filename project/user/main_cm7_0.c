/*********************************************************************************************************************
 * CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
 * Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 CYT4BB 开源库的一部分
 *
 * CYT4BB 开源库 是免费软件
 * 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
 * 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参见 GPL
 *
 * 您应该在收到本开源库的同时收到一份 GPL 的副本
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明：
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
 * 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
 * 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
 *
 * 文件名称          main_cm7_0
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环境          IAR 9.40.1
 * 适用平台          CYT4BB
 * 店铺链接          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作者                备注
 * 2024-1-4       pudding            first version
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************

// 图像备份数组，在发送前将图像备份再进行发送，这样可以避免图像出现撕裂的问题
// 全局变量定义区(需发送的数据)
double real_car_light_delta_x, real_car_light_delta_y; // 灯相对于车的位置(车的方向为x轴正方向，顺时针作y轴正方向)->发送给车(CAN通信)
double real_car_photo_delta_x, real_car_photo_delta_y; // 摄像头中点相对于车的位置(车的方向为x轴正方向，顺时针作y轴正方向)->发送给飞控(串口)
char text[30] = {0};                                   // 发送给蓝牙的数据字符串
// 全局变量定义区

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M); // 时钟配置及系统初始化<务必保留>
    debug_init();                  // 调试串口信息初始化

    gpio_init(P15_1, GPI, GPIO_HIGH, GPI_PULL_UP); // 按键输入

    gpio_init(P17_4, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(P18_0, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(P19_0, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    uart_init(UART_2, 115200, UART2_TX_P10_1, UART2_RX_P10_0); // 无人机通信串口初始化
    if (hal_can_init() < 0)
        printf("CAN init failed\n");
    // 设置逐飞助手使用DEBUG串口进行收发
    if (DEBUG_MODE == 0)
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

    if (DEBUG_MODE == 2 || DEBUG_MODE == 3)
    {
        tft180_set_dir(TFT180_CROSSWISE); // 需要先横屏 不然显示不下
        tft180_init();
        tft180_show_string(0, 0, "mt9v03x init.");
    }
    if (BLE_SEND)
        ble6a20_init();

    // ===== 定时器初始化 =====
    timer_init(TC_TIME2_CH0, TIMER_US);
    timer_start(TC_TIME2_CH0);
    // 此处编写用户代码 例如外设初始化代码等
    while ((mt9v03x_init() != 0))
    {
        printf("hello,world\r\n");
        if (DEBUG_MODE == 1)
            printf("mt9v03x init false\r\n");
        if (DEBUG_MODE == 2 || DEBUG_MODE == 3)
        {

            tft180_show_string(0, 16, "mt9v03x reinit.");
        }
        if (BLE_SEND)
        {
            sprintf(text, "mt9v03x init false\r\n");
            ble6a20_send_string(text);
        }
    }

    if (DEBUG_MODE == 2 || DEBUG_MODE == 3)
        tft180_show_string(0, 16, "init success.");

    // ... existing code ...

    // 局部变量定义区
    uint32 last_time, time = 0, temp_time;
    int label[MT9V03X_H][MT9V03X_W];  // 连通域检测后的标签数组
    Rect_t rect[MAX_RECT_NUM];        // 连通域矩形数组
    uint8 mask[MT9V03X_H][MT9V03X_W]; // 掩膜后图像数组
    uint8 rect_num;                   // 矩形数量
    uint32 label_area[MAX_LAB];       // 每个标签的面积
    memset(mask, 0, sizeof(uint8) * MT9V03X_H * MT9V03X_W);
    Corner_df line_corners[3]; // 箭头三个点(未去畸变)
    double delta_x, delta_y;
    Corner_df light_point_detect[30];                                                  // 箭头所指方向(已去畸变)
    Corner_df car_point, light_point, photo_middle_point;                              // 两个物体的坐标以及摄像头中心坐标(已去畸变)
    double car_light_delta_x, car_light_delta_y, car_photo_delta_x, car_photo_delta_y; // 在摄像头坐标下的的两两之间距离(已去畸变)
    uint8 key_state = 0, key_last_state = 0;
    uint8 acount = 0, bcount = 0;
    // 局部变量定义区

    photo_middle_point.x = MT9V03X_W / 2.00;
    photo_middle_point.y = MT9V03X_H / 2.00;
    if (UNDISTORT)
        undistort_point(photo_middle_point, &photo_middle_point); // 对图片中点进行去畸变(即内参的光点)
                                                                  // // 此处编写用户代码 例如外设初始化代码等

    // uint32 can_clk = Check_CLK_HF2();
    // printf("CAN Clock: %lu Hz\n", can_clk);

    // if (hal_can_init() < 0)
    printf("CAN init failed\n");

    while (true)
    {
        // can_send_motion(125, -20);
        // system_delay_ms(15);
        // 此处编写需要循环执行的代码

        key_state = gpio_get_level(P15_1);
        if (key_state == 0 && key_last_state == 1)
        {
            used_tft180 = !used_tft180; // 切换
        }
        key_last_state = key_state;

        if (mt9v03x_finish_flag)
        {
            last_time = timer_get(TC_TIME2_CH0);
            // printf("mt9v03x finish\r\n");
            mt9v03x_finish_flag = 0;
            memcpy(image_copy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);

            // 图像处理部分
            Get_Bin_Image(0);
            int current_label = connected_components(bin_image, label, 3); // 连通域检测
            if (DEBUG_MODE == 1)
                printf("current_label: %d\r\n", current_label);
            if (BLE_SEND)
            {
                printf("current_label: %d\r\n", current_label);
                ble6a20_send_string(text);
            }
            memset(rect, 0, sizeof(Rect_t) * MAX_LAB);

            rect_num = Get_Rect_from_label(label, current_label, rect, THRESHOLD_AREA, label_area); // 获取框以及面积过滤
            if (DRAW_FLAG)
                draw_rects(image_copy, rect, rect_num);

            for (uint8 i = 0; i < rect_num; i++)
            {
                extract_roi(bin_image, rect[i].min_x, rect[i].min_y, (rect[i].max_y - rect[i].min_y + 1), (rect[i].max_x - rect[i].min_x + 1), mask);
                // 对掩膜图像(即每个连通域进行处理)
                if ((rect[i].max_y - rect[i].min_y) * (rect[i].max_x - rect[i].min_x) == 0) // 避免除零错误
                {
                    continue;
                }
                float fill_ratio = label_area[i] / (float)((rect[i].max_y - rect[i].min_y + 1) * (rect[i].max_x - rect[i].min_x + 1)); // 求图像中占空比
                float aspect_ratio = (float)(rect[i].max_x - rect[i].min_x) / (rect[i].max_y - rect[i].min_y);                         // 求图像长宽比
                aspect_ratio = aspect_ratio > 1.00 ? aspect_ratio : 1.00 / aspect_ratio;                                               // 将长宽比调整为大于等于1的数，便于判断(因为长宽比小于1时是长边在竖直方向的情况，此时长宽比的倒数就是长边在水平方向的情况，两者都可以视为直线)
                                                                                                                                       // 直线->fill_ratio与aspect_ratio成反比,实心圆->fill_ratio较大且aspect_ratio大
                if (DEBUG_MODE == 1)
                    printf("label_area[i]: %d\r\n", label_area[i]);
                if (def_line(fill_ratio, aspect_ratio) == 1 && label_area[i] >= 45) // 判断为箭头(车位置)，此处的阈值可以根据实际情况进行调整
                {
                    // 处理箭头(车位置)
                    car_point.x = rect[i].middle_x;
                    car_point.y = rect[i].middle_y;
                    if (UNDISTORT)
                        undistort_point(car_point, &car_point); // 对车位置进行去畸变
                    int8 ret = Get_2Point_from_mask(mask, line_corners, rect[i]);
                    if (ret == -1)
                    {
                        if (DEBUG_MODE == 1)
                        {
                            printf("err:找到直线但无法确定点/方向,找到多个连通域:%d\r\n", rect_num);
                        }
                        if (BLE_SEND)
                        {
                            sprintf(text, "err:找到直线但无法确定点/方向,找到多个连通域:%d\r\n", rect_num);
                            ble6a20_send_string(text);
                        }
                    }
                    else if (ret == 1)
                    {
                        if (acount >= 1)
                        {
                            if (DEBUG_MODE == 1)
                                printf("err:找到多个直线:%d\r\n", rect_num);
                            if (BLE_SEND)
                            {
                                sprintf(text, "err:找到多个直线:%d\r\n", rect_num);
                                ble6a20_send_string(text);
                            }
                            break; // 如果找到多个箭头直接取索引最前一个实心连通域作为车位置并且报错
                        }
                        if (DRAW_FLAG)
                        {
                            draw_corners(image_copy, line_corners[0]);
                            draw_corners(image_copy, line_corners[1]);
                        }
                        image_copy[(int)line_corners[2].y][(int)line_corners[2].x] = 255; // 在图像上标记箭头顶点位置，便于调试
                        for (uint8 j = 0; j < 3; j++)
                            if (UNDISTORT)
                                undistort_point(line_corners[(j + 2) % 3], &line_corners[(j + 2) % 3]); // 对顶点去畸变,line_corners[(j + 2) % 3]为箭头顶点

                        if (line_corners[0].y > line_corners[1].y) // 判断箭头指向，确定车的方向
                        {
                            delta_x = line_corners[0].x - line_corners[1].x;
                            delta_y = line_corners[0].y - line_corners[1].y;
                        }
                        else if (line_corners[1].y > line_corners[0].y)
                        {
                            delta_x = line_corners[1].x - line_corners[0].x;
                            delta_y = line_corners[1].y - line_corners[0].y;
                        }
                        if (delta_x >= 0)
                        {
                            double temp = delta_x;
                            delta_x = -delta_y;
                            delta_y = temp; // 将delta_x/y进行坐标变换,得到车的方向,车的方向为y轴正方向,顺时针旋转90则为x轴正方向
                        } // 求得去畸变后的车方向
                        else if (delta_x < 0)
                        {
                            double temp = delta_x;
                            delta_x = delta_y;
                            delta_y = -temp; // 将delta_x/y进行坐标变换,得到车的方向,车的方向为y轴正方向,逆时针旋转90则为x轴正方向
                        } // 求得去畸变后的车方向
                        acount = 1;
                    }
                    // 处理箭头(车位置)
                }
                else if (aspect_ratio < 2.5 && bcount <= 29) // 判断为信标，此处的阈值可以根据实际情况进行调整,如果信标数量过多可以适当增加bcount的判断条件
                {
                    // 处理信标
                    // 此处可进行连通域排查是否为信标连通域
                    light_point_detect[bcount].x = rect[i].middle_x;
                    light_point_detect[bcount].y = rect[i].middle_y;

                    if (DRAW_FLAG)
                        draw_corners(image_copy, light_point_detect[bcount]); // 在图像上标记信标位置，便于调试
                    if (UNDISTORT)
                        undistort_point(light_point_detect[bcount], &light_point_detect[bcount]); // 信标坐标去畸变
                    bcount++;
                    // 处理信标
                }
                memset(mask, 0, sizeof(mask)); // 处理完毕后重置mask数组
            }
            if (acount >= 1)
            {
                car_photo_delta_x = car_point.x - photo_middle_point.x;
                car_photo_delta_y = car_point.y - photo_middle_point.y;
                real_car_photo_delta_x = car_photo_delta_x;
                real_car_photo_delta_y = car_photo_delta_y;
            }
            if (acount >= 1 && bcount >= 1) // 程序运行正常,所有坐标均检测到,可以进行数据后续处理
            {
                // 如果找到多个信标,进行信标处理,寻找最近信标进行距离判断以及路径规划
                uint32 min_distance = 1000000; // 初始化一个较大的数
                uint8 index = 0;               // 记录最近信标的索引
                for (uint8 i = 0; i < bcount; i++)
                {
                    uint32 distance = (int)(car_point.y - light_point_detect[i].y) * (int)(car_point.y - light_point_detect[i].y) + (int)fabs(car_point.x - light_point_detect[i].x) * (int)fabs(car_point.x - light_point_detect[i].x);
                    if (distance < min_distance)
                    {
                        min_distance = distance;
                        index = i;
                    }
                }
                light_point = light_point_detect[index];

                // 如果找到多个信标,进行信标处理,寻找最近信标进行距离判断以及路径规划
                car_light_delta_x = car_point.x - light_point.x;
                car_light_delta_y = car_point.y - light_point.y;

                // detal_x/y为车方向,车方向为y轴正方向,顺时针旋转90则为x轴正方向
                printf("delta_x:%.2f, delta_y:%.2f\n", delta_x, delta_y);
                transform_distance(delta_x, delta_y, car_light_delta_x, car_light_delta_y, &real_car_light_delta_x, &real_car_light_delta_y);

                // 车灯相对于车的位置进行坐标变换,得到在车的坐标系下的坐标,车相对于摄像头位置不进行坐标变换,因为飞控可以根据车相对于摄像头的位置以及车的方向来判断车相对于飞控的位置
                if (DEBUG_MODE == 1)
                    printf("car_light_delta_x:%.2f, car_light_delta_y:%.2f, car_photo_delta_x:%.2f, car_photo_delta_y:%.2f\n", real_car_light_delta_x, real_car_light_delta_y, real_car_photo_delta_x, real_car_photo_delta_y);
                if (BLE_SEND)
                {
                    sprintf(text, "car_light_delta_x:%.2f, car_light_delta_y:%.2f, car_photo_delta_x:%.2f, car_photo_delta_y:%.2f\r\n", real_car_light_delta_x, real_car_light_delta_y, real_car_photo_delta_x, real_car_photo_delta_y);
                    ble6a20_send_string(text);
                }
            }
        }
        else
        {
            // real_car_light_delta_x = real_car_light_delta_y = real_car_photo_delta_x = real_car_photo_delta_y = 0; // 只要全部值均为0，则数据接收方可以认为该帧数据检测失败
            if (DEBUG_MODE == 1)
                printf("detect error\r\n");
            if (BLE_SEND)
            {
                sprintf(text, "detect error\r\n");
                ble6a20_send_string(text);
            }
        }
        // 调试信息
        for (int i = 0; i < rect_num; i++)
        {
            if (DEBUG_MODE == 1)
                printf("rect[%d]: (%d, %d, %d, %d)\r\n", i, rect[i].min_x, rect[i].min_y, rect[i].max_x, rect[i].max_y);
            if (BLE_SEND)
            {
                sprintf(text, "rect[%d]: (%d, %d, %d, %d)\r\n", i, rect[i].min_x, rect[i].min_y, rect[i].max_x, rect[i].max_y);
                ble6a20_send_string(text);
            }
        }
        if (DEBUG_MODE == 1)
            printf("rect_num = %d\r\n", rect_num);
        if (BLE_SEND)
        {
            sprintf(text, "rect_num = %d\r\n", rect_num);
            ble6a20_send_string(text);
        }
        // 调试信息

        // 图像处理部分
        // 发送图像
        if (DEBUG_MODE == 0)
        {
            seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, image_copy[0], MT9V03X_W, MT9V03X_H);
            seekfree_assistant_camera_send();
        }
        if (DEBUG_MODE == 2)
        {
            if (used_tft180)
                tft180_show_gray_image(0, 0, (const uint8 *)image_copy, MT9V03X_W, MT9V03X_H, 160, 128, THRESHOLD_BIN);
        }
        time = timer_get(TC_TIME2_CH0);
        temp_time = last_time;
        last_time = time;
        if (DEBUG_MODE == 1)
            printf("run_fps: %d\r\n\r\n", 1000000 / (time - temp_time));
        if (BLE_SEND)
        {
            sprintf(text, "run_fps: %d\r\n\r\n", 1000000 / (time - temp_time));
            ble6a20_send_string(text);
        }
        // else if (DEBUG_MODE == 1 && !mt9v03x_finish_flag)
        // {
        //     printf("get image falied\r\n");
        // }

        //==================== 无人机通信 ====================//
        if (acount >= 1) // 检测到了车坐标
        {
            uint8 uart_send_buf[10] = {0};
            uart_send_buf[0] = '@';                                                                      // 帧头
            uart_send_buf[9] = '!';                                                                      // 帧尾
            uart_send_buf[1] = (uint8)(real_car_photo_delta_x < 0 ? '1' : '0');                          // 符号位
            uart_send_buf[2] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_x)) / 100 % 10) + '0'); // 百位
            uart_send_buf[3] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_x)) / 10 % 10) + '0');  // 十位
            uart_send_buf[4] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_x)) % 10) + '0');       // 个位
            uart_send_buf[5] = (uint8)(real_car_photo_delta_y < 0 ? '1' : '0');                          // 符号位
            uart_send_buf[6] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_y)) / 100 % 10) + '0'); // 百位
            uart_send_buf[7] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_y)) / 10 % 10) + '0');  // 十位
            uart_send_buf[8] = (uint8)((uint8)(((uint8)fabs(real_car_photo_delta_y)) % 10) + '0');       // 个位
            uart_write_string(UART_2, uart_send_buf);
            if (BLE_SEND)
                ble6a20_send_string(uart_send_buf);
        }
        else
        {
            uart_write_string(UART_2, "@99999999!");
            if (BLE_SEND)
                ble6a20_send_string("@99999999!");
        }
        //==================== 无人机通信 ====================//
        // ==================== 车通信 ====================//
        if (DEBUG_MODE == 1)
            printf("a:%d, b:%d\r\n", acount, bcount);
        if (bcount >= 1 && acount >= 1) // 检测到了坐标
        {
            if (DEBUG_MODE == 1)
                printf("car_light_delta_x:%.2f, car_light_delta_y:%.2f\r\n", real_car_light_delta_x, real_car_light_delta_y);
            if (real_car_light_delta_x < 1000 && real_car_light_delta_y < 1000 && real_car_light_delta_x > -1000 && real_car_light_delta_y > -1000) // 距离过大可能是检测错误，可以根据实际情况调整阈值
                can_send_motion((int16)-real_car_light_delta_y, (int16)-real_car_light_delta_x);                                                    // 通信协议
            else
                can_send_motion(999, 999);
        }
        else
        {
            can_send_motion(999, 999);
        }
        // ==================== 车通信 ====================//
        acount = bcount = 0; // 每帧数据发送完毕后重置acount和bcount

        if (DEBUG_MODE == 3)
        {
            sprintf(text, "c,x:%.1f,y:%.1f", real_car_light_delta_x, real_car_light_delta_y);
            tft180_show_string(0, 0, text);
            sprintf(text, "f,x:%.1f,y:%.1f", real_car_photo_delta_x, real_car_photo_delta_y);
            tft180_show_string(0, 50, text);
            sprintf(text, "freq:%d", 1000000 / (time - temp_time));
            tft180_show_string(0, 100, text);
        }
    }
    // 此处编写需要循环执行的代码
}
