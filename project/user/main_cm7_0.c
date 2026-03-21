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
// 全局变量定义区

int main(void)
{
    // ===== 定时器初始化 =====
    timer_init(TC_TIME2_CH0, TIMER_US);
    timer_start(TC_TIME2_CH0);
    // 设置逐飞助手使用DEBUG串口进行收发
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

    // 此处编写用户代码 例如外设初始化代码等
    while ((mt9v03x_init() != 0) && DEBUG_MODE)
    {
        printf("mt9v03x init false\r\n");
    }

    // ... existing code ...

    // 局部变量定义区
    uint32 last_time, time = 0, temp_time;
    int label[MT9V03X_H][MT9V03X_W];  // 连通域检测后的标签数组
    Rect_t rect[MAX_RECT_NUM];        // 连通域矩形数组
    uint8 mask[MT9V03X_H][MT9V03X_W]; // 掩膜后图像数组
    uint8 rect_num;                   // 矩形数量
    memset(mask, 0, sizeof(uint8) * MT9V03X_H * MT9V03X_W);
    Corner_df arrow_corners[3];                                                        // 箭头三个点(未去畸变)
    double delta_x, delta_y;                                                           // 箭头所指方向(已去畸变)
    Corner_df car_point, light_point, photo_middle_point;                              // 两个物体的坐标以及摄像头中心坐标(已去畸变)
    double car_light_delta_x, car_light_delta_y, car_photo_delta_x, car_photo_delta_y; // 在摄像头坐标下的的两两之间距离(已去畸变)
    // 局部变量定义区

    photo_middle_point.x = MT9V03X_W / 2.00;
    photo_middle_point.y = MT9V03X_H / 2.00;
    undistort_point(photo_middle_point, &photo_middle_point); // 对图片中点进行去畸变(即内参的光点)
    // // 此处编写用户代码 例如外设初始化代码等
    clock_init(SYSTEM_CLOCK_250M); // 时钟配置及系统初始化<务必保留>
    debug_init();                  // 调试串口信息初始化
    // uint32 can_clk = Check_CLK_HF2();
    // printf("CAN Clock: %lu Hz\n", can_clk);

    // if (hal_can_init() < 0)
    //     printf("CAN init failed\n");

    while (true)
    {
        // can_send_motion(125, 20);
        // system_delay(15);
        // 此处编写需要循环执行的代码
        if (mt9v03x_finish_flag)
        {
            last_time = timer_get(TC_TIME2_CH0);
            // printf("mt9v03x finish\r\n");
            mt9v03x_finish_flag = 0;
            memcpy(image_copy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);

            // 图像处理部分
            Get_Bin_Image(0);
            // morph_open_close(bin_image, bin_image, 0);                     // 开运算
            int current_label = connected_components(bin_image, label, 1); // 连通域检测
            if (DEBUG_MODE)
                printf("current_label: %d\r\n", current_label);
            // 处理
            memset(rect, 0, sizeof(Rect_t) * MAX_LAB);
            // 处理

            rect_num = Get_Rect_from_label(label, current_label, rect, 25); // 获取框以及面积过滤
            draw_rects(image_copy, rect, rect_num);
            uint8 acount = 0, bcount = 0;
            if (rect_num >= 2) // 判断两个以上框
            {
                for (uint8 i = 0; i < rect_num; i++)
                {
                    extract_roi(bin_image, rect[i].min_x, rect[i].min_y, (rect[i].max_y - rect[i].min_y), (rect[i].max_x - rect[i].min_x), mask);
                    // 对掩膜图像(即每个连通域进行处理)
                    if (bin_image[(int)rect[i].middle_y][(int)rect[i].middle_x] == 0 && acount == 0) // 中点为黑则为箭头(车位置)，否则为信标
                    {
                        // 处理箭头(车位置)
                        car_point.x = rect[i].middle_x;
                        car_point.y = rect[i].middle_y;
                        undistort_point(car_point, &car_point); // 对车位置进行去畸变
                        uint8 ret = Get_3Point_from_mask(mask, arrow_corners, rect[i]);
                        if (ret != 3) // arrow_pnum不为3则不视为箭头处理(也可以继续进行处理，这样的话就会把前三个检测到的点作为箭头的三个点)
                        {
                            if (DEBUG_MODE)
                            {
                                printf("ret: %d ,error\r\n", ret);
                                printf("arrow_找到多个连通域:%d\r\n", rect_num);
                            }
                        }
                        else // 如果检测到的角点等于三个则进行处理,如果ret == 0也允许进行处理的话，arrow_corners只接收前三个检测到的角点(具体情况可以用arrow_pnum判断)
                        {
                            for (uint8 j = 0; j < 3; j++)
                            {
                                Corner_df middle_point = {
                                    .x = (arrow_corners[j].x + arrow_corners[(j + 1) % 3].x) / 2.00,
                                    .y = (arrow_corners[j].y + arrow_corners[(j + 1) % 3].y) / 2.00};
                                if (bin_image[(int)round(middle_point.y)][(int)round(middle_point.x)] == 0)
                                {
                                    undistort_point(arrow_corners[(j + 2) % 3], &arrow_corners[(j + 2) % 3]); // 对顶点去畸变,arrow_corners[(j + 2) % 3]为箭头顶点
                                    undistort_point(middle_point, &middle_point);                             // 对底边中点去畸变
                                    delta_x = middle_point.x - arrow_corners[(j + 2) % 3].x;
                                    delta_y = middle_point.y - arrow_corners[(j + 2) % 3].y; // 求得去畸变后的车方向
                                    acount = 1;
                                    break; // 跳出找箭头顶点与方向的for循环,但仍然处于处理连通域的for循环(不会再次进入此for循环，哪怕再次有符合中点为黑的连通域)
                                }
                            }
                        }
                        // 处理箭头(车位置)
                    }
                    else if (bcount == 0) // 找到一个连通域，但该连通域没有黑点(即为信标点)
                    {
                        // 处理信标
                        // 此处可进行连通域排查是否为信标连通域
                        light_point.x = rect[i].middle_x;
                        light_point.y = rect[i].middle_y;
                        undistort_point(light_point, &light_point); // 信标坐标去畸变
                        bcount = 1;
                        if (rect_num > 2)
                        {
                            if (DEBUG_MODE)
                                printf("light_找到多个连通域:%d\r\n", rect_num);
                            break; // 如果找到多个连通域直接取索引最前一个实心连通域作为信标
                        }
                        // 处理信标
                    }
                    memset(mask, 0, sizeof(mask)); // 处理完毕后重置mask数组
                }
            }
            if (acount >= 1 && bcount >= 1) // 程序运行正常,所有坐标均检测到,可以进行数据后续处理
            {
                car_light_delta_x = car_point.x - light_point.x;
                car_light_delta_y = car_point.y - light_point.y;
                car_photo_delta_x = car_point.x - photo_middle_point.x;
                car_photo_delta_y = car_point.y - photo_middle_point.y;
                transform_distance(delta_x, delta_y, car_light_delta_x, car_light_delta_y, &real_car_light_delta_x, &real_car_light_delta_y);
                transform_distance(delta_x, delta_y, car_photo_delta_x, car_photo_delta_y, &real_car_photo_delta_x, &real_car_photo_delta_y);
                if (DEBUG_MODE)
                    printf("car_light_delta_x:%.2f, car_light_delta_y:%.2f, car_photo_delta_x:%.2f, car_photo_delta_y:%.2f\n", real_car_light_delta_x, real_car_light_delta_y, real_car_photo_delta_x, real_car_photo_delta_y);
            }
            else
            {
                real_car_light_delta_x = real_car_light_delta_y = real_car_photo_delta_x = real_car_photo_delta_y = 0; // 只要全部值均为0，则数据接收方可以认为该帧数据检测失败
                if (DEBUG_MODE)
                    printf("detect error\r\n");
            }
            // 调试信息
            for (int i = 0; i < rect_num; i++)
            {
                if (DEBUG_MODE)
                    printf("rect[%d]: (%d, %d, %d, %d)\r\n", i, rect[i].min_x, rect[i].min_y, rect[i].max_x, rect[i].max_y);
            }
            if (DEBUG_MODE)
                printf("rect_num = %d\r\n", rect_num);
            // 调试信息

            // 图像处理部分
            // 发送图像
            if (!DEBUG_MODE)
            {
                seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, image_copy[0], MT9V03X_W, MT9V03X_H);
                seekfree_assistant_camera_send();
            }
            time = timer_get(TC_TIME2_CH0);
            temp_time = last_time;
            last_time = time;
            if (DEBUG_MODE)
                printf("run_fps: %d\r\n\r\n", 1000000 / (time - temp_time));
        }
        else if (DEBUG_MODE && !mt9v03x_finish_flag)
        {
            printf("get image falied\r\n");
        }
    }
    // 此处编写需要循环执行的代码
}

// **************************** 代码区域 ****************************

// 点畸变校正测试代码
// Corner_df output_point = {0};
// Corner_df input_point = {
//     .x = 72.00,
//     .y = 23.00};
// undistort_point(input_point, &output_point);
// printf("输入: (%.2f, %.2f)\n", input_point.x, input_point.y);
// printf("C语言计算结果: (%.2f, %.2f)\n", output_point.x, output_point.y);
// printf("Python目标值:  (64.10, 15.13)\n");

// 连通域检测测试代码
//  Get_Bin_Image(0);
//  morph_open_close(bin_image, bin_image, 0);                     // 开运算
//  int current_label = connected_components(bin_image, label, 1); // 连通域检测
//  for (int i = 0; i < MT9V03X_H; i++)
//  {
//      for (int j = 0; j < MT9V03X_W; j++)
//      {
//          if (label[i][j] > 0)
//              printf("%d ,%d = %d\r\n", i, j, label[i][j]); // 用于验证连通域检测是否正确
//      }
//  }
//  printf("current_label: %d\r\n", current_label);
//  draw_rects(image_copy, rect, rect_num);