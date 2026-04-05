// 图像的坐标可以使用uint8类型来存储，因为图像的宽高都不超过255

#ifndef CAMEAR_H
#define CAMEAR_H

#define LINE_DETECT_THRESHOLD 3.5 // 线段检测时的阈值，取值范围为0-1，数值越大检测越严格，建议取值在0.3-0.7之间
#define THRESHOLD_SOBEL 80        // 使用手动调节边缘检测阈值，可修改该参数来确定阈值(mode2)
#define THRESHOLD_BIN 150         // 使用手动调节阈值时，可修改该参数来确定阈值
#define SENGMENT_LEN 9            // 在使用fast进行角点检测时候，要求连续的角点个数应该取的值(值越大角点检测越严格，取值在9-15之间，建议为9-12)
#define NBR_RADIUS 3              // 角点非极大值抑制时的邻域大小(3表示3x3邻域，修改时要为奇数)
#define MAX_LAB 30                // 连通域检测时上限标签数，该值过大会导致内存占用过大无法运行
#define MAX_RECT_NUM 500          // 从连通域标签中获取矩形时的上限矩形数，建议大一点,因为程序开始时rect会检测到多个矩形
#define DEBUG_MODE 2              // 0为开启图传，1为开启调试模式，2为在tft180上显示
#define BLE_SEND 1                // 1为开启蓝牙发送数据，0为不开启蓝牙发送数据
#define DRAW_FLAG 1               // 1为在图像上绘制相关信息，0为不绘制(在DEBUG_MODE为1时生效)
#define THRESHOLD_AREA 10          // 连通域面积过滤阈值，单位为像素数量，建议取值在5-15之间
#include "zf_common_headfile.h"

typedef struct
{
    uint8 x, y;
} Corner_t;

typedef struct
{
    double x, y;
} Corner_df;

typedef struct
{
    uint8 min_x, min_y, max_x, max_y;
    double middle_x, middle_y;
} Rect_t;

typedef struct
{
    double fx, fy, cx, cy; // 内参
    double k1, k2, k3;     // 径向畸变
    double p1, p2;         // 切向畸变
} CameraParams;

extern uint8 image_copy[MT9V03X_H][MT9V03X_W];
extern uint8 bin_image[MT9V03X_H][MT9V03X_W];

// 8连通邻域偏移
extern int dx[8];
extern int dy[8];

void Get_Bin_Image(unsigned char mode);

int GetOSTU(unsigned char tmImage[MT9V03X_H][MT9V03X_W]);

void lq_sobel(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W], unsigned char Threshold);

void lq_sobelAutoThreshold(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W]);

void dilate(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W]);

void erode(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W]);

uint8 morph_open_close(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W], uint8 mode);

int connected_components(unsigned char binary[MT9V03X_H][MT9V03X_W], int label[MT9V03X_H][MT9V03X_W], uint8 mode);

int extract_roi(uint8 Image_In[MT9V03X_H][MT9V03X_W], int roi_x, int roi_y, int roi_h, int roi_w, uint8 Mask[MT9V03X_H][MT9V03X_W]);

uint8 Get_Rect_from_label(int label[MT9V03X_H][MT9V03X_W], uint32 all_label, Rect_t *value, uint32 threshold_area, uint32 *area);

int detect_fast9(uint8 height, uint8 width, unsigned char image_roi[height][width], int threshold, Corner_t *corners);

void undistort_point(Corner_df Input_point, Corner_df *Output_point);

void draw_rects(unsigned char Image_In[MT9V03X_H][MT9V03X_W], Rect_t *rects, uint8 rect_count);

int Get_2Point_from_mask(uint8 Image_In[MT9V03X_H][MT9V03X_W], Corner_df corners[3], Rect_t rect);

int8 transform_distance(double delta_x, double delta_y, double car_light_delta_x, double car_light_delta_y, double *real_delta_x, double *real_delta_y);

void draw_corners(unsigned char Image_In[MT9V03X_H][MT9V03X_W], Corner_df corners);

#endif
