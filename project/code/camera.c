#include "camera.h"

uint8 image_copy[MT9V03X_H][MT9V03X_W];
uint8 bin_image[MT9V03X_H][MT9V03X_W];

int dx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
int dy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

CameraParams camera_params = {
    .fx = 130.04365799,
    .fy = 133.05635603,
    .cx = 96.591832,
    .cy = 56.51949886,
    .k1 = -0.83095168,
    .k2 = -0.30609062,
    .k3 = 0.53795137,
    .p1 = -0.0020095,
    .p2 = 0.09839935};

/**
 * @brief 获取二值化图像
 *
 * @param mode 图像处理模式选择：
 *             - 0: 使用固定阈值进行二值化
 *             - 1: 使用大津法 (OTSU) 自动计算阈值
 *             - 2: 使用平均灰度值 + 20 作为阈值
 *
 *             - 3: 使用固定阈值进行 Sobel 边缘检测
 *             - 4: 使用动态调节阈值进行 Sobel 边缘检测
 *
 * @return 无返回值，结果存储在 bin_image 数组中
 */
void Get_Bin_Image(unsigned char mode)
{
    int i = 0, j = 0;
    int Threshold = 0;
    unsigned long tv = 0;

    switch (mode)
    {
    case 0:
        Threshold = THRESHOLD_BIN;
        break;

    case 1:
        Threshold = GetOSTU(image_copy); // 大津法阈值
        break;
    case 2:

        // 累加
        for (i = 0; i < MT9V03X_H; i++)
        {
            for (j = 0; j < MT9V03X_W; j++)
            {
                tv += image_copy[i][j]; // 累加
            }
        }
        Threshold = tv / MT9V03X_H / MT9V03X_W; // 求平均值,光线越暗越小，全黑约35，对着屏幕约160，一般情况下大约100
        Threshold = Threshold + 20;             // 此处阈值设置，根据环境的光线来设定
        break;

    case 3:

        lq_sobel(image_copy, bin_image, (unsigned char)THRESHOLD_SOBEL);
        return;
        break;
    case 4:
        lq_sobelAutoThreshold(image_copy, bin_image); // 动态调节阈值
        return;
        break;
    default:
        Threshold = THRESHOLD_BIN;
        break;
    }
    /* 二值化 */
    for (i = 0; i < MT9V03X_H; i++)
    {
        for (j = 0; j < MT9V03X_W; j++)
        {
            if (image_copy[i][j] > Threshold) // 数值越大，显示的内容越多，较浅的图像也能显示出来
                bin_image[i][j] = 255;
            else
                bin_image[i][j] = 0;
        }
    }
}
/*
@函数名称：short GetOSTU (unsigned char tmImage[MT9V03X_H][MT9V03X_W])
@功能说明：大津法求阈值大小
@参数说明：tmImage ： 图像数据
@函数返回：无
@调用方法：GetOSTU(image_copy);//大津法阈值
@备    注：
ostu方法又名最大类间差方法，通过统计整个图像的直方图特性来实现全局阈值T的自动选取，其算法步骤为：
1) 先计算图像的直方图，即将图像所有的像素点按照0~255共256个bin，统计落在每个bin的像素点数量
2) 归一化直方图，也即将每个bin中像素点数量除以总的像素点
3) i表示分类的阈值，也即一个灰度级，从0开始迭代 1
4) 通过归一化的直方图，统计0~i 灰度级的像素(假设像素值在此范围的像素叫做前景像素) 所占整幅图像
的比例w0，        并统计前景像素的平均灰度u0；统计i~255灰度级的像素(假设像素值在此范围的像素叫做背
景像素)  * 所占整幅图像的比例w1，并统计背景像素的平均灰度u1；
5) 计算前景像素和背景像素的方差 g = w0*w1*(u0-u1) (u0-u1)
6) i++；转到4)，直到i为256时结束迭代
7) 将最大g相应的i值作为图像的全局阈值
缺陷:OSTU算法在处理光照不均匀的图像的时候，效果会明显不好，因为利用的是全局像素信息。
*/
int GetOSTU(unsigned char tmImage[MT9V03X_H][MT9V03X_W])
{
    signed short i, j;
    unsigned long Amount = 0; // 图像像素总数
    unsigned long PixelBack = 0;
    unsigned long PixelIntegralBack = 0;
    unsigned long PixelIntegral = 0; // 灰度值总数
    signed long PixelIntegralFore = 0;
    signed long PixelFore = 0;
    float OmegaBack, OmegaFore, MicroBack, MicroFore, SigmaB, Sigma; // 类间方差;
    signed short MinValue, MaxValue;
    signed short Threshold = 0;
    unsigned char HistoGram[256]; // 存储图像灰度直方图的数组

    for (j = 0; j < 256; j++)
        HistoGram[j] = 0; // 初始化灰度直方图

    for (j = 0; j < MT9V03X_H; j++)
    {
        for (i = 0; i < MT9V03X_W; i++)
        {
            HistoGram[tmImage[j][i]]++; // 统计灰度级中每个像素在整幅图像中的个数
        }
    }

    for (MinValue = 0; MinValue < 256 && HistoGram[MinValue] == 0; MinValue++)
        ; // 获取最小灰度的值
    for (MaxValue = 255; MaxValue > MinValue && HistoGram[MinValue] == 0; MaxValue--)
        ; // 获取最大灰度的值

    if (MaxValue == MinValue)
        return MaxValue; // 图像中只有一个颜色
    if (MinValue + 1 == MaxValue)
        return MinValue; // 图像中只有二个颜色

    for (j = MinValue; j <= MaxValue; j++)
        Amount += HistoGram[j]; //  像素总数

    PixelIntegral = 0;
    for (j = MinValue; j <= MaxValue; j++)
    {
        PixelIntegral += HistoGram[j] * j; // 灰度值总数
    }
    SigmaB = -1;
    for (j = MinValue; j < MaxValue; j++)
    {
        PixelBack = PixelBack + HistoGram[j];                                              // 前景像素点数
        PixelFore = Amount - PixelBack;                                                    // 背景像素点数
        OmegaBack = (float)PixelBack / Amount;                                             // 前景像素百分比
        OmegaFore = (float)PixelFore / Amount;                                             // 背景像素百分比
        PixelIntegralBack += HistoGram[j] * j;                                             // 前景灰度值
        PixelIntegralFore = PixelIntegral - PixelIntegralBack;                             // 背景灰度值
        MicroBack = (float)PixelIntegralBack / PixelBack;                                  // 前景灰度百分比
        MicroFore = (float)PixelIntegralFore / PixelFore;                                  // 背景灰度百分比
        Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore); // 计算类间方差
        if (Sigma > SigmaB)                                                                // 遍历最大的类间方差g //找出最大类间方差以及对应的阈值
        {
            SigmaB = Sigma;
            Threshold = j;
        }
    }
    return Threshold; // 返回最佳阈值;
}

/*
@函数名称：void lq_sobel (unsigned char imageIn[MT9V03X_H][MT9V03X_W],
@                         unsigned char imageOut[MT9V03X_H][MT9V03X_W], unsigned char Threshold)
@功能说明：基于soble边沿检测算子的一种边沿检测
@参数说明：imageIn(输入数组)，imageOut(输出数组，保存的二值化后的边沿信息)，Threshold(阈值)
@函数返回：无
@调用方法：lq_sobel(image_copy, Bin_Image, (unsigned char) Threshold);
@备    注：注意需要使用  带与非门版(白色)转接座，或者新版摄像头模块
*/
void lq_sobel(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W], unsigned char Threshold)
{
    /** 卷积核大小 */
    int KERNEL_SIZE = 3;
    int xStart = KERNEL_SIZE / 2;
    int xEnd = MT9V03X_W - KERNEL_SIZE / 2;
    int yStart = KERNEL_SIZE / 2;
    int yEnd = MT9V03X_H - KERNEL_SIZE / 2;
    int i, j, k;
    int temp[4];
    for (i = yStart; i < yEnd; i++)
    {
        for (j = xStart; j < xEnd; j++)
        {
            /* 计算不同方向梯度幅值  */
            temp[0] = -(int)imageIn[i - 1][j - 1] + (int)imageIn[i - 1][j + 1]   //{{-1, 0, 1},
                      - (int)imageIn[i][j - 1] + (int)imageIn[i][j + 1]          // {-1, 0, 1},
                      - (int)imageIn[i + 1][j - 1] + (int)imageIn[i + 1][j + 1]; // {-1, 0, 1}};

            temp[1] = -(int)imageIn[i - 1][j - 1] + (int)imageIn[i + 1][j - 1]   //{{-1, -1, -1},
                      - (int)imageIn[i - 1][j] + (int)imageIn[i + 1][j]          // { 0,  0,  0},
                      - (int)imageIn[i - 1][j + 1] + (int)imageIn[i + 1][j + 1]; // { 1,  1,  1}};

            temp[2] = -(int)imageIn[i - 1][j] + (int)imageIn[i][j - 1]           //  0, -1, -1
                      - (int)imageIn[i][j + 1] + (int)imageIn[i + 1][j]          //  1,  0, -1
                      - (int)imageIn[i - 1][j + 1] + (int)imageIn[i + 1][j - 1]; //  1,  1,  0

            temp[3] = -(int)imageIn[i - 1][j] + (int)imageIn[i][j + 1]           // -1, -1,  0
                      - (int)imageIn[i][j - 1] + (int)imageIn[i + 1][j]          // -1,  0,  1
                      - (int)imageIn[i - 1][j - 1] + (int)imageIn[i + 1][j + 1]; //  0,  1,  1

            temp[0] = abs(temp[0]);
            temp[1] = abs(temp[1]);
            temp[2] = abs(temp[2]);
            temp[3] = abs(temp[3]);

            /* 找出梯度幅值最大值  */
            for (k = 1; k < 4; k++)
            {
                if (temp[0] < temp[k])
                {
                    temp[0] = temp[k];
                }
            }

            if (temp[0] > Threshold)
            {
                imageOut[i][j] = 0;
            }
            else
            {
                imageOut[i][j] = 255;
            }
        }
    }
}

/*
@函数名称：void lq_sobelAutoThreshold (unsigned char imageIn[MT9V03X_H][MT9V03X_W],
@                                      unsigned char imageOut[MT9V03X_H][MT9V03X_W])
@功能说明：基于soble边沿检测算子的一种自动阈值边沿检测
@参数说明：imageIn(输入数组)imageOut(输出数组，保存的二值化后的边沿信息)
@函数返回：无
@调用方法：lq_sobelAutoThreshold(image_copy, Bin_Image);  //动态调节阈值
@备    注：注意需要使用  带与非门版(白色)转接座，或者新版摄像头模块
*/
void lq_sobelAutoThreshold(unsigned char imageIn[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W])
{
    /** 卷积核大小 */
    int KERNEL_SIZE = 3;
    int xStart = KERNEL_SIZE / 2;
    int xEnd = MT9V03X_W - KERNEL_SIZE / 2;
    int yStart = KERNEL_SIZE / 2;
    int yEnd = MT9V03X_H - KERNEL_SIZE / 2;
    int i, j, k;
    int temp[4];
    for (i = yStart; i < yEnd; i++)
    {
        for (j = xStart; j < xEnd; j++)
        {
            /* 计算不同方向梯度幅值  */
            temp[0] = -(int)imageIn[i - 1][j - 1] + (int)imageIn[i - 1][j + 1]   //{{-1, 0, 1},
                      - (int)imageIn[i][j - 1] + (int)imageIn[i][j + 1]          // {-1, 0, 1},
                      - (int)imageIn[i + 1][j - 1] + (int)imageIn[i + 1][j + 1]; // {-1, 0, 1}};

            temp[1] = -(int)imageIn[i - 1][j - 1] + (int)imageIn[i + 1][j - 1]   //{{-1, -1, -1},
                      - (int)imageIn[i - 1][j] + (int)imageIn[i + 1][j]          // { 0,  0,  0},
                      - (int)imageIn[i - 1][j + 1] + (int)imageIn[i + 1][j + 1]; // { 1,  1,  1}};

            temp[2] = -(int)imageIn[i - 1][j] + (int)imageIn[i][j - 1]           //  0, -1, -1
                      - (int)imageIn[i][j + 1] + (int)imageIn[i + 1][j]          //  1,  0, -1
                      - (int)imageIn[i - 1][j + 1] + (int)imageIn[i + 1][j - 1]; //  1,  1,  0

            temp[3] = -(int)imageIn[i - 1][j] + (int)imageIn[i][j + 1]           // -1, -1,  0
                      - (int)imageIn[i][j - 1] + (int)imageIn[i + 1][j]          // -1,  0,  1
                      - (int)imageIn[i - 1][j - 1] + (int)imageIn[i + 1][j + 1]; //  0,  1,  1

            temp[0] = abs(temp[0]);
            temp[1] = abs(temp[1]);
            temp[2] = abs(temp[2]);
            temp[3] = abs(temp[3]);
            /* 找出梯度幅值最大值  */
            for (k = 1; k < 4; k++)
            {
                if (temp[0] < temp[k])
                {
                    temp[0] = temp[k];
                }
            }
            /* 使用像素点邻域内像素点之和的一定比例    作为阈值  */
            temp[3] = (int)imageIn[i - 1][j - 1] + (int)imageIn[i - 1][j] + (int)imageIn[i - 1][j + 1] + (int)imageIn[i][j - 1] + (int)imageIn[i][j] + (int)imageIn[i][j + 1] + (int)imageIn[i + 1][j - 1] + (int)imageIn[i + 1][j] + (int)imageIn[i + 1][j + 1];

            if (temp[0] > temp[3] / 12.0f)
            {
                imageOut[i][j] = 0;
            }
            else
            {
                imageOut[i][j] = 255;
            }
        }
    }
}

/**
 * 对二值图像进行膨胀操作(3x3正方形结构元素)
 * @param src  输入图像数据，每个像素取值0或255，按行优先存储
 * @param width  图像宽度(像素数)
 * @param height 图像高度(像素数)
 * @return  新分配的内存指针，指向膨胀后的图像，使用后需调用free()释放
 */
void dilate(unsigned char binary[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W])
{
    // 初始化输出图像为全黑(背景0)
    memset(imageOut, 0, MT9V03X_H * MT9V03X_W);

    for (int y = 1; y < MT9V03X_H - 1; y++)
    {
        for (int x = 1; x < MT9V03X_W - 1; x++)
        {
            int max_val = 0; // 标记邻域内是否有前景

            // 检查3x3邻域(结构元素为全1)
            for (int j = -1; j <= 1; j++)
            {
                for (int i = -1; i <= 1; i++)
                {
                    // 获取邻域像素值
                    unsigned char p = binary[y + j][x + i];
                    if (p == 255)
                    {
                        max_val = 255;
                        break; // 只要发现一个前景即可退出内层循环
                    }
                }
                if (max_val == 255)
                    break; // 退出外层循环
            }

            // 将结果写入输出图像
            imageOut[y][x] = (unsigned char)max_val;
        }
    }
}

/**
 * 对二值图像进行腐蚀操作(3x3正方形结构元素)
 * @param src  输入图像数据，每个像素取值0或255，按行优先存储
 * @param width  图像宽度(像素数)
 * @param height 图像高度(像素数)
 * @return  新分配的内存指针，指向腐蚀后的图像，使用后需调用free()释放
 */
void erode(unsigned char binary[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W])
{
    // 初始化输出图像为全黑(背景0)
    memset(imageOut, 0, MT9V03X_H * MT9V03X_W);

    for (int y = 1; y < MT9V03X_H - 1; y++)
    {
        for (int x = 1; x < MT9V03X_W - 1; x++)
        {
            int min_val = 255; // 标记邻域内是否有背景

            // 检查3x3邻域(结构元素为全1)
            for (int j = -1; j <= 1; j++)
            {
                for (int i = -1; i <= 1; i++)
                {
                    // 获取邻域像素值
                    unsigned char p = binary[y + j][x + i];
                    if (p == 0)
                    {
                        min_val = 0;
                        break; // 只要发现一个背景即可退出内层循环
                    }
                }
                if (min_val == 0)
                    break; // 退出外层循环
            }

            // 将结果写入输出图像
            imageOut[y][x] = (unsigned char)min_val;
        }
    }
}

/**
 * 形态学开运算或闭运算(一个函数处理)
 * @param imageIn  输入二值图像
 * @param imageOut 输出图像
 * @param mode     操作模式 0: 开运算(先腐蚀后膨胀); 1: 闭运算(先膨胀后腐蚀)
 * @return  成功返回true，否则返回false
 */
uint8 morph_open_close(unsigned char binary[MT9V03X_H][MT9V03X_W], unsigned char imageOut[MT9V03X_H][MT9V03X_W], uint8 mode)
{
    uint8 temp[MT9V03X_H][MT9V03X_W];

    switch (mode)
    {
    case 0:
        erode(binary, temp);    // 先腐蚀
        dilate(temp, imageOut); // 再膨胀
        break;
    case 1:
        dilate(binary, temp);  // 先膨胀
        erode(temp, imageOut); // 再腐蚀
        break;
    default:
        return false;
        break;
    }
    return true;
}

int connected_components_dfs(unsigned char binary[MT9V03X_H][MT9V03X_W], int label[MT9V03X_H][MT9V03X_W])
{
    memset(label, 0, MT9V03X_H * MT9V03X_W * sizeof(int)); // 初始化标签为0
    int current_label = 0;
    int stack_x[MT9V03X_H * MT9V03X_W], stack_y[MT9V03X_H * MT9V03X_W]; // 坐标栈
    int top;

    for (int y = 0; y < MT9V03X_H; y++)
    {
        for (int x = 0; x < MT9V03X_W; x++)
        {
            if (binary[y][x] == 255 && label[y][x] == 0)
            {
                current_label++;
                top = 0;
                stack_x[top] = x;
                stack_y[top] = y;
                label[y][x] = current_label;

                while (top >= 0)
                {
                    int cx = stack_x[top];
                    int cy = stack_y[top];
                    top--;

                    // 检查8个邻域
                    for (int k = 0; k < 8; k++)
                    {
                        int nx = cx + dx[k];
                        int ny = cy + dy[k];
                        if (nx >= 0 && nx < MT9V03X_W && ny >= 0 && ny < MT9V03X_H && binary[ny][nx] == 255 && label[ny][nx] == 0)
                        {
                            top++;
                            stack_x[top] = nx;
                            stack_y[top] = ny;
                            label[ny][nx] = current_label;
                        }
                    }
                }
            }
        }
    }
    return current_label;
}

int connected_components_bfs(unsigned char binary[MT9V03X_H][MT9V03X_W], int label[MT9V03X_H][MT9V03X_W])
{
    memset(label, 0, MT9V03X_H * MT9V03X_W * sizeof(int));
    int current_label = 0;
    int queue_x[MT9V03X_H * MT9V03X_W], queue_y[MT9V03X_H * MT9V03X_W]; // 队列
    int front, rear;

    for (int y = 0; y < MT9V03X_H; y++)
    {
        for (int x = 0; x < MT9V03X_W; x++)
        {
            if (binary[y][x] == 255 && label[y][x] == 0)
            {
                current_label++;
                front = rear = 0;
                queue_x[rear] = x;
                queue_y[rear] = y;
                rear++;
                label[y][x] = current_label;

                while (front < rear)
                {
                    int cx = queue_x[front];
                    int cy = queue_y[front];
                    front++;

                    for (int k = 0; k < 8; k++)
                    {
                        int nx = cx + dx[k];
                        int ny = cy + dy[k];
                        if (nx >= 0 && nx < MT9V03X_W && ny >= 0 && ny < MT9V03X_H && binary[ny][nx] == 255 && label[ny][nx] == 0)
                        {
                            queue_x[rear] = nx;
                            queue_y[rear] = ny;
                            rear++;
                            label[ny][nx] = current_label;
                        }
                    }
                }
            }
        }
    }
    return current_label;
}

// 并查集查找（带路径压缩）
int find(int parent[], int x)
{
    if (parent[x] != x)
        parent[x] = find(parent, parent[x]);
    return parent[x];
}

// 合并两个集合
void union_set(int parent[], int a, int b)
{
    int ra = find(parent, a);
    int rb = find(parent, b);
    if (ra != rb)
        parent[ra] = rb; // 简单合并，将ra的根设为rb
}

/**
 * 两遍扫描法实现连通组件标记（8连通）
 *
 * 该函数使用并查集数据结构来管理等价标签关系，通过两次扫描完成连通区域的标记：
 * 第一遍扫描建立临时标签和等价关系，第二遍扫描将所有标签替换为根标签，
 * 最后重新映射为连续的整数标签。
 *
 * @param binary 二值图像数组，像素值为255表示前景，其他值表示背景
 *               维度：[MT9V03X_H][MT9V03X_W]
 * @param label  输出标签数组，用于存储每个像素的连通区域标签
 *               维度：[MT9V03X_H][MT9V03X_W]
 *               返回值：0表示背景，正整数表示不同的连通区域
 *
 * @return 连通区域的数量（即不同标签的总数）
 *
 * @note 使用8连通邻域（左、上、左上、右上）进行连通性判断
 * @note 标签从1开始编号，0保留给背景
 */
int connected_components_twopass(unsigned char binary[MT9V03X_H][MT9V03X_W], int label[MT9V03X_H][MT9V03X_W])
{
    memset(label, 0, MT9V03X_H * MT9V03X_W * sizeof(int));
    // int max_labels = MT9V03X_H * MT9V03X_W / 2 + 1; // 最多可能的标签数
    int parent[MAX_LAB];
    int current_label = 0;

    // 第一遍：临时标记并记录等价关系
    for (int y = 0; y < MT9V03X_H; y++)
    {
        for (int x = 0; x < MT9V03X_W; x++)
        {
            if (binary[y][x] == 255)
            {
                // 检查左边、上边、左上、右上（8连通）
                int neighbor_labels[4];
                int count = 0;

                // 左
                if (x > 0 && label[y][x - 1] > 0)
                    neighbor_labels[count++] = label[y][x - 1];
                // 上
                if (y > 0 && label[y - 1][x] > 0)
                    neighbor_labels[count++] = label[y - 1][x];
                // 左上
                if (x > 0 && y > 0 && label[y - 1][x - 1] > 0)
                    neighbor_labels[count++] = label[y - 1][x - 1];
                // 右上
                if (x < MT9V03X_W - 1 && y > 0 && label[y - 1][x + 1] > 0)
                    neighbor_labels[count++] = label[y - 1][x + 1];

                if (count == 0)
                {
                    // 无邻域标签，分配新标签
                    current_label++;
                    label[y][x] = current_label;
                    parent[current_label] = current_label;
                }
                else
                {
                    // 取最小标签
                    int min_label = neighbor_labels[0];
                    for (int i = 1; i < count; i++)
                    {
                        if (neighbor_labels[i] < min_label)
                            min_label = neighbor_labels[i];
                    }
                    label[y][x] = min_label;

                    // 合并所有邻域标签
                    for (int i = 0; i < count; i++)
                    {
                        union_set(parent, neighbor_labels[i], min_label);
                    }
                }
            }
        }
    }

    // 第二遍：将每个像素的标签替换为其根标签
    for (int y = 0; y < MT9V03X_H; y++)
    {
        for (int x = 0; x < MT9V03X_W; x++)
        {
            if (label[y][x] > 0)
            {
                label[y][x] = find(parent, label[y][x]);
            }
        }
    }

    // 可选：重新映射标签为连续整数（1,2,3...）
    int map[MAX_LAB];
    memset(map, 0, sizeof(map));
    int new_label = 0;
    for (int y = 0; y < MT9V03X_H; y++)
    {
        for (int x = 0; x < MT9V03X_W; x++)
        {
            if (label[y][x] > 0)
            {
                int r = label[y][x];
                if (map[r] == 0)
                {
                    new_label++;
                    map[r] = new_label;
                }
                label[y][x] = map[r];
            }
        }
    }
    return new_label;
}

/**
 * @brief 连通域分析函数，根据指定模式对二值图像进行连通区域标记
 *
 * 该函数提供三种不同的连通域标记算法供选择：DFS（深度优先搜索）、
 * BFS（广度优先搜索）和 Two-Pass（两遍扫描）算法。
 *
 * @param binary 二值图像数组，[MT9V03X_H][MT9V03X_W]，像素值为 0 或 255
 *               其中 0 表示背景，非 0 表示前景
 * @param label 标签输出数组，[MT9V03X_H][MT9V03X_W]，用于存储每个像素所属的连通域标签
 *              背景像素标签为 0，前景像素标签为 1, 2, 3...
 * @param mode 连通域标记算法模式选择：
 *             - 1: DFS（深度优先搜索）算法
 *             - 2: BFS（广度优先搜索）算法
 *             - 3: Two-Pass（两遍扫描）算法
 *             - 其他值：无效模式，返回 0
 *
 * @return 连通域数量（标记的最大标签值），如果模式无效则返回 0
 *
 * @note 调用前需确保 binary 数组已完成二值化处理
 * @note label 数组会在函数内部被完全初始化
 */
int connected_components(unsigned char binary[MT9V03X_H][MT9V03X_W], int label[MT9V03X_H][MT9V03X_W], uint8 mode)
{
    switch (mode)
    {
    case 1:
        return connected_components_dfs(binary, label);
    case 2:
        return connected_components_bfs(binary, label);
    case 3:
        return connected_components_twopass(binary, label);
    default:
        return 0;
    }
}

/**
 * @brief 从输入图像中提取感兴趣区域（ROI）到掩码图像
 *
 * 该函数将输入图像中指定矩形区域的像素数据复制到掩码图像中。
 * 函数会先验证 ROI 区域是否在图像有效范围内，若超出范围则返回错误。
 *
 * @param Image_In 输入图像数组
 *                 维度：[MT9V03X_H][MT9V03X_W]（源图像数据）
 * @param roi_x ROI 区域左上角的 X 坐标（列索引）
 * @param roi_y ROI 区域左上角的 Y 坐标（行索引）
 * @param roi_h ROI 区域的高度（行数）
 * @param roi_w ROI 区域的宽度（列数）
 * @param Mask 输出掩码图像数组
 *              维度：[MT9V03X_H][MT9V03X_H]（用于存储提取的 ROI 区域数据）
 *
 * @return int 执行状态：0-成功；-1-ROI 区域超出图像边界
 *
 * @note 调用前需确保 Mask 数组已正确分配空间且维度足够大，Mask需要为全黑数组
 *       ROI 区域必须在图像有效范围内：0 <= roi_x < MT9V03X_W, 0 <= roi_y < MT9V03X_H
 */
int extract_roi(uint8 Image_In[MT9V03X_H][MT9V03X_W], int roi_x, int roi_y, int roi_h, int roi_w, uint8 Mask[MT9V03X_H][MT9V03X_W])
{
    if (roi_x < 0 || roi_y < 0 || roi_x + roi_w > MT9V03X_W || roi_y + roi_h > MT9V03X_H)
        return -1;

    for (int y = roi_y; y < roi_y + roi_h; y++)
    {
        for (int x = roi_x; x < roi_x + roi_w; x++)
        {
            Mask[y][x] = Image_In[y][x];
        }
    }
    return 0;
}

/**
 * @brief 从标签图像中提取满足面积阈值的矩形区域信息
 *
 * 该函数遍历整个标签图像，对每个标签计算其外接矩形边界框，
 * 并筛选出面积大于等于阈值的标签，返回其矩形坐标和中心点信息。
 *
 * @param label 二维标签图像数组
 *              维度：[MT9V03X_H][MT9V03X_W](传入connected_components的输出标签图像即可)
 * @param all_label 标签总数，即图像中不同标签的数量(直接传入connected_components的传出参即可)
 * @param value 输出数组，存储满足条件的标签的矩形信息
 *              每个标签占用 6 个值：[min_x, min_y, max_x, max_y, center_x, center_y]
 *              维度：[all_label][6]
 * @param threshold_area 最小面积阈值，只有像素数量 大于等于 此值的标签才会被保留
 *
 * @return i 满足面积阈值的标签数量
 *
 * @note 返回值 i 表示实际满足条件的标签数量，同时作为 value 数组的有效索引数
 *       不满足面积条件的标签会被重置为无效坐标值
 *       value 数组的索引相较于标签值小于1，即标签值为 lab+1 对应 value 的索引 i
 */
uint8 Get_Rect_from_label(int label[MT9V03X_H][MT9V03X_W], uint32 all_label, Rect_t *value, uint32 threshold_area)
{
    if (all_label == 0)
        return 0; // 没有标签，直接返回
    // 利用变量申请数组大小需要malloc动态申请内存
    // uint8 *min_x = (uint8 *)malloc(sizeof(uint8) * all_label);
    // uint8 *max_x = (uint8 *)malloc(sizeof(uint8) * all_label);
    // uint8 *min_y = (uint8 *)malloc(sizeof(uint8) * all_label);
    // uint8 *max_y = (uint8 *)malloc(sizeof(uint8) * all_label);
    uint8 min_x[MAX_LAB], max_x[MAX_LAB], max_y[MAX_LAB], min_y[MAX_LAB];

    // uint8 min_x[all_label], max_x[all_label], min_y[all_label], max_y[all_label];

    uint8 i = 0, area;

    for (int lab = 0; lab < all_label; lab++) // 遍历所有标签
    {
        area = 0;
        memset(min_x, MT9V03X_W - 1, sizeof(uint8) * all_label);
        memset(max_x, 0, sizeof(uint8) * all_label);
        memset(min_y, MT9V03X_H - 1, sizeof(uint8) * all_label);
        memset(max_y, 0, sizeof(uint8) * all_label);
        for (uint8 y = 0; y < MT9V03X_H; y++)
        {
            for (uint8 x = 0; x < MT9V03X_W; x++)
            {
                if (label[y][x] == lab + 1) // 找到标签为 lab + 1 的像素点(lab相对于label的索引小1)
                {
                    if (x <= min_x[i])
                    {
                        min_x[i] = x;
                    }
                    if (x >= max_x[i])
                    {
                        max_x[i] = x;
                    }
                    if (y <= min_y[i])
                    {
                        min_y[i] = y;
                    }
                    if (y >= max_y[i])
                    {
                        max_y[i] = y;
                    }
                    area++;
                }
            }
        }
        if (area >= threshold_area)
        {
            value[i].min_x = min_x[i];
            value[i].min_y = min_y[i];
            value[i].max_x = max_x[i];
            value[i].max_y = max_y[i];
            value[i].middle_x = (min_x[i] + max_x[i]) / 2.00;
            value[i].middle_y = (min_y[i] + max_y[i]) / 2.00;

            i++;
        }
        else
        {
            min_x[i] = MT9V03X_W - 1;
            min_y[i] = MT9V03X_H - 1;
            max_x[i] = 0;
            max_y[i] = 0; // 面积不满足条件的标签，重置坐标为无效值
        }
    }
    // free(min_x);
    // free(max_x);
    // free(min_y);
    // free(max_y);
    return i; // 返回满足条件的标签数量
}

/**
 * @brief 使用 FAST9 算法检测图像中的角点
 *
 * 该函数基于 FAST(Features from Accelerated Segment Test)角点检测算法的改进版本，
 * 通过检查圆周上连续点的亮度差异来识别角点特征。算法分为预检测、完整检测和
 * 非极大值抑制三个步骤，能够有效提取图像中的稳定角点特征。
 *
 * @param height 输入 ROI 图像的高度（像素数）
 * @param width 输入 ROI 图像的宽度（像素数）
 * @param image_roi 输入的感兴趣区域图像数组（灰度图），尺寸为 [height][width]
 * @param threshold 亮度差异阈值，用于判断圆周上的点是否与中心点灰度值显著不同
 *                  阈值越大检测越严格，建议值一般在 10-30 之间
 * @param corners 输出参数，用于存储检测到的角点坐标数组（Corner_t 结构体，包含 x、y 坐标）
 *
 * @return 经过非极大值抑制后最终检测到的角点数量
 *         如果输入参数无效（图像指针为空、尺寸过小或阈值过低）则返回 -1
 *         如果未检测到角点，则返回 0
 */
int detect_fast9(uint8 height, uint8 width, unsigned char image_roi[height][width], int threshold, Corner_t *corners)
{
    uint8 border = 3;              // FAST9算法中，圆周上第一个点与中心点的距离为3像素
    uint16_t score[height][width]; // 存储每个像素的得分，得分越高表示越可能是角点
    uint32_t corner_count = 0;     // 未经过非极大值抑制前,已检测到的角点数量
    memset(score, 0, sizeof(uint16_t) * height * width);
    if (!image_roi || width < 7 || height < 7 || threshold <= 10)
        return -1;

    // 圆周偏移量(半径为3的圆上的16个点相对于中心点的坐标)
    int8 offsets[16][2] = {
        {0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0}, {3, 1}, {2, 2}, {1, 3}, {0, 3}, {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};
    for (uint8 y = border; y < height - border; y++)
    {
        for (uint8 x = border; x < width - border; x++)
        {
            uint8 cb = image_roi[y][x];
            // 步骤1: 快速预检测（检查第1、5、9、13个点）
            // 如果这四个点中至少有三个与中心点亮度差超过阈值，才可能是角点
            uint8 p1 = image_roi[y + offsets[0][1]][x + offsets[0][0]];    // 上
            uint8 p5 = image_roi[y + offsets[4][1]][x + offsets[4][0]];    // 右
            uint8 p9 = image_roi[y + offsets[8][1]][x + offsets[8][0]];    // 下
            uint8 p13 = image_roi[y + offsets[12][1]][x + offsets[12][0]]; // 左

            uint8 bright_count = 0;
            uint8 dark_count = 0;

            // 统计这四个点中比中心点亮或暗的数量
            if (p1 - cb > threshold)
                bright_count++;
            if (p5 - cb > threshold)
                bright_count++;
            if (p9 - cb > threshold)
                bright_count++;
            if (p13 - cb > threshold)
                bright_count++;

            if (cb - p1 > threshold)
                dark_count++;
            if (cb - p5 > threshold)
                dark_count++;
            if (cb - p9 > threshold)
                dark_count++;
            if (cb - p13 > threshold)
                dark_count++;

            // 若四个点中满足条件的少于3个，则跳过此点（不可能是角点）
            if (bright_count < 3 && dark_count < 3)
                continue;

            // 步骤2: 完整检测圆周16点
            uint8 is_corner = 0;
            uint8 segment_len;

            // 检测亮点连续段（中心点较暗）
            if (bright_count >= 3)
            {
                // 检查是否有连续9个点比中心点亮超过阈值
                for (uint8 start = 0; start < 16; start++)
                {
                    segment_len = 0;
                    for (uint8 i = 0; i < 16; i++)
                    {
                        int idx = (start + i) % 16;
                        int val = image_roi[y + offsets[idx][1]][x + offsets[idx][0]];
                        if (val - cb > threshold)
                        {
                            segment_len++;
                            if (segment_len >= SENGMENT_LEN)
                            {
                                is_corner = 1;
                                break;
                            }
                        }
                        else
                        {
                            segment_len = 0; // 要求连续的九个点
                        }
                    }
                    if (is_corner)
                        break;
                }
            }
            // 检测暗点连续段（中心点较亮）
            else if (dark_count >= 3)
            {
                // 检查是否有连续9个点比中心点暗超过阈值
                for (uint8 start = 0; start < 16; start++)
                {
                    segment_len = 0;
                    for (uint8 i = 0; i < 16; i++)
                    {
                        int idx = (start + i) % 16;
                        int val = image_roi[y + offsets[idx][1]][x + offsets[idx][0]];
                        if (cb - val > threshold)
                        {
                            segment_len++;
                            if (segment_len >= SENGMENT_LEN)
                            {
                                is_corner = 1;
                                break;
                            }
                        }
                        else
                        {
                            segment_len = 0; // 要求连续的九个点
                        }
                    }
                    if (is_corner)
                        break;
                }
            }
            if (is_corner)
            {
                // 步骤3: 计算得分
                for (uint8 i = 0; i < 16; i++)
                {
                    int val = image_roi[y + offsets[i][1]][x + offsets[i][0]];
                    score[y][x] += abs(val - cb);
                }
                corner_count++;
            }
        }
    }
    // 步骤4: 非极大值抑制（3x3邻域内保留局部最大值）
    uint8 suppressed = 0;
    for (uint8 y = border; y < height - border && suppressed < corner_count; y++)
    {
        for (uint8 x = border; x < width - border; x++)
        {
            if (score[y][x] == 0) // 忽略掉非角点（得分为0的像素）
                continue;

            uint8 is_max = 1;
            for (int8 dy = -(NBR_RADIUS / 2); dy <= (NBR_RADIUS / 2); dy++)
            {
                for (int8 dx = -(NBR_RADIUS / 2); dx <= (NBR_RADIUS / 2); dx++)
                {
                    if (dy == 0 && dx == 0)
                        continue;
                    int ny = y + dy;
                    int nx = x + dx;
                    if (ny >= border && ny < height - border && nx >= border && nx < width - border)
                    {
                        if (score[ny][nx] >= score[y][x])
                        {
                            is_max = 0;
                            break;
                        }
                    }
                }
                if (!is_max)
                    break;
            }

            if (is_max)
            {
                corners[suppressed].x = x;
                corners[suppressed].y = y;
                suppressed++;
            }
        }
    }
    return suppressed; // 返回最终检测到的角点数量
}

/**
 * @brief 对图像角点进行去畸变处理，将畸变像素坐标转换为理想像素坐标
 *
 * 该函数通过迭代方法求解非线性畸变方程，去除镜头的径向畸变和切向畸变影响。
 * 采用 OpenCV 官方推荐的移项迭代公式，通常 3-5 次迭代即可收敛。
 *
 * @param Input_point 输入的畸变角点坐标（像素坐标系）
 * @param Output_point 输出的去畸变后角点坐标（像素坐标系），通过指针返回
 *
 * @note 相机内参需要从全局变量 camera_params 中获取，包括：
 *       - fx, fy: 焦距（像素单位）
 *       - cx, cy: 主点坐标（像素单位）
 *       - k1, k2, k3: 径向畸变系数
 *       - p1, p2: 切向畸变系数
 */
void undistort_point(Corner_df Input_point, Corner_df *Output_point)
{
    // 步骤1: 像素坐标 → 畸变归一化坐标 (x_d, y_d)
    double x_d = (Input_point.x - camera_params.cx) / camera_params.fx;
    double y_d = (Input_point.y - camera_params.cy) / camera_params.fy;

    // 初始猜测：理想归一化坐标 = 畸变归一化坐标
    double x_u = x_d;
    double y_u = y_d;

    // 步骤2: 迭代求解理想归一化坐标
    // 设为 20 次
    for (int iter = 0; iter < 20; ++iter)
    {
        double r2 = x_u * x_u + y_u * y_u;
        double r4 = r2 * r2;
        double r6 = r4 * r2;

        // 径向畸变因子
        double radial = 1.0 + camera_params.k1 * r2 + camera_params.k2 * r4 + camera_params.k3 * r6;

        // 切向畸变分量
        double dx_tang = 2.0 * camera_params.p1 * x_u * y_u + camera_params.p2 * (r2 + 2.0 * x_u * x_u);
        double dy_tang = camera_params.p1 * (r2 + 2.0 * y_u * y_u) + 2.0 * camera_params.p2 * x_u * y_u;

        // 关键修改点：OpenCV 官方采用的移项迭代公式
        double x_new = (x_d - dx_tang) / radial;
        double y_new = (y_d - dy_tang) / radial;

        // 误差判断（比较本次与上次迭代的差值）
        double dx = x_new - x_u;
        double dy = y_new - y_u;

        // 更新估计值
        x_u = x_new;
        y_u = y_new;

        if (fabs(dx) < 1e-6 && fabs(dy) < 1e-6)
            break; // 收敛
    }

    // 步骤3: 理想归一化坐标 → 理想像素坐标 (等价于 Python 中传入 P 矩阵)
    Output_point->x = camera_params.fx * x_u + camera_params.cx;
    Output_point->y = camera_params.fy * y_u + camera_params.cy;
}

void draw_rects(unsigned char Image_In[MT9V03X_H][MT9V03X_W], Rect_t *rects, uint8 rect_count)
{
    for (uint8 i = 0; i < rect_count; i++)
    {
        // 绘制矩形边界
        for (uint8 x = rects[i].min_x; x <= rects[i].max_x; x++)
        {
            Image_In[rects[i].min_y][x] = 255; // 上边界
            Image_In[rects[i].max_y][x] = 255; // 下边界
        }
        for (uint8 y = rects[i].min_y; y <= rects[i].max_y; y++)
        {
            Image_In[y][rects[i].min_x] = 255; // 左边界
            Image_In[y][rects[i].max_x] = 255; // 右边界
        }
    }
}

/**
 * @brief 从掩码图像中提取三个角点
 *
 * 该函数在指定的矩形区域内扫描二值化图像，检测并提取三个关键角点。
 * 通过识别矩形的四个顶点位置以及四条边上的像素点，计算边的平均位置作为角点。
 * 使用非极大值抑制的思想，将同一条边上的多个候选点合并为一个平均点。
 *
 * @param Image_In 输入的二值化图像数组，维度为 [MT9V03X_H][MT9V03X_W]，像素值为 255 表示目标点
 * @param corners 输出参数，用于存储提取的角点坐标数组，至少需要容纳 3 个 Corner_df 结构体
 * @param rect 搜索区域矩形定义，指定最小/最大的 x 和 y 坐标范围
 *
 * @return int 成功提取的角点数量
 *         - 3: 成功提取 3 个角点
 *         - -1: 未能提取到足够的角点
 *         - 0: 在提取过程中途超过 3 个角点而提前返回
 */
int Get_3Point_from_mask(uint8 Image_In[MT9V03X_H][MT9V03X_W], Corner_df corners[3], Rect_t rect)
{
    Corner_t points_may[10], points_max[10], points_miy[10], points_mix[10]; // 储存同一条线上不同角点,用于非极大值抑制
    uint8 p_may = 0, p_max = 0, p_miy = 0, p_mix = 0, courner_num = 0;
    for (uint8 y = rect.min_y; y <= rect.max_y; y++)
    {
        for (uint8 x = rect.min_x; x <= rect.max_x; x++)
        {
            if (Image_In[y][x] == 255)
            {
                if (x == rect.min_x && y == rect.min_y)
                {
                    corners[courner_num].x = (double)x;
                    corners[courner_num].y = (double)y;
                    courner_num++;
                }
                if (x == rect.max_x && y == rect.min_y)
                {

                    corners[courner_num].x = (double)x;
                    corners[courner_num].y = (double)y;
                    courner_num++;
                }
                if (x == rect.min_x && y == rect.max_y)
                {

                    corners[courner_num].x = (double)x;
                    corners[courner_num].y = (double)y;
                    courner_num++;
                }
                if (x == rect.max_x && y == rect.max_y)
                {
                    if (courner_num >= 3)
                        return 0;
                    corners[courner_num].x = (double)x;
                    corners[courner_num].y = (double)y;
                    courner_num++;
                }

                // 边判断
                if (y == rect.max_y && x != rect.min_x && x != rect.max_x)
                {
                    points_may[p_may].x = x;
                    points_may[p_may].y = y;
                    p_may++;
                }
                if (x == rect.max_x && y != rect.min_y && y != rect.max_y)
                {
                    points_max[p_max].x = x;
                    points_max[p_max].y = y;
                    p_max++;
                }
                if (y == rect.min_y && x != rect.min_x && x != rect.max_x)
                {
                    points_miy[p_miy].x = x;
                    points_miy[p_miy].y = y;
                    p_miy++;
                }
                if (x == rect.min_x && y != rect.min_y && y != rect.max_y)
                {
                    points_mix[p_mix].x = x;
                    points_mix[p_mix].y = y;
                    p_mix++;
                }

                // 角点判断
                if (p_may != 0)
                {
                    uint8 ave_may_x = 0, ave_may_y = 0;
                    for (uint8 i = 0; i < p_may; i++)
                    {
                        ave_may_x += points_may[i].x;
                        ave_may_y += points_may[i].y;
                    }
                    if (courner_num >= 3)
                        return 0;
                    corners[courner_num].x = (ave_may_x) * 1.00 / p_may;
                    corners[courner_num].y = (ave_may_y) * 1.00 / p_may;
                    courner_num++;
                }
                if (p_max != 0)
                {
                    uint8 ave_max_x = 0, ave_max_y = 0;
                    for (uint8 i = 0; i < p_max; i++)
                    {
                        ave_max_x += points_max[i].x;
                        ave_max_y += points_max[i].y;
                    }
                    if (courner_num >= 3)
                        return 0;
                    corners[courner_num].x = (ave_max_x) * 1.00 / p_max;
                    corners[courner_num].y = (ave_max_y) * 1.00 / p_max;
                    courner_num++;
                }
                if (p_mix != 0)
                {
                    uint8 ave_mix_x = 0, ave_mix_y = 0;
                    for (uint8 i = 0; i < p_mix; i++)
                    {
                        ave_mix_x += points_mix[i].x;
                        ave_mix_y += points_mix[i].y;
                    }
                    if (courner_num >= 3)
                        return 0;
                    corners[courner_num].x = (ave_mix_x) * 1.00 / p_mix;
                    corners[courner_num].y = (ave_mix_y) * 1.00 / p_mix;
                    courner_num++;
                }
                if (p_miy != 0)
                {
                    uint8 ave_miy_x = 0, ave_miy_y = 0;
                    for (uint8 i = 0; i < p_miy; i++)
                    {
                        ave_miy_x += points_miy[i].x;
                        ave_miy_y += points_miy[i].y;
                    }
                    if (courner_num >= 3)
                        return 0;
                    corners[courner_num].x = (ave_miy_x) * 1.00 / p_miy;
                    corners[courner_num].y = (ave_miy_y) * 1.00 / p_miy;
                    courner_num++;
                }
            }
        }
    }
    return courner_num == 3 ? 3 : -1;
}

int8 transform_distance(double delta_x, double delta_y, double car_light_delta_x, double car_light_delta_y, double *real_delta_x, double *real_delta_y)
{
    double LA = hypot(delta_x, delta_y);                     // 方向模长
    double LB = hypot(car_light_delta_x, car_light_delta_y); // 距离长
    if (LA < 1e-2)                                           // 即车信标方向未检测到
    {
        // 处理零向量的情况，避免除以零
        *real_delta_y = 0;
        *real_delta_x = (int)LB;
        return -1;
    }
    double cross = car_light_delta_y * delta_x - car_light_delta_x * delta_y; // 叉积
    double dot = car_light_delta_x * delta_x + car_light_delta_y * delta_y;   // 点积
    *real_delta_y = cross / LA;                                               // 计算垂直距离，并四舍五入
    *real_delta_x = dot / LA;                                                 // 计算平行距离，并四舍五入
    return 1;
}
