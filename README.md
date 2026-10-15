# Camera V1.0 视觉处理系统

## 📖 项目概述

本项目是一个基于 **CYT4BB** 微控制器的嵌入式视觉处理系统，主要用于车辆定位和通信。系统通过 MT9V03X 全局快门摄像头采集图像，运用图像处理算法检测车辆位置和标识点，并通过 CAN 总线（CAN FD 外设，经典模式，500 kbps）与上位机进行实时数据交换。

### 主要功能
- ✅ MT9V03X 摄像头图像采集
- ✅ 实时图像处理（二值化、连通域分析、特征提取）
- ✅ 车辆位置识别与坐标计算
- ✅ CAN 通信协议（CAN FD 外设经典模式，500 kbps）
- ✅ SeekFree 助理数据上传
- ✅ 相机畸变校正
- ✅ 性能监控（FPS 实时统计）

---

## 📁 项目结构

```
camera_v1.0/
├── libraries/              # 库文件目录
│   ├── sdk/               # 官方 SDK
│   ├── zf_common/         # 基础公共库
│   ├── zf_device/         # 设备驱动库（MT9V03X 等）
│   └── zf_driver/         # 硬件驱动库
├── project/               # 工程目录
│   ├── code/             # ⭐ 用户核心代码目录
│   │   ├── app_config.h  # 应用配置文件
│   │   ├── camera.c      # 图像处理实现
│   │   ├── camera.h      # 图像处理接口
│   │   ├── hal_can.c     # CAN 通信实现
│   │   └── hal_can.h     # CAN 通信接口
│   ├── iar/              # IAR 工程配置
│   └── user/             # 用户主程序
│       ├── main_cm7_0.c  # ⭐ 主核心 0 主程序
│       ├── main_cm7_1.c  # 主核心 1 主程序
│       └── ...
└── README.md             # 项目说明文档
```

---

## 🔧 核心模块详解

### 1️⃣ 主程序模块 ([main_cm7_0.c](project/user/main_cm7_0.c))

#### 🎯 功能概述
`main_cm7_0.c` 是整个系统的核心控制单元，运行在 CM7 核心 0 上，负责：
- 系统初始化和时钟配置
- 摄像头驱动初始化
- 实时图像处理循环
- 数据计算与通信

#### 📊 系统初始化流程

```c
// 1. 定时器初始化（微秒级精度）
timer_init(TC_TIME2_CH0, TIMER_US);
timer_start(TC_TIME2_CH0);

// 2. SeekFree 助理接口初始化
seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

// 3. 摄像头初始化
mt9v03x_init();

// 4. 系统时钟配置（250MHz）
clock_init(SYSTEM_CLOCK_250M);

// 5. 调试串口初始化
debug_init();
```

#### 🔄 主循环工作流程

```
等待图像采集完成
    ↓
复制图像到缓冲区
    ↓
图像二值化处理
    ↓
连通域分析
    ↓
提取矩形区域
    ↓
识别车辆点和标识点
    ↓
坐标畸变校正
    ↓
距离变换计算
    ↓
数据发送（CAN/SeekFree）
    ↓
FPS 性能统计
```

#### 📦 关键数据结构

##### 全局变量（用于数据传输）
```c
double real_car_light_delta_x;  // 车辆到标识点 X 方向实际偏移（发送给 CAN）
double real_car_light_delta_y;  // 车辆到标识点 Y 方向实际偏移（发送给 CAN）
double real_car_photo_delta_x;  // 车辆到图像中心 X 方向实际偏移（发送给 SeekFree）
double real_car_photo_delta_y;  // 车辆到图像中心 Y 方向实际偏移（发送给 SeekFree）
```

##### 局部变量（图像处理）
```c
uint8 image_copy[MT9V03X_H][MT9V03X_W];     // 图像备份缓冲区
uint8 bin_image[MT9V03X_H][MT9V03X_W];      // 二值化图像
int label[MT9V03X_H][MT9V03X_W];            // 连通域标签矩阵
Rect_t rect[MAX_RECT_NUM];                  // 矩形区域数组
uint8 mask[MT9V03X_H][MT9V03X_W];           // 掩膜图像缓冲区
Corner_df arrow_corners[3];                 // 箭头角点（三角形顶点）
Corner_df car_point;                        // 车辆位置坐标
Corner_df light_point;                      // 标识点坐标
Corner_df photo_middle_point;               // 图像中心坐标（已校正）
```

#### 🧮 核心算法

##### 1. 图像处理算法
```c
// 二值化处理
Get_Bin_Image(0);

// 形态学处理（可选）
morph_open_close(bin_image, bin_image, 0);

// 连通域分析
int current_label = connected_components(bin_image, label, 1);

// 提取矩形区域
rect_num = Get_Rect_from_label(label, current_label, rect, 25);
```

##### 2. 特征点识别逻辑
```c
// 遍历所有连通域
for (uint8 i = 0; i < rect_num; i++) {
    // 提取 ROI 区域
    extract_roi(bin_image, rect[i].min_x, rect[i].min_y, 
                rect[i].height, rect[i].width, mask);
    
    // 判断是否为车辆点（中心为黑色）
    if (bin_image[rect[i].middle_y][rect[i].middle_x] == 0) {
        // 提取箭头角点
        Get_3Point_from_mask(mask, arrow_corners, rect[i]);
        // 计算指向向量 (delta_x, delta_y)
    }
    // 判断是否为标识点（中心为白色）
    else {
        light_point = rect[i].middle;
    }
}
```

##### 3. 坐标变换
```c
// 畸变校正
undistort_point(car_point, &car_point);
undistort_point(light_point, &light_point);
undistort_point(arrow_corners[j], &arrow_corners[j]);

// 距离变换（像素坐标 -> 物理坐标）
transform_distance(delta_x, delta_y, 
                   car_light_delta_x, car_light_delta_y, 
                   &real_car_light_delta_x, &real_car_light_delta_y);
```

#### 📈 性能监控
```c
// 使用定时器精确测量处理时间
last_time = timer_get(TC_TIME2_CH0);
// ... 图像处理代码 ...
time = timer_get(TC_TIME2_CH0);
printf("run_fps: %d\r\n", 1000000 / (time - temp_time));
```

---

### 2️⃣ 图像处理模块 ([camera.h](project/code/camera.h) / [camera.c](project/code/camera.c))

#### 🔧 宏定义配置

| 宏名称 | 默认值 | 说明 |
|--------|--------|------|
| `THRESHOLD_SOBEL` | 80 | Sobel 边缘检测阈值 |
| `THRESHOLD_BIN` | 245 | 手动二值化阈值 |
| `SENGMENT_LEN` | 9 | 角点检测分段长度（9-15 推荐） |
| `NBR_RADIUS` | 3 | 邻域半径（3×3 窗口） |
| `MAX_LAB` | 30 | 连通域最大标签数 |
| `MAX_RECT_NUM` | 500 | 最大矩形数量 |
| `DEBUG_MODE` | 0 | 调试模式开关（1:调试，0:正常） |

#### 📐 数据结构定义

```c
// 整数坐标点
typedef struct {
    uint8 x, y;
} Corner_t;

// 浮点坐标点（用于精确计算）
typedef struct {
    double x, y;
} Corner_df;

// 矩形区域
typedef struct {
    uint8 min_x, min_y, max_x, max_y;
    double middle_x, middle_y;  // 中心点坐标
} Rect_t;

// 相机参数（内参 + 畸变参数）
typedef struct {
    double fx, fy, cx, cy;  // 焦距和主点
    double k1, k2, k3;      // 径向畸变系数
    double p1, p2;          // 切向畸变系数
} CameraParams;
```

#### 🛠️ 核心函数接口

##### 图像预处理
```c
void Get_Bin_Image(unsigned char mode);
// 功能：将原始图像转换为二值图像
// 参数：mode - 二值化模式（0:固定阈值，1:Otsu 自适应）

int GetOSTU(unsigned char tmImage[MT9V03X_H][MT9V03X_W]);
// 功能：Otsu 算法自动计算最佳阈值
// 返回：计算得到的二值化阈值

void lq_sobel(unsigned char imageIn[][MT9V03X_W], 
              unsigned char imageOut[][MT9V03X_W], 
              unsigned char Threshold);
// 功能：Sobel 边缘检测
// 参数：Threshold - 边缘检测阈值

void lq_sobelAutoThreshold(unsigned char imageIn[][MT9V03X_W], 
                           unsigned char imageOut[][MT9V03X_W]);
// 功能：自动阈值 Sobel 边缘检测
```

##### 连通域处理
```c
int connected_components(uint8 binary_image[][MT9V03X_W], 
                         int label[][MT9V03X_W], 
                         int connectivity);
// 功能：连通域分析并标记
// 参数：connectivity - 连通性（4 或 8）
// 返回：连通域数量（标签总数）

Rect_t* Get_Rect_from_label(int label[][MT9V03X_W], 
                            int num_labels, 
                            Rect_t* rect, 
                            int min_area);
// 功能：从标签矩阵提取矩形边界框
// 参数：min_area - 最小面积过滤阈值
// 返回：矩形数组指针

void draw_rects(uint8 image[][MT9V03X_W], 
                Rect_t* rect, 
                uint8 rect_num);
// 功能：在图像上绘制矩形框（用于可视化）
```

##### ROI 和特征提取
```c
void extract_roi(uint8 image[][MT9V03X_W], 
                 uint8 x, uint8 y, uint8 height, uint8 width, 
                 uint8 mask[][MT9V03X_W]);
// 功能：从图像中提取 ROI 区域到掩膜

uint8 Get_3Point_from_mask(uint8 mask[][MT9V03X_W], 
                           Corner_df corners[3], 
                           Rect_t rect);
// 功能：从掩膜中提取三角形三个角点
// 返回：检测到的角点数量（正常应为 3）

void undistort_point(Corner_df input, Corner_df* output);
// 功能：对坐标点进行相机畸变校正
// 说明：使用相机内参和畸变参数进行校正

void transform_distance(double ref_dx, double ref_dy, 
                        double pixel_x, double pixel_y, 
                        double* real_x, double* real_y);
// 功能：将像素坐标转换为实际物理坐标
// 参数：ref_dx/ref_dy - 参考方向向量（用于建立坐标系）
```

---

### 3️⃣ CAN 通信模块 ([hal_can.h](project/code/hal_can.h) / [hal_can.c](project/code/hal_can.c))

#### 🔌 硬件配置 ([app_config.h](project/code/app_config.h))

```c
// CAN 波特率配置
#define CAN_BAUDRATE 500000           // 500kbps

// 时钟配置
#define PCLK_CAN 80000000UL           // CAN 外设时钟 80MHz

// GPIO 引脚配置
#define CAN_PORT CY_CANFD0_2_TYPE     // CAN FD 端口 2
#define CAN_GPIO_PRT12 GPIO_PRT12     // Port 12
#define CAN_TX_PIN 0                  // TX: P12.0
#define CAN_RX_PIN 1                  // RX: P12.1

// HSIOM 复用配置
#define CAN_TX_HSIOM HSIOM_SEL_ACT_9  // ACT#9 (num:21)
#define CAN_RX_HSIOM HSIOM_SEL_ACT_9

// 中断配置
#define CAN0_IRQn                     // CAN0 中断号
#define CAN_USE_ISR CPUIntIdx0_IRQn   // CPU 中断索引
#define CAN_IRQN canfd_0_interrupts0_2_IRQn

// CAN 消息 ID
#define CAN_MSG_ID_MOTION_CMD 0x100   // 运动控制命令（上位机->MCU）
#define CAN_MSG_ID_CALLBACK_CMD 0x101 // 状态回传（MCU->上位机）
```

#### 📦 CAN 帧数据结构

```c
typedef struct {
    uint32_t id;      // CAN 消息 ID（11 位标准帧或 29 位扩展帧）
    uint8_t dlc;      // 数据长度码（0-8 字节）
    uint8_t data[8];  // 数据缓冲区
} can_frame_t;
```

#### 🛠️ CAN 通信接口

##### 初始化和基本操作
```c
int32_t hal_can_init(void);
// 功能：初始化 CAN 外设（FD 控制器，经典模式）
// 返回：0-成功，-1-失败

int32_t hal_can_send(can_frame_t *frame);
// 功能：发送 CAN 帧
// 返回：0-成功，-1-失败

int32_t hal_can_receive(can_frame_t *frame);
// 功能：接收 CAN 帧（阻塞模式）
// 返回：1-有数据，0-无数据，-1-错误

uint32_t hal_can_get_error(void);
// 功能：获取 CAN 错误计数器值
// 返回：错误计数（0 表示无错误）

void hal_can_clear_rx_buffer(void);
// 功能：清除 CAN 接收缓冲区
```

##### 高级功能
```c
uint32_t Check_CLK_HF2(void);
// 功能：检测 HFCLK2 时钟频率（Hz）
// 说明：CAN 通信时钟通常等于 HFCLK2

uint8 can_send_motion(uint8 distance_x, uint8 distance_y);
// 功能：发送运动控制数据
// 参数：distance_x/distance_y - X/Y 方向距离值

void hal_canfd_rx_callback(bool bRxFifoMsg, 
                           uint8_t u8MsgBufOrRxFifoNum, 
                           cy_stc_canfd_msg_t *pstcCanFDmsg);
// 功能：CAN 接收中断回调函数
// 说明：在中断上下文中调用
```

---

## ⚙️ 开发环境

### 硬件要求
| 组件 | 型号/规格 | 说明 |
|------|-----------|------|
| MCU | **CYT4BB** (Traveo II) | 双核 Cortex-M7，250MHz |
| 摄像头 | **MT9V03X** | 全局快门，752×480 |
| 通信 | **CAN**（FD 控制器经典模式） | 500 kbps |
| 调试 | UART | 串口调试输出 |

### 软件要求
- **IDE**: IAR Embedded Workbench 9.40.1 或更高版本
- **SDK**: Infineon Traveo II SDK
- **库版本**: SEEKFREE CYT4BB 开源库（GPL 3.0）
- **编译器**: ARM Compiler

### 编译配置
```xml
<!-- IAR 工程配置 -->
<configuration>
  <core>CM7_0</core>          <!-- 主核心 0 -->
  <clock>SYSTEM_CLOCK_250M</clock>
  <optimization>根据 Debug/Release 配置</optimization>
</configuration>
```

---

## 🚀 快速开始

### 1. 环境搭建
```bash
# 克隆或解压项目后
# 确保 IAR 版本 >= 9.40.1
# 打开 IAR 工程文件
project/iar/your_project.eww
```

### 2. 编译配置
- 选择正确的芯片型号：**CYT4BB**
- 确认时钟配置：`SYSTEM_CLOCK_250M`
- 检查 CAN 引脚配置：P12.0/P12.1

### 3. 烧录程序
- 连接 J-Link 调试器
- 下载程序到 Flash
- 复位运行

### 4. 调试模式配置
```c
// 在 camera.h 中修改
#define DEBUG_MODE 1  // 开启调试模式（串口输出详细信息）
#define DEBUG_MODE 0  // 关闭调试模式（正常图像传输）
```

---

## 📊 性能指标

### 图像处理性能
| 参数 | 数值 | 说明 |
|------|------|------|
| 分辨率 | MT9V03X 默认 | 通常 752×480 |
| 处理帧率 | 实时显示 | 通过 `run_fps` 查看 |
| 处理延迟 | 微秒级 | 定时器精确测量 |

### 通信性能
| 参数 | 数值 | 说明 |
|------|------|------|
| CAN 波特率 | 500 kbps | CAN FD 控制器，经典模式 |
| 数据格式 | 11 位标准 ID | 或 29 位扩展帧 |
| 更新频率 | 取决于 FPS | 每帧更新一次 |

---

## 🔍 调试技巧

### 串口调试输出
开启 `DEBUG_MODE` 后，串口会输出：
```
current_label: 5
rect[0]: (120, 80, 180, 140)
rect[1]: (300, 200, 350, 260)
rect_num = 2
car_light_delta_x:15.23, car_light_delta_y:-8.45
run_fps: 45
```

### 常见问题排查

#### 1. 摄像头初始化失败
```c
// 检查连接线
// 确认供电电压
// 验证 SPI/I2C 通信
while ((mt9v03x_init() != 0) && DEBUG_MODE) {
    printf("mt9v03x init false\r\n");
}
```

#### 2. 检测不到特征点
```
可能原因：
- 光照条件不佳
- 阈值设置不当（调整 THRESHOLD_BIN）
- 连通域数量不足（rect_num < 2）
解决方法：
- 改善光照
- 使用 Otsu 自适应阈值
- 检查二值化效果
```

#### 3. CAN 通信失败
```c
// 检查时钟频率
uint32 can_clk = Check_CLK_HF2();
printf("CAN Clock: %lu Hz\n", can_clk);

// 检查初始化
if (hal_can_init() < 0)
    printf("CAN init failed\n");

// 检查错误计数
uint32 err = hal_can_get_error();
```

---

## 📝 代码示例

### 测试代码（已注释在 main_cm7_0.c 中）

#### 相机畸变校正测试
```c
Corner_df output_point = {0};
Corner_df input_point = {.x = 72.00, .y = 23.00};
undistort_point(input_point, &output_point);
printf("原始：(%.2f, %.2f)\n", input_point.x, input_point.y);
printf("校正：(%.2f, %.2f)\n", output_point.x, output_point.y);
printf("Python 目标值：(64.10, 15.13)\n");
```

#### 连通域分析测试
```c
Get_Bin_Image(0);
morph_open_close(bin_image, bin_image, 0);
int current_label = connected_components(bin_image, label, 1);

// 打印所有标签
for (int i = 0; i < MT9V03X_H; i++) {
    for (int j = 0; j < MT9V03X_W; j++) {
        if (label[i][j] > 0)
            printf("%d,%d = %d\r\n", i, j, label[i][j]);
    }
}
printf("current_label: %d\r\n", current_label);
draw_rects(image_copy, rect, rect_num);
```

---

## 📄 许可证

本项目基于 **GPL 3.0** (GNU General Public License v3.0) 开源协议发布。

- 可以自由使用、修改和分发
- 修改后的代码必须保持相同的开源协议
- 详见 `libraries/doc/GPL3_permission_statement.txt`
- 版权所有者：成都 seekfree 科技有限公司

---

## 🤝 技术支持

- **官方网站**: https://seekfree.taobao.com/
- **技术论坛**: SeekFree 开源社区
- **文档位置**: `libraries/doc/version` 查看版本说明

---

## 📧 联系方式

如有问题或建议，欢迎联系：
- 通过 SeekFree 淘宝店铺咨询
- 提交 Issue 到项目仓库
- 参与社区讨论

---

## 📅 版本历史

| 版本 | 日期 | 作者 | 说明 |
|------|------|------|------|
| 1.0 | 2026-03-22 | wool.to| 初始版本发布 |

---

**最后更新时间**: 2026-03-22

