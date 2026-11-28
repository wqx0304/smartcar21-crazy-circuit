#include "zf_common_headfile.h"
#include "grayImageContour.h"
#include "string.h"
#include "image_lut.h"

// 全局/外部变量声明
extern vuint8 mt9v03x_finish_flag;
extern uint8_t mt9v03x_image[120][188];
extern unsigned char processImage[60][93];

// 全局变量定义
int Binarization_threshold_Min = 50;
int Binarization_threshold_Max = 220;
int midthreshold = 70;
int grayImgAve = 70;
uint8 grayImg[60][93];

// 伽马校正查找表（预计算3组适配不同区域）
uint8 gamma_table_05[256]; // 暗区强提亮（γ=0.5）
uint8 gamma_table_06[256]; // 常规提亮（γ=0.6）
uint8 gamma_table_08[256]; // 亮区弱提亮（γ=0.8）

// ===================== 卡尔曼滤波核心定义（适配远中近行分块） =====================
typedef struct
{
    float X;    // 后验估计值
    float P;    // 协方差
    float Q;    // 过程噪声
    float R;    // 观测噪声
} KalmanFilter;

// 远/中/近行区域滤波
static KalmanFilter kf_mid = {.X=80, .P=1.0, .Q=0.15, .R=3.5};     // 中区（核心：解决过白）
static KalmanFilter kf_grayAve = {.X=70, .P=1.0, .Q=0.1, .R=1.5};

/**
 * @brief 标量卡尔曼滤波（TC264优化：定点化思路，减少浮点耗时）
 */
static float kalman_filter(KalmanFilter *kf, float z)
{
    float X_pred = kf->X;
    float P_pred = kf->P + kf->Q;
    float K = P_pred / (P_pred + kf->R);
    kf->X = X_pred + K * (z - X_pred);
    kf->P = (1 - K) * P_pred;

    // 钳位防止发散（适配行分块阈值范围）
    kf->X = (kf->X < 20) ? 20 : (kf->X > 240 ? 240 : kf->X);
    return kf->X;
}


// 极限优化版的 4邻域降噪 (修复了原图的数据污染Bug，且避免了二维数组的高频乘法耗时)
void Image_filter_fast(uint8 input[60][93], uint8 output[60][93])
{
    // 拷贝第一行和最后一行(边缘不处理)
    for(int j=0; j<93; j++) {
        output[0][j] = input[0][j];
        output[59][j] = input[59][j];
    }

    // 从第1行遍历到第58行
    for (int i = 1; i < 59; i++)
    {
        output[i][0] = input[i][0];   // 左边缘拷贝
        output[i][92] = input[i][92]; // 右边缘拷贝

        // 使用一维指针平移代替二维寻址，速度起飞！
        uint8 *p_up   = &input[i-1][1];
        uint8 *p_mid  = &input[i][1];
        uint8 *p_down = &input[i+1][1];
        uint8 *p_out  = &output[i][1];

        for (int j = 1; j < 92; j++)
        {
            uint8 current = *p_mid;
            // 统计上下左右的白色数量 (利用只有 0 和 255 的特性，直接相加)
            int white_sum = *(p_mid - 1) + *(p_mid + 1) + *p_up + *p_down;

            if (current == WROAD && white_sum <= WROAD) { // 只有0或1个白邻居
                *p_out = BKOUT;
            }
            else if (current == BKOUT && white_sum >= WROAD * 3) { // 有3或4个白邻居
                *p_out = WROAD;
            }
            else {
                *p_out = current; // 保持不变
            }

            // 指针向右滑动
            p_up++; p_mid++; p_down++; p_out++;
        }
    }
}

/**
 * @brief 形态学闭运算（先膨胀后腐蚀，极限优化版）
 * @note  支持原地运算，可以直接调用 morph_close(imageOut, imageOut);
 */
static void morph_close(uint8 input[60][93], uint8 output[60][93])
{
    // 使用 static 防止 5.5KB 的局部变量导致 TC264 栈溢出（Stack Overflow）
    static uint8 temp[60][93];

    // =========================================================
    // 第一步：膨胀 (Dilation) - 白变胖，强力填补内部黑洞和断裂
    // =========================================================
    for (int i = 0; i < 60; i++)
    {
        for (int j = 0; j < 93; j++)
        {
            // 极限优化1：如果自身已经是白点，膨胀后绝对是白点，直接跳过邻域搜索
            if (input[i][j] == WROAD)
            {
                temp[i][j] = WROAD;
                continue;
            }

            // 极限优化2：外层提前计算边界，避免在 3x3 内层循环中做耗时的 if 防越界判断
            int r_min = (i == 0) ? 0 : i - 1;
            int r_max = (i == 59) ? 59 : i + 1;
            int c_min = (j == 0) ? 0 : j - 1;
            int c_max = (j == 92) ? 92 : j + 1;

            uint8 is_white = BKOUT;
            for (int r = r_min; r <= r_max; r++)
            {
                for (int c = c_min; c <= c_max; c++)
                {
                    if (input[r][c] == WROAD)
                    {
                        is_white = WROAD;
                        break; // 极限优化3：只要找到一个白点，立刻打断循环
                    }
                }
                if (is_white == WROAD) break;
            }
            temp[i][j] = is_white;
        }
    }

    // =========================================================
    // 第二步：腐蚀 (Erosion) - 消除外围膨胀出来的“虚胖”边缘
    // =========================================================
    for (int i = 0; i < 60; i++)
    {
        for (int j = 0; j < 93; j++)
        {
            // 如果自身在膨胀后是黑点，腐蚀后绝对还是黑点
            if (temp[i][j] == BKOUT)
            {
                output[i][j] = BKOUT;
                continue;
            }

            int r_min = (i == 0) ? 0 : i - 1;
            int r_max = (i == 59) ? 59 : i + 1;
            int c_min = (j == 0) ? 0 : j - 1;
            int c_max = (j == 92) ? 92 : j + 1;

            uint8 is_black = WROAD;
            for (int r = r_min; r <= r_max; r++)
            {
                for (int c = c_min; c <= c_max; c++)
                {
                    if (temp[r][c] == BKOUT)
                    {
                        is_black = BKOUT;
                        break; // 只要邻域有一个黑点，就会被腐蚀掉
                    }
                }
                if (is_black == BKOUT) break;
            }
            output[i][j] = is_black;
        }
    }
}
//static void morph_close(uint8 input[60][93], uint8 output[60][93])
//{
//    for (int i=0; i<60; i++)
//    {
//        for (int j=0; j<93; j++)
//        {
//            uint8 max_val = BKOUT;
//            // 遍历3×3所有邻域（含自身与斜向）
//            for (int di=-1; di<=1; di++)
//            {
//                for (int dj=-1; dj<=1; dj++)
//                {
//                    int ni = i + di;
//                    int nj = j + dj;
//                    // 防越界判断
//                    if (ni >=0 && ni <60 && nj >=0 && nj <93)
//                    {
//                        if (input[ni][nj] == WROAD)
//                        {
//                            max_val = WROAD; // 只要邻域有白色，就膨胀为白色
//                            break;
//                        }
//                    }
//                }
//                if (max_val == WROAD) break; // 提前退出，压榨算力
//            }
//            output[i][j] = max_val;
//        }
//    }
//}
/**
 * @brief 顶端噪声专项过滤（核心：清除顶端0~19行零散白点）
 */
//static void top_noise_filter(uint8 input[60][93], uint8 output[60][93])
//{
//    // 先拷贝全部数据
//    memcpy(output, input, sizeof(uint8)*60*93);
//    // 仅处理顶端0~19行的零散白点（远区）
//    for (int i = 0; i <= 19; i++)
//    {
//        for (int j = 1; j < 92; j++)
//        {
//            // 判定规则1：当前为白，左右均为黑 → 判定为噪声，置黑
//            if (output[i][j] == WROAD && output[i][j-1] == BKOUT && output[i][j+1] == BKOUT)
//            {
//                output[i][j] = BKOUT;
//            }
//            // 判定规则2：当前为白，上下均为黑 → 也判定为噪声
//            if (i > 0 && i < 19)
//            {
//                if (output[i][j] == WROAD && output[i-1][j] == BKOUT && output[i+1][j] == BKOUT)
//                {
//                    output[i][j] = BKOUT;
//                }
//            }
//        }
//    }
//}


// ===================== 核心：远/中/近行分块OTSU =====================
/**
 * @brief 按行分块OTSU（远：0~19行、中：20~39行、近：40~59行）
 */
//static int OTSU_threshold_row(int start_row, int end_row)
//{
//    int r = end_row - start_row + 1;
//    int c = 93;
//    int T = 70;
//    int i, j;
//    int ftNum = 0, bgNum = 0, N = r * c;
//    int ftSum = 0, bgSum = 0, graySum = 0;
//    int Histogram[256] = {0};
//
//    // 防除零容错
//    if (N == 0) return (start_row == 0) ? 100 : (start_row ==20) ? 90 :70;
//
//    // 1. 统计行区域灰度直方图
//    for (i = start_row; i <= end_row; i++)
//    {
//        for (j = 0; j < 93; j++) {
//            Histogram[grayImg[i][j]]++;
//        }
//    }
//
//    // 单峰防白斑检测 (参数保持不变)
//    int max_gray_val = 255;
//    while(max_gray_val > 0 && Histogram[max_gray_val] < 5)
//    {
//        max_gray_val--;
//    }
//    if (max_gray_val < 65)
//    {
//        return 200;
//    }
//
//    // 2. 计算区域总灰度
//    for (i = 0; i < 256; i++)
//    {
//        graySum += Histogram[i] * i;
//    }
//    int raw_grayAve = graySum / N;
//
//    // 3. 差异化阈值约束 (参数保持不变)
//    int grayMin = Binarization_threshold_Min;
//    int grayMax = Binarization_threshold_Max;
//
//    if (start_row == 0) {
//        grayMin = 50; grayMax = 150;  // 原 85（只改了Min）
//    } else if (start_row == 20) {
//        grayMin = 45; grayMax = 160;  // 原 70 (中段)
//    } else if (start_row == 40) {
//        grayMin = 50; grayMax = 180;  // 原 75
//    }
//
//    if (raw_grayAve * 0.4 > grayMin) {
//        grayMin = (int)(raw_grayAve * 0.4);
//    }
//    if (raw_grayAve * 1.6 < grayMax && raw_grayAve > 70) {
//        grayMax = (int)(raw_grayAve * 1.6);
//    }
//
//    // 4. 计算最大类间方差 (核心优化：全部替换为等效的长整型运算，去掉float)
//    long long max_variance = 0;
//    for (i = 0; i < 256; i++)
//    {
//        ftNum += Histogram[i];
//        if (ftNum == 0) continue;
//        if (ftNum == N) break;
//        bgNum = N - ftNum;
//        ftSum += i * Histogram[i];
//
//        if (i > grayMin && i < grayMax)
//        {
//            bgSum = graySum - ftSum;
//            // 等效替代原有的 float g = w0 * w1 * (u0 - u1) * (u0 - u1);
//            long long diff = (long long)ftSum * bgNum - (long long)bgSum * ftNum;
//            long long variance = (diff * diff) / ((long long)ftNum * bgNum);
//
//            if (variance > max_variance)
//            {
//                max_variance = variance;
//                T = i;
//            }
//        }
//    }
//
//    // 5. 阈值钳位 + 历史值兜底 (参数保持不变)
//    static int last_valid_T[3] = {80, 90, 70};
//    int region_idx = (start_row == 0) ? 0 : (start_row == 20) ? 1 : 2;
//
//    if (T < 20 || T > 240)
//    {
//        T = last_valid_T[region_idx];
//    }
//    else
//    {
//        last_valid_T[region_idx] = T;
//    }
//
//    return T;
//}

static int OTSU_threshold_global(void)
{
    int T = 70;
    int i, j;
    int N = 60 * 93; // 全图总像素
    int ftNum = 0, bgNum = 0;
    int ftSum = 0, bgSum = 0, graySum = 0;
    int Histogram[256] = {0};

    // 1. 统计全图灰度直方图
    for (i = 0; i < 60; i++)
    {
        for (j = 0; j < 93; j++) {
            Histogram[grayImg[i][j]]++; //
        }
    }

    // 单峰防白斑检测
    int max_gray_val = 255;
    while(max_gray_val > 0 && Histogram[max_gray_val] < 5)
    {
        max_gray_val--;
    }
    if (max_gray_val < 65)
    {
        return 200; //
    }

    // 2. 计算全图总灰度
    for (i = 0; i < 256; i++)
    {
        graySum += Histogram[i] * i; //
    }
    int raw_grayAve = graySum / N;

    // 3. 全局动态阈值约束（放宽钳位大闸）
    int grayMin = Binarization_threshold_Min; //
    int grayMax = Binarization_threshold_Max; //

    if (raw_grayAve * 0.4 > grayMin) {
        grayMin = (int)(raw_grayAve * 0.4); //
    }
    if (raw_grayAve * 1.6 < grayMax && raw_grayAve > 70) {
        grayMax = (int)(raw_grayAve * 1.6); //
    }

    // 4. 计算最大类间方差（放弃慢速 long long，激活硬件 FPU 单精度浮点除法）
    float max_variance = 0.0f;
    for (i = 0; i < 256; i++)
    {
        ftNum += Histogram[i]; //
        if (ftNum == 0) continue;
        if (ftNum == N) break;
        bgNum = N - ftNum; //
        ftSum += i * Histogram[i]; //

        if (i > grayMin && i < grayMax)
        {
            bgSum = graySum - ftSum; //

            // 硬件 FPU 极其擅长单精度浮点运算，开销缩减为原来的几十分之一
            float diff = (float)ftSum * bgNum - (float)bgSum * ftNum;
            float variance = (diff * diff) / ((float)ftNum * bgNum);

            if (variance > max_variance)
            {
                max_variance = variance;
                T = i;
            }
        }
    }

    // 5. 阈值钳位 + 历史值兜底
    static int last_valid_T = 70; //
    if (T < 20 || T > 240)
    {
        T = last_valid_T; //
    }
    else
    {
        last_valid_T = T;
    }

    return T;
}

// ===================== 全局灰度均值计算 =====================
void calc_global_grayAve(void)
{
    int graySum = 0;
    int N = 60 * 93;
    for (int i = 0; i < 60; i++)
    {
        for (int j = 0; j < 93; j++)
        {
            graySum += grayImg[i][j];
        }
    }
    int raw_grayAve = graySum / N;
    grayImgAve = (int)kalman_filter(&kf_grayAve, (float)raw_grayAve);
}

// ===================== 主处理函数 =====================
void sobel_getImage(void)
{
    // 核心硬大闸：只有底层原厂 DMA 真正收完一帧新图时，才允许进来处理
    if (mt9v03x_finish_flag)
    {
        // 局部行缓冲区：用于触发硬件级 Burst 突发连续读取，瞬间释放总线
        static uint8_t local_row_buf[188];

        // 1. 连续内存高速抢图线段搬运
        for (int i = 0; i < 60; i++)
        {
            int src_y = Y_MAP_LUT[i]; // 调用 image_lut.h 中的固化纵向映射

            // 突发连续行拷贝，4像素平移错位当场物理消散
            memcpy(local_row_buf, mt9v03x_image[src_y], 188);

            for (int j = 0; j < 93; j++)
            {
                grayImg[i][j] = local_row_buf[X_MAP_LUT[j]];
            }
        }

        // 2. 自适应进化：调用高性能全局大津法计算动态阈值
        int current_th = OTSU_threshold_global();

        // 3. 建立静态中间二值化大平层（使用 static 规避 5.5KB 栈溢出风险）
        static uint8 temp_bin[60][93];
        for (int i = 0; i < 60; i++)
        {
            for (int j = 0; j < 93; j++)
            {
                temp_bin[i][j] = (grayImg[i][j] < current_th) ? BKOUT : WROAD;
            }
        }

        // 4. 【重新召回】极限四邻域快速消噪手术
        // 将刚切出来的多噪点中间层 temp_bin 注入，消噪后的金刚不坏之身直接吐给 processImage
        Image_filter_fast(temp_bin, processImage);

        // 5. 【可选预留】形态学闭运算接口
        // 如果你的赛道在大曲率弯道或者撞上强电容干扰时仍有微小断裂，可以取消下面这行的注释。
        // 它会执行你文件中已写好的先膨胀后腐蚀，强力焊死内部黑洞。
        // morph_close(processImage, processImage);

        // 6. 原厂时序闭环：清零标志位，安全交出下一帧的接收权
        mt9v03x_finish_flag = 0;
    }
}



//int OTSU_threshold(void)
//{
//    int c = 93; //图像列数
//    int r = 60; //图像行数
//    int T = 70; //阈值
//    int i,j;
//    int ftNum = 0; //前景像素个数
//    int bgNum = 0; //背景像素个数
//    int N = c*r; //总像素个数
//    int ftSum = 0; //前景总灰度值
//    int bgSum = 0; //背景总灰度值
//    int graySum = 0;
//    float w0 = 0; //前景像素个数占比
//    float w1 = 0; //背景像素个数占比
//    float u0 = 0; //前景平均灰度
//    float u1 = 0; //背景平均灰度
//    int Histogram[256] = {0};
//    float temp = 0; //临时类ram[256]
//    float g = 0; //最大类间方差
//
//    for(i=0;i<256;i++)
//    {
//        Histogram[i]=0;
//
//    }
//
//
//    for(i=0;i<60;i++)
//           {
//               for(j=0;j<93;j++)
//               {
//                   Histogram[grayImg[i][j]]++;
//               }
//           }
//
//
//    //求总灰度值
//        for(i = 0; i < 256; i++)
//        {
////            graySum += Histogram[i]*i;
//
////            if(Histogram[i]>gray_number)
////                       {
////                           gray_number = Histogram[i];
////                           gray_number_max = i;//找到灰度分布最大位置
////                       }
//                       graySum+=Histogram[i]*i;
//        }
//        grayImgAve=graySum/N;//用该阈值就是灰度平均法的阈值
////        Far_grayImgAve=graySum/N;//用该阈值就是灰度平均法的阈值
//
//           int grayMin=Binarization_threshold_Min;
//           int grayMax=Binarization_threshold_Max;
//           if(grayImgAve*0.4>grayMin)grayMin=grayImgAve*0.4;
//           if(grayImgAve*1.6<grayMax)grayMax=grayImgAve*1.6;
//           for(i = 0; i < 256; i ++)
//           {
//               ftNum += Histogram[i];  //阈值为i时前景个数
//               if(ftNum == 0) continue;
//               else if(ftNum == N) break;
//               bgNum = N - ftNum;      //阈值为i时背景个数
//               //前景总灰度
//               ftSum += i*Histogram[i];
//               if(i>grayMin&&i<grayMax)//这里的值的大小就代表了限幅的大小
//               {
//                   w0 = (float)ftNum/N; //前景像素占总数比
//                   w1 = (float)bgNum/N; //背景像素占总数比
//
//                   //背景总灰度
//                   bgSum = graySum - ftSum;
//
//                   //前景平均灰度
//                   u0 = (float)ftSum/ftNum;
//
//                   //背景平均灰度
//                   u1 = (float)bgSum/bgNum;
//
//                   g = w0*w1*(u0-u1)*(u0-u1);
//                   if(g > temp) {
//                       temp = g;
//                       T = i;
//                   }
//               }
//            }
//           return T;
//}
//
//void sobel_getImage(void)
//{
//    int i,j,t;
//
//    for(i = 0; i <=59; i++)
//       {
//           for(j = 1,t=0; j <186; j+=2,t++)//[1-185],2为步长，闭区间，共93个有效点
//           {
//               grayImg[i][t]=mt9v03x_image[i+7][j];
//           }
//       }
//
//         midthreshold=OTSU_threshold();//大津法规划阈值并顺手计算平均灰度
//
//         //压缩图像并二值化
////         for(i = 0; i <=59; i++)
////         {
////             for(j = 1,t=0; j <186; j+=2,t++)//[1-185],2为步长，闭区间，共93个有效点
////             {
////                 grayImg[i][t]=imageIn[i+yrayoffsent][j];
////                 if(imageIn[i+yrayoffsent][j]<midthreshold)
////                 {
////                     imageOut[i][t]=BKOUT;
////                 }
////                 else{
////                     imageOut[i][t]=WROAD;
////                 }
////             }
////         }
//
//         //二值化
//         for(i = 0; i <=59; i++)
//         {
//             for(j = 0; j <93; j++)//[1-185],2为步长，闭区间，共93个有效点
//             {
//                 if(grayImg[i][j]<midthreshold)
//                 {
//                     imageOut[i][j]=BKOUT;
//                 }
//                 else{
//                     imageOut[i][j]=WROAD;
//                 }
//             }
//         }
//
//
//
//}
