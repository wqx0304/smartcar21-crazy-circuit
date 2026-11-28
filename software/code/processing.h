#ifndef CODE_PROCESSING_H_
#define CODE_PROCESSING_H_

#define PIMAGE_H 60
#define PIMAGE_W 93

void ProcessImage_Display(unsigned char startXray,unsigned char startYray);
unsigned char CarControl_DirectAimArbitration(void);
unsigned char CarControl_SpeedAimArbitration(void);
float PointAngleCOSCaculate(int xO, int yO, int xA, int yA, int xB, int yB);
void Connect_Line(int Point0[2], int Point1[2]);
void Least_Square_Method(int Boundary, int Line);
void Straight_line_equations(int x1, int y1, int x2, int y2, float *line_k, float *line_b);
float AngleCaculate(int side, int point, int len);
void image_sent(void);
void showline(int i,int line_w,unsigned char col);
int Crossroad(void);

void ImageProcess_Main(void);
void ProcessImage_Values(void);

int Find_Base(void);
void Find_Side(void);
void Boundary_Analysis(void);
void Handle_Y_Crossroad(void);
void Find_Mid(void);

void Filter_1D_Edge(int *line_array, int invalid_val);
int Calculate_Line_Row_Jumps(int *line_array, int start_row, int end_row);

#endif /* CODE_PROCESSING_H_ */
