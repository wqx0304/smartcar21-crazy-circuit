
#ifndef CODE_WIRELESS_H_
#define CODE_WIRELESS_H_

unsigned long Wireless_Send(unsigned char *buff, unsigned long len);
void Wireless_uart_callback(void);

void VOFA_Send(const float *data, int count);
#define VOFA_SEND(...) do { float _vd[] = {__VA_ARGS__}; VOFA_Send(_vd, (int)(sizeof(_vd)/sizeof(float))); } while(0)

void vofa_init(void);


typedef struct {
    const char *vofa_cmd;  // VOFA 发送的匹配字符串，例如 "KP:%f"
    const char *ui_label;  // 屏幕上显示的标签，例如 "Spd P:"
    float *var_ptr;        // 指向你实际变量的指针（重点）
} VofaParamMap_t;

extern float speedP;
extern float speedI;

extern VofaParamMap_t vofa_map[];
extern const int vofa_param_count;


#endif /* CODE_WIRELESS_H_ */
