#include "zf_common_headfile.h"
#include "wifi.h"
#include "grayImageContour.h"
#include "processing.h"

extern unsigned char imageOut[60][93];
#define INCLUDE_BOUNDARY_TYPE   0


#define WIFI_SSID_TEST          "YOUR_WIFI_SSID"
#define WIFI_PASSWORD_TEST      "YOUR_WIFI_PASSWORD"                  // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL
#define TCP_TARGET_IP           "192.0.2.1"             // 连接目标的 IP
#define TCP_TARGET_PORT         "8086"                      // 连接目标的端口
#define WIFI_LOCAL_PORT         "6666"                      // 本机的端口 0：随机  可设置范围2048-65535  默认 6666



//void wifi_init(void)
//{
//    while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
//        {
//            printf("\r\n connect wifi failed. \r\n");
//            system_delay_ms(100);                                                   // 初始化失败 等待 100ms
//        }
//
//        printf("\r\n module version:%s",wifi_spi_version);                          // 模块固件版本
//        printf("\r\n module mac    :%s",wifi_spi_mac_addr);                         // 模块 MAC 信息
//        printf("\r\n module ip     :%s",wifi_spi_ip_addr_port);                     // 模块 IP 地址
//
//        // zf_device_wifi_spi.h 文件内的宏定义可以更改模块连接(建立) WIFI 之后，是否自动连接 TCP 服务器、创建 UDP 连接
//        if(1 != WIFI_SPI_AUTO_CONNECT)                                              // 如果没有开启自动连接 就需要手动连接目标 IP
//        {
//            while(wifi_spi_socket_connect(                                          // 向指定目标 IP 的端口建立 TCP 连接
//                "TCP",                                                              // 指定使用TCP方式通讯
//                TCP_TARGET_IP,                                                      // 指定远端的IP地址，填写上位机的IP地址
//                TCP_TARGET_PORT,                                                    // 指定远端的端口号，填写上位机的端口号，通常上位机默认是8080
//                WIFI_LOCAL_PORT))                                                   // 指定本机的端口号
//            {
//                // 如果一直建立失败 考虑一下是不是没有接硬件复位
//                printf("\r\n Connect TCP Servers error, try again.");
//                system_delay_ms(100);                                               // 建立连接失败 等待 100ms
//            }
//        }
//}
void wifi_init(void)
{
    uint8_t retry_count = 0; // 增加重试计数器

    // 1. 尝试连接 WiFi 热点
    while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
    {
        printf("\r\n connect wifi failed. \r\n");
        system_delay_ms(100);

        retry_count++;
        if(retry_count > 20) // 重试20次 (约2秒)，如果还连不上就放弃
        {
            printf("\r\n [Warning] WiFi connect timeout! Skip WiFi Init. \r\n");
            return; // 直接退出函数，不阻塞系统后续执行
        }
    }

    printf("\r\n module version:%s",wifi_spi_version);
    printf("\r\n module mac    :%s",wifi_spi_mac_addr);
    printf("\r\n module ip     :%s",wifi_spi_ip_addr_port);

    // 2. 尝试连接 TCP 服务器
    if(1 != WIFI_SPI_AUTO_CONNECT)
    {
        retry_count = 0; // 计数器清零
        while(wifi_spi_socket_connect(
            "TCP",
            TCP_TARGET_IP,
            TCP_TARGET_PORT,
            WIFI_LOCAL_PORT))
        {
            printf("\r\n Connect TCP Servers error, try again.");
            system_delay_ms(100);

            retry_count++;
            if(retry_count > 20) // 重试20次 (约2秒) 连不上TCP上位机也放弃
            {
                printf("\r\n [Warning] TCP Server connect timeout! Skip. \r\n");
                return; // 直接退出函数
            }
        }
        printf("\r\n TCP Server Connected! \r\n");
    }
}
