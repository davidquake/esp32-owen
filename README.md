# esp32-owen
esp32-owen program firmware

其中：
// 设为 true 用虚拟模型测试；接好 LM393 模块后改为 false
#define SIMULATE_OVEN true

// 引脚定义

#define PIN_NTC_AO    1   // LM393 模拟温度输出 (AO)

#define PIN_HEATER    4   // 加热管 SSR

#define PIN_FAN       5   // 风机继电器

#define PIN_TURNTABLE 6   // 转盘继电器

#define PIN_RGB       48  // 板载 RGB 指示灯


// 1.8寸 ST7735S 屏幕 SPI 引脚（预留 MISO=13, CS=10 给后续热电偶）

#define TFT_SCLK      12

#define TFT_MISO      13

#define TFT_MOSI      11

#define TFT_CS        9

#define TFT_DC        14

#define TFT_RST       15

#define TFT_BL        16
