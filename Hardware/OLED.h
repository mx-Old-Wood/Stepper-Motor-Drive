#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>

// 左上角为 (0, 0)，X 向右、Y 向下，单位是像素。字号的值就是字符宽度。
#define OLED_WIDTH   128U
#define OLED_HEIGHT   32U
#define OLED_6X8       6U
#define OLED_8X16      8U

// 在主循环绘制。所有绘制和清除操作只改显存，一帧画完调用一次 OLED_Update()。
void OLED_Init(void);
void OLED_Update(void);
void OLED_Clear(void);
void OLED_ClearArea(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height);
void OLED_ClearLine(uint8_t Y, uint8_t FontSize);

// 字符串支持 ASCII 和换行，行尾自动折回起始 X。定宽文本按字符计宽，补空格、不换行。
void OLED_ShowChar(uint8_t X, uint8_t Y, char Char, uint8_t FontSize);
void OLED_ShowString(uint8_t X, uint8_t Y, const char *String, uint8_t FontSize);
void OLED_ShowField(uint8_t X, uint8_t Y, uint8_t Width, const char *Text, uint8_t FontSize);
void OLED_ShowDegree(uint8_t X, uint8_t Y, uint8_t FontSize);

// Length 为数字位数，左侧补零。带符号数另占一格。字段放不下时跳过，数值溢出显示 #。
void OLED_ShowNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowSignedNum(uint8_t X, uint8_t Y, int32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowHexNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowBinNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);

// 整数位 1~10，小数位 0~9，正负号和小数点另计。例：3, 2 显示 +012.34。
// 定点数按小数位数缩放，例如 11532 mV 传 2, 3 显示 +11.532。
void OLED_ShowFloatNum(uint8_t X, uint8_t Y, double Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize);
void OLED_ShowFixedNum(uint8_t X, uint8_t Y, int32_t Scaled, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize);

// 进度条宽度按字符计。格式化输出的字号在格式串之前。
void OLED_ShowBar(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Percent, uint8_t FontSize);
void OLED_Printf(uint8_t X, uint8_t Y, uint8_t FontSize, const char *Format, ...);

#endif
