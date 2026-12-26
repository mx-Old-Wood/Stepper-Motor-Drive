#include "stm32f10x.h"
#include "OLED.h"
#include "OLED_Font.h"
#include "Delay.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// XDrive H1.1，SSD1306 128x32。PB13 为 SCK，PB15 为 MOSI。
#define OLED_DC   GPIO_Pin_8
#define OLED_RST  GPIO_Pin_9
#define OLED_CS   GPIO_Pin_10

static uint8_t spi_ready;

// 每页高 8 像素。显存保存像素，允许不同字号共用一页。
#define OLED_PAGES  (OLED_HEIGHT / 8U)
static uint8_t display_buf[OLED_PAGES][OLED_WIDTH];
static uint8_t dirty_begin[OLED_PAGES], dirty_end[OLED_PAGES];

static void OLED_SPI_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    GPIO_SetBits(GPIOA, OLED_CS);
    GPIO_ResetBits(GPIOA, OLED_DC | OLED_RST);
	GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = OLED_CS | OLED_DC | OLED_RST;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

	SPI_I2S_DeInit(SPI2);
	SPI_InitTypeDef SPI_InitStructure;
    SPI_StructInit(&SPI_InitStructure);
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_Direction = SPI_Direction_1Line_Tx;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_4;  // APB1 36 MHz / 4
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI2, &SPI_InitStructure);
    SPI_Cmd(SPI2, ENABLE);
    spi_ready = 1;
}

// 超时就释放片选，停止本次初始化后的显示写入，避免外设故障卡住主循环。
static void OLED_WriteByte(BitAction dc, uint8_t value)
{
    uint32_t timeout = 10000U;
    if (!spi_ready) return;

    GPIO_WriteBit(GPIOA, OLED_DC, dc);
    GPIO_ResetBits(GPIOA, OLED_CS);
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET && --timeout) {}
    if (timeout)
    {
        SPI_I2S_SendData(SPI2, value);
        while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_BSY) == SET && --timeout) {}
    }
    GPIO_SetBits(GPIOA, OLED_CS);
    if (!timeout) spi_ready = 0;
}

static void OLED_WriteCommand(uint8_t command)
{
    OLED_WriteByte(Bit_RESET, command);
}

static void OLED_WriteData(uint8_t data)
{
    OLED_WriteByte(Bit_SET, data);
}

static void OLED_SetCursor(uint8_t Page, uint8_t X)
{
    OLED_WriteCommand(0xB0 | Page);
    OLED_WriteCommand(0x10 | (X >> 4));
    OLED_WriteCommand(X & 0x0F);
}

// 每页只发送发生变化的区间 [begin, end)，读数不变时无需写 SPI。
void OLED_Update(void)
{
    for (uint8_t page = 0; page < OLED_PAGES && spi_ready; ++page)
    {
        if (dirty_begin[page] >= dirty_end[page]) continue;
        OLED_SetCursor(page, dirty_begin[page]);
        for (uint8_t x = dirty_begin[page]; x < dirty_end[page] && spi_ready; ++x)
            OLED_WriteData(display_buf[page][x]);

        dirty_begin[page] = OLED_WIDTH;
        dirty_end[page] = 0;
    }
}

void OLED_Clear(void)
{
    memset(display_buf, 0, sizeof(display_buf));
    memset(dirty_begin, 0, sizeof(dirty_begin));
    memset(dirty_end, OLED_WIDTH, sizeof(dirty_end));
}

// 写入一列像素，最低位在最上方。Y 可以不对齐到 8 的倍数。
// 每次只覆盖当前页内属于该列的部分，保留上下相邻内容。
static void OLED_WriteColumn(uint8_t X, uint8_t Y, uint8_t Height, uint16_t Bits)
{
    while (Height)
    {
        uint8_t page = Y / 8;
        uint8_t shift = Y % 8;
        uint8_t count = 8 - shift;
        if (count > Height) count = Height;

        uint8_t mask = ((1U << count) - 1U) << shift;
        uint8_t old = display_buf[page][X];
        uint8_t value = (old & ~mask) | ((Bits << shift) & mask);
        if (old != value)
        {
            display_buf[page][X] = value;
            if (X < dirty_begin[page]) dirty_begin[page] = X;
            if (X >= dirty_end[page]) dirty_end[page] = X + 1;
        }
        Y += count;
        Height -= count;
        Bits >>= count;
    }
}

void OLED_ClearArea(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height)
{
    if (X >= OLED_WIDTH || Y >= OLED_HEIGHT) return;
    if (X + Width > OLED_WIDTH) Width = OLED_WIDTH - X;
    if (Y + Height > OLED_HEIGHT) Height = OLED_HEIGHT - Y;
    for (uint8_t i = 0; i < Width; ++i)
        OLED_WriteColumn(X + i, Y, Height, 0);
}

static uint8_t OLED_FontHeight(uint8_t FontSize)
{
    if (FontSize == OLED_6X8) return 8;
    if (FontSize == OLED_8X16) return 16;
    return 0;
}

void OLED_ClearLine(uint8_t Y, uint8_t FontSize)
{
    OLED_ClearArea(0, Y, OLED_WIDTH, OLED_FontHeight(FontSize));
}

static uint8_t OLED_Fits(uint8_t X, uint8_t Y, uint8_t Length, uint8_t FontSize)
{
    uint8_t height = OLED_FontHeight(FontSize);
    uint16_t end_x = X + Length * FontSize;
    return height && Length && end_x <= OLED_WIDTH && Y + height <= OLED_HEIGHT;
}

static void OLED_DrawGlyph(uint8_t X, uint8_t Y, const uint8_t *Glyph, uint8_t FontSize)
{
    if (!OLED_Fits(X, Y, 1, FontSize)) return;
    for (uint8_t i = 0; i < FontSize; ++i)
    {
        uint16_t bits = Glyph[i];
        if (FontSize == OLED_8X16) bits |= (uint16_t)Glyph[i + 8] << 8;
        OLED_WriteColumn(X + i, Y, OLED_FontHeight(FontSize), bits);
    }
}

void OLED_ShowChar(uint8_t X, uint8_t Y, char Char, uint8_t FontSize)
{
    if (Char < ' ' || Char > '~') Char = '?';
    const uint8_t *glyph = FontSize == OLED_6X8 ? OLED_F6x8[Char - ' '] : OLED_F8x16[Char - ' '];
    OLED_DrawGlyph(X, Y, glyph, FontSize);
}

void OLED_ShowDegree(uint8_t X, uint8_t Y, uint8_t FontSize)
{
    static const uint8_t small[6] = {0x06, 0x09, 0x09, 0x06, 0x00, 0x00};
    static const uint8_t large[16] = {0x00, 0x0C, 0x12, 0x12, 0x0C};
    OLED_DrawGlyph(X, Y, FontSize == OLED_6X8 ? small : large, FontSize);
}

void OLED_ShowString(uint8_t X, uint8_t Y, const char *String, uint8_t FontSize)
{
    if (!String || !OLED_Fits(X, Y, 1, FontSize)) return;
    uint8_t start = X;
    uint8_t height = OLED_FontHeight(FontSize);
    while (*String)
    {
        char ch = *String++;
        if (ch == '\n' || X + FontSize > OLED_WIDTH)
        {
            X = start;
            Y += height;
            if (Y + height > OLED_HEIGHT) break;
            if (ch == '\n') continue;
        }
        OLED_ShowChar(X, Y, ch, FontSize);
        X += FontSize;
    }
}

void OLED_ShowField(uint8_t X, uint8_t Y, uint8_t Width, const char *Text, uint8_t FontSize)
{
    if (!Text) return;
    for (uint8_t i = 0; i < Width && OLED_Fits(X, Y, 1, FontSize); ++i)
    {
        OLED_ShowChar(X, Y, *Text ? *Text++ : ' ', FontSize);
        X += FontSize;
    }
}

void OLED_Printf(uint8_t X, uint8_t Y, uint8_t FontSize, const char *Format, ...)
{
    char text[(OLED_WIDTH / OLED_6X8 + 1) * OLED_PAGES];
    va_list args;
    if (!Format || !OLED_Fits(X, Y, 1, FontSize)) return;
    va_start(args, Format);
    int length = vsnprintf(text, sizeof(text), Format, args);
    va_end(args);
    OLED_ShowString(X, Y, length < 0 ? "ERR" : text, FontSize);
}

void OLED_ShowBar(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Percent, uint8_t FontSize)
{
    if (!OLED_Fits(X, Y, Width, FontSize)) return;
    if (Percent > 100U) Percent = 100U;
    uint8_t pixels = Width * FontSize;
    uint8_t filled = ((pixels - 2) * Percent + 50) / 100;
    for (uint8_t i = 0; i < pixels; ++i)
    {
        uint8_t solid = i <= filled || i == pixels - 1;
        uint16_t bits = FontSize == OLED_6X8 ? (solid ? 0x7E : 0x42) : (solid ? 0x1FF8 : 0x1008);
        OLED_WriteColumn(X + i, Y, OLED_FontHeight(FontSize), bits);
    }
}

static void OLED_ShowOverflow(uint8_t X, uint8_t Y, uint8_t Length, uint8_t FontSize)
{
    for (uint8_t i = 0; i < Length; ++i)
        OLED_ShowChar(X + i * FontSize, Y, '#', FontSize);
}

// 从最低位向左填数，十进制、十六进制和二进制共用。
static void OLED_ShowInteger(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length,
                             uint8_t Base, uint8_t FontSize)
{
    static const char digits[] = "0123456789ABCDEF";
    char text[OLED_WIDTH / OLED_6X8 + 1];
    if (!OLED_Fits(X, Y, Length, FontSize)) return;
    text[Length] = '\0';
    for (uint8_t i = Length; i > 0; --i)
    {
        text[i - 1] = digits[Number % Base];
        Number /= Base;
    }
    if (Number) OLED_ShowOverflow(X, Y, Length, FontSize);
    else OLED_ShowString(X, Y, text, FontSize);
}

void OLED_ShowNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    OLED_ShowInteger(X, Y, Number, Length, 10, FontSize);
}

void OLED_ShowSignedNum(uint8_t X, uint8_t Y, int32_t Number, uint8_t Length, uint8_t FontSize)
{
    if (!Length || Length > 10 || !OLED_Fits(X, Y, Length + 1, FontSize)) return;
    uint32_t value = Number < 0 ? 0U - (uint32_t)Number : (uint32_t)Number;
    OLED_ShowChar(X, Y, Number < 0 ? '-' : '+', FontSize);
    OLED_ShowNum(X + FontSize, Y, value, Length, FontSize);
}

void OLED_ShowHexNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    OLED_ShowInteger(X, Y, Number, Length, 16, FontSize);
}

void OLED_ShowBinNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    OLED_ShowInteger(X, Y, Number, Length, 2, FontSize);
}

static uint32_t OLED_Pow10(uint8_t Length)
{
    uint32_t result = 1;
    while (Length--) result *= 10U;
    return result;
}

// 返回包含符号、小数点在内的字符数。字段越界时不显示残缺数字。
static uint8_t OLED_DecimalWidth(uint8_t X, uint8_t Y, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    if (!IntLength || IntLength > 10 || FraLength > 9) return 0;
    uint8_t width = 1 + IntLength + (FraLength ? 1 + FraLength : 0);
    return OLED_Fits(X, Y, width, FontSize) ? width : 0;
}

static void OLED_ShowDecimal(uint8_t X, uint8_t Y, uint32_t Integer, uint32_t Fraction,
                             uint8_t Negative, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    if (IntLength < 10 && Integer >= OLED_Pow10(IntLength))
    {
        OLED_ShowOverflow(X, Y, OLED_DecimalWidth(X, Y, IntLength, FraLength, FontSize), FontSize);
        return;
    }
    OLED_ShowChar(X, Y, Negative && (Integer || Fraction) ? '-' : '+', FontSize);
    OLED_ShowNum(X + FontSize, Y, Integer, IntLength, FontSize);
    if (FraLength)
    {
        X += (1 + IntLength) * FontSize;
        OLED_ShowChar(X, Y, '.', FontSize);
        OLED_ShowNum(X + FontSize, Y, Fraction, FraLength, FontSize);
    }
}

void OLED_ShowFixedNum(uint8_t X, uint8_t Y, int32_t Scaled, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    if (!OLED_DecimalWidth(X, Y, IntLength, FraLength, FontSize)) return;
    uint32_t scale = OLED_Pow10(FraLength);
    uint32_t value = Scaled < 0 ? 0U - (uint32_t)Scaled : (uint32_t)Scaled;
    OLED_ShowDecimal(X, Y, value / scale, value % scale, Scaled < 0, IntLength, FraLength, FontSize);
}

void OLED_ShowFloatNum(uint8_t X, uint8_t Y, double Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    uint8_t width = OLED_DecimalWidth(X, Y, IntLength, FraLength, FontSize);
    if (!width) return;
    double value = Number < 0 ? -Number : Number;
    if (!(value < 4294967296.0))   // 排除非数、无穷大和超范围的数
    {
        OLED_ShowOverflow(X, Y, width, FontSize);
        return;
    }

    uint32_t scale = OLED_Pow10(FraLength);
    uint32_t integer = (uint32_t)value;
    uint32_t fraction = (uint32_t)((value - integer) * scale + 0.5);
    if (fraction >= scale)   // 例如 9.999 保留两位小数，进位到 10.00
    {
        if (integer == UINT32_MAX)
        {
            OLED_ShowOverflow(X, Y, width, FontSize);
            return;
        }
        ++integer;
        fraction = 0;
    }
    OLED_ShowDecimal(X, Y, integer, fraction, Number < 0, IntLength, FraLength, FontSize);
}

/**
  * @brief  OLED初始化
  * @param  无
  * @retval 无
  */
void OLED_Init(void)
{
	OLED_SPI_Init();
	Delay_ms(10);
	GPIO_SetBits(GPIOA, OLED_RST);
	Delay_ms(10);

	OLED_WriteCommand(0xAE);	//关闭显示
	
	OLED_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
	OLED_WriteCommand(0x80);
	
	OLED_WriteCommand(0xA8);	//设置多路复用率
	OLED_WriteCommand(0x1F);	//32 行
	
	OLED_WriteCommand(0xD3);	//设置显示偏移
	OLED_WriteCommand(0x00);
	
	OLED_WriteCommand(0x40);	//设置显示开始行
	
	OLED_WriteCommand(0xA0);	//设置左右方向，0xA1正常 0xA0左右反置
	
	OLED_WriteCommand(0xC0);	//设置上下方向，0xC8正常 0xC0上下反置

	OLED_WriteCommand(0xDA);	//设置COM引脚硬件配置
	OLED_WriteCommand(0x00);
	
	OLED_WriteCommand(0x81);	//设置对比度控制
	OLED_WriteCommand(0xFF);

	OLED_WriteCommand(0xD9);	//设置预充电周期
	OLED_WriteCommand(0x1F);

	OLED_WriteCommand(0xDB);	//设置VCOMH取消选择级别
	OLED_WriteCommand(0x40);

	OLED_WriteCommand(0xA4);	//设置整个显示打开/关闭

	OLED_WriteCommand(0xA6);	//设置正常/倒转显示

	OLED_WriteCommand(0x8D);	//设置充电泵
	OLED_WriteCommand(0x14);

	OLED_Clear();
	OLED_Update();
	OLED_WriteCommand(0xAF);	//开启显示
}
