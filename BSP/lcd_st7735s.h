/**
 * @file    lcd_st7735s.h
 * @brief   ST7735S 1.8寸 TFT LCD 驱动头文件（MSPM0G3507 天猛星开发板）
 *
 * 【ST7735S 简介】
 *   ST7735S 是 Sitronix 公司生产的 1.8 寸 TFT LCD 驱动芯片，广泛用于嵌入式系统。
 *   支持 4线SPI 和 8/16位并行接口，本项目使用 **4线SPI** 模式（仅需 SCL/MOSI/DC/CS）。
 *
 * 【天猛星板 LCD 引脚映射】
 *   信号名   MCU引脚    IOMUX索引  功能说明
 *   ------   -------   ----------  --------------------
 *   SCL      PB9       PINCM26     SPI1 时钟线 (SCK)
 *   SDA      PB8       PINCM25     SPI1 数据线 MOSI (PICO)
 *   RES      PB10      PINCM27     LCD 硬件复位（低有效）
 *   DC       PB11      PINCM28     数据/命令选择（高=数据, 低=命令）
 *   CS       PB14      PINCM31     片选信号（低有效）
 *   BLK      PB26      PINCM57     背光控制（高=亮, 低=灭）
 *
 * 【通信协议】
 *   接口: SPI1, Motorola 3线模式, CPOL=0 CPHA=0, MSB先发, 8bit数据
 *   速率: BUSCLK/4 = 32MHz/4 = 8MHz
 *
 * 【色彩格式】
 *   RGB565 (16位色): RRRRR GGGGGG BBBBB (5+6+5位)
 *   共 65536 种颜色，每个像素占 2 字节
 */

#ifndef LCD_ST7735S_H
#define LCD_ST7735S_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* ============================================================================
 *  LCD 物理分辨率
 * ============================================================================
 * LCD_WIDTH   = 128 → X轴像素数，对应 ST7735S 的列地址 (Column)
 * LCD_HEIGHT  = 160 → Y轴像素数，对应 ST7735S 的行地址 (Row)
 * 总像素数: 128 × 160 = 20480 像素
 */
#define LCD_WIDTH   128
#define LCD_HEIGHT  160

/* ============================================================================
 *  LCD 控制引脚宏定义
 * ============================================================================
 * 每个控制引脚需要三个要素：
 *   1. GPIO 端口基地址 (PORT)   —— 用于 DL_GPIO_setPins/clearPins 操作
 *   2. GPIO 引脚位掩码 (PIN)     —— 指定端口内的具体位
 *   3. IOMUX 索引 (IOMUX)        —— 用于 DL_GPIO_initDigitalOutput 初始化
 */

/* RES - PB10 (硬件复位, 低电平有效)
 * 上电后需给一个低脉冲（>10μs），然后等待 >120ms 让内部电路稳定 */
#define LCD_RES_PORT            GPIOB
#define LCD_RES_PIN             DL_GPIO_PIN_10
#define LCD_RES_IOMUX           IOMUX_PINCM27

/* DC - PB11 (Data/Command 选择)
 * DC=0 → 接下来传输的是命令字节
 * DC=1 → 接下来传输的是数据字节（像素数据或寄存器参数） */
#define LCD_DC_PORT             GPIOB
#define LCD_DC_PIN              DL_GPIO_PIN_11
#define LCD_DC_IOMUX            IOMUX_PINCM28

/* CS - PB14 (Chip Select, 低有效)
 * 每次 SPI 传输前拉低 CS 以选中 LCD，传输完成后拉高释放总线 */
#define LCD_CS_PORT             GPIOB
#define LCD_CS_PIN              DL_GPIO_PIN_14
#define LCD_CS_IOMUX            IOMUX_PINCM31

/* BLK - PB26 (背光控制)
 * 高电平 = 背光点亮，低电平 = 背光熄灭
 * 本项目中初始化即点亮，始终开启 */
#define LCD_BLK_PORT            GPIOB
#define LCD_BLK_PIN             DL_GPIO_PIN_26
#define LCD_BLK_IOMUX           IOMUX_PINCM57

/* ---- SPI1 外设引脚定义 ---- */
/* SDA/MOSI - PB8  功能: IOMUX_PINCM25_PF_SPI1_PICO (SPI1 控制器输出/外设输入) */
#define LCD_SPI_MOSI_IOMUX      IOMUX_PINCM25
#define LCD_SPI_MOSI_FUNC       IOMUX_PINCM25_PF_SPI1_PICO

/* SCL/SCK  - PB9  功能: IOMUX_PINCM26_PF_SPI1_SCLK (SPI1 时钟线) */
#define LCD_SPI_SCK_IOMUX       IOMUX_PINCM26
#define LCD_SPI_SCK_FUNC        IOMUX_PINCM26_PF_SPI1_SCLK

/* 本项目 LCD 使用的 SPI 外设实例 (SPI1) */
#define LCD_SPI_INST            SPI1

/* ============================================================================
 *  GPIO 控制宏函数（简化代码可读性）
 * ============================================================================
 * DL_GPIO_setPins(port, pin)   → 对应引脚输出高电平
 * DL_GPIO_clearPins(port, pin) → 对应引脚输出低电平
 */

/* RES 复位控制 */
#define LCD_RES_HIGH()          DL_GPIO_setPins(LCD_RES_PORT, LCD_RES_PIN)
#define LCD_RES_LOW()           DL_GPIO_clearPins(LCD_RES_PORT, LCD_RES_PIN)

/* DC 数据/命令选择控制 */
#define LCD_DC_HIGH()           DL_GPIO_setPins(LCD_DC_PORT, LCD_DC_PIN)
#define LCD_DC_LOW()            DL_GPIO_clearPins(LCD_DC_PORT, LCD_DC_PIN)

/* CS 片选控制 */
#define LCD_CS_HIGH()           DL_GPIO_setPins(LCD_CS_PORT, LCD_CS_PIN)
#define LCD_CS_LOW()            DL_GPIO_clearPins(LCD_CS_PORT, LCD_CS_PIN)

/* BLK 背光控制 */
#define LCD_BLK_ON()            DL_GPIO_setPins(LCD_BLK_PORT, LCD_BLK_PIN)
#define LCD_BLK_OFF()           DL_GPIO_clearPins(LCD_BLK_PORT, LCD_BLK_PIN)

/* ============================================================================
 *  ST7735S 命令定义表
 * ============================================================================
 * 以下为 ST7735S 数据手册中定义的关键寄存器命令码。
 * 使用方式: LCD_WriteCommand(ST7735S_XXX); → 发送命令码
 *          LCD_WriteData(value);           → 发送参数（可能有多个字节）
 *
 * 命令分类:
 *   0x00-0x0F: 基础控制（NOP, SWRESET, 读ID, 读状态）
 *   0x10-0x1F: 电源模式（SLPIN睡眠, SLPOUT唤醒, PTLON局部, NORON正常）
 *   0x20-0x2F: 显示控制（INVOFF/ON反转, DISPOFF/ON开关, CASET/RASET/RAMWR窗口）
 *   0x30-0x3F: 局部显示和色彩（PTLAR, COLMOD色彩模式, MADCTL内存访问控制）
 *   0xB0-0xBF: 帧率和时序（FRMCTR1/2/3, INVCTR反转控制, DISSET5）
 *   0xC0-0xCF: 电源配置（PWCTR1~5, VMCTR1）
 *   0xE0-0xEF: Gamma 校正（GMCTRP1正极性, GMCTRN1负极性）
 *   0xDA-0xDD: 读设备 ID（RDID1~4）
 *   0xFC:      额外的电源控制（PWCTR6）
 */
#define ST7735S_NOP             0x00  /* 空操作 */
#define ST7735S_SWRESET         0x01  /* 软件复位（触发后需等待 >150ms） */
#define ST7735S_RDDID           0x04  /* 读显示 ID */
#define ST7735S_RDDST           0x09  /* 读显示状态 */
#define ST7735S_SLPIN           0x10  /* 进入睡眠模式（低功耗，显示关闭） */
#define ST7735S_SLPOUT          0x11  /* 退出睡眠模式（需等待 >120ms） */
#define ST7735S_PTLON           0x12  /* 局部显示模式开启 */
#define ST7735S_NORON           0x13  /* 正常显示模式（全屏） */
#define ST7735S_INVOFF          0x20  /* 关闭显示反转（正常色彩） */
#define ST7735S_INVON           0x21  /* 开启显示反转（反色显示） */
#define ST7735S_DISPOFF         0x28  /* 关闭显示输出（画面消隐但数据保留） */
#define ST7735S_DISPON          0x29  /* 开启显示输出 */
#define ST7735S_CASET           0x2A  /* 设置列地址范围（Column Address Set, X轴） */
#define ST7735S_RASET           0x2B  /* 设置行地址范围（Row Address Set, Y轴） */
#define ST7735S_RAMWR           0x2C  /* 内存写入（紧跟像素数据, 自增地址） */
#define ST7735S_RAMRD           0x2E  /* 内存读取 */
#define ST7735S_PTLAR           0x30  /* 局部显示区域设置 */
#define ST7735S_COLMOD          0x3A  /* 色彩模式设置（0x05=16bit RGB565） */
#define ST7735S_MADCTL          0x36  /* 内存数据访问控制（旋转/镜像/色彩顺序） */
#define ST7735S_FRMCTR1         0xB1  /* 帧率控制1（正常模式） */
#define ST7735S_FRMCTR2         0xB2  /* 帧率控制2（空闲模式） */
#define ST7735S_FRMCTR3         0xB3  /* 帧率控制3（局部模式） */
#define ST7735S_INVCTR          0xB4  /* 显示反转控制 */
#define ST7735S_DISSET5         0xB6  /* 显示设置5 */
#define ST7735S_PWCTR1          0xC0  /* 电源控制1 (AVDD, AVCL, AVDD voltage) */
#define ST7735S_PWCTR2          0xC1  /* 电源控制2 (VGH, VGL voltage) */
#define ST7735S_PWCTR3          0xC2  /* 电源控制3 (Normal mode op-amp current) */
#define ST7735S_PWCTR4          0xC3  /* 电源控制4 (Idle mode op-amp current) */
#define ST7735S_PWCTR5          0xC4  /* 电源控制5 (Partial mode op-amp current) */
#define ST7735S_VMCTR1          0xC5  /* VCOMH 电压控制 */
#define ST7735S_RDID1           0xDA  /* 读 ID1（制造商 ID） */
#define ST7735S_RDID2           0xDB  /* 读 ID2（驱动版本） */
#define ST7735S_RDID3           0xDC  /* 读 ID3（模块版本） */
#define ST7735S_RDID4           0xDD  /* 读 ID4（驱动 IC ID） */
#define ST7735S_PWCTR6          0xFC  /* 电源控制6 (partial+idle op-amp current) */
#define ST7735S_GMCTRP1         0xE0  /* Gamma 校正（正极性电压曲线, 共16字节） */
#define ST7735S_GMCTRN1         0xE1  /* Gamma 校正（负极性电压曲线, 共16字节） */

/* ============================================================================
 *  MADCTL 寄存器位定义 (Memory Data Access Control - 0x36)
 * ============================================================================
 * 该寄存器控制 GRAM 到显示面板的映射方式，可实现旋转和镜像：
 *
 *   MY (Bit7) = 1 → 行地址递增方向反转 (Y轴镜像)
 *   MX (Bit6) = 1 → 列地址递增方向反转 (X轴镜像)
 *   MV (Bit5) = 1 → 行列交换 (用于横屏/竖屏切换)
 *   ML (Bit4) = 1 → 行地址刷新方向反转
 *   RGB/BGR (Bit3) = 1 → BGR顺序, = 0 → RGB顺序
 *   MH (Bit2) = 1 → 列地址刷新方向反转
 *
 * 常用组合：
 *   0x00 → 竖屏模式，RGB顺序
 *   0xC0 → 竖屏模式，180°旋转
 *   0xA0 → 横屏模式，RGB顺序
 *   0x60 → 横屏模式，180°旋转
 */
#define ST7735S_MADCTL_MY       0x80  /* 行地址递增方向反转 */
#define ST7735S_MADCTL_MX       0x40  /* 列地址递增方向反转 */
#define ST7735S_MADCTL_MV       0x20  /* 行列交换 */
#define ST7735S_MADCTL_ML       0x10  /* 行地址刷新反转 */
#define ST7735S_MADCTL_RGB      0x00  /* RGB 色彩顺序 */
#define ST7735S_MADCTL_BGR      0x08  /* BGR 色彩顺序 */
#define ST7735S_MADCTL_MH       0x04  /* 列地址刷新反转 */

/* ============================================================================
 *  RGB565 颜色宏定义
 * ============================================================================
 * RGB565 编码格式: RRRRR GGGGGG BBBBB
 *   红色分量: 5 bits (bit 11-15), 范围 0~31
 *   绿色分量: 6 bits (bit 5-10),  范围 0~63
 *   蓝色分量: 5 bits (bit 0-4),   范围 0~31
 * 总共 16 位 = 2 字节，存储为 uint16_t
 *
 * 举例：
 *   0xF800 = 11111 000000 00000 → 纯红色（R=31, G=0, B=0）
 *   0x07E0 = 00000 111111 00000 → 纯绿色（R=0, G=63, B=0）
 *   0x001F = 00000 000000 11111 → 纯蓝色（R=0, G=0, B=31）
 *   0xFFFF = 11111 111111 11111 → 纯白色
 */
#define LCD_COLOR_BLACK         0x0000  /* 黑色 (R=0,  G=0,  B=0)  */
#define LCD_COLOR_WHITE         0xFFFF  /* 白色 (R=31, G=63, B=31) */
#define LCD_COLOR_RED           0xF800  /* 红色 (R=31, G=0,  B=0)  */
#define LCD_COLOR_GREEN         0x07E0  /* 绿色 (R=0,  G=63, B=0)  */
#define LCD_COLOR_BLUE          0x001F  /* 蓝色 (R=0,  G=0,  B=31) */
#define LCD_COLOR_YELLOW        0xFFE0  /* 黄色 (R=31, G=63, B=0)  = 红+绿 */
#define LCD_COLOR_CYAN          0x07FF  /* 青色 (R=0,  G=63, B=31) = 绿+蓝 */
#define LCD_COLOR_MAGENTA       0xF81F  /* 品红 (R=31, G=0,  B=31) = 红+蓝 */
#define LCD_COLOR_GRAY          0x8430  /* 灰色 (R=16, G=32, B=16) = 50%亮度 */

/* ============================================================================
 *  LCD 驱动 API 函数声明
 * ============================================================================
 * 注意：以下函数为公共 API，可供外部模块调用。
 * LCD_GPIO_Init() 和 LCD_SPI_Init() 由 LCD_Init() 内部调用，一般不需外部单独调用。
 */

/**
 * @brief  初始化 LCD 控制 GPIO 引脚
 * @note   配置 PB8(SPI_MOSI), PB9(SPI_SCK) 为 SPI1 外设功能
 *         配置 PB10(RES), PB11(DC), PB14(CS), PB26(BLK) 为数字输出
 *         默认状态: CS=HIGH(未选中), RES=HIGH(不复位), BLK=ON(背光亮)
 */
void LCD_GPIO_Init(void);

/**
 * @brief  初始化 SPI1 外设（LCD 通信接口）
 * @note   配置: Motorola 3线模式0, 8bit, MSB先发, 8MHz时钟
 *         SPI1 时钟 = BUSCLK/4 = 32MHz/4 = 8MHz
 */
void LCD_SPI_Init(void);

/**
 * @brief  ST7735S 完整初始化序列
 * @note   调用顺序: LCD_GPIO_Init → 硬件复位 → LCD_SPI_Init → 命令序列 → 清屏
 *         必须在上电后且 SPI 初始化完成后调用一次
 *         整个初始化过程约需 500ms（含多处等待延时）
 */
void LCD_Init(void);

/**
 * @brief  全屏填充单一颜色
 * @param  color  16位 RGB565 颜色值
 * @note   会清除整个 128×160 像素区域
 */
void LCD_Clear(uint16_t color);

/**
 * @brief  在指定坐标绘制一个像素点
 * @param  x     X 坐标 (0 ~ LCD_WIDTH-1)
 * @param  y     Y 坐标 (0 ~ LCD_HEIGHT-1)
 * @param  color 16位 RGB565 颜色值
 * @note   超出屏幕范围的坐标会被自动忽略
 */
void LCD_DrawPixel(uint16_t x, uint16_t y, uint16_t color);

/**
 * @brief  填充矩形区域
 * @param  x     矩形左上角 X 坐标
 * @param  y     矩形左上角 Y 坐标
 * @param  w     矩形宽度（像素）
 * @param  h     矩形高度（像素）
 * @param  color 16位 RGB565 颜色值
 * @note   如果矩形超出屏幕范围，函数会直接返回不绘制
 */
void LCD_Fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);

/**
 * @brief  在指定位置显示一个 ASCII 字符（8×16 像素）
 * @param  x       字符左上角 X 坐标
 * @param  y       字符左上角 Y 坐标
 * @param  ch      ASCII 字符（仅支持 0x20~0x7E 可打印字符）
 * @param  color   字符前景色（RGB565）
 * @param  bgcolor 字符背景色（RGB565）
 * @note   每个字符占用 8×16 像素区域
 *         不可打印字符会自动替换为空格
 */
void LCD_ShowChar(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bgcolor);

/**
 * @brief  显示字符串（支持自动换行）
 * @param  x       字符串起始 X 坐标
 * @param  y       字符串起始 Y 坐标
 * @param  str     待显示的字符串（以 '\0' 结尾）
 * @param  color   前景色
 * @param  bgcolor 背景色
 * @note   支持 '\n' 换行符
 *         超过屏幕宽度会自动换到下一行（行高 16 像素）
 *         超出屏幕高度自动截断
 */
void LCD_ShowString(uint16_t x, uint16_t y, const char *str,
                    uint16_t color, uint16_t bgcolor);

/**
 * @brief  设置 LCD 显示旋转方向（功能未实现，预留接口）
 * @param  rotation  旋转角度: 0=0°, 1=90°, 2=180°, 3=270°
 * @note   当前为空函数，如需旋转请修改 MADCTL 寄存器配置
 */
void LCD_SetRotation(uint8_t rotation);

#endif /* LCD_ST7735S_H */
