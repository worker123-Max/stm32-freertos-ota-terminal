/*  Copyright (s) 2019 深圳百问网科技有限公司
 *  All rights reserved
 * 
 * 文件名称：driver_spiflash_w25q64.c
 * 摘要：
 *  
 * 修改历史     版本号        Author       修改内容
 *--------------------------------------------------
 * 2023.08.04      v01         百问科技      创建文件
 *--------------------------------------------------
*/

#include "driver_spiflash_w25q64.h"
#include "stm32f1xx_hal.h"

extern SPI_HandleTypeDef hspi1;
static SPI_HandleTypeDef *g_HSPI_Flash = &hspi1;

/* v26：片选从 PB9 改成 PB1。
 *
 * 为什么原来写 PB9：这份驱动是百问网开发板配套的，他们板子上焊了一颗
 * W25Q64，CS 走 PB9。我们用的是 C8T6 最小系统板，板上没有这颗芯片，
 * PB9 在这儿是空的，接的是外挂的 W25Q64 模块，片选接 PB1。
 *
 *   CS        -> PB1   （普通 GPIO，软件拉低选中）
 *   SPI1_SCK  -> PA5   （硬件定死）
 *   SPI1_MISO -> PA6   （硬件定死，模块的 DO/SO 接这里）
 *   SPI1_MOSI -> PA7   （硬件定死，模块的 DI/SI 接这里）
 */

#define W25Q64_CS_GPIO_GROUP GPIOB
#define W25Q64_CS_GPIO_PIN   GPIO_PIN_1
#define W25Q64_TIMEOUT       500

/**********************************************************************
 * 函数名称： W25Q64_Select
 * 功能描述： 选中W25Q64
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void W25Q64_Select(void)
{
    HAL_GPIO_WritePin(W25Q64_CS_GPIO_GROUP, W25Q64_CS_GPIO_PIN, GPIO_PIN_RESET);
}

/**********************************************************************
 * 函数名称： W25Q64_Deselect
 * 功能描述： 不选中W25Q64
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void W25Q64_Deselect(void)
{
    HAL_GPIO_WritePin(W25Q64_CS_GPIO_GROUP, W25Q64_CS_GPIO_PIN, GPIO_PIN_SET);
}

/**********************************************************************
 * 函数名称： W25Q64_TxRx
 * 功能描述： 使用SPI发送/接收数据(注意这个函数没有设置片选信号)
 * 输入参数： pTxData - 要发送的数据
 *            Size    - 数据长度
 *            Timeout - 超时时间(单位ms)
 * 输出参数： pRxData - 接收缓冲区
 * 返 回 值： 0 - 成功, (-1)-失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int  W25Q64_TxRx(uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    if (HAL_OK == HAL_SPI_TransmitReceive(g_HSPI_Flash, pTxData, pRxData, Size, Timeout))
        return 0;
    else
        return -1;
}

/**********************************************************************
 * 函数名称： W25Q64_Tx
 * 功能描述： 使用SPI发送数据(注意这个函数没有设置片选信号)
 * 输入参数： pTxData - 要发送的数据
 *            Size    - 数据长度
 *            Timeout - 超时时间(单位ms)
 * 输出参数： 无
 * 返 回 值： 0 - 成功, (-1)-失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int  W25Q64_Tx(uint8_t *pTxData, uint16_t Size, uint32_t Timeout)
{
    if (HAL_OK == HAL_SPI_Transmit(g_HSPI_Flash, pTxData, Size, Timeout))
        return 0;
    else
        return -1;
}

/**********************************************************************
 * 函数名称： W25Q64_Rx
 * 功能描述： 使用SPI读取数据(注意这个函数没有设置片选信号)
 * 输入参数： Size    - 数据长度
 *            Timeout - 超时时间(单位ms)
 * 输出参数： pRxData - 接收缓冲区
 * 返 回 值： 0 - 成功, (-1)-失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int  W25Q64_Rx(uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    if (HAL_OK == HAL_SPI_Receive(g_HSPI_Flash, pRxData, Size, Timeout))
        return 0;
    else
        return -1;
}


/**********************************************************************
 * 函数名称： W25Q64_WaitReady
 * 功能描述： 等待W25Q64就绪
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 0 - 成功, (-1)-失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int W25Q64_WaitReady(void)
{
    unsigned char tx_buf[2];
    unsigned char rx_buf[2];
    int timeout = W25Q64_TIMEOUT;

    tx_buf[0] = 0x05; /* 读状态 */
    tx_buf[1] = 0xff;
	
	while (timeout--)
	{
		rx_buf[0] = rx_buf[1] = 0;
        W25Q64_Select();
		W25Q64_TxRx(tx_buf, rx_buf, 2, W25Q64_TIMEOUT);
        W25Q64_Deselect();
		if ((rx_buf[1] & 1) == 0)
			return 0;
        HAL_Delay(1);          /* 原来用 driver_timer 的 mdelay，等价于 HAL_Delay */
	}

    if (!timeout)
    {
    	return -1;
    }
	return 0;
}

/**********************************************************************
 * 函数名称： W25Q64_WriteEnable
 * 功能描述： 写使能
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 0 - 成功, (-1)-失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int W25Q64_WriteEnable(void)
{
    unsigned char tmpbuf[1];
    int err;
    
    tmpbuf[0] = 0x06; /* 写使能 */
    W25Q64_Select();
    err = W25Q64_Tx(tmpbuf, 1, W25Q64_TIMEOUT);
    W25Q64_Deselect();

    return err;
}


/**********************************************************************
 * 函数名称： W25Q64_Init
 * 功能描述： W25Q64的初始化函数
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/04	     V1.0	  韦东山	      创建
 ***********************************************************************/
void W25Q64_Init(void)
{
    /* 片选信号 PB1 在 MX_GPIO_Init 中已被配置为"推挽输出 + 初始高电平" */
    /* SPI1（PA5/PA6/PA7）在 MX_SPI1_Init 中也被配置好了 */

    uint8_t tx = 0xAB;          /* Release Power-down / Read Device ID */
    uint8_t rx = 0;

    /* ① 上电等待（v36 新增，很关键）
     *
     * W25Q64 从 VCC 上电到"能接受命令"需要 tPUW，手册给的最大值是 5ms。
     * 冷启动时 MCU 和 Flash 同时上电，MCU 复位只要几毫秒就开始跑，
     * 这时候发 0x9F 读 ID，芯片还没醒，MISO 上全是 0xFF → 读 ID 失败
     * → 整轮历史当作"没有 Flash"，一条都读不出来 → latest = 0
     * → Q 归零。这就是"断电重启后 Q 刷新"的根，不是电池的问题。
     *
     * 热复位（按复位键 / 烧录后自动运行）时 VDD 没断，Flash 早就好了，
     * 所以以前看不出问题 —— 一断电就露出来。
     */
    HAL_Delay(10);

    /* ② 释放掉电模式
     *
     * 如果上一次运行结束前芯片被 0xB9（Deep Power-down）关掉了，
     * 必须发 0xAB 唤醒，然后等 tRES1（手册 30us，这里给 1ms 富余）。
     * 本工程没主动发过 0xB9，但上电时电源跌落有可能让芯片进入该状态，
     * 多发一次 0xAB 没有任何副作用。 */
    W25Q64_Select();
    W25Q64_TxRx(&tx, &rx, 1, 50);
    W25Q64_Deselect();
    HAL_Delay(1);
}

/* 读 JEDEC ID：真正"芯片在不在"的判据。
 * 这一步取代了原来那种"先擦再写再读"的笨办法 —— 读 ID 只要几微秒，
 * 而且不会破坏任何数据，上电先读一次就能决定后面要不要用 Flash。 */
uint32_t W25Q64_ReadID(void)
{
    uint8_t tx[4] = { 0x9F, 0xFF, 0xFF, 0xFF };
    uint8_t rx[4] = { 0, 0, 0, 0 };
    uint32_t id;

    W25Q64_Select();
    if (W25Q64_TxRx(tx, rx, 4, 50) != 0) {
        W25Q64_Deselect();
        return 0xFFFFFFFF;      /* SPI 本身传输出错 */
    }
    W25Q64_Deselect();

    id = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
    return id;
}

/* 擦一个扇区。用现成的 W25Q64_Erase(offset, 4096) 包一层，
 * 让上层只要写"第几个扇区"，不用自己算地址。 */
int W25Q64_SectorErase(uint32_t sector)
{
    return W25Q64_Erase(sector * 4096UL, 4096UL);
}

/**********************************************************************
 * 函数名称： W25Q64_Read
 * 功能描述： W25Q64读函数
 * 输入参数： offset - 读哪个地址
 *            len    - 读多少字节
 * 输出参数： buf - 用来保存数据
 * 返 回 值： 非负数 - 读取了多少字节的数据, (-1) - 失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/04	     V1.0	  韦东山	      创建
 ***********************************************************************/
int W25Q64_Read(uint32_t offset, uint8_t *buf, uint32_t len)
{
    unsigned char tmpbuf[4];
    int err;
    
    /* 自己实现SPI Flash的读操作 */
    tmpbuf[0] = 0x03;
    tmpbuf[1] = (offset >> 16) & 0xff;
    tmpbuf[2] = (offset >> 8) & 0xff;
    tmpbuf[3] = (offset >> 0) & 0xff;
    
    W25Q64_Select();

    /* 发送读命令 */
    err = W25Q64_Tx(tmpbuf, 4, W25Q64_TIMEOUT);
    if (err)
    {
        W25Q64_Deselect();
        return -1;
    }

    /* 读数据 */
    err = W25Q64_Rx(buf, len, W25Q64_TIMEOUT);
    if (err)
    {
        W25Q64_Deselect();
        return -1;
    }

    W25Q64_Deselect();    
    return len;
}


/**********************************************************************
 * 函数名称： W25Q64_Write
 * 功能描述： W25Q64写函数(需要先擦除)
 * 输入参数： offset - 写哪个地址
 *            buf    - 数据buffer
 *            len    - 写多少字节
 * 输出参数： 无
 * 返 回 值： 非负数 - 写了多少字节的数据, (-1) - 失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/04	     V1.0	  韦东山	      创建
 ***********************************************************************/
int W25Q64_Write(uint32_t offset, uint8_t *buf, uint32_t len)
{
    uint8_t tmpbuf[4];
    uint32_t phy_pos = offset;
    int err;
    uint32_t cur_len;
    uint32_t remain_len;

    /* 写数据 */
    phy_pos = offset;
    remain_len = len;

    /* 可能不是从Page开头写数据(1个Page是256字节) */
    cur_len = offset & (256-1);
    cur_len = 256 - cur_len;
    if (cur_len > len)
        cur_len = len;
    
    for (; phy_pos < offset + len; )
    {
        /* 写使能 */
        err = W25Q64_WriteEnable();
        if (err)
        {
            return -1;
        }
        
        tmpbuf[0] = 0x02; /* page program */
        tmpbuf[1] = (phy_pos >> 16) & 0xff;
        tmpbuf[2] = (phy_pos >> 8) & 0xff;
        tmpbuf[3] = (phy_pos >> 0) & 0xff;

        /* 发送page program命令 */
        W25Q64_Select();
        err = W25Q64_Tx(tmpbuf, 4, W25Q64_TIMEOUT);
        if (err)
        {
            W25Q64_Deselect();
            return -1;
        }
        
        /* 发送数据 */
        err = W25Q64_Tx(buf, cur_len, W25Q64_TIMEOUT);
        if (err)
        {
            W25Q64_Deselect();
            return -1;
        }
        W25Q64_Deselect();
        
        /* 读状态 */
        err = W25Q64_WaitReady();
        if (err)
        {
            return -1;
        }

        phy_pos += cur_len;
        buf     += cur_len;
        remain_len -= cur_len;

        cur_len = (remain_len < 256) ? remain_len : 256;
    }
    return len;
}

/**********************************************************************
 * 函数名称： W25Q64_Erase
 * 功能描述： W25Q64写函数
 * 输入参数： offset - 擦除哪个地址(4096对齐)
 *            len    - 擦除多少字节(4096对齐)
 * 输出参数： 无
 * 返 回 值： 非负数 - 擦除了多少字节的数据, (-1) - 失败
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/04	     V1.0	  韦东山	      创建
 ***********************************************************************/
int W25Q64_Erase(uint32_t offset, uint32_t len)
{
    unsigned char tmpbuf[4];
    uint32_t phy_pos = offset;
    int err;

    if ((offset & (4096-1)) && (len & (4096-1)))
        return -1;

    for (int sector = 0; sector < len/4096; sector++)
    {
        /* 写使能 */
        err = W25Q64_WriteEnable();
        if (err)
        {
            return -1;
        }
        
        tmpbuf[0] = 0x20; /* 擦除 */
        tmpbuf[1] = (phy_pos >> 16) & 0xff;
        tmpbuf[2] = (phy_pos >> 8) & 0xff;
        tmpbuf[3] = (phy_pos >> 0) & 0xff;
        
        W25Q64_Select();
        W25Q64_Tx(tmpbuf, 4, W25Q64_TIMEOUT);
        if (err)
        {
            W25Q64_Deselect();
            return -1;
        }
        W25Q64_Deselect();
        
        phy_pos += 4096;

        /* 读状态 */
        err = W25Q64_WaitReady();
        if (err)
        {
            return -1;
        }
    }

    return len;
}
