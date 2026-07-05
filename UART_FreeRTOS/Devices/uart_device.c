#include "stm32f4xx_hal.h"
#include "usart.h"
#include "uart_device.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "queue.h"
#include <string.h>

#define UART_RX_QUEUE_LEN 100

static struct UART_Device *g_cur_uart1_dev=NULL;
// 前置声明
static int stm32_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop);
static int stm32_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms);
static int stm32_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms);

static int stm32_bear_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop);
static int stm32_bear_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms);
static int stm32_bear_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms);

static int stm32_dma_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop);
static int stm32_dma_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms);
static int stm32_dma_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms);

// 内部结构体，不透明
struct UART_Device {
    char *name;
    int (*Init)(struct UART_Device *pDev, int baud, int datas, char parity, int stop);
    int (*Send)(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms);
    int (*Recv)(struct UART_Device *pDev, uint8_t *data, int timeout_ms);
    void *priv_data;
	int r;//记录DMA读到哪里了
};

typedef struct {
    UART_HandleTypeDef *handle;
    SemaphoreHandle_t xTxSem;
    QueueHandle_t xRxQueue;
    uint8_t rxdata[100];
} UART_Data;

// ======================= 绑定串口句柄 =======================
static UART_Data g_stm32_uart1_data = {
    .handle = &huart1, 
};

static struct UART_Device g_stm32_uart1 = {
    .name = "stm32_uart1",
    .Init = stm32_uart_init,
    .Send = stm32_uart_send,
    .Recv = stm32_uart_recv,
    .priv_data = &g_stm32_uart1_data,
};
static struct UART_Device g_stm32_bear_uart1 = {
    .name = "stm32_bear_uart1",
    .Init = stm32_bear_uart_init,
    .Send = stm32_bear_uart_send,
    .Recv = stm32_bear_uart_recv,
    .priv_data = &g_stm32_uart1_data,
};
static struct UART_Device g_stm32_dma_uart1 = {
    "stm32_dma_uart1",
    stm32_dma_uart_init,
    stm32_dma_uart_send,
    stm32_dma_uart_recv,
    &g_stm32_uart1_data,
};
static struct UART_Device *g_uart_devs[] = {&g_stm32_uart1,&g_stm32_bear_uart1,&g_stm32_dma_uart1};

// ======================= 对外API =======================
UART_Device *UART_GetDevice(const char *name)
{
    for (int i = 0; i < sizeof(g_uart_devs)/sizeof(g_uart_devs[0]); i++) {
        if (strcmp(name, g_uart_devs[i]->name) == 0)
            return (UART_Device*)g_uart_devs[i];
    }
    return NULL;
}

int UART_Init(UART_Device *pDev, int baud, int datas, char parity, int stop)
{
	if (pDev == NULL) return -1;  // 空指针判断
    return pDev->Init(pDev, baud, datas, parity, stop);
}

int UART_Send(UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    return pDev->Send(pDev, datas, len, timeout_ms);
}

int UART_Recv(UART_Device *pDev, uint8_t *data, int timeout_ms)
{
    return pDev->Recv(pDev, data, timeout_ms);
}

// ======================= 底层实现 =======================

// ======================= 中断 =======================
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	UART_Data *data;
    if (huart == &huart1) {
        data = g_cur_uart1_dev->priv_data;
        xSemaphoreGiveFromISR(data->xTxSem, NULL);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	UART_Data *data;
    int len = huart->RxXferSize - huart->RxXferCount;
	
    if (huart == &huart1) {
        data = g_cur_uart1_dev->priv_data;
        /* 写队列 */
        for (int i = 0; i < len; i++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdata[i], NULL);
        }
        /* 再次启动数据的接收 */
        if (g_cur_uart1_dev == &g_stm32_uart1)
		{
            HAL_UART_Receive_IT(data->handle, data->rxdata, huart->RxXferSize);
		}
        else
		{//因为使用 HAL_UARTEx_ReceiveToIdle_DMA 后不会再触发 HAL_UART_RxCpltCallback
			//HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdata, huart->RxXferSize);
		}
            
    } 
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    UART_Data *data;
    int len = Size;
	int r; 
    
    if (huart == &huart1)
    {
        data = g_cur_uart1_dev->priv_data;
        
        /* 写队列 */
        for (r = g_cur_uart1_dev->r; r < len; r++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdata[r], NULL);
        }
        g_cur_uart1_dev->r = r;
        
        if (huart->RxEventType == HAL_UART_RXEVENT_TC)
            g_cur_uart1_dev->r = 0;

        //对于 circular dma, 无需我们手工启动DMA        
//        if (huart->RxEventType == HAL_UART_RXEVENT_IDLE || huart->RxEventType == HAL_UART_RXEVENT_TC)
//        {
//            /* 再次启动数据的接收 */
//            HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdata, huart->RxXferSize);
//            g_cur_uart1_dev->r = 0;
//        }
    }
	
}

// ======================= FreeRTOS 中断方式实现 =======================
static int stm32_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop)
{
    UART_Data *data = (UART_Data*)pDev->priv_data;
	g_cur_uart1_dev = pDev;
    data->xTxSem = xSemaphoreCreateBinary();//作用：让我知道发送是否完成
    data->xRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, 1);
	xSemaphoreGive(data->xTxSem);//让第一次可以发送
    /* 启动第1次数据的接收 */
    HAL_UART_Receive_IT(data->handle, (uint8_t*)&data->rxdata, 1);

    return 0;
}

static int stm32_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    UART_Data *data = (UART_Data*)pDev->priv_data;
    if (xSemaphoreTake(data->xTxSem, pdMS_TO_TICKS(timeout_ms)) != pdPASS)
        return -1;

    if (HAL_UART_Transmit_IT(data->handle, datas, len) != HAL_OK) {
        xSemaphoreGive(data->xTxSem);
        return -1;
    }
    return 0;
}

static int stm32_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms)
{
    UART_Data *uart_data = (UART_Data*)pDev->priv_data;
     /* 读取队列得到数据, 问题:谁写队列?中断:写队列 */
    if (pdPASS == xQueueReceive(uart_data->xRxQueue, data,pdMS_TO_TICKS(timeout_ms)))
        return 0;
    else
        return -1;
}

// ======================= 裸机查询方式= ================================

static int stm32_bear_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop)
{    
    g_cur_uart1_dev = pDev;
	return 0;
}

static int stm32_bear_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    UART_Data *priv = (UART_Data*)pDev->priv_data;
    if (HAL_UART_Transmit(priv->handle, datas, len, timeout_ms) == HAL_OK) {
        return 0;
    } else {
        return -1;
    }
}

static int stm32_bear_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms)
{
    UART_Data *priv = (UART_Data*)pDev->priv_data;
    if (HAL_UART_Receive(priv->handle, data, 1, timeout_ms) == HAL_OK) {
        return 0;
    } else {
        return -1;
    }
}

//======================= DMA+FreeRTOS(队列,信号量)=======================
static int stm32_dma_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop)
{
    UART_Data *data = pDev->priv_data;

    g_cur_uart1_dev = pDev;

    data->xTxSem = xSemaphoreCreateBinary();
    data->xRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, 1);

    /* 启动第1次数据的接收 */
    //HAL_UART_Receive_DMA(data->handle, &data->rxdatas, 100);
    HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdata, 10);
    
    return 0;
}
static int stm32_dma_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    UART_Data *data = pDev->priv_data;
    
    /* 仅仅是触发中断而已 */
    HAL_UART_Transmit_DMA(data->handle, datas, len);

    /* 等待发送完毕:等待信号量 */
    if (pdTRUE == xSemaphoreTake(data->xTxSem, timeout_ms))
        return 0;
    else
        return -1;
}

static int stm32_dma_uart_recv(struct UART_Device *pDev, uint8_t *data, int timeout_ms)
{
    UART_Data *uart_data = pDev->priv_data;
    
    /* 读取队列得到数据, 问题:谁写队列?中断:写队列 */
    if (pdPASS == xQueueReceive(uart_data->xRxQueue, data,timeout_ms))
        return 0;
    else
        return -1;
}
