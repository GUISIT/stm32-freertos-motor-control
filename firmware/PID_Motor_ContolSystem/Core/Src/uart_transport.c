#include "uart_transport.h"

#include "usart.h"

#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "semphr.h"

/* USART2字节收发适配；DMA/RTOS接口已实现，尚待接入两个任务并上板验证。 */

static uint8_t rx_dma_buffer[UART_TRANSPORT_RX_DMA_SIZE];

static StreamBufferHandle_t rx_stream = NULL;
static SemaphoreHandle_t tx_done = NULL;

static uint16_t rx_previous = 0;

static volatile bool rx_overflow = false;
static volatile uint32_t rx_overflow_count = 0;

bool uart_transport_start(void)
{
    /* 对象存在时保留当前通道，不重复创建或复位。 */
    if (rx_stream != NULL || tx_done != NULL)
    {
        return false;
    }
    rx_stream = xStreamBufferCreate(UART_TRANSPORT_RX_STREAM_SIZE, 1);
    if (rx_stream == NULL)
    {
        return false;
    }
    tx_done = xSemaphoreCreateBinary();
    if (tx_done == NULL)
    {
        vStreamBufferDelete(rx_stream);
        rx_stream = NULL;
        return false;
    }
    rx_previous = 0;
    rx_overflow = false;
    rx_overflow_count = 0;
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buffer, UART_TRANSPORT_RX_DMA_SIZE);
    if (status != HAL_OK)
    {
        /* 先停止接收，确认回调不再使用对象后才释放。 */
        if (HAL_UART_AbortReceive(&huart2) != HAL_OK)
        {
            Error_Handler();
            return false;
        }
        vSemaphoreDelete(tx_done);
        tx_done = NULL;
        vStreamBufferDelete(rx_stream);
        rx_stream = NULL;
        return false;
    }
    /* 成功后保留DMA和对象，供后续回调与任务使用。 */
    return true;
}

size_t uart_transport_read(uint8_t *data, size_t capacity)
{
    if (data == NULL || capacity == 0)
    {
        return 0;
    }
    /* 未初始化或接收已溢出时，停止向协议层交付字节。 */
    if (rx_stream == NULL || rx_overflow)
    {
        return 0;
    }
    size_t count = xStreamBufferReceive(rx_stream, data, capacity, 0);
    return count;
}

bool uart_transport_send(const uint8_t *data, size_t length)
{
    if (data == NULL || length == 0 || length > UINT16_MAX)
    {
        return false;
    }
    /* 先清旧通知，再启动DMA；超时确认中止后才归还调用者缓存。 */
    if (tx_done == NULL)
    {
        return false;
    }
    xSemaphoreTake(tx_done, 0);
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart2, data, (uint16_t)length);
    if (status != HAL_OK)
    {
        return false;
    }
    BaseType_t completed = xSemaphoreTake(tx_done, pdMS_TO_TICKS(UART_TRANSPORT_TX_TIMEOUT_MS));
    if (completed != pdTRUE)
    {
        HAL_StatusTypeDef abort_status = HAL_UART_AbortTransmit(&huart2);
        if (abort_status != HAL_OK)
        {
            Error_Handler();
        }
        return false;
    }
    return true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == NULL || huart->Instance != USART2 || Size == 0 || Size > UART_TRANSPORT_RX_DMA_SIZE)
    {
        return;
    }
    /* Size为DMA写入边界；重复位置不交付，溢出后等待复位恢复。 */
    if (rx_stream == NULL || rx_overflow || Size == rx_previous)
    {
        return;
    }
    BaseType_t woken = pdFALSE;
    if (Size > rx_previous)
    {
        size_t requested = Size - rx_previous;
        size_t copied = xStreamBufferSendFromISR(rx_stream, rx_dma_buffer + rx_previous, requested, &woken);
        if (copied != requested)
        {
            rx_overflow = true;
            rx_overflow_count++;
        }
    }
    else
    {
        uint16_t tail_length = UART_TRANSPORT_RX_DMA_SIZE - rx_previous;
        if (tail_length > 0)
        {
            size_t copied1 = xStreamBufferSendFromISR(rx_stream, rx_dma_buffer + rx_previous, tail_length, &woken);
            if (copied1 != tail_length)
            {
                rx_overflow = true;
                rx_overflow_count++;
            }
        }
        /* 尾部长度为零时仍要搬头部；尾部溢出时则停止。 */
        if (!rx_overflow)
        {
            size_t copied2 = xStreamBufferSendFromISR(rx_stream, rx_dma_buffer, Size, &woken);
            if (copied2 != Size)
            {
                rx_overflow = true;
                rx_overflow_count++;
            }
        }
    }
    if (!rx_overflow)
    {
        rx_previous = Size;
    }
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance != USART2)
    {
        return;
    }
    /* 完成通知只释放信号量，任务调度由内核在中断退出后处理。 */
    if (tx_done == NULL)
    {
        return;
    }
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(tx_done, &woken);
    portYIELD_FROM_ISR(woken);
}
