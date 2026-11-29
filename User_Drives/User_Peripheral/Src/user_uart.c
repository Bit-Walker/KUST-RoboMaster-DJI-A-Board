#ifndef USER_UART_TEST
#include "../../../Core/Inc/bsp.h"
#endif
#ifdef HAL_UART_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#ifndef USER_UART_TEST
#include "../user_uart.h"
#endif
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* 私有变量 ------------------------------------------------------------------*/
static UART_DRIVES *uart_drives[UART_NUM];
static uint8_t uart_num = 0;
static uint8_t is_init_loop_event_sign = 0;

/* Circular RX stays armed across IDLE/HT/TC. Only recovery starts it again. */
static void UART_StartRx(UART_DRIVES *uart, uint8_t use_a) {
    uint8_t *buffer = use_a ? uart->rx_buffer_a : uart->rx_buffer_b;
    if (HAL_UARTEx_ReceiveToIdle_DMA(uart->huart, buffer, UART_BUFFER_SIZE) == HAL_OK) {
        uart->is_buffer_a = use_a;
        uart->rx_dma_position = 0;
        uart->rx_recovery_pending = 0;
        if (uart->huart->hdmarx->Init.Mode != DMA_CIRCULAR)
            __HAL_DMA_DISABLE_IT(uart->huart->hdmarx, DMA_IT_HT);
    } else {
        uart->rx_restart_failures++;
        uart->rx_recovery_pending = 1;
    }
}

static void UART_StoreRx(UART_DRIVES *uart, const uint8_t *data, uint16_t size) {
    if (size == 0) return;
    const uint16_t free_bytes = RING_BUFFER_SIZE - 1U - RingBuffer_GetLength(&uart->rx_ringBuffer);
    if (size > free_bytes) uart->rx_overflow_bytes += size - free_bytes;
    RingBuffer_Put(&uart->rx_ringBuffer, data, size);
    uart->receive_new_data = 1;
}

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 处理 UART 队列
* @note  处理接收和发送队列，该函数会自动注册在全局注册表
*/
static void UART_QueueHandle(void) {
    for (uint8_t uart_index = 0; uart_index < uart_num; uart_index++) {
        UART_DRIVES *uart = uart_drives[uart_index];

        if (uart->rx_recovery_pending) {
            /* Run outside the IRQ: RX-only abort cannot cancel an active TX
             * or leave its queued node permanently marked SENDING. */
            if (HAL_UART_AbortReceive(uart->huart) == HAL_OK) {
                __HAL_UART_CLEAR_OREFLAG(uart->huart);
                UART_StartRx(uart, uart->is_buffer_a);
            } else {
                uart->rx_restart_failures++;
            }
        }

        if (uart->tx_complete) {
            uart->tx_complete = 0;
            Queue_FreeNode(uart->tx_queue.popped);
            uart->tx_queue.popped = NULL;
            uart->status = UART_IDLE;
        }

        // 处理接收队列
        if (RingBuffer_GetLength(&uart->rx_ringBuffer) && uart->receive_new_data == 1) {
            for (uint8_t i = 0; i < uart->callback_num; i++) {
                uart->callbacks[i](uart);
            }
            uart->receive_new_data = 0;
        }

        // 处理发送队列
        if (!Queue_IsEmpty(&uart->tx_queue)) {
            if (uart->status == UART_IDLE) {
                const Node* temp = Queue_Pop(&uart->tx_queue);
                /* Publish ownership before enabling DMA/its error IRQ. */
                uart->status = UART_SENDING;
                if (HAL_UART_Transmit_DMA(uart->huart, (uint8_t*)temp->data, temp->len) != HAL_OK) {
                    Queue_FreeNode(uart->tx_queue.popped);
                    uart->tx_queue.popped = NULL;
                    uart->status = UART_IDLE;
                }
            }
        }
    }
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化 UART 驱动
* @param user_uart  UART 驱动结构体指针
* @param huart      UART 句柄
*/
void UART_Init(UART_DRIVES* user_uart, UART_HandleTypeDef* huart) {
    user_uart->huart = huart;
    user_uart->status = UART_IDLE;
    user_uart->tx_complete = 0;
    user_uart->is_buffer_a = 1;
    user_uart->rx_dma_position = 0;
    user_uart->rx_recovery_pending = 0;

    Queue_Init(&user_uart->tx_queue, TX_QUEUE_LEN);

    uart_drives[uart_num] = user_uart;
    uart_num++;

    UART_StartRx(user_uart, 1);

    if (is_init_loop_event_sign == 0) {
        loop_event[loop_event_num] = &UART_QueueHandle;
        loop_event_num++;
        is_init_loop_event_sign = 1;
    }
}

/**
* @brief 注册 UART 接收回调函数
* @param user_uart  UART 驱动结构体指针
* @param callback   接收回调函数
*/
void UART_RegisterCallback(UART_DRIVES* user_uart, const UART_Callback callback) {
    user_uart->callbacks[user_uart->callback_num] = callback;
    user_uart->callback_num++;
}

/**
* @brief 通过队列发送字符串
* @param user_uart UART 驱动结构体指针
* @param str       要发送的字符串
*/
void UART_Send_String(UART_DRIVES* user_uart, const char* str) {
    Queue_Push(&user_uart->tx_queue, (char*)str, strlen(str));
}

/**
* @brief 通过队列发送数据
* @param user_uart UART 驱动结构体指针
* @param data      要发送的数据
* @param len       发送数据的长度
*/
void UART_Send_Data(UART_DRIVES* user_uart, const char* data, const uint16_t len) {
    Queue_Push(&user_uart->tx_queue, (char*)data, len);
}


/**
* @brief 根据帧头和帧尾获取数据
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @param head      帧头字符串
* @param tail      帧尾字符串
* @return 获取的数据长度
*/
uint16_t UART_GetDataWithHT(UART_DRIVES* user_uart, uint8_t *data, const char *head, const char *tail) {
    return RingBuffer_GetWith_H_T(&user_uart->rx_ringBuffer, data, head, tail);
}

/**
* @brief 根据帧头、帧尾和总长度获取数据
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @param head      帧头字符串
* @param tail      帧尾字符串
* @param len       期望的数据帧总长度
* @return 获取的数据长度
*/
uint16_t UART_GetDataWithHTLen(UART_DRIVES* user_uart, uint8_t *data, const char *head, const char *tail, const uint16_t len) {
    return RingBuffer_GetWith_HT_Len(&user_uart->rx_ringBuffer, data, head, tail, len);
}

/**
* @brief 根据帧头和指定长度获取数据
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @param head      帧头字符串
* @param len       期望的数据帧总长度
* @return 获取的数据长度
*/
uint16_t UART_GetDataWithHLen(UART_DRIVES* user_uart, uint8_t *data, const char *head, const uint16_t len) {
    return RingBuffer_GetWith_H_Len(&user_uart->rx_ringBuffer, data, head, len);
}

/**
* @brief 根据指定长度获取数据
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @param len       期望的数据帧总长度
* @return 获取的数据长度
*/
uint16_t UART_GetDataWithLen(UART_DRIVES* user_uart, uint8_t *data, uint16_t len) {
    return RingBuffer_GetWith_Len(&user_uart->rx_ringBuffer, data, len);
}

/**
* @brief 根据帧头获取数据（直到缓冲区末尾）
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @param head      帧头字符串
* @return 获取的数据长度
*/
uint16_t UART_GetDataWithH(UART_DRIVES* user_uart, uint8_t *data, const char *head) {
    return RingBuffer_GetWith_H_H(&user_uart->rx_ringBuffer, data, head);
}

/**
* @brief 获取所有数据
* @param user_uart UART 驱动结构体指针
* @param data      数据缓冲区
* @return 获取的数据长度
*/
uint16_t UART_GetAllDate(UART_DRIVES* user_uart, uint8_t *data) {
    return RingBuffer_GetWith_Len(&user_uart->rx_ringBuffer, data, RingBuffer_GetLength(&user_uart->rx_ringBuffer));
}

/**
* @brief 格式化输出
* @param user_uart UART 驱动结构体指针
* @param format    格式化字符串
* @param ...       可变参数
*/
void UART_Printf(UART_DRIVES* user_uart, const char* format, ...) {
    static char buffer[UART_BUFFER_SIZE];
    va_list args;

    va_start(args, format);
    const int len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (len > 0 && (size_t)len < sizeof(buffer)) {
        Queue_Push(&user_uart->tx_queue, buffer, len);
    }
}

/**
* @brief 从 UART 接收缓冲区解析数据
* @param user_uart UART 驱动结构体指针
* @param format    格式化字符串
* @param ...       可变参数
* @return 成功解析的参数数量，失败返回 -1
*/
int32_t UART_Scanf(UART_DRIVES* user_uart, const char *format, ...) {
    /* RX ring may hold up to RING_BUFFER_SIZE-1 bytes; the former 256-byte
     * array was overwritten before the terminator could be placed. */
    static uint8_t buffer[RING_BUFFER_SIZE];
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint16_t len = UART_GetAllDate(user_uart, buffer);
    __set_PRIMASK(mask);
    
    if (len == 0)
        return -1;

    buffer[len] = '\0';  // 确保字符串结束
    
    va_list args;
    va_start(args, format);
    const int32_t result = vsscanf((const char*)buffer, format, args);
    va_end(args);
    
    return result;
}

/* Parse one complete newline-terminated command, preserving partial lines.
 * Multiple queued commands are consumed one at a time by the caller. */
uint16_t UART_TxPending(const UART_DRIVES* user_uart) {
    return Queue_GetSize(&user_uart->tx_queue);
}

uint16_t UART_ReadBytes(UART_DRIVES* user_uart, uint8_t *buffer, uint16_t capacity) {
    if (buffer == NULL || capacity == 0) return 0;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint16_t count = RingBuffer_GetLength(&user_uart->rx_ringBuffer);
    if (count > capacity) count = capacity;
    if (count) RingBuffer_GetWith_Len(&user_uart->rx_ringBuffer, buffer, count);
    __set_PRIMASK(mask);
    return count;
}

int32_t UART_ReadLine(UART_DRIVES* user_uart, char *buffer, uint16_t capacity) {
    static uint8_t line[RING_BUFFER_SIZE];
    if (buffer == NULL || capacity == 0) return 0;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint16_t available = RingBuffer_GetLength(&user_uart->rx_ringBuffer);
    uint16_t line_len = 0;
    for (uint16_t i = 0; i < available; i++) {
        const uint16_t index = (user_uart->rx_ringBuffer.read_index + i) % RING_BUFFER_SIZE;
        if (user_uart->rx_ringBuffer.buffer[index] == '\n') {
            line_len = i + 1;
            break;
        }
    }
    if (line_len != 0) {
        RingBuffer_GetWith_Len(&user_uart->rx_ringBuffer, line, line_len);
    }
    __set_PRIMASK(mask);
    if (line_len == 0) return -1;
    uint16_t text_len = line_len - 1;
    if (text_len > 0 && line[text_len - 1] == '\r') --text_len;
    if (text_len >= capacity) { buffer[0] = '\0'; return 0; }
    memcpy(buffer, line, text_len);
    buffer[text_len] = '\0';
    return text_len;
}

int32_t UART_ScanfLine(UART_DRIVES* user_uart, const char *format, ...) {
    static char buffer[RING_BUFFER_SIZE];
    const int32_t length = UART_ReadLine(user_uart, buffer, sizeof(buffer));
    if (length < 0) return -1;

    va_list args;
    va_start(args, format);
    const int32_t result = vsscanf(buffer, format, args);
    va_end(args);
    return result;
}

/* 覆写中断回调函数 -----------------------------------------------------------*/

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    for (uint8_t uart_index = 0; uart_index < uart_num; uart_index++) {
        UART_DRIVES *uart = uart_drives[uart_index];

        if (huart != uart->huart)
            continue;

        if (uart->tx_queue.popped) {
            uart->tx_complete = 1;
        }
    }
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    for (uint8_t uart_index = 0; uart_index < uart_num; uart_index++) {
        UART_DRIVES *uart = uart_drives[uart_index];

        if (uart->huart != huart)
            continue;
        if (Size == 0 || Size > UART_BUFFER_SIZE || uart->rx_recovery_pending) return;
        uint8_t *buffer = uart->is_buffer_a ? uart->rx_buffer_a : uart->rx_buffer_b;
        if (huart->hdmarx->Init.Mode == DMA_CIRCULAR) {
            /* USART IDLE and DMA HT/TC IRQs can be serviced out of order.
             * Read the current DMA cursor rather than an older event offset. */
            const uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
            if (remaining > UART_BUFFER_SIZE) return;
            Size = UART_BUFFER_SIZE - remaining;
            const uint16_t previous = uart->rx_dma_position;
            if (Size == previous) return; /* IDLE can repeat the TC/HT offset. */
            if (Size > previous) {
                UART_StoreRx(uart, buffer + previous, Size - previous);
            } else {
                UART_StoreRx(uart, buffer + previous, UART_BUFFER_SIZE - previous);
                UART_StoreRx(uart, buffer, Size);
            }
            uart->rx_dma_position = Size;
        } else {
            if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;
            UART_StartRx(uart, !uart->is_buffer_a);
            UART_StoreRx(uart, buffer, Size);
        }
        return;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    for (uint8_t uart_index = 0; uart_index < uart_num; uart_index++) {
        UART_DRIVES *uart = uart_drives[uart_index];

        if (uart->huart != huart)
            continue;

        uart->rx_error_count++;
        uart->rx_recovery_pending = 1;
        /* A TX DMA error ends hardware TX without its ordinary completion.
         * Release the failed queued node once in the main loop. RX errors
         * while TX is busy deliberately leave that transmission untouched. */
        if ((huart->ErrorCode & HAL_UART_ERROR_DMA) && huart->gState == HAL_UART_STATE_READY &&
            uart->status == UART_SENDING && uart->tx_queue.popped)
            uart->tx_complete = 1;
        break;
    }
}

#endif /* HAL_UART_MODULE_ENABLED */

