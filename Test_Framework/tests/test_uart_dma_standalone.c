/* Actual UART driver against HAL doubles. No hardware or firmware flashing.
 * gcc -std=c11 -Wall -Wextra -Werror this_file.c -o test_uart.exe */
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#define USER_UART_TEST
#define HAL_UART_MODULE_ENABLED
#define UART_NUM 4
#define UART_CALLBACK_NUM 4
#define UART_BUFFER_SIZE 256
#define TX_QUEUE_LEN 16
#define RING_BUFFER_SIZE 1024
#define HAL_OK 0
#define HAL_BUSY 1
#define DMA_NORMAL 0
#define DMA_CIRCULAR 1
#define DMA_IT_HT 1
#define HAL_UART_RXEVENT_HT 1
#define HAL_UART_RXEVENT_IDLE 2
#define HAL_UART_ERROR_DMA 16
#define HAL_UART_STATE_READY 0
#define UART_IDLE 0
#define UART_SENDING 1
typedef struct { struct { int Mode; } Init; uint16_t Counter; } DMA_HandleTypeDef;
typedef struct {
    DMA_HandleTypeDef *hdmarx; unsigned ErrorCode, gState;
    int rx_active, tx_active, event; uint8_t *buffer;
} UART_HandleTypeDef;
typedef struct { uint8_t buffer[RING_BUFFER_SIZE]; uint16_t read_index, write_index; } RING_BUFFER;
typedef struct Node { char *data; uint16_t len; } Node;
typedef struct { Node *popped, *waiting; } Queue;
typedef void (*UART_Callback)(void *);
typedef struct {
    UART_HandleTypeDef *huart;
    unsigned status; volatile uint8_t tx_complete; uint8_t is_buffer_a;
    uint16_t rx_dma_position; volatile uint8_t rx_recovery_pending;
    volatile uint32_t rx_error_count, rx_overflow_bytes, rx_restart_failures;
    uint8_t rx_buffer_a[256], rx_buffer_b[256];
    RING_BUFFER rx_ringBuffer; Queue tx_queue;
    uint8_t receive_new_data; UART_Callback callbacks[4]; uint8_t callback_num;
} UART_DRIVES;
static void (*loop_event[8])(void); static uint8_t loop_event_num;
static unsigned starts, aborts, ht_disabled, freed;
static int start_failure;
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t x) { (void)x; }
#define __HAL_DMA_DISABLE_IT(a,b) ((void)(a),(void)(b),ht_disabled++)
#define __HAL_DMA_GET_COUNTER(a) ((a)->Counter)
#define __HAL_UART_CLEAR_OREFLAG(a) ((void)(a))
static int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *h) { return h->event; }
static int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,unsigned n) {
    (void)n; starts++;
    if (h->rx_active || start_failure) return HAL_BUSY;
    h->rx_active=1; h->buffer=p; return HAL_OK;
}
static int HAL_UART_AbortReceive(UART_HandleTypeDef *h) { aborts++; h->rx_active=0; return HAL_OK; }
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *p,unsigned n) {
    (void)p;(void)n; if (h->tx_active) return HAL_BUSY; h->tx_active=1;h->gState=1;return HAL_OK;
}
static uint16_t RingBuffer_GetLength(const RING_BUFFER *r) { return (r->write_index+1024-r->read_index)%1024; }
static uint16_t RingBuffer_Put(RING_BUFFER *r,const uint8_t *p,uint16_t n) {
    for (unsigned i=0;i<n;i++) { unsigned next=(r->write_index+1)%1024;
        if (next==r->read_index) r->read_index=(r->read_index+1)%1024;
        r->buffer[r->write_index]=p[i];r->write_index=(uint16_t)next; }
    return n;
}
static uint16_t RingBuffer_GetWith_Len(RING_BUFFER *r,uint8_t *p,uint16_t n) {
    assert(n<=RingBuffer_GetLength(r));
    for(unsigned i=0;i<n;i++){p[i]=r->buffer[r->read_index];r->read_index=(r->read_index+1)%1024;}return n;
}
static uint16_t RingBuffer_GetWith_H_T(RING_BUFFER *r,uint8_t *p,const char *a,const char *b) {(void)r;(void)p;(void)a;(void)b;return 0;}
static uint16_t RingBuffer_GetWith_HT_Len(RING_BUFFER *r,uint8_t *p,const char *a,const char *b,uint16_t n) {(void)r;(void)p;(void)a;(void)b;return n;}
static uint16_t RingBuffer_GetWith_H_Len(RING_BUFFER *r,uint8_t *p,const char *a,uint16_t n) {(void)r;(void)p;(void)a;return n;}
static uint16_t RingBuffer_GetWith_H_H(RING_BUFFER *r,uint8_t *p,const char *a) {(void)r;(void)p;(void)a;return 0;}
static void Queue_Init(Queue *q,unsigned n) {(void)n;memset(q,0,sizeof(*q));}
static void Queue_FreeNode(Node *node) {if(node){free(node->data);free(node);freed++;}}
static int Queue_IsEmpty(Queue *q) {return q->waiting==NULL;}
static unsigned Queue_GetSize(const Queue *q) {return !!q->waiting+!!q->popped;}
static const Node *Queue_Pop(Queue *q) {q->popped=q->waiting;q->waiting=NULL;return q->popped;}
static void Queue_Push(Queue *q,char *p,uint16_t n) {
    assert(!q->waiting);q->waiting=calloc(1,sizeof(Node));assert(q->waiting);
    q->waiting->data=malloc(n);assert(q->waiting->data);memcpy(q->waiting->data,p,n);q->waiting->len=n;
}
#include "../../User_Drives/User_Peripheral/Src/user_uart.c"

static UART_DRIVES uart; static DMA_HandleTypeDef dma; static UART_HandleTypeDef handle;
static void receive_event(uint16_t offset) {
    dma.Counter=UART_BUFFER_SIZE-offset;
    HAL_UARTEx_RxEventCallback(&handle,offset);
}
static void setup(int mode) {
    memset(&uart,0,sizeof(uart));memset(&handle,0,sizeof(handle));
    dma.Init.Mode=mode;dma.Counter=UART_BUFFER_SIZE;handle.hdmarx=&dma;
    uart_num=loop_event_num=is_init_loop_event_sign=0;
    starts=aborts=ht_disabled=freed=0;start_failure=0;
    UART_Init(&uart,&handle);
}
static void test_circular_offsets_and_duplicates(void) {
    setup(DMA_CIRCULAR);assert(starts==1 && !ht_disabled);
    for(unsigned i=0;i<256;i++) uart.rx_buffer_a[i]=(uint8_t)i;
    handle.event=HAL_UART_RXEVENT_HT;receive_event(128);
    handle.event=HAL_UART_RXEVENT_IDLE;receive_event(200);
    receive_event(200);
    receive_event(256);receive_event(256);
    assert(RingBuffer_GetLength(&uart.rx_ringBuffer)==256 && starts==1);
    receive_event(64);
    uint8_t received[320];assert(UART_ReadBytes(&uart,received,sizeof(received))==320);
    for(unsigned i=0;i<320;i++) assert(received[i]==(uint8_t)i);
    assert(starts==1 && handle.rx_active);
}
static void test_rx_recovery_preserves_tx_and_completion_owner(void) {
    setup(DMA_CIRCULAR);UART_Send_Data(&uart,"hello",5);UART_QueueHandle();
    assert(handle.tx_active && uart.status==UART_SENDING && uart.tx_queue.popped);
    HAL_UART_ErrorCallback(&handle);assert(uart.rx_recovery_pending && uart.rx_error_count==1);
    assert(handle.tx_active && uart.tx_queue.popped);
    UART_QueueHandle();assert(aborts==1 && starts==2 && !uart.rx_recovery_pending);
    assert(handle.tx_active && uart.status==UART_SENDING && !freed);
    handle.tx_active=0;handle.gState=HAL_UART_STATE_READY;HAL_UART_TxCpltCallback(&handle);
    UART_QueueHandle();assert(freed==1 && uart.status==UART_IDLE && !uart.tx_queue.popped);
}
static void test_out_of_order_irqs_follow_current_hardware_cursor(void) {
    setup(DMA_CIRCULAR);
    for(unsigned i=0;i<256;i++) uart.rx_buffer_a[i]=(uint8_t)i;
    receive_event(200);
    /* An older pending HT IRQ follows IDLE; DMA is still at byte 200. */
    HAL_UARTEx_RxEventCallback(&handle,128);
    assert(RingBuffer_GetLength(&uart.rx_ringBuffer)==200);
    receive_event(256);
    /* Counter reload to 256 denotes offset zero, not a second full buffer. */
    dma.Counter=256;HAL_UARTEx_RxEventCallback(&handle,256);
    assert(RingBuffer_GetLength(&uart.rx_ringBuffer)==256);
    dma.Counter=256-10;HAL_UARTEx_RxEventCallback(&handle,256);
    assert(RingBuffer_GetLength(&uart.rx_ringBuffer)==266);
    assert(starts==1);
}
static void test_tx_dma_fault_releases_node_once(void) {
    setup(DMA_CIRCULAR);UART_Send_Data(&uart,"hello",5);UART_QueueHandle();
    handle.tx_active=0;handle.gState=HAL_UART_STATE_READY;handle.ErrorCode=HAL_UART_ERROR_DMA;
    HAL_UART_ErrorCallback(&handle);UART_QueueHandle();UART_QueueHandle();
    assert(freed==1 && uart.status==UART_IDLE && !uart.tx_queue.popped);
}
static void test_normal_ht_and_failed_restart(void) {
    setup(DMA_NORMAL);assert(ht_disabled==1);
    handle.event=HAL_UART_RXEVENT_HT;receive_event(128);
    assert(starts==1 && uart.is_buffer_a && !RingBuffer_GetLength(&uart.rx_ringBuffer));
    handle.event=HAL_UART_RXEVENT_IDLE;handle.rx_active=0;start_failure=1;
    receive_event(7);
    assert(uart.is_buffer_a && uart.rx_recovery_pending && uart.rx_restart_failures==1);
    start_failure=0;UART_QueueHandle();assert(uart.is_buffer_a && !uart.rx_recovery_pending);
}
static void test_overflow_is_counted_and_partial_lines_preserved(void) {
    setup(DMA_CIRCULAR);
    for(unsigned i=0;i<5;i++){receive_event(128);receive_event(256);}
    assert(uart.rx_overflow_bytes==1280-1023 && RingBuffer_GetLength(&uart.rx_ringBuffer)==1023);
    setup(DMA_CIRCULAR);RingBuffer_Put(&uart.rx_ringBuffer,(const uint8_t*)"12",2);
    char text[32];assert(UART_ReadLine(&uart,text,sizeof(text))==-1);
    RingBuffer_Put(&uart.rx_ringBuffer,(const uint8_t*)"34\n5678\r\n",9);
    assert(UART_ReadLine(&uart,text,sizeof(text))==4 && !strcmp(text,"1234"));
    assert(UART_ReadLine(&uart,text,sizeof(text))==4 && !strcmp(text,"5678"));
}
int main(void) {
    test_circular_offsets_and_duplicates();test_rx_recovery_preserves_tx_and_completion_owner();
    test_out_of_order_irqs_follow_current_hardware_cursor();
    test_tx_dma_fault_releases_node_once();test_normal_ht_and_failed_restart();
    test_overflow_is_counted_and_partial_lines_preserved();
    puts("UART_DMA_RESULT PASS (6 groups)");return 0;
}
