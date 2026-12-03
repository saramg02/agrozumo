// lwIP para LocalPositioning_rtos: las mismas opciones del programa normal,
// pero con sistema operativo (hilo tcpip_thread de FreeRTOS)
#ifndef LWIPOPTS_RTOS_H
#define LWIPOPTS_RTOS_H

#include "../lwipopts.h"

#undef NO_SYS
#define NO_SYS                      0
#define LWIP_TIMEVAL_PRIVATE        0
#define TCPIP_THREAD_STACKSIZE      2048
#define TCPIP_THREAD_PRIO           5
#define TCPIP_MBOX_SIZE             8
#define DEFAULT_THREAD_STACKSIZE    1024
#define DEFAULT_UDP_RECVMBOX_SIZE   8
#define DEFAULT_RAW_RECVMBOX_SIZE   8
#define DEFAULT_TCP_RECVMBOX_SIZE   8
#define DEFAULT_ACCEPTMBOX_SIZE     8

#endif
