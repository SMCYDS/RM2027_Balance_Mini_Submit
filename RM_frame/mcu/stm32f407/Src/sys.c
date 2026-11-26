/**
  ******************************************************************************
  * File Name          : SYS.c
  * Description        : This file provides code for the configuration
  *                      of the SYS instances.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sys.h"

/* USER CODE BEGIN 0 */

#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6000000) && !defined(__MICROLIB)
#include <rt_sys.h>
#include <string.h>

// 标准库初始化会在 main() 前打开标准流。禁用半主机，避免触发 BKPT 0xAB。
__asm(".global __use_no_semihosting");
__asm(".global __ARM_use_no_argv");

FILEHANDLE _sys_open(const char* name, int openmode) {
  (void)openmode;
  return strcmp(name, ":tt") == 0 ? 1 : -1;
}

int _sys_close(FILEHANDLE fh) {
  (void)fh;
  return 0;
}

// 当前工程未配置标准流的硬件后端，读写显式返回失败。
int _sys_write(FILEHANDLE fh, const unsigned char* buf, unsigned len, int mode) {
  (void)fh;
  (void)buf;
  (void)len;
  (void)mode;
  return -1;
}

int _sys_read(FILEHANDLE fh, unsigned char* buf, unsigned len, int mode) {
  (void)fh;
  (void)buf;
  (void)len;
  (void)mode;
  return -1;
}

int _sys_istty(FILEHANDLE fh) {
  return fh == 1;
}

int _sys_seek(FILEHANDLE fh, long pos) {
  (void)fh;
  (void)pos;
  return -1;
}

int _sys_ensure(FILEHANDLE fh) {
  (void)fh;
  return 0;
}

long _sys_flen(FILEHANDLE fh) {
  (void)fh;
  return -1;
}

void _ttywrch(int ch) {
  (void)ch;
}

void _sys_exit(int return_code) {
  (void)return_code;
  while (1) {
  }
}
#endif

/* USER CODE END 0 */

/* SYS init function */
void MX_SYS_Init(void)
{

}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
