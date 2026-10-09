#ifndef __COMMON_INC_H__
#define __COMMON_INC_H__

#include "main.h"

/*Lib*/
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/*Core*/
#include "gpio.h"
#include "adc.h"
#include "fdcan.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

/*FreeRTOS*/
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "stream_buffer.h"

/*Bsp*/
#include "led.h"
#include "encoder.h"
#include "rgb.h"
#include "flash.h"
#include "hw_conf.h"
#include "bsp_task.h"

/*Foc*/
#include "foc_algorithm.h"
#include "foc_sensing.h"
#include "foc_sensorless.h"
#include "foc_calibration.h"
#include "foc_param.h"
#include "foc_mtpa_fw.h"
#include "foc_pid.h"
#include "foc_traptraj.h"
#include "foc_run.h"
#include "foc_sweep.h"
#include "foc_errhandle.h"
#include "foc_task.h"

/*Communication*/
#include "interface_can.h"
#include "interface_uart.h"
#include "interface_usb.h"

/*System*/
#include "utils.h"
#include "board_config.h"
#include "data_type.h"


#endif
