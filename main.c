//*****************************************************************************
//
// Copyright (C) 2014 Texas Instruments Incorporated - http://www.ti.com/
//
//
//  Redistribution and use in source and binary forms, with or without
//  modification, are permitted provided that the following conditions
//  are met:
//
//    Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//
//    Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the
//    distribution.
//
//    Neither the name of Texas Instruments Incorporated nor the names of
//    its contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
//  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
//  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
//  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
//  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
//  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
//  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
//  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
//  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
//  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
//  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
//*****************************************************************************

//*****************************************************************************
//
// Application Name     - Timer Demo
// Application Overview - This application is to showcases the usage of Timer
//                        DriverLib APIs. The objective of this application is
//                        to showcase the usage of 16 bit timers to generate
//                        interrupts which in turn toggle the state of the GPIO
//                        (driving LEDs).
//                        Two timers with different timeout value(one is twice
//                        the other) are set to toggle two different GPIOs which
//                        in turn drives two different LEDs, which will give a
//                        blinking effect.
// Application Details  -
// http://processors.wiki.ti.com/index.php/CC32xx_Timer_Demo_Application
// or
// docs\examples\CC32xx_Timer_Demo_Application.pdf
//
//*****************************************************************************

//*****************************************************************************
//
//! \addtogroup timer_demo
//! @{
//
//*****************************************************************************

// Standard include
#include <stdio.h>
#include <stdbool.h>

// Simplelink includes
#include "simplelink.h"

// Driverlib includes
#include "hw_types.h"
#include "interrupt.h"
#include "hw_ints.h"
#include "hw_apps_rcm.h"
#include "hw_common_reg.h"
#include "prcm.h"
#include "spi.h"
#include "rom.h"
#include "rom_map.h"
#include "hw_memmap.h"
#include "timer.h"
#include "utils.h"
#include "systick.h"
#include "uart.h"

// Common interface includes
#include "timer_if.h"
#include "gpio_if.h"
#include "uart_if.h"
#include "i2c_if.h"
#include "common.h"

#include "gpio.h"


#include "pin_mux_config.h"

// Custom includes
#include "utils/network_utils.h"
#include "string.h"
//OLED includes
#include "glcdfont.h"
#include "Adafruit_SSD1351.h"
#include "Adafruit_GFX.h"

//*****************************************************************************
//                      AWS IOT Configuration
//*****************************************************************************

#define DATE                22    /* Current Date */
#define MONTH               5     /* Month 1-12 */
#define YEAR                2025  /* Current year */
#define HOUR                16    /* Time - hours */
#define MINUTE              19    /* Time - minutes */
#define SECOND              0     /* Time - seconds */


#define APPLICATION_NAME      "SSL"
#define APPLICATION_VERSION   "SQ24"
#define SERVER_NAME "YOUR_AWS_IOT_ENDPOINT"
#define GOOGLE_DST_PORT       8443

#define GETHEADER "GET /things/YOUR_THING_NAME/shadow HTTP/1.1\r\n"
#define POSTHEADER "POST /things/YOUR_THING_NAME/shadow HTTP/1.1\r\n"
#define HOSTHEADER "Host: YOUR_AWS_IOT_ENDPOINT\r\n"
#define CHEADER "Connection: Keep-Alive\r\n"
#define CTHEADER "Content-Type: application/json; charset=utf-8\r\n"
#define CLHEADER1 "Content-Length: "
#define CLHEADER2 "\r\n\r\n"

#define DATA1_LENGTH 512
#define MAX_MESSAGE_LEN 128


char DATA1[DATA1_LENGTH];

//color definitions
#define BLACK 0X0000
#define WHITE 0xFFFFFFFF

//constant definitions for pwm
#define TIMER_INTERVAL_RELOAD   40035 /* =(255*157) */
#define DUTYCYCLE_GRANULARITY   157

//*****************************************************************************
//                      MACRO DEFINITIONS
//*****************************************************************************
#define APPLICATION_VERSION        "1.1.1.16"
#define FOREVER                    1

//*****************************************************************************
//                      Global Variables for Vector Table
//*****************************************************************************
#if defined(ccs) || defined(gcc)
extern void (* const g_pfnVectors[])(void);
#endif
#if defined(ewarm)
extern uVectorEntry __vector_table;
#endif

//*****************************************************************************
//                      Local Function Prototypes
//*****************************************************************************
static int set_time();
static void BoardInit(void);
static int http_post(int);
static int http_get(int);
//*****************************************************************************
//
// Globals used by the timer interrupt handler.
//
//*****************************************************************************
static volatile unsigned long g_ulSysTickValue;
static volatile unsigned long g_ulBase;
//static volatile unsigned long g_ulRefBase;
static volatile unsigned long g_ulRefTimerInts = 0;
static volatile unsigned long g_ulIntClearVector;
unsigned long g_ulTimerInts;
int timer = 0;
int timer2 = 0;
int timer3 = 0;
int timer4 = 0;
//*****************************************************************************
//
//! The interrupt handler for the first timer interrupt.
//!
//! \param  None
//!
//! \return none
//
//*****************************************************************************

#define MAX_MSG_LEN 80
char acc_str[MAX_MSG_LEN] = {0};
char speed_str[MAX_MSG_LEN] = {0};
int accIdx = 0;
int speedIdx = 0;
float acc = 0.0;
float acc_prev = 0.0;
float speed = 0.0;
float speed_prev = 0.0;
bool revolvingLetter = false;
char shadowJson[1460];
char parsedMessage[MAX_MESSAGE_LEN];


void
TimerBaseIntHandler(void)
{
    //
    // Clear the timer interrupt.
    //
    Timer_IF_InterruptClear(g_ulBase);

    g_ulTimerInts ++;
    timer++;
    timer2++;
    timer3++;
    timer4++;
}

//****************************************************************************
//
//! Update the dutycycle of the PWM timer
//!
//! \param ulBase is the base address of the timer to be configured
//! \param ulTimer is the timer to be setup (TIMER_A or  TIMER_B)
//! \param ucLevel translates to duty cycle settings (0:255)
//!
//! This function
//!    1. The specified timer is setup to operate as PWM
//!
//! \return None.
//
//****************************************************************************
void UpdateDutyCycle(unsigned long ulBase, unsigned long ulTimer,
                     unsigned char ucLevel)
{
    //
    // Match value is updated to reflect the new dutycycle settings
    //
    MAP_TimerMatchSet(ulBase,ulTimer,(ucLevel*DUTYCYCLE_GRANULARITY));
}

//****************************************************************************
//
//! Setup the timer in PWM mode
//!
//! \param ulBase is the base address of the timer to be configured
//! \param ulTimer is the timer to be setup (TIMER_A or  TIMER_B)
//! \param ulConfig is the timer configuration setting
//! \param ucInvert is to select the inversion of the output
//!
//! This function
//!    1. The specified timer is setup to operate as PWM
//!
//! \return None.
//
//****************************************************************************
void SetupTimerPWMMode(unsigned long ulBase, unsigned long ulTimer,
                       unsigned long ulConfig, unsigned char ucInvert)
{
    //
    // Set GPT - Configured Timer in PWM mode.
    //
    MAP_TimerConfigure(ulBase,ulConfig);
    MAP_TimerPrescaleSet(ulBase,ulTimer,0);

    //
    // Inverting the timer output if required
    //
    MAP_TimerControlLevel(ulBase,ulTimer,ucInvert);

    //
    // Load value set to ~0.5 ms time period
    //
    MAP_TimerLoadSet(ulBase,ulTimer,TIMER_INTERVAL_RELOAD);

    //
    // Match value set so as to output level 0
    //
    MAP_TimerMatchSet(ulBase,ulTimer,TIMER_INTERVAL_RELOAD);

}

//****************************************************************************
//
//! Sets up the identified timers as PWM to drive the peripherals
//!
//! \param none
//!
//! This function sets up the folowing
//!    1. TIMERA2 (TIMER B) as RED of RGB light
//!
//! \return None.
//
//****************************************************************************
void InitPWMModules()
{
    //
    // Initialization of timers to generate PWM output
    //
    MAP_PRCMPeripheralClkEnable(PRCM_TIMERA2, PRCM_RUN_MODE_CLK);
    MAP_PRCMPeripheralClkEnable(PRCM_TIMERA3, PRCM_RUN_MODE_CLK);

    //
    // TIMERA2 (TIMER B) as RED of RGB light. GPIO 9 --> PWM_5
    //
    SetupTimerPWMMode(TIMERA2_BASE, TIMER_B,
            (TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_PWM), 1);
    //
    // TIMERA3 (TIMER B) as YELLOW of RGB light. GPIO 10 --> PWM_6
    //
//    SetupTimerPWMMode(TIMERA3_BASE, TIMER_A,
//            (TIMER_CFG_SPLIT_PAIR | TIMER_CFG_A_PWM | TIMER_CFG_B_PWM), 1)    ;
    //
    // TIMERA3 (TIMER A) as GREEN of RGB light. GPIO 11 --> PWM_7
    //
    SetupTimerPWMMode(TIMERA3_BASE, TIMER_B,
            (TIMER_CFG_SPLIT_PAIR | TIMER_CFG_A_PWM | TIMER_CFG_B_PWM), 1);

    MAP_TimerEnable(TIMERA2_BASE,TIMER_B);
    //MAP_TimerEnable(TIMERA3_BASE,TIMER_A);
    MAP_TimerEnable(TIMERA3_BASE,TIMER_B);
}


//*****************************************************************************
//
//! Board Initialization & Configuration
//!
//! \param  None
//!
//! \return None
//
//*****************************************************************************
static void
BoardInit(void)
{
/* In case of TI-RTOS vector table is initialize by OS itself */
#ifndef USE_TIRTOS
  //
  // Set vector table base
  //
#if defined(ccs)
    MAP_IntVTableBaseSet((unsigned long)&g_pfnVectors[0]);
#endif
#if defined(ewarm)
    MAP_IntVTableBaseSet((unsigned long)&__vector_table);
#endif
#endif
    //
    // Enable Processor
    //
    MAP_IntMasterEnable();
    MAP_IntEnable(FAULT_SYSTICK);

    PRCMCC3200MCUInit();
}


//*****************************************************************************
//
//! This function updates the date and time of CC3200.
//!
//! \param None
//!
//! \return
//!     0 for success, negative otherwise
//!
//*****************************************************************************

static int set_time() {
    long retVal;

    g_time.tm_day = DATE;
    g_time.tm_mon = MONTH;
    g_time.tm_year = YEAR;
    g_time.tm_hour = HOUR;
    g_time.tm_min = MINUTE;
    g_time.tm_sec = SECOND;

    retVal = sl_DevSet(SL_DEVICE_GENERAL_CONFIGURATION,
                          SL_DEVICE_GENERAL_CONFIGURATION_DATE_TIME,
                          sizeof(SlDateTime),(unsigned char *)(&g_time));

    ASSERT_ON_ERROR(retVal);
    return SUCCESS;
}

//*****************************************************************************

#define BUFFER_SIZE 34
#define FIRST_PULSE_MIN 4000
#define FIRST_PULSE_MAX 5000
#define SHORT_PULSE_MIN 450
#define SHORT_PULSE_MAX 700
#define LONG_PULSE_MIN 1000
#define LONG_PULSE_MAX 1200
#define IN_BETWEEN_PRESSES_MIN 15000
#define IN_BETWEEN_PRESSES_MAX 50000
#define TIME_TO_PRESS_BUTTON 1500000
//bitmasks
#define BUTTON_ZERO 3772811383
#define BUTTON_ONE 3772784863
#define BUTTON_TWO 3772817503
#define BUTTON_THREE 3772801183
#define BUTTON_FOUR 3772780783
#define BUTTON_FIVE 3772813423
#define BUTTON_SIX 3772797103
#define BUTTON_SEVEN 3772788943
#define BUTTON_EIGHT 3772821583
#define BUTTON_NINE 3772805263
//Key Mapping for RC Car Control
#define BUTTON_UP 3772795063
#define BUTTON_DOWN 3772778743
#define BUTTON_RIGHT 3772833823
#define BUTTON_LEFT 3772829743
#define BUTTON_TV 3772839943
#define BUTTON_OK 3772782313
//definitions for accelerometer and oled coloring
#define RED 0xF800
#define BLACK 0X0000
#define FILTER_SIZE 8
int y_buffer[FILTER_SIZE] = {0};
int x_buffer[FILTER_SIZE] = {0};
int z_buffer[FILTER_SIZE] = {0};
int buf_index = 0;
unsigned char x_value, y_value, z_value;
int last_x = 64;
int last_y = 64;
unsigned char reg_x = 0x03;
unsigned char reg_y = 0x05;
unsigned char reg_z = 0x07;
int iRetValx = -1;
int iRetValy = -1;
int iRetValz = -1;
//User Defined Global Variables
bool start_recording = false;
bool convert_time_to_bits = false;
bool continuous_pulse = true;


int current_idx = 0;
int bitmask = 0;

int top_Cursor_x = 0;
int top_Cursor_y = 0;
int bottom_Cursor_x = 0;
int bottom_Cursor_y = 68;

int top_Cursor_x_prev = 0;
int top_Cursor_y_prev = 0;
int bottom_Cursor_x_prev = 0;
int bottom_Cursor_y_prev = 68;
void falling_edge_handler(){


    if(timer > IN_BETWEEN_PRESSES_MIN && timer < IN_BETWEEN_PRESSES_MAX){
        continuous_pulse = true;
    }
    else if(timer > IN_BETWEEN_PRESSES_MAX){
        continuous_pulse = false;
    }
    if(!continuous_pulse){
        if(timer > FIRST_PULSE_MAX){
            bitmask = 0;
            current_idx = 0;
        }else if(timer > FIRST_PULSE_MIN && timer < FIRST_PULSE_MAX){
            start_recording = true;
        }else if(start_recording){
            timer2 = timer;
            bitmask <<= 1;
            if(timer > SHORT_PULSE_MIN && timer < SHORT_PULSE_MAX){//0
            }else if(timer > LONG_PULSE_MIN && timer < LONG_PULSE_MAX){//1
                bitmask++;
            }
            current_idx++;
        }
        timer = 0;
        if(current_idx == 32){
            convert_time_to_bits = true;
            start_recording = false;
        }
    }
    MAP_GPIOIntClear(GPIOA0_BASE, 0x1);
    MAP_GPIOIntEnable(GPIOA0_BASE, 0x1);
}

// cursor : 0: top 1: bottom
void printFont(unsigned char ch, int cursor){

    int x, y = 0;

    if(cursor == 0){
        x = top_Cursor_x;
        y = top_Cursor_y;

    }
    else if(cursor == 1){
        x = bottom_Cursor_x;
        y = bottom_Cursor_y;

    }

    int i, j, col;

    for (i = 0; i < 5; i++) {
        col = font[ch * 5 + i];
        for (j = 0; j < 8; j++) {
            if (col & (1 << j)) {
                drawPixel(x + i, y + j, WHITE);
            }
        }
    }

    x += 6;

    if (x + 5 >= width()) {
        x = 0;
        y += 8;
    }
    if(cursor == 0){
        top_Cursor_x = x;
        top_Cursor_y = y;
    }
    else if(cursor == 1){
        bottom_Cursor_x = x;
        bottom_Cursor_y = y;
    }
}

void deleteFont(unsigned char ch, int cursor){

    int x, y = 0;

    if(cursor == 0){
        x = top_Cursor_x_prev;
        y = top_Cursor_y_prev;
    }
    else if(cursor == 1){
        x = bottom_Cursor_x_prev;
        y = bottom_Cursor_y_prev;
    }

    int i, j, col;

    for (i = 0; i < 5; i++) {
        col = font[ch * 5 + i];
        for (j = 0; j < 8; j++) {
            if (col & (1 << j)) {
                drawPixel(x + i, y + j, BLACK);
            }
        }
    }

    x += 6;

    if (x + 5 >= width()) {
        x = 0;
        y += 8;
    }
    if(cursor == 0){
        top_Cursor_x_prev = x;
        top_Cursor_y_prev = y;
    }
    else if(cursor == 1){
        bottom_Cursor_x_prev = x;
        bottom_Cursor_y_prev = y;
    }
}

void outputStr (char * str, int cursor) {
    char* ptr;

    ptr = str;

    if(cursor == 0){
        top_Cursor_x_prev = top_Cursor_x;
        top_Cursor_y_prev = top_Cursor_y;
    }
    else{
        bottom_Cursor_x_prev = bottom_Cursor_x;
        bottom_Cursor_y_prev = bottom_Cursor_y;
    }
    while (*ptr) {
        printFont(*ptr++, cursor);
    }
}




bool got_uart_data = false;


void initScreen(){
    top_Cursor_x = 0;
    top_Cursor_y = 0;
    bottom_Cursor_x = 0;
    bottom_Cursor_y = 68;

    fillScreen(BLACK);
    //drawLine(0, 64, 128, 64, WHITE);
    outputStr("Acceleration [m/s^2]: ", 1);
    outputStr("Speed [m/s]: ", 0);

    top_Cursor_x = 0;
    top_Cursor_y = 8;
    bottom_Cursor_x = 0;
    bottom_Cursor_y = 76;

    top_Cursor_x_prev = 0;
    top_Cursor_y_prev = 8;
    bottom_Cursor_x_prev = 0;
    bottom_Cursor_y_prev = 76;
}

void eraseValue(char * str, int cursor){
    char* ptr;
    ptr = str;


    if(cursor == 0){
        top_Cursor_x = top_Cursor_x_prev;
        top_Cursor_y = top_Cursor_y_prev;
    }
    else{
        bottom_Cursor_x = bottom_Cursor_x_prev;
        bottom_Cursor_y = bottom_Cursor_y_prev;
    }
    while (*ptr) {
        deleteFont(*ptr++, cursor);
    }

    if(cursor == 0){
        top_Cursor_x_prev = top_Cursor_x;
        top_Cursor_y_prev = top_Cursor_y;
    }
    else{
        bottom_Cursor_x_prev = bottom_Cursor_x;
        bottom_Cursor_y_prev = bottom_Cursor_y;
    }
}

void extractMessageField(const char* json, char* outMessage) {
    const char* key = "\"message\":\"";
    char* start = strstr(json, key);
    if (start) {
        start += strlen(key); // move past the key
        char* end = strchr(start, '"'); // find closing quote
        if (end) {
            size_t len = end - start;
            if (len >= MAX_MESSAGE_LEN) len = MAX_MESSAGE_LEN - 1;
            strncpy(outMessage, start, len);
            outMessage[len] = '\0'; // null-terminate
        } else {
            strcpy(outMessage, ""); // failed to find end
        }
    } else {
        strcpy(outMessage, ""); // key not found
    }
}
//**********************************************
//driving variables
int speed_left = 0;
int speed_right = 0;
//***********************************************
//==============================================================================
//RC CAR CONTROL FUNCTION
void drive_forward(void)
{
    speed_left = 190;
    speed_right = 254;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 190);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 254);
    //GPIO_IF_Set(9, GPIOA1_BASE, 0x2, 1);

    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 1);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 0);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 1);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 0);


}

void drive_backward(void)
{
    speed_left = 190;
    speed_right = 254;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 190);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 254);
    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 0);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 1);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 0);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 1);
}

void rotate_right(void)
{
    speed_left = 254;
    speed_right = 254;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 254);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 254);

    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 1);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 0);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 0);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 1);
}

void drive_right(void)
{
    speed_left = 254;
    speed_right = 220;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 254);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 220);
    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 1);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 0);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 1);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 0);
}

void rotate_left(void)
{
    speed_left = 254;
    speed_right = 254;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 254);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 254);
    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 0);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 1);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 1);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 0);
}

void drive_left(void)
{
    speed_left = 70;
    speed_right = 254;
    UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 95);
    UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 254);
    /* IN1  (PIN_60) HIGH  */
    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 1);

    /* IN2  (PIN_62) LOW   */
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 0);

    /* IN1  (PIN_61) HIGH  */
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 1);

    /* IN2  (PIN_63) LOW   */
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 0);
}

/* stop motor : both inputs LOW */
void motor_stop(void)
{
    //UpdateDutyCycle(TIMERA3_BASE, TIMER_B, 0);
    int i;
    for(i = 255; i > 0; i--){
        //speed_left--;
        speed_right--;
        if(speed_left > 0)speed_left--;
        if(speed_right < 0)speed_right = 0;
        UpdateDutyCycle(TIMERA2_BASE, TIMER_B, speed_left);
        UpdateDutyCycle(TIMERA3_BASE, TIMER_B, speed_right);
        MAP_UtilsDelay(10000);
    }


    GPIO_IF_Set(5, GPIOA0_BASE, 0x20, 0);
    GPIO_IF_Set(7, GPIOA0_BASE, 0x80, 0);
    GPIO_IF_Set(6, GPIOA0_BASE, 0x40, 0);
    GPIO_IF_Set(8, GPIOA1_BASE, 0x1, 0);
}
//************************************************
//function for the calculation and display of the acceleration as well as speed
//************************************************
float speed_accelerometer = 0;
void accelerometer(){
    char acceleration[10];
    //last_x = cursor_x;
    //last_y = cursor_y;

    //iRetValx = I2C_IF_ReadFrom(0x18, &reg_x, 1, &x_value, 1);
    iRetValy = I2C_IF_ReadFrom(0x18, &reg_y, 1, &y_value, 1);
    //iRetValz = I2C_IF_ReadFrom(0x18, &reg_z, 1, &z_value, 1);

    int y_raw = (signed char)y_value;
    //int x_raw = (signed char)x_value;
    //int z_raw = (signed char)z_value;

    // Store into buffers
    //y_buffer[buf_index] = y_raw;
    //x_buffer[buf_index] = x_raw;
    //z_buffer[buf_index] = z_raw;

   // buf_index = (buf_index + 1) % FILTER_SIZE;

    // Compute moving average
//    int y_sum = 0;//, x_sum = 0, z_sum = 0;
//    int i;
//    for(i = 0; i < FILTER_SIZE; i++) {
//        y_sum += y_buffer[i];
//        //x_sum += x_buffer[i];
//        //z_sum += z_buffer[i];
//    }

    //int y_filtered = y_sum / FILTER_SIZE;
    //int x_filtered = x_sum / FILTER_SIZE;
    //int z_filtered = z_sum / FILTER_SIZE;

    //UART_PRINT("Filtered X: %d  Y: %d  Z: %d\n\r", x_filtered, y_filtered, z_filtered);
    UART_PRINT("Filtered Y: %d \n\r", y_raw);

    float g_per_lsb = 2.0f / 128.0f; // LSB to g conversion
    float accel_y_g = y_raw * g_per_lsb;
    float accel_y_ms2 = accel_y_g * 9.81f;

    acc = accel_y_ms2;

    //float dt = timer3 * 1e-6f;
    //speed += acc * dt;
    //timer3 = timer3/1000;
    //speed = speed + acc*((float)timer3)/1000000;
    UART_PRINT("Timer: %d m/s^2\n\r", timer3);
    //* (float)(timer3/1000000);
    timer3 = 0;


    UART_PRINT("Acceleration Y: %.2f m/s^2\n\r", accel_y_ms2);
    UART_PRINT("speed Y: %.2f m/s^2\n\r", speed);
    /*
    UART_PRINT("Acceleration Y: %.2f m/s^2\n\r", accel_y_ms2);

    speed_accelerometer = speed_accelerometer + accel_y_ms2;

    UART_PRINT("speed Y: %.2f m/s^2\n\r", speed_accelerometer);

    //fillScreen(BLACK);
    setTextColor(WHITE, BLACK);
    setCursor(0,0);
    sprintf(acceleration, "%f", accel_y_ms2);
    outputStr("Acceleration: ",1);
    outputStr(acceleration,1);
    outputStr(" m/s^2",1);
    */

}

//*****************************************************************************
//
//!    main function demonstrates the use of the timers to generate
//! periodic interrupts.
//!
//! \param  None
//!
//! \return none
//
//*****************************************************************************
int main(void)
{
    long lRetVal = -1;
    //
    // Initialize board configurations
    BoardInit();
    //
    // Pinmuxing for LEDs
    //

    MAP_IntMasterEnable();
    PRCMCC3200MCUInit();
    PinMuxConfig();
    I2C_IF_Open(I2C_MASTER_MODE_FST);
    PinMuxConfig();
    InitPWMModules();






    //
    //our code
    //

//    // SPI setup
    MAP_PRCMPeripheralClkEnable(PRCM_GSPI, PRCM_RUN_MODE_CLK);
    MAP_SPIReset(GSPI_BASE);
    MAP_SPIConfigSetExpClk(
        GSPI_BASE,
        MAP_PRCMPeripheralClockGet(PRCM_GSPI),
        1000000,
        SPI_MODE_MASTER,
        SPI_SUB_MODE_0,
       (SPI_SW_CTRL_CS | SPI_4PIN_MODE | SPI_TURBO_OFF | SPI_CS_ACTIVELOW | SPI_WL_8)
    );
    MAP_SPIEnable(GSPI_BASE);
//
//
//    // Pulse reset using direct writes
    GPIOPinWrite(GPIOA0_BASE, 0x8, 0x00);
    UtilsDelay(800000);
    GPIOPinWrite(GPIOA0_BASE, 0x8, 0x01);
    UtilsDelay(800000);
//
//    // OLED init and test

    Adafruit_Init();
    //UARTEnable(UARTA0);

    GPIO_IF_ConfigureNIntEnable(GPIOA0_BASE, 0x1, GPIO_FALLING_EDGE, falling_edge_handler);



    // Base address for first timer
    //
    g_ulBase = TIMERA0_BASE;

    // Base address for second timer
    //
    //g_ulRefBase = TIMERA1_BASE;

    //
    // Configuring the timers
    //
    Timer_IF_Init(PRCM_TIMERA0, g_ulBase, TIMER_CFG_PERIODIC, TIMER_A, 0);
    //
    // Setup the interrupts for the timer timeouts.
    //
    Timer_IF_IntSetup(g_ulBase, TIMER_A, TimerBaseIntHandler);
    //
    // Turn on the timers feeding values in uSec
    //
    Timer_IF_Start(g_ulBase, TIMER_A, 1);
    //
    // Loop forever while the timers run.
    //
    InitTerm();
    ClearTerm();
    Message("My terminal works!\n\r");

    initScreen();
    Message("Screen Initialized!\n\r");



//// initialize global default app configuration
//    g_app_config.host = SERVER_NAME;
//    g_app_config.port = GOOGLE_DST_PORT;
//
//    //Connect the CC3200 to the local access point
//    lRetVal = connectToAccessPoint();
//    //Set time so that encryption can be used
//    lRetVal = set_time();
//    if(lRetVal < 0) {
//        UART_PRINT("Unable to set time in the device");
//        LOOP_FOREVER();
//    }
//    //Connect to the website with TLS encryption
//    lRetVal = tls_connect();
//    if(lRetVal < 0) {
//        ERR_PRINT(lRetVal);
//    }

    acc = 0,0;
    speed = 0,0;
    snprintf(acc_str, MAX_MSG_LEN, "%.2f\0", acc);
    snprintf(speed_str, MAX_MSG_LEN, "%.2f\0", speed);
    outputStr(acc_str, 0);
    outputStr(speed_str, 1);

//*******************************************************************************//
//    int iLoopCnt;
//
//            //
//            // RYB - Update the duty cycle of the corresponding timers.
//            // This changes the brightness of the LEDs appropriately.
//            // The timers used are as per LP schematics.
//            //
//            for(iLoopCnt = 0; iLoopCnt < 255; iLoopCnt++)
//            {
//                UpdateDutyCycle(TIMERA2_BASE, TIMER_B, iLoopCnt);
//                UpdateDutyCycle(TIMERA3_BASE, TIMER_B, iLoopCnt);
//                UpdateDutyCycle(TIMERA3_BASE, TIMER_A, iLoopCnt);
//                MAP_UtilsDelay(800000);
//            }



//*******************************************************************************//





    while(FOREVER)
    {

        acc_prev = acc;
        speed_prev = speed;
        //if(timer3 > 100000){
        accelerometer();
        //}


        if(timer4 > 50000){
            timer4 = 0;
            if(acc - acc_prev > 0.01 || acc - acc_prev < -0.01){
                eraseValue(acc_str, 1);
                snprintf(acc_str, MAX_MSG_LEN, "%.2f\0", acc);
                outputStr(acc_str, 1);
            }

            if(speed - speed_prev > 0.01 || speed - speed_prev < -0.01){
                eraseValue(speed_str, 0);
                snprintf(speed_str, MAX_MSG_LEN, "%.2f\0", speed);
                outputStr(speed_str, 0);
            }
        }

        if(convert_time_to_bits){
            Message("Bitmask: \n\r");
            Report("%u", bitmask);
            switch(bitmask){
                case BUTTON_UP:
                    //UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 80);
                    //GPIO_IF_Set(25, GPIOA3_BASE, 0x2, 1);
                    //GPIO_IF_Set(9, GPIOA1_BASE, 0x2, 1);
                    drive_forward();
                    break;
                case BUTTON_RIGHT:
                    //UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 255);
                    rotate_right();
                    //Message("Turning Right \n\r");
                    break;
                case BUTTON_LEFT:
                    //UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 255);
                    rotate_left();
                   // Message("Turning Left\n\r");
                    break;
                case BUTTON_DOWN:
                    //UpdateDutyCycle(TIMERA2_BASE, TIMER_B, 80);
                    drive_backward();
                    //Message("Driving backward\n\r");
                    break;
                case BUTTON_OK:
                    motor_stop();
                    //Message("Stopping\n\r");
                    break;
                case BUTTON_TV:
                    http_post(lRetVal);
                    break;
                case BUTTON_ONE:
                    drive_right();
                    break;
                case BUTTON_TWO:
                    drive_left();
                    break;
                default:
                    //Message("did not detect\n\r");
            }
            convert_time_to_bits = false;
        }
    }
}


static int http_post(int iTLSSockID){
    char acSendBuff[512];
    char acRecvbuff[1460];
    char cCLLength[200];
    char* pcBufHeaders;
    int lRetVal = 0;

    pcBufHeaders = acSendBuff;
    strcpy(pcBufHeaders, POSTHEADER);
    pcBufHeaders += strlen(POSTHEADER);
    strcpy(pcBufHeaders, HOSTHEADER);
    pcBufHeaders += strlen(HOSTHEADER);
    strcpy(pcBufHeaders, CHEADER);
    pcBufHeaders += strlen(CHEADER);
    strcpy(pcBufHeaders, "\r\n\r\n");

    snprintf(DATA1, DATA1_LENGTH,
        "{"
            "\"state\": {"
                "\"desired\": {"
                    "\"message\": \"%.2f\","
                    "\"default\": \"This is the default field.\""
                "}"
            "}"
        "}", acc);

    int dataLength = strlen(DATA1);

    strcpy(pcBufHeaders, CTHEADER);
    pcBufHeaders += strlen(CTHEADER);
    strcpy(pcBufHeaders, CLHEADER1);

    pcBufHeaders += strlen(CLHEADER1);
    sprintf(cCLLength, "%d", dataLength);

    strcpy(pcBufHeaders, cCLLength);
    pcBufHeaders += strlen(cCLLength);
    strcpy(pcBufHeaders, CLHEADER2);
    pcBufHeaders += strlen(CLHEADER2);

    strcpy(pcBufHeaders, DATA1);
    pcBufHeaders += strlen(DATA1);

    int testDataLength = strlen(pcBufHeaders);

    UART_PRINT(acSendBuff);


    //
    // Send the packet to the server */
    //
    lRetVal = sl_Send(iTLSSockID, acSendBuff, strlen(acSendBuff), 0);
    if(lRetVal < 0) {
        UART_PRINT("POST failed. Error Number: %i\n\r",lRetVal);
        sl_Close(iTLSSockID);
        GPIO_IF_LedOn(MCU_RED_LED_GPIO);
        return lRetVal;
    }
    lRetVal = sl_Recv(iTLSSockID, &acRecvbuff[0], sizeof(acRecvbuff), 0);
    if(lRetVal < 0) {
        UART_PRINT("Received failed. Error Number: %i\n\r",lRetVal);
        //sl_Close(iSSLSockID);
        GPIO_IF_LedOn(MCU_RED_LED_GPIO);
           return lRetVal;
    }
    else {
        acRecvbuff[lRetVal+1] = '\0';
        UART_PRINT(acRecvbuff);
        UART_PRINT("\n\r\n\r");
    }

    return 0;
}


static int http_get(int iTLSSockID){
    char acSendBuff[512];
    char acRecvbuff[1460];
    char* pcBufHeaders;
    int lRetVal = 0;

    pcBufHeaders = acSendBuff;
    strcpy(pcBufHeaders, GETHEADER);
    pcBufHeaders += strlen(GETHEADER);
    strcpy(pcBufHeaders, HOSTHEADER);
    pcBufHeaders += strlen(HOSTHEADER);
    strcpy(pcBufHeaders, CHEADER);
    pcBufHeaders += strlen(CHEADER);
    strcpy(pcBufHeaders, "\r\n\r\n");

    //
    // Send the packet to the server */
    //
    lRetVal = sl_Send(iTLSSockID, acSendBuff, strlen(acSendBuff), 0);
    if(lRetVal < 0) {
        UART_PRINT("POST failed. Error Number: %i\n\r",lRetVal);
        sl_Close(iTLSSockID);
        GPIO_IF_LedOn(MCU_RED_LED_GPIO);
        return lRetVal;
    }
    lRetVal = sl_Recv(iTLSSockID, &acRecvbuff[0], sizeof(acRecvbuff), 0);
    if(lRetVal < 0) {
        UART_PRINT("Received failed. Error Number: %i\n\r",lRetVal);
        //sl_Close(iSSLSockID);
        GPIO_IF_LedOn(MCU_RED_LED_GPIO);
           return lRetVal;
    }
    else {
        acRecvbuff[lRetVal+1] = '\0';
        strcpy(shadowJson, acRecvbuff);
        UART_PRINT(acRecvbuff);
        UART_PRINT("\n\r\n\r");
    }

    return 0;
}
//*****************************************************************************
//
// Close the Doxygen group.
//! @}
//
//*****************************************************************************
