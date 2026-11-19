#ifndef TIMER_TYPES_H__
#define TIMER_TYPES_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct 
{
    uint16_t REF; 
    uint16_t ACK_BLE; 
    uint16_t DEFAULT;
    uint16_t REQUEST;
    uint16_t POWER_SAVE;

} timer_int_t;

extern timer_int_t TIMER_INT;

typedef struct
{
    struct 
    {
        uint16_t STAND;
        uint16_t MOTION;

        uint16_t SLEEP_MODE_1;
        uint16_t SLEEP_MODE_2;
        uint16_t SLEEP_MODE_3;

    } SEND_TAG;

    struct 
    {

        uint16_t MODE_1;
        uint16_t MODE_2;
        uint16_t MODE_3;

    } SLEEP;

    struct 
    {

        uint16_t OFF;

    } MOTION;

    struct 
    {

        uint16_t UPDATE_DEFAULT;
        uint16_t UPDATE_HIGH;

        uint16_t INCREASE;
        uint16_t DECREASE;

    } BATT;

    struct 
    {

      uint16_t LED;

    } UART;

    struct 
    {

        uint16_t BLINK;
        uint16_t BLINK_MS;

    } LED1;

    struct 
    {

      uint16_t MODE;

    } AIRPLAN;

} timer_t;

extern timer_t TIMER_T;

#endif // TIMER_TYPES_H__