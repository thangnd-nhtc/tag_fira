#ifndef UWB_FRAME_H__
#define UWB_FRAME_H__

#include "app_error.h"

#include <stdint.h>
#include <stdbool.h>
#include <deca_spi.h>
#include <deca_device_api.h>

#include "define_TRILE.h"

typedef struct
{
    uint32_t Des;                // Dia chi Dich
    uint32_t Src;                // Dia chi Nguon
    volatile uint32_t Packet_Id; // Packet_Id

    union
    {
        uint32_t U32_Init[4];

        /* Goi tin SYNC -------------------------*/
        struct
        {
          uint8_t Ts[5]; // Timestamp
        } SYNC;          // 4bytes

        /* Goi tin DISTANCE ---------------------*/
        struct
        {
          uint32_t Dis;
        } DIST; // 4bytes

        /* Goi tin Two-way ----------------------*/
        struct
        {
          struct
          {
            uint8_t poll_tx[5];  // poll_tx_ts
            uint8_t resp_rx[5];  // resp_rx_ts
            uint8_t final_tx[5]; // final_tx_ts
          } TIME_STAMP;

          uint8_t Cmd; //'N'(Normal), 'D'(Distance)

        } DS_TWR;      // 5*3 + 1 = 16

        /* Goi tin TAG ----------------------------*/
        struct
        {
            // Type data TAG
            uint8_t Type;    // Type data TAG
            uint8_t Battery; // Battery
            uint8_t Motion;  // Motion
            uint8_t Button;  // Button

            union
            {
                uint32_t U32_Init[3];

                struct
                {
                    uint16_t Version;
                    uint16_t Temp;
                    uint32_t Hi_MAC;
                    uint32_t Low_MAC;
                } ETAG; /* Du lieu TAG */

                struct
                {
                    uint8_t Temper;
                    uint8_t Humi;
                    uint8_t Vibra;
                } SOLUT; /* Du lieu tuy bien cho khach hang */

                struct
                {
                    uint16_t Temper;
                    uint32_t Pressure;
                } DPS422; /* Du lieu tuy bien cho cam bien DPS422 */

            } Custom;

        } TAG; // 1+1+1+1+8*3 = 16bytes

    } Data;  // 12

    uint8_t Cmd;

    // dw_command Cmd;
    uint8_t TypeDev; // Type Device
    uint16_t DCRC;   // Luon du phong 2 byte CRC cho bo dem du lieu

} tag_frame_t;

extern volatile tag_frame_t tx_tag;

void send_tx_tag_msg(uint32_t time_ms);

#endif // UWB_FRAME_H__