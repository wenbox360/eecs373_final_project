/*
 * lidar.c
 *
 *  Created on: Nov 20, 2025
 *      Author: darrendong
 */

#include "lidar.h"
#include "lcd.h"
#include <stdio.h>

int new_scan_flag = false;
uint16_t* f = pingframe;

const uint8_t express_scan[9] = {
	        0xA5, 0x82,
	        0x05,                    // Payload length
	        0x00,                    // working_mode (0 for legacy express)
	        0x00, 0x00,             // working_flags
	        0x00, 0x00,             // param
	        0x22                     // Checksum
	    };

const uint8_t stop[2] = {
	        0xA5, 0x25
	    };

uint8_t prev_packet[84];
extern bool has_prev_packet;
float prev_start_angle = 0;

//float angle_diff(float angle1, float angle2) {
//    if (angle1 <= angle2) {
//        return angle2 - angle1;
//    } else {
//        return 360.0f + angle2 - angle1;
//    }
//}

void send_stop_command(UART_HandleTypeDef* huart_addr) {
	HAL_UART_Transmit(huart_addr, stop, sizeof(stop), HAL_MAX_DELAY);
}



void send_express_scan_command(UART_HandleTypeDef* huart_addr) {
	HAL_UART_Transmit(huart_addr, express_scan, sizeof(express_scan), HAL_MAX_DELAY);
}


void decode_express_capsule(uint8_t* capsule_data) {
    // Express scan DATA packets (84 bytes total):
    // Bytes 0-1: sync1/sync2 with embedded checksum
    // Bytes 2-3: start_angle (15 bits) + new_scan flag (1 bit)
    // Bytes 4-83: 16 cxabins (5 bytes each) with distance and angle data

    // Extract start angle from bytes 2-3 (matches Python: packet[2] + ((packet[3] & 0b01111111) << 8)) / 64)
    uint16_t start_angle_q6 = capsule_data[2] + ((capsule_data[3] & 0x7F) << 8);
    float current_start_angle = start_angle_q6 / 64.0f;
    bool new_scan = (capsule_data[3] >> 7) != 0;


    if (new_scan) {
        printf("=== NEW SCAN START (angle: %.1f) ===\n", current_start_angle);
        new_scan_flag = true;
        if (f == pingframe) f = pongframe;
        else if (f == pongframe) f = pingframe;
    }

    // Process PREVIOUS packet if we have it (need current for angle interpolation)
    if (has_prev_packet) {
        uint16_t prev_start_angle_q6 = prev_packet[2] + ((prev_packet[3] & 0x7F) << 8);
        float prev_start_angle = prev_start_angle_q6 / 64.0f;

        // Calculate angle difference between packets (modulo 360)
        float new_angle = current_start_angle;
        float angle_diff = fmodf((new_angle - prev_start_angle + 360.0f), 360.0f);

        // Process 16 cabins from previous packet (80 bytes total, 5 bytes per cabin)
        // Python code: for i in range(0,80,5)
        for (int i = 0; i < 80; i += 5) {
            // Each cabin contains 2 measurements
            // Python indexes: packet[i+4], packet[i+5], packet[i+6], packet[i+7], packet[i+8]

            // ===== First measurement =====
            // Distance: (packet[i+4] >> 2) + (packet[i+5] << 6)
            // This extracts a 14-bit value in quarter-millimeters
            uint16_t dist1_raw = (prev_packet[i+4] >> 2) + (prev_packet[i+5] << 6);

            // Angle offset: ((packet[i+8] & 0x0F) + ((packet[i+4] & 0x01) << 4)) / 8 * sign
            // Sign lookup: sign = {0: 1, 1: -1}, key = (packet[i+4] & 0x02) >> 1
            uint8_t angle_offset1_raw = (prev_packet[i+8] & 0x0F) + ((prev_packet[i+4] & 0x01) << 4);
            uint8_t sign_bit1 = (prev_packet[i+4] & 0x02) >> 1;
            float angle_offset1 = (angle_offset1_raw / 8.0f) * (sign_bit1 ? -1.0f : 1.0f);

            // Trame number (1-32): first measurement of cabin i/5 is at position (i/5)*2 + 1
            int trame1 = (i / 5) * 2 + 1;

            // Python formula: angle = (start_angle + ((new_angle - start_angle) % 360)/32*trame - angle_offset) % 360
            float angle1 = fmodf((prev_start_angle + (angle_diff / 32.0f) * trame1 - angle_offset1 + 360.0f), 360.0f);

            // New scan detection: (new_angle < start_angle) & (trame == 1)
            bool sync1 = (new_angle < prev_start_angle) && (trame1 == 1);

            // Convert from quarter-millimeters to millimeters
            float dist1_mm = dist1_raw / 4.0f;

//            printf("%s theta: %06.1f Dist: %08.2f Q: %d\n",
//                   sync1 ? "S " : "  ", angle1, dist1_mm, 47);


            // ===== Second measurement =====
            // Distance: (packet[i+6] >> 2) + (packet[i+7] << 6)
            uint16_t dist2_raw = (prev_packet[i+6] >> 2) + (prev_packet[i+7] << 6);

            // Angle offset: ((packet[i+8] >> 4) + ((packet[i+6] & 0x01) << 4)) / 8 * sign
            uint8_t angle_offset2_raw = (prev_packet[i+8] >> 4) + ((prev_packet[i+6] & 0x01) << 4);
            uint8_t sign_bit2 = (prev_packet[i+6] & 0x02) >> 1;
            float angle_offset2 = (angle_offset2_raw / 8.0f) * (sign_bit2 ? -1.0f : 1.0f);

            int trame2 = (i / 5) * 2 + 2;

            float angle2 = fmodf((prev_start_angle + (angle_diff / 32.0f) * trame2 - angle_offset2 + 360.0f), 360.0f);

            bool sync2 = (new_angle < prev_start_angle) && (trame2 == 1);

            float dist2_mm = dist2_raw / 4.0f;

            //            printf("%s theta: %06.1f Dist: %08.2f Q: %d\n",
            //                   sync2 ? "S " : "  ", angle2, dist2_mm, 47);

            DrawPoint(angle1, dist1_mm, f);
            DrawPoint(angle2, dist2_mm, f);
        }
    }

    // Buffer current packet for next iteration
    memcpy(prev_packet, capsule_data, 84);
    has_prev_packet = true;
}
