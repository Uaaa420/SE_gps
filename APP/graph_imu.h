#ifndef _GRAPH_IMU_H
#define _GRAPH_IMU_H

#include <stdint.h>

float Acc2pitch(const signed short accData[3]);
float Acc2roll(const signed short accData[3]);

/* Callers must serialize access to the LCD and the curve history. */
void LCD_DrawBar(uint16_t Xpos, uint16_t Ypos, uint16_t Width, uint16_t Height,
                 int16_t sample, const char *title, uint32_t barColor);

void LCD_DrawCurve3(uint16_t Xpos, uint16_t Ypos, uint16_t Width,
                    uint16_t Height, int16_t sample1, int16_t sample2,
                    int16_t sample3, const char *title);

/* Initialize the two foreground buffers in SDRAM after the background buffer.
 */
void LCD_InitAttitude(void);

/* Draw the attitude display and leave the background layer selected.
   Supply pitch in [-90, 90] degrees and roll in degrees. */
void LCD_DrawAcctitude(float pitchDegrees, float rollDegrees);
#define ATTITUDE_Y 20
#define ATTITUDE_WIDTH 240
#define ATTITUDE_HEIGHT 240

/* Draw a 180-degree tape centered on the clockwise heading in degrees from
 * north. */
void LCD_DrawHeading(float headingDegrees);
#define HEADING_Y 260
#define HEADING_WIDTH 240
#define HEADING_HEIGHT 60

#endif /* LIBGRAPH_IMU_H */
