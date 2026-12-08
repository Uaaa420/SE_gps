
#include "mi_app.h"

//************************************************************* */
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
PUTCHAR_PROTOTYPE {
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

//************************************************************* */

//==================================================================
void StartTarea1(void *argument) { // configuración del sistema

  BSP_SDRAM_Init();
  BSP_LCD_Init();
  //-------------------------------------------------------------

  BSP_LCD_LayerDefaultInit(LCD_BACKGROUND_LAYER, LCD_FRAME_BUFFER);
  BSP_LCD_LayerDefaultInit(LCD_FOREGROUND_LAYER, LCD_FRAME_BUFFER);
  BSP_LCD_SelectLayer(LCD_FOREGROUND_LAYER);
  BSP_LCD_DisplayOn();
  BSP_LCD_Clear(LCD_COLOR_BLACK);

  //-------------------------------------------------------------
  pcf8574_init();
  MPU9250_Init();
  LCD_InitAttitude();

  osThreadExit();
}

//==================================================================
void StartTarea2(void *argument) {

  osDelay(1000); // Espera a que se inicialice la pantalla
  //-------------------------------------------------------------
  //-------------------------------------------------------------
  BSP_LCD_SetFont(&Font16);
  BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
  BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
  BSP_LCD_DisplayStringAtLine(15, (uint8_t *)"TEST de GRAPH IMU");
  BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
  BSP_LCD_DisplayStringAtLine(16, (uint8_t *)"Instrumentos Vuelo");

  osDelay(1000);

  //-------------------------------------------------------------

  for (;;) {
    // BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
    // BSP_LCD_FillRect(130, 110, 50, 40);
    // osDelay(200);
    // BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
    // BSP_LCD_FillRect(130, 110, 50, 40);
    // osDelay(200);
    osDelay(1000);
  }
}
//==================================================================

void StartTarea3(void *argument) {

#define RXBUFFERSIZE 70
#define GPS_FRAME_SIZE 68

  uint8_t rxbuffer[RXBUFFERSIZE] = {0};

  osDelay(1000);

  for (;;) {

    HAL_UART_Receive(&huart5, rxbuffer, GPS_FRAME_SIZE, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, rxbuffer, GPS_FRAME_SIZE, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t *)"\n\r", 2, HAL_MAX_DELAY);
    memset(rxbuffer, 0, RXBUFFERSIZE); //(borrado del buffer)
  }
}

//==================================================================

void StartTarea4(void *argument) {
  int num = 0;

  for (;;) {
    osDelay(1000);
    pcf8574_clr();
    pcf8574_cursor(0, 0);
    pcf8574_send_string("Demo Texto LCD");
    pcf8574_cursor(1, 0);
    pcf8574_send_string("Mensaje No: ");
    pcf8574_send_integer(num);
    num++;
  }
}

//==================================================================

int16_t AccData[3], GyroData[3], MagData[3];

void StartTarea5(void *argument) { // de momento no usamos Tarea5
  // uint16_t counter = 0;

  // osDelay(3000);
  // BSP_LCD_Clear(LCD_COLOR_BLACK);

  while (1) {
    /*  DESACTIVADO POR CONFLICTO CON EL DISPLAY: NO HAY EXCLUSION NMUTUA
    MPU9250_GetData(AccData, MagData, GyroData);

    LCD_DrawBar(2, 23, 76, 167, AccData[0], "AccData[0]", LCD_COLOR_RED);
    LCD_DrawBar(82, 23, 76, 167, AccData[1], "AccData[1]", LCD_COLOR_DARKGREEN);
    LCD_DrawBar(162, 23, 76, 167, AccData[2], "AccData[2]", LCD_COLOR_BLUE);

    LCD_DrawCurve3(2, 200, 230, 120, GyroData[0], GyroData[1], GyroData[2],
                   "GyroData xyz");

    printf("%04d: %08d;%08d;%08d\n\r", counter, (int16_t)AccData[0],
           (int16_t)AccData[1], (int16_t)AccData[2]);
    //     (int16_t)GyroData[0], (int16_t)GyroData[1], (int16_t)GyroData[2],
    //     (int16_t)MagData[0],  (int16_t)MagData[1],  (int16_t)MagData[2]);

    HAL_Delay(100);
    counter++;
    */

    osDelay(5000);
  }
}

//==================================================================
// de momento no usamos Tarea6
//==================================================================

void StartTarea6(void *argument) {

  float pitch, roll, heading = 0.0f;
  int32_t paso = 4;

  osDelay(2000);
  BSP_LCD_Clear(LCD_COLOR_BLACK);

  while (1) {

    LCD_DrawAcctitude(pitch, roll);
    LCD_DrawHeading(heading);

    // valores de prueba para ver el funcionamiento de los instrumentos
    //----------------------------------------------------------------
    roll += paso;
    if (roll >= 40.0f || roll <= -40.0f) {
      paso = -paso;
    }
    heading += 1;
    if (heading >= 360.0f)
      heading = 0;
    // -----------------------------------------------------------------

    osDelay(100);
  }
}

//==================================================================
