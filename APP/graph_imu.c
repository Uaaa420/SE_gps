
#include "graph_imu.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f429i_discovery_lcd.h"

// ==============================================================================================

typedef struct {
  uint32_t address;
  bool warningVisible;
} LCD_InstrumentBuffer;

typedef struct {
  int left;
  int top;
  int width;
  int height;
} LCD_InstrumentArea;

// ==============================================================================================

static LCD_InstrumentBuffer instrumentBuffers[2];
static unsigned int instrumentFrontIndex;
static LCD_InstrumentArea attitudeArea;
static LCD_InstrumentArea headingArea;
static const LCD_InstrumentArea *lastDrawnArea;
static bool attitudeWarningActive;
static uint32_t attitudeWarningStartMs;
static const char attitudeWarningText[] = "WARNING";
static const uint32_t instrumentCaseColor = 0xFF222426;
enum {
  ATTITUDE_MAX_PITCH = 90,
  ATTITUDE_WARNING_LENGTH = sizeof attitudeWarningText - 1
};
static const float radiansPerDegree = 0.01745329252f;
static const float attitudePitchScale = 0.95f / ATTITUDE_MAX_PITCH;

// ==============================================================================================

static Point LCD_AttitudePoint(Point center, float along, float down, float sine, float cosine);
static void LCD_DrawAttitudeNumber(Point center, unsigned int degrees, uint32_t color);
static void LCD_DrawAttitudePitchScale(Point center, int radius, float pitchOffset,
                                       float sine, float cosine, bool showNumbers);

static void LCD_DrawAttitudeBezelScale(Point center, int bezelRadius, int faceRadius,
                                       bool showNumbers);
static void LCD_DrawAttitudeAircraft(Point center, int radius, uint32_t color);
// ==============================================================================================



static const float degreesPerRadian = 57.29577951f;

float Acc2pitch(const signed short accData[3]) {
  const float ax = accData[0];
  const float ay = accData[1];
  const float az = accData[2];
  return atan2f(ax, sqrtf(ay * ay + az * az)) * degreesPerRadian;
}

float Acc2roll(const signed short accData[3]) {
  return atan2f((float)accData[1], (float)accData[2]) * degreesPerRadian;
}

// ==============================================================================================



void LCD_DrawBar(uint16_t Xpos, uint16_t Ypos, uint16_t Width, uint16_t Height,
                        int16_t sample, const char *title, uint32_t barColor) {
  enum { REFERENCE_WIDTH = 104, REFERENCE_HEIGHT = 228, LIMIT = 16768, VALUE_CHARS = 6 };
  uint16_t panelWidth = Width;
  uint16_t panelHeight = Height;
  int32_t clipped = sample;
  char text[VALUE_CHARS + 1];

  if (Width == 0 || Height == 0 ||
      (uint32_t)Xpos + Width > BSP_LCD_GetXSize() ||
      (uint32_t)Ypos + Height > BSP_LCD_GetYSize()) {
    return;
  }

  /* Fit the original aspect ratio and center it within the requested rectangle. */
  if ((uint32_t)Width * REFERENCE_HEIGHT > (uint32_t)Height * REFERENCE_WIDTH) {
    panelWidth = (uint32_t)Height * REFERENCE_WIDTH / REFERENCE_HEIGHT;
  } else {
    panelHeight = (uint32_t)Width * REFERENCE_HEIGHT / REFERENCE_WIDTH;
  }

  const uint16_t panelX = Xpos + (Width - panelWidth) / 2;
  const uint16_t panelY = Ypos + (Height - panelHeight) / 2;
  const uint16_t axisX = panelX + 50U * panelWidth / REFERENCE_WIDTH;
  const uint16_t gridX = axisX + 1;
  const uint16_t gridWidth = 48U * panelWidth / REFERENCE_WIDTH;
  const uint16_t barWidth = 24U * panelWidth / REFERENCE_WIDTH;
  const uint16_t zeroY = panelY + 116U * panelHeight / REFERENCE_HEIGHT;
  const uint16_t halfHeight = 80U * panelHeight / REFERENCE_HEIGHT;
  const uint16_t top = zeroY - halfHeight;
  const uint16_t bottom = zeroY + halfHeight;
  const uint16_t labelX = panelX + 5U * panelWidth / REFERENCE_WIDTH;
  const uint16_t valueY = bottom + 10U * panelHeight / REFERENCE_HEIGHT;
  const uint16_t labelSpace = axisX - labelX;
  sFONT *font = &Font12;

  if (barWidth == 0 || halfHeight < 2) {
    return;
  }

  if (VALUE_CHARS * Font12.Width > labelSpace || Font12.Height > halfHeight / 2) {
    font = &Font8;
  }
  const uint16_t textWidth = VALUE_CHARS * font->Width;
  const bool showTickLabels = textWidth <= labelSpace && font->Height <= halfHeight / 2;

  if (clipped > LIMIT) {
    clipped = LIMIT;
  } else if (clipped < -LIMIT) {
    clipped = -LIMIT;
  }
  const int32_t barHeight = clipped * halfHeight / LIMIT;

  BSP_LCD_SetBackColor(LCD_COLOR_LIGHTGRAY);
  BSP_LCD_SetTextColor(LCD_COLOR_LIGHTGRAY);
  BSP_LCD_FillRect(panelX, panelY, panelWidth, panelHeight);
  BSP_LCD_SetTextColor(LCD_COLOR_BLACK);

  const uint16_t titleY = panelY + 6U * panelHeight / REFERENCE_HEIGHT;
  const uint16_t tickLabelMargin = showTickLabels ? font->Height / 2 : 0;
  if (title != NULL && titleY + Font12.Height + tickLabelMargin <= top) {
    const uint16_t maxTitleLength = panelWidth / Font12.Width;
    uint16_t titleLength = 0;
    while (titleLength < maxTitleLength && title[titleLength] != '\0') {
      ++titleLength;
    }

    uint16_t titleX = panelX + (panelWidth - titleLength * Font12.Width) / 2;
    BSP_LCD_SetFont(&Font12);
    for (uint16_t i = 0; i < titleLength; ++i) {
      const uint8_t glyph = (uint8_t)title[i];
      BSP_LCD_DisplayChar(titleX, titleY, glyph >= ' ' && glyph <= '~' ? glyph : '?');
      titleX += Font12.Width;
    }
  }

  BSP_LCD_SetFont(font);
  BSP_LCD_FillRect(axisX, top, 1, bottom - top + 1);

  for (int tick = -2; tick <= 2; ++tick) {
    const uint16_t tickY = zeroY + tick * halfHeight / 2;
    BSP_LCD_SetTextColor(tick == 0 ? LCD_COLOR_DARKGRAY : LCD_COLOR_WHITE);
    BSP_LCD_FillRect(gridX, tickY, gridWidth, 1);

    if (showTickLabels) {
      snprintf(text, sizeof text, "%6d", -tick * (LIMIT / 2));
      BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
      BSP_LCD_DisplayStringAt(labelX, tickY - font->Height / 2, (uint8_t *)text, LEFT_MODE);
    }
  }

  if (barHeight != 0) {
    const uint16_t barX = gridX + (gridWidth - barWidth) / 2;
    const uint16_t barY = barHeight > 0 ? zeroY - barHeight : zeroY + 1;
    const uint16_t length = barHeight > 0 ? barHeight : -barHeight;

    BSP_LCD_SetTextColor(barColor);
    BSP_LCD_FillRect(barX, barY, barWidth, length);
  }

  if (textWidth <= panelWidth && valueY + font->Height <= panelY + panelHeight) {
    const uint16_t valueX = panelX + (panelWidth - textWidth) / 2;
    snprintf(text, sizeof text, "%6d", (int)sample);
    BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
    BSP_LCD_DisplayStringAt(valueX, valueY, (uint8_t *)text, LEFT_MODE);
  }
}
//==============================================================================================
void LCD_DrawCurve3(uint16_t Xpos, uint16_t Ypos, uint16_t Width, uint16_t Height,
                           int16_t sample1, int16_t sample2, int16_t sample3, const char *title) {
  enum {
    AXES = 3,
    HISTORY_LENGTH = 240,
    PIXELS_PER_SAMPLE = 5,
    LIMIT = 16768,
    TOP_MARGIN = 18,
    BOTTOM_MARGIN = 4,
    GRID_ROWS = 8,
    GRID_COLUMNS = 12
  };
  static const uint32_t colors[AXES] = { LCD_COLOR_RED, LCD_COLOR_GREEN, LCD_COLOR_LIGHTBLUE };
  static int16_t history[AXES][HISTORY_LENGTH];
  static uint16_t next;
  static uint16_t count;
  const int16_t samples[AXES] = { sample1, sample2, sample3 };
  const uint16_t leftMargin = 6U * Font8.Width + 4U;

  if (Width < leftMargin + 2U || Height < TOP_MARGIN + BOTTOM_MARGIN + 2U * Font8.Height + 1U ||
      (uint32_t)Xpos + Width > BSP_LCD_GetXSize() ||
      (uint32_t)Ypos + Height > BSP_LCD_GetYSize()) {
    return;
  }

  const uint16_t plotX = Xpos + leftMargin;
  const uint16_t plotTop = Ypos + TOP_MARGIN;
  const uint16_t plotWidth = Width - leftMargin;
  const uint16_t plotHeight = Height - TOP_MARGIN - BOTTOM_MARGIN;
  const uint16_t columns = plotWidth > GRID_COLUMNS ? GRID_COLUMNS : plotWidth - 1U;
  const uint16_t legendStep = 2U * Font8.Width;
  const uint16_t titleWidth = Width - AXES * legendStep;

  for (uint16_t axis = 0; axis < AXES; ++axis) {
    int16_t sample = samples[axis];
    if (sample > LIMIT) {
      sample = LIMIT;
    } else if (sample < -LIMIT) {
      sample = -LIMIT;
    }
    history[axis][next] = sample;
  }
  next = (next + 1U) % HISTORY_LENGTH;
  if (count < HISTORY_LENGTH) {
    ++count;
  }

  BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
  BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
  BSP_LCD_FillRect(Xpos, Ypos, Width, Height);

  if (title != NULL) {
    const uint16_t maxLength = titleWidth / Font12.Width;
    uint16_t length = 0;
    while (length < maxLength && title[length] != '\0') {
      ++length;
    }

    const uint16_t titleX = Xpos + (titleWidth - length * Font12.Width) / 2U;
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    for (uint16_t i = 0; i < length; ++i) {
      const uint8_t glyph = (uint8_t)title[i];
      BSP_LCD_DisplayChar(titleX + i * Font12.Width, Ypos + 2U,
                          glyph >= ' ' && glyph <= '~' ? glyph : '?');
    }
  }

  BSP_LCD_SetFont(&Font8);
  for (uint16_t axis = 0; axis < AXES; ++axis) {
    BSP_LCD_SetTextColor(colors[axis]);
    BSP_LCD_DisplayChar(Xpos + titleWidth + axis * legendStep, Ypos + 4U, 'X' + axis);
  }

  BSP_LCD_SetTextColor(LCD_COLOR_DARKGRAY);
  for (uint16_t column = 0; column <= columns; ++column) {
    const uint16_t x = plotX + (plotWidth - 1U) * column / columns;
    BSP_LCD_FillRect(x, plotTop, 1, plotHeight);
  }

  for (uint16_t row = 0; row <= GRID_ROWS; ++row) {
    const uint16_t y = plotTop + ((plotHeight - 1U) * row + GRID_ROWS / 2U) / GRID_ROWS;
    BSP_LCD_SetTextColor(row == GRID_ROWS / 2 ? LCD_COLOR_GRAY : LCD_COLOR_DARKGRAY);
    BSP_LCD_FillRect(plotX, y, plotWidth, 1);

    if (row == 0 || row == GRID_ROWS / 2 || row == GRID_ROWS) {
      char label[7];
      snprintf(label, sizeof label, "%6d", LIMIT - (int)row * (2 * LIMIT / GRID_ROWS));
      BSP_LCD_SetTextColor(LCD_COLOR_LIGHTGRAY);
      BSP_LCD_DisplayStringAt(Xpos, y - Font8.Height / 2U, (uint8_t *)label, LEFT_MODE);
    }
  }

  /* Read the visible part of the history from oldest to newest. */
  const uint16_t maxVisible = 1U + (plotWidth - 1U) / PIXELS_PER_SAMPLE;
  const uint16_t visible = count < maxVisible ? count : maxVisible;
  const uint16_t first = (next + HISTORY_LENGTH - visible) % HISTORY_LENGTH;
  const uint16_t lastX = plotX + plotWidth - 1U;
  const uint16_t firstX = lastX - (visible - 1U) * PIXELS_PER_SAMPLE;

  for (uint16_t axis = 0; axis < AXES; ++axis) {
    uint16_t index = first;
    uint16_t previousY = plotTop;
    BSP_LCD_SetTextColor(colors[axis]);

    for (uint16_t i = 0; i < visible; ++i) {
      const uint16_t x = firstX + i * PIXELS_PER_SAMPLE;
      const int32_t offset = (int32_t)(LIMIT - history[axis][index]) * (plotHeight - 1U);
      const uint16_t y = plotTop + (offset + LIMIT) / (2 * LIMIT);

      if (i == 0) {
        BSP_LCD_DrawPixel(x, y, colors[axis]);
      } else {
        BSP_LCD_DrawLine(x - PIXELS_PER_SAMPLE, previousY, x, y);
      }
      previousY = y;
      index = (index + 1U) % HISTORY_LENGTH;
    }
  }
}

// ==============================================================================================

static Point LCD_AttitudePoint(Point center, float along, float down, float sine, float cosine) {
  const float x = center.X + along * cosine + down * sine;
  const float y = center.Y - along * sine + down * cosine;
  const Point point = { (int16_t)(x + 0.5f), (int16_t)(y + 0.5f) };
  return point;
}

// ==============================================================================================
static void LCD_DrawAttitudeNumber(Point center, unsigned int degrees, uint32_t color) {
  /* Font8 stores one byte per row. Draw only the foreground pixels. */
  const char digits[] = { '0' + degrees / 10U, '0' };
  const int left = center.X - Font8.Width;
  const int top = center.Y - Font8.Height / 2;

  for (unsigned int i = 0; i < sizeof digits; ++i) {
    const uint8_t *glyph = Font8.table + (digits[i] - ' ') * Font8.Height;
    for (unsigned int row = 0; row < Font8.Height; ++row) {
      for (unsigned int column = 0; column < Font8.Width; ++column) {
        if (glyph[row] & (0x80U >> column)) {
          BSP_LCD_DrawPixel(left + i * Font8.Width + column, top + row, color);
        }
      }
    }
  }
}

// ==============================================================================================

static void LCD_DrawAttitudePitchScale(Point center, int radius, float pitchOffset,
                                       float sine, float cosine, bool showNumbers) {
  enum { PITCH_GRID_LIMIT = 60 };
  const int clipRadius = radius - 1;
  const uint32_t color = 0xFF253A45;
  BSP_LCD_SetTextColor(color);

  for (int degrees = -PITCH_GRID_LIMIT; degrees <= PITCH_GRID_LIMIT; degrees += 5) {
    if (degrees == 0) {
      continue;
    }
    const float down = pitchOffset - degrees * radius * attitudePitchScale;
    if (fabsf(down) >= clipRadius) {
      continue;
    }

    const bool major = degrees % 10 == 0;
    const float visibleHalfWidth = sqrtf(clipRadius * clipRadius - down * down);
    float halfWidth = radius * (major ? 0.22f : 0.13f);
    if (halfWidth > visibleHalfWidth) {
      halfWidth = visibleHalfWidth;
    }
    const Point left = LCD_AttitudePoint(center, -halfWidth, down, sine, cosine);
    const Point right = LCD_AttitudePoint(center, halfWidth, down, sine, cosine);
    BSP_LCD_DrawLine(left.X, left.Y, right.X, right.Y);

    if (major && showNumbers) {
      const float labelOffset = radius * 0.22f + Font8.Width + 3;
      for (int side = -1; side <= 1; side += 2) {
        const Point label = LCD_AttitudePoint(center, side * labelOffset, down, sine, cosine);
        const int x = abs(label.X - center.X) + Font8.Width;
        const int y = abs(label.Y - center.Y) + Font8.Height / 2;
        if (x * x + y * y <= clipRadius * clipRadius) {
          LCD_DrawAttitudeNumber(label, abs(degrees), color);
        }
      }
    }
  }
}
// ==============================================================================================

static void LCD_DrawAttitudeBezelScale(Point center, int bezelRadius, int faceRadius,
                                       bool showNumbers) {
  const uint32_t color = 0xFF4C5257;
  const int tickStart = bezelRadius - 1;
  const int tickEnd = bezelRadius - 4 > faceRadius ? bezelRadius - 4 : faceRadius + 1;
  BSP_LCD_SetTextColor(color);

  for (int degrees = -40; degrees <= 40; degrees += 10) {
    const float angle = degrees * radiansPerDegree;
    const float up = sinf(angle);
    const float across = cosf(angle);
    for (int side = -1; side <= 1; side += 2) {
      const Point start = LCD_AttitudePoint(center, side * tickStart, 0.0f,
                                            side * up, across);
      const Point end = LCD_AttitudePoint(center, side * tickEnd, 0.0f,
                                          side * up, across);
      BSP_LCD_DrawLine(start.X, start.Y, end.X, end.Y);

      if (showNumbers && degrees != 0) {
        const float labelRadius = (bezelRadius + faceRadius) / 2.0f - 1.0f;
        const Point label = LCD_AttitudePoint(center, side * labelRadius, 0.0f,
                                              side * up, across);
        LCD_DrawAttitudeNumber(label, abs(degrees), color);
      }
    }
  }
}

//==============================================================================================

static void LCD_DrawAttitudeAircraft(Point center, int radius, uint32_t color) {
  const int wing = radius * 65 / 100;
  const int elbow = radius * 24 / 100;
  const int tip = radius * 12 / 100;
  const int drop = radius * 12 / 100;
  const int notch = radius * 5 / 100;
  BSP_LCD_SetTextColor(color);

  for (int side = -1; side <= 1; side += 2) {
    for (int offset = 0; offset <= (radius >= 40); ++offset) {
      const int y = center.Y + offset;
      BSP_LCD_DrawLine(center.X + side * wing, y, center.X + side * elbow, y);
      BSP_LCD_DrawLine(center.X + side * elbow, y, center.X + side * tip, y + drop);
      BSP_LCD_DrawLine(center.X, y + drop - notch, center.X + side * notch, y + drop);
    }
  }

  for (int mark = -3; mark <= 3; ++mark) {
    const int x = center.X + mark * radius / 9;
    const int y = center.Y + radius * 83 / 100;
    BSP_LCD_DrawLine(x, y, x, y - radius * (mark % 2 == 0 ? 9 : 5) / 100);
  }
}
// ==============================================================================================

static void LCD_DrawCaseScrews(int left, int top, int width, int height) {
  const int insetX = width / 16;
  const int screwRadius = width < 90 ? 2 : width / 45;
  const int insetY = height / 16 > screwRadius ? height / 16 : screwRadius + 1;
  for (int row = 0; row <= 1; ++row) {
    const int y = top + (row == 0 ? insetY : height - 1 - insetY);
    for (int column = 0; column <= 1; ++column) {
      const int x = left + (column == 0 ? insetX : width - 1 - insetX);
      BSP_LCD_SetTextColor(0xFF86898B);
      BSP_LCD_FillCircle(x, y, screwRadius);
      BSP_LCD_SetTextColor(0xFF323639);
      BSP_LCD_DrawLine(x - screwRadius + 1, y + 1, x + screwRadius - 1, y - 1);
    }
  }
}

static void LCD_DrawAttitudeCase(int left, int top, int size, Point center, int faceRadius) {
  const int bezelRadius = size * 45 / 100;
  const int shadowRadius = faceRadius + (size >= 80 ? 3 : 1);

  for (int y = 0; y < size; ++y) {
    const int dy = top + y - center.Y;
    const int dySquared = dy * dy;
    const uint32_t shade = 196U - 76U * y / size;
    const uint32_t metal = 0xFF000000U | (shade << 16) | ((shade + 6U) << 8) | (shade + 10U);
    for (int x = 0; x < size; ++x) {
      const int dx = left + x - center.X;
      const int distanceSquared = dx * dx + dySquared;
      uint32_t color = instrumentCaseColor;
      if (distanceSquared <= faceRadius * faceRadius) {
        color = LCD_COLOR_BLACK;
      } else if (distanceSquared <= (faceRadius + 1) * (faceRadius + 1)) {
        color = 0xFFB5C3CA;
      } else if (distanceSquared <= shadowRadius * shadowRadius) {
        color = 0xFF697780;
      } else if (distanceSquared <= (bezelRadius - 1) * (bezelRadius - 1)) {
        color = metal;
      } else if (distanceSquared <= bezelRadius * bezelRadius) {
        color = 0xFF555B60;
      }
      BSP_LCD_DrawPixel(left + x, top + y, color);
    }
  }

  BSP_LCD_SetTextColor(0xFF47484B);
  BSP_LCD_DrawRect(left, top, size - 1, size - 1);
  if (size >= 80) {
    LCD_DrawCaseScrews(left, top, size, size);
  }

  LCD_DrawAttitudeBezelScale(center, bezelRadius, faceRadius, size >= 140);
  LCD_DrawAttitudeAircraft(center, faceRadius, 0xFFFFDE45);
}

static void LCD_DrawAttitudeWarning(int centerX, int top, int size, bool visible) {
  sFONT *font = size >= 100 ? &Font16 : &Font8;
  const int textWidth = ATTITUDE_WARNING_LENGTH * font->Width;
  const int x = centerX - textWidth / 2;
  const int y = top + size - font->Height - 4;
  const uint32_t warning = 0xFF921F24;
  BSP_LCD_SetTextColor(visible ? warning : 0U);
  BSP_LCD_FillRect(x - 3, y - 2, textWidth + 6, font->Height + 4);
  if (!visible) {
    return;
  }

  sFONT *const previousFont = BSP_LCD_GetFont();
  const uint32_t previousBack = BSP_LCD_GetBackColor();
  BSP_LCD_SetBackColor(warning);
  BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
  BSP_LCD_SetFont(font);
  for (int i = 0; i < ATTITUDE_WARNING_LENGTH; ++i) {
    BSP_LCD_DisplayChar(x + i * font->Width, y, attitudeWarningText[i]);
  }
  BSP_LCD_SetFont(previousFont);
  BSP_LCD_SetBackColor(previousBack);
}

void LCD_InitAttitude(void) {
  const uint32_t frameBytes = BSP_LCD_GetXSize() * BSP_LCD_GetYSize() * sizeof(uint32_t);
  const uint32_t frontBuffer = LCD_FRAME_BUFFER + frameBytes;
  const uint32_t backBuffer = LCD_FRAME_BUFFER + 2U * frameBytes;
  memset((void *)(uintptr_t)frontBuffer, 0, frameBytes);
  memset((void *)(uintptr_t)backBuffer, 0, frameBytes);
  __DSB();
  BSP_LCD_LayerDefaultInit(LCD_FOREGROUND_LAYER, frontBuffer);

  instrumentBuffers[0] = (LCD_InstrumentBuffer){ .address = frontBuffer };
  instrumentBuffers[1] = (LCD_InstrumentBuffer){ .address = backBuffer };
  instrumentFrontIndex = 0;
  attitudeArea = (LCD_InstrumentArea){ 0 };
  headingArea = (LCD_InstrumentArea){ 0 };
  lastDrawnArea = NULL;
  attitudeWarningActive = false;
}

static void LCD_CopyInstrumentArea(uint32_t source, uint32_t destination,
                                   const LCD_InstrumentArea *area) {
  const uint32_t screenWidth = BSP_LCD_GetXSize();
  const uint32_t *src = (const uint32_t *)(uintptr_t)source;
  uint32_t *dst = (uint32_t *)(uintptr_t)destination;
  for (int y = area->top; y < area->top + area->height; ++y) {
    const uint32_t offset = y * screenWidth + area->left;
    memcpy(dst + offset, src + offset, area->width * sizeof *dst);
  }
}

static LCD_InstrumentBuffer *LCD_SelectDrawingBuffer(const LCD_InstrumentArea *area) {
  enum { RELOAD_TIMEOUT_MS = 50 };
  const uint32_t start = HAL_GetTick();
  /* The previous front buffer is available again after the vertical reload. */
  while ((LTDC->SRCR & LCD_RELOAD_VERTICAL_BLANKING) != 0) {
    if (HAL_GetTick() - start >= RELOAD_TIMEOUT_MS) {
      return NULL;
    }
  }

  const LCD_InstrumentBuffer *front = &instrumentBuffers[instrumentFrontIndex];
  LCD_InstrumentBuffer *back = &instrumentBuffers[1U - instrumentFrontIndex];
  /* If the other instrument was drawn last, its pixels exist only in front. */
  if (lastDrawnArea != NULL && lastDrawnArea != area) {
    LCD_CopyInstrumentArea(front->address, back->address, lastDrawnArea);
    if (lastDrawnArea == &attitudeArea) {
      back->warningVisible = front->warningVisible;
    }
  }
  BSP_LCD_SetLayerAddress_NoReload(LCD_FOREGROUND_LAYER, back->address);
  return back;
}

static void LCD_PresentInstrument(const LCD_InstrumentArea *area) {
  BSP_LCD_SelectLayer(LCD_BACKGROUND_LAYER);
  __DSB();
  LTDC->SRCR = LCD_RELOAD_VERTICAL_BLANKING;
  instrumentFrontIndex = 1U - instrumentFrontIndex;
  lastDrawnArea = area;
}

void LCD_DrawAcctitude(float pitchDegrees, float rollDegrees) {


  enum { WARNING_DEGREES = 60, WARNING_HALF_PERIOD_MS = 500, TRIG_SCALE = 1024 };
  if (instrumentBuffers[0].address == 0 || !isfinite(pitchDegrees) || !isfinite(rollDegrees)) {
    return;
  }
  const int screenWidth = BSP_LCD_GetXSize();
  const int screenHeight = BSP_LCD_GetYSize();
  const int size = ATTITUDE_WIDTH < ATTITUDE_HEIGHT ? ATTITUDE_WIDTH : ATTITUDE_HEIGHT;
  if (size < ATTITUDE_WARNING_LENGTH * Font8.Width + 6 ||
      ATTITUDE_WIDTH > screenWidth || ATTITUDE_Y + ATTITUDE_HEIGHT > screenHeight) {
    return;
  }
  LCD_InstrumentBuffer *back = LCD_SelectDrawingBuffer(&attitudeArea);
  if (back == NULL) {
    return;
  }

  const int left = (screenWidth - size) / 2;
  const int top = ATTITUDE_Y + (ATTITUDE_HEIGHT - size) / 2;
  const Point center = { left + size / 2, top + size / 2 };
  const int faceRadius = size * 36 / 100;
  const uint32_t nowMs = HAL_GetTick();
  const bool warningActive = fabsf(pitchDegrees) >= WARNING_DEGREES ||
                             fabsf(rollDegrees) >= WARNING_DEGREES;
  if (warningActive && !attitudeWarningActive) {
    attitudeWarningStartMs = nowMs;
  }
  attitudeWarningActive = warningActive;
  const uint32_t warningElapsedMs = nowMs - attitudeWarningStartMs;
  const bool warningVisible = warningActive &&
      warningElapsedMs % (2U * WARNING_HALF_PERIOD_MS) < WARNING_HALF_PERIOD_MS;

  if (attitudeArea.width == 0) {
    BSP_LCD_SelectLayer(LCD_BACKGROUND_LAYER);
    const uint32_t previousText = BSP_LCD_GetTextColor();
    LCD_DrawAttitudeCase(left, top, size, center, faceRadius);
    BSP_LCD_SetTextColor(previousText);
    attitudeArea = (LCD_InstrumentArea){ left, top, size, size };
  }

  BSP_LCD_SelectLayer(LCD_FOREGROUND_LAYER);
  const uint32_t previousText = BSP_LCD_GetTextColor();
  if (back->warningVisible && !warningVisible) {
    LCD_DrawAttitudeWarning(center.X, top, size, false);
  }

  const float rollRadians = rollDegrees * radiansPerDegree;
  const float sine = sinf(rollRadians);
  const float cosine = cosf(rollRadians);
  const float pitchOffset = pitchDegrees * faceRadius * attitudePitchScale;
  const int sinScaled = (int)(sine * TRIG_SCALE);
  const int cosScaled = (int)(cosine * TRIG_SCALE);
  const int horizon = (int)(pitchOffset * TRIG_SCALE);
  uint32_t *const pixels = (uint32_t *)(uintptr_t)back->address;

  for (int dy = -faceRadius; dy <= faceRadius; ++dy) {
    const int y = center.Y + dy;
    const int halfWidth = (int)sqrtf(faceRadius * faceRadius - dy * dy);
    const uint32_t sky = 0xFF007DACU + 0x000101U * (40U * (y - top) / size);
    const uint32_t ground = 0xFFAA7B4BU - 0x010101U * (24U * (y - top) / size);
    uint32_t *pixel = pixels + y * screenWidth + center.X - halfWidth;
    int down = dy * cosScaled - halfWidth * sinScaled - horizon;
    for (int x = -halfWidth; x <= halfWidth; ++x) {
      *pixel++ = abs(down) < TRIG_SCALE / 2 ? 0xFFC4E0DC : (down < 0 ? sky : ground);
      down += sinScaled;
    }
  }

  LCD_DrawAttitudePitchScale(center, faceRadius, pitchOffset, sine, cosine, size >= 125);
  /* Transparent pixels reveal the fixed aircraft painted on the background. */
  LCD_DrawAttitudeAircraft(center, faceRadius, 0U);
  if (warningVisible) {
    LCD_DrawAttitudeWarning(center.X, top, size, true);
  }
  BSP_LCD_SetTextColor(previousText);

  back->warningVisible = warningVisible;
  LCD_PresentInstrument(&attitudeArea);
}

static void LCD_DrawHeadingCase(int left, int top, int width, int height) {
  BSP_LCD_SelectLayer(LCD_BACKGROUND_LAYER);
  const uint32_t previousText = BSP_LCD_GetTextColor();
  const int center = left + width / 2;

  BSP_LCD_SetTextColor(instrumentCaseColor);
  BSP_LCD_FillRect(left, top, width, height);
  BSP_LCD_SetTextColor(0xFF47484B);
  BSP_LCD_DrawRect(left, top, width - 1, height - 1);
  LCD_DrawCaseScrews(left, top, width, height);
  BSP_LCD_SetTextColor(LCD_COLOR_RED);
  const int pointerBase = top + height - 6;
  BSP_LCD_FillTriangle(center, center - 12, center + 12,
                       top + height - 15, pointerBase, pointerBase);
  BSP_LCD_SetTextColor(previousText);
}

void LCD_DrawHeading(float headingDegrees) {



  /* Leave room for the cardinal letters beside the screws. */
  enum { HALF_WINDOW_DEGREES = 90, TICK_DEGREES = 30, TAPE_INSET = 24 };
  if (instrumentBuffers[0].address == 0 || !isfinite(headingDegrees)) {
    return;
  }
  const int screenWidth = BSP_LCD_GetXSize();
  const int screenHeight = BSP_LCD_GetYSize();
  if (HEADING_WIDTH > screenWidth || HEADING_Y + HEADING_HEIGHT > screenHeight) {
    return;
  }
  if (LCD_SelectDrawingBuffer(&headingArea) == NULL) {
    return;
  }

  const int left = (screenWidth - HEADING_WIDTH) / 2;
  const int top = HEADING_Y;
  const char cardinalPoints[] = "NESW";
  const int center = left + HEADING_WIDTH / 2;
  const int tapeHalfWidth = center - left - TAPE_INSET;
  sFONT *const font = &Font12;
  const int cardinalY = top + 8;
  const int tickBottom = top + 34;
  const int labelY = top + 36;
  const float pixelsPerDegree = tapeHalfWidth / (float)HALF_WINDOW_DEGREES;
  float heading = fmodf(headingDegrees, 360.0f);
  if (heading < 0.0f) {
    heading += 360.0f;
  }
  const float windowStart = heading - HALF_WINDOW_DEGREES;
  const float windowEnd = heading + HALF_WINDOW_DEGREES;
  const int firstTick = (int)ceilf(windowStart / TICK_DEGREES) * TICK_DEGREES;

  if (headingArea.width == 0) {
    LCD_DrawHeadingCase(left, top, HEADING_WIDTH, HEADING_HEIGHT);
    headingArea = (LCD_InstrumentArea){ left, top, HEADING_WIDTH, HEADING_HEIGHT };
  }

  BSP_LCD_SelectLayer(LCD_FOREGROUND_LAYER);
  const uint32_t previousText = BSP_LCD_GetTextColor();
  const uint32_t previousBack = BSP_LCD_GetBackColor();
  sFONT *const previousFont = BSP_LCD_GetFont();
  BSP_LCD_SetTextColor(0U);
  BSP_LCD_FillRect(left + 5, cardinalY, HEADING_WIDTH - 10, labelY + font->Height - cardinalY);
  BSP_LCD_SetBackColor(0U);
  BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
  BSP_LCD_SetFont(font);

  for (int angle = firstTick; angle <= windowEnd; angle += TICK_DEGREES) {
    const int degrees = (angle + 360) % 360;
    const int label = degrees / 10;
    const bool cardinal = degrees % 90 == 0;
    const int x = center - tapeHalfWidth + (int)((angle - windowStart) * pixelsPerDegree + 0.5f);
    if (cardinal) {
      BSP_LCD_DisplayChar(x - font->Width / 2, cardinalY, cardinalPoints[degrees / 90]);
    }
    const int tickWidth = cardinal ? 5 : 3;
    const int tickHeight = cardinal ? 12 : 8;
    BSP_LCD_FillRect(x - tickWidth / 2, tickBottom - tickHeight, tickWidth, tickHeight);

    const int digits = label >= 10 ? 2 : 1;
    int textX = x - digits * font->Width / 2;
    if (digits == 2) {
      BSP_LCD_DisplayChar(textX, labelY, '0' + label / 10);
      textX += font->Width;
    }
    BSP_LCD_DisplayChar(textX, labelY, '0' + label % 10);
  }
  BSP_LCD_SetFont(previousFont);
  BSP_LCD_SetBackColor(previousBack);
  BSP_LCD_SetTextColor(previousText);

  LCD_PresentInstrument(&headingArea);
}

