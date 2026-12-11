#include "race_display.h"
#include "i2c.h"
#include "line_follow.h"
#include "ball_beam.h"
#include "stepper.h"
#include "vision_i2c.h"
#include <stdio.h>
#include <string.h>

/* Both controllers use page addressing. Select SH1106 for a 132-column panel. */
#ifndef OLED_SH1106
#define OLED_SH1106 0
#endif

#define WIDTH 128U
#define PAGES 8U
#define BALL_STATUS_PAGE 0U
#define STEP_STATUS_PAGE 1U
#define TIMER_FIRST_PAGE 2U
#define DIGIT_SCALE 3U
#define DIGIT_PAGES 3U
#define TIMER_PAGES (1U + DIGIT_PAGES)
#define RESULT_PAGES 2U
#define PAGE_HEADER_BYTES 7U
#define REFRESH_MS 200U
#define TRANSFER_TIMEOUT_MS 30U

#if OLED_SH1106
#define COLUMN_OFFSET 2U
static uint8_t init_commands[] = {
  0x00, 0xae, 0xd5, 0x80, 0xa8, 63, 0xd3, 0x00, 0x40,
  0xad, 0x8b, 0xa1, 0xc8, 0xda, 0x12, 0x81, 0x80, 0xa4, 0xa6
};
#else
#define COLUMN_OFFSET 0U
static uint8_t init_commands[] = {
  0x00, 0xae, 0xd5, 0x80, 0xa8, 63, 0xd3, 0x00, 0x40,
  0x8d, 0x14, 0x20, 0x02, 0xa1, 0xc8, 0xda, 0x12, 0x81, 0x7f,
  0xd9, 0xf1, 0xdb, 0x40, 0xa4, 0xa6, 0x2e
};
#endif

#if OLED_SH1106
static uint8_t display_wake[] = {0x00, 0xaf};
#else
static uint8_t display_wake[] = {0x00, 0x8d, 0x14, 0xaf};
#endif
static uint8_t display_on[] = {0x00, 0xaf};
static uint8_t packet[PAGE_HEADER_BYTES + WIDTH];
static uint8_t ball_pixels[TIMER_FIRST_PAGE][WIDTH];
static uint8_t timer_pixels[TIMER_PAGES + RESULT_PAGES][WIDTH];
static uint8_t address = 0x3cU;
static uint32_t retry_at = 100U, started_at, pending, page, page_end, wake_at;
static uint32_t shown_state = UINT32_MAX, shown_centis, shown_fault, refresh_at;
static uint32_t shown_ball_stage = UINT32_MAX, shown_ball_lost = UINT32_MAX;
static uint32_t shown_encoder_waiting, shown_step_hz;
static int32_t shown_ball_pos_d = INT32_MIN, shown_ball_ref_d = INT32_MIN;
static enum { OLED_INIT, OLED_CLEAR, OLED_ENABLE, OLED_READY } stage;

static const uint8_t font[128][5] = {
  ['0'] = {0x3e, 0x51, 0x49, 0x45, 0x3e}, ['1'] = {0x00, 0x42, 0x7f, 0x40, 0x00},
  ['2'] = {0x42, 0x61, 0x51, 0x49, 0x46}, ['3'] = {0x21, 0x41, 0x45, 0x4b, 0x31},
  ['4'] = {0x18, 0x14, 0x12, 0x7f, 0x10}, ['5'] = {0x27, 0x45, 0x45, 0x45, 0x39},
  ['6'] = {0x3c, 0x4a, 0x49, 0x49, 0x30}, ['7'] = {0x01, 0x71, 0x09, 0x05, 0x03},
  ['8'] = {0x36, 0x49, 0x49, 0x49, 0x36}, ['9'] = {0x06, 0x49, 0x49, 0x29, 0x1e},
  ['.'] = {0x00, 0x60, 0x60, 0x00, 0x00}, ['s'] = {0x48, 0x54, 0x54, 0x54, 0x20},
  ['+'] = {0x08, 0x08, 0x3e, 0x08, 0x08}, ['-'] = {0x08, 0x08, 0x08, 0x08, 0x08},
  [':'] = {0x00, 0x36, 0x36, 0x00, 0x00},
  ['A'] = {0x7e, 0x11, 0x11, 0x11, 0x7e}, ['D'] = {0x7f, 0x41, 0x41, 0x22, 0x1c},
  ['B'] = {0x7f, 0x49, 0x49, 0x49, 0x36}, ['C'] = {0x3e, 0x41, 0x41, 0x41, 0x22},
  ['F'] = {0x7f, 0x09, 0x09, 0x09, 0x01}, ['M'] = {0x7f, 0x02, 0x0c, 0x02, 0x7f},
  ['O'] = {0x3e, 0x41, 0x41, 0x41, 0x3e}, ['V'] = {0x1f, 0x20, 0x40, 0x20, 0x1f},
  ['S'] = {0x46, 0x49, 0x49, 0x49, 0x31}, ['T'] = {0x01, 0x01, 0x7f, 0x01, 0x01},
  ['W'] = {0x3f, 0x40, 0x38, 0x40, 0x3f},
  ['E'] = {0x7f, 0x49, 0x49, 0x49, 0x41}, ['L'] = {0x7f, 0x40, 0x40, 0x40, 0x40},
  ['I'] = {0x00, 0x41, 0x7f, 0x41, 0x00},
  ['N'] = {0x7f, 0x04, 0x08, 0x10, 0x7f}, ['P'] = {0x7f, 0x09, 0x09, 0x09, 0x06},
  ['H'] = {0x7f, 0x08, 0x08, 0x08, 0x7f}, ['Z'] = {0x61, 0x51, 0x49, 0x45, 0x43},
  ['R'] = {0x7f, 0x09, 0x19, 0x29, 0x46}, ['U'] = {0x3f, 0x40, 0x40, 0x40, 0x3f},
  ['Y'] = {0x07, 0x08, 0x70, 0x08, 0x07}
};

static void draw_label(uint8_t *pixels, const char *label)
{
  size_t length = strlen(label);
  if (length > WIDTH / 6U) length = WIDTH / 6U;
  uint32_t x = (WIDTH - length * 6U) / 2U;
  for (size_t i = 0U; i < length; i++, x += 6U)
    memcpy(&pixels[x], font[(uint8_t)label[i]], 5U);
}

static void render_ball_status(uint32_t bstage, uint32_t blost, int32_t pos_d, int32_t ref_d,
                               uint32_t encoder_waiting, uint32_t step_hz)
{
  char line[36];
  if (pos_d > 999) pos_d = 999;
  if (pos_d < -999) pos_d = -999;
  if (ref_d > 999) ref_d = 999;
  if (ref_d < -999) ref_d = -999;
  uint32_t ap = (uint32_t)(pos_d < 0 ? -pos_d : pos_d);
  uint32_t ar = (uint32_t)(ref_d < 0 ? -ref_d : ref_d);
  memset(ball_pixels, 0, sizeof(ball_pixels));
  if (bstage == BALL_FAULT)
    (void)snprintf(line, sizeof(line), "BERR%lu", (unsigned long)ball_error);
  else if (encoder_waiting)
    (void)snprintf(line, sizeof(line), "ENC WAIT");
  else if (bstage == BALL_IDLE) {
    if (ball_has_valid_sample)
      (void)snprintf(line, sizeof(line), "B:%c%u.%uCM RUN",
                     pos_d < 0 ? '-' : '+', (unsigned)(ap / 10U), (unsigned)(ap % 10U));
    else
      (void)snprintf(line, sizeof(line), "NO BALL");
  }
  else if (blost == BALL_VISION_LOST_RIGHT)
    (void)snprintf(line, sizeof(line), "LOSTR T:%c%u.%u",
                   ref_d < 0 ? '-' : '+', (unsigned)(ar / 10U), (unsigned)(ar % 10U));
  else if (blost == BALL_VISION_LOST_LEFT)
    (void)snprintf(line, sizeof(line), "LOSTL T:%c%u.%u",
                   ref_d < 0 ? '-' : '+', (unsigned)(ar / 10U), (unsigned)(ar % 10U));
  else if (blost == BALL_VISION_LOST_CENTER)
    (void)snprintf(line, sizeof(line), "LOST T:%c%u.%u",
                   ref_d < 0 ? '-' : '+', (unsigned)(ar / 10U), (unsigned)(ar % 10U));
  else
    (void)snprintf(line, sizeof(line), "B:%c%u.%u T:%c%u.%u",
                   pos_d < 0 ? '-' : '+', (unsigned)(ap / 10U), (unsigned)(ap % 10U),
                   ref_d < 0 ? '-' : '+', (unsigned)(ar / 10U), (unsigned)(ar % 10U));
  draw_label(ball_pixels[BALL_STATUS_PAGE], line);
  if (bstage == BALL_HOLD_TARGET || bstage == BALL_FAULT) {
    (void)snprintf(line, sizeof(line), "STEP:%luHZ", (unsigned long)step_hz);
    draw_label(ball_pixels[STEP_STATUS_PAGE], line);
  }
}

static void render_timer(uint32_t state, uint32_t centis)
{
  static const char *const labels[] = {"READY", "RUN", "ERR", "LAP"};
  char time[] = {
    (char)('0' + centis / 1000U % 10U), (char)('0' + centis / 100U % 10U), '.',
    (char)('0' + centis / 10U % 10U), (char)('0' + centis % 10U), 's'
  };
  memset(timer_pixels, 0, sizeof(timer_pixels));
  if (state == 2U)
  {
    char error[14];
    (void)snprintf(error, sizeof(error), "ERR%lu", (unsigned long)line_fault);
    draw_label(timer_pixels[0], error);
  }
  else draw_label(timer_pixels[0], state == 3U && line_race_odom_stop ? "ODO" : labels[state]);
  if (state == 3U)
  {
    char detail[24];
    (void)snprintf(detail, sizeof(detail), "L%lu R%lu", (unsigned long)line_race_last_lap_counts,
                   (unsigned long)line_race_lap_reference_counts);
    draw_label(timer_pixels[TIMER_PAGES], detail);
    (void)snprintf(detail, sizeof(detail), "B%lu S%lu", (unsigned long)line_race_brake_counts,
                   (unsigned long)line_race_stopped_counts);
    draw_label(timer_pixels[TIMER_PAGES + 1U], detail);
  }

  uint32_t x = (WIDTH - sizeof(time) * 6U * DIGIT_SCALE) / 2U;
  for (uint32_t i = 0U; i < sizeof(time); i++, x += 6U * DIGIT_SCALE)
    for (uint32_t col = 0U; col < 5U; col++)
    {
      uint32_t pixels = 0U;
      uint8_t source = font[(uint8_t)time[i]][col];
      for (uint32_t row = 0U; row < 7U; row++)
        if (source & (1U << row)) pixels |= 7U << (DIGIT_SCALE * row);
      uint32_t dst = x + DIGIT_SCALE * col;
      for (uint32_t row_page = 0U; row_page < DIGIT_PAGES; row_page++)
        memset(&timer_pixels[1U + row_page][dst], (uint8_t)(pixels >> (8U * row_page)), DIGIT_SCALE);
    }
}

static void retry_display(uint32_t now)
{
  pending = 0U;
  stage = OLED_INIT;
  address = address == 0x3cU ? 0x3dU : 0x3cU;
  retry_at = now + 250U;
}

static uint32_t send(uint8_t *data, uint16_t size, uint32_t now)
{
  if (HAL_I2C_Master_Transmit_IT(&hi2c1, (uint16_t)address << 1U, data, size) != HAL_OK)
  {
    retry_display(now);
    return 0U;
  }
  pending = 1U;
  started_at = now;
  return 1U;
}

static uint32_t send_page(uint32_t address_page, const uint8_t *pixels, uint32_t now)
{
  /* Co=1 introduces each command; Co=0 then streams the page data. */
  packet[0] = packet[2] = packet[4] = 0x80U;
  packet[1] = 0xb0U | (uint8_t)address_page;
  packet[3] = COLUMN_OFFSET & 0x0fU;
  packet[5] = 0x10U | (COLUMN_OFFSET >> 4U);
  packet[6] = 0x40U;
  if (pixels) memcpy(packet + PAGE_HEADER_BYTES, pixels, WIDTH);
  else memset(packet + PAGE_HEADER_BYTES, 0, WIDTH);
  return send(packet, sizeof(packet), now);
}

void RaceDisplay_Task(void)
{
  uint32_t now = HAL_GetTick();
  if (pending)
  {
    if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)
    {
      if (now - started_at < TRANSFER_TIMEOUT_MS) return;
      (void)HAL_I2C_DeInit(&hi2c1);
      __HAL_RCC_I2C1_FORCE_RESET();
      __HAL_RCC_I2C1_RELEASE_RESET();
      (void)HAL_I2C_Init(&hi2c1);
      retry_display(now);
      return;
    }
    pending = 0U;
    if (HAL_I2C_GetError(&hi2c1) != HAL_I2C_ERROR_NONE)
    {
      retry_display(now);
      return;
    }
  }

  /* Avoid the HAL transmit routine's synchronous BUSY wait. I2C1 is OLED-only. */
  if ((int32_t)(now - retry_at) < 0 || __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) return;
  if (stage == OLED_INIT)
  {
    if (send(init_commands, sizeof(init_commands), now))
    {
      page = 0U;
      stage = OLED_CLEAR;
    }
    return;
  }
  if (stage == OLED_CLEAR)
  {
    if (send_page(page, NULL, now) && ++page == PAGES) stage = OLED_ENABLE;
    return;
  }
  if (stage == OLED_ENABLE)
  {
    if (send(display_on, sizeof(display_on), now))
    {
      page = page_end = 0U;
      shown_state = UINT32_MAX;
      stage = OLED_READY;
    }
    return;
  }

  if (page == page_end)
  {
    if (now - wake_at >= 2000U)
    {
      wake_at = now;
      (void)send(display_wake, sizeof(display_wake), now);
      return;
    }
    uint32_t state = line_state;
    uint32_t fault = line_fault;
    uint32_t centis = state == 3U ? line_race_lap_ms / 10U :
                      state == 1U ? line_race_elapsed_ms / 10U : 0U;
    uint32_t bstage = ball_stage;
    uint32_t blost = ball_vision_lost;
    uint32_t encoder_waiting = ball_encoder_waiting;
    uint32_t step_hz = stepper_actual_hz;
    int32_t pos_d = (int32_t)(ball_position_cm * 10.0f);
    int32_t ref_d = (int32_t)(ball_reference_cm * 10.0f);
    uint32_t ball_changed = (bstage != shown_ball_stage || blost != shown_ball_lost ||
                             encoder_waiting != shown_encoder_waiting || step_hz != shown_step_hz ||
                             pos_d != shown_ball_pos_d || ref_d != shown_ball_ref_d);
    if (state == shown_state && fault == shown_fault &&
        ((centis == shown_centis && !ball_changed) || now - refresh_at < REFRESH_MS)) return;
    render_ball_status(bstage, blost, pos_d, ref_d, encoder_waiting, step_hz);
    render_timer(state, centis);
    page_end = TIMER_FIRST_PAGE + TIMER_PAGES +
               ((state == 3U || shown_state == 3U) ? RESULT_PAGES : 0U);
    shown_state = state;
    shown_fault = fault;
    shown_centis = centis;
    shown_ball_stage = bstage;
    shown_ball_lost = blost;
    shown_encoder_waiting = encoder_waiting;
    shown_step_hz = step_hz;
    shown_ball_pos_d = pos_d;
    shown_ball_ref_d = ref_d;
    refresh_at = now;
    page = 0U;
  }
  if (page < TIMER_FIRST_PAGE)
  {
    if (send_page(page, ball_pixels[page], now)) page++;
  }
  else if (send_page(page, timer_pixels[page - TIMER_FIRST_PAGE], now))
  {
    page++;
  }
}
