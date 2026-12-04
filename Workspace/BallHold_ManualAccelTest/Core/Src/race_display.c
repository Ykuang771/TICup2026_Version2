#include "race_display.h"
#include "i2c.h"
#include "ball_beam.h"
#include "vision_i2c.h"
#include <stdio.h>
#include <string.h>

#ifndef OLED_SH1106
#define OLED_SH1106 0
#endif

#define WIDTH 128U
#define PAGES 8U
#define DIGIT_SCALE 3U
#define DIGIT_PAGES 3U
#define PAGE_HEADER_BYTES 7U
#define REFRESH_MS 150U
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

static uint8_t display_on[] = {0x00, 0xaf};
static uint8_t packet[PAGE_HEADER_BYTES + WIDTH];
static uint8_t screen_pages[PAGES][WIDTH];
static uint8_t address = 0x3cU;
static uint32_t retry_at = 100U, started_at, pending, page, page_end;
static uint32_t refresh_at;
static enum { OLED_INIT, OLED_CLEAR, OLED_ENABLE, OLED_READY } stage;

static const uint8_t font[128][5] = {
  ['0'] = {0x3e, 0x51, 0x49, 0x45, 0x3e}, ['1'] = {0x00, 0x42, 0x7f, 0x40, 0x00},
  ['2'] = {0x42, 0x61, 0x51, 0x49, 0x46}, ['3'] = {0x21, 0x41, 0x45, 0x4b, 0x31},
  ['4'] = {0x18, 0x14, 0x12, 0x7f, 0x10}, ['5'] = {0x27, 0x45, 0x45, 0x45, 0x39},
  ['6'] = {0x3c, 0x4a, 0x49, 0x49, 0x30}, ['7'] = {0x01, 0x71, 0x09, 0x05, 0x03},
  ['8'] = {0x36, 0x49, 0x49, 0x49, 0x36}, ['9'] = {0x06, 0x49, 0x49, 0x29, 0x1e},
  ['.'] = {0x00, 0x60, 0x60, 0x00, 0x00}, ['+'] = {0x08, 0x08, 0x3e, 0x08, 0x08},
  ['-'] = {0x08, 0x08, 0x08, 0x08, 0x08}, [':'] = {0x00, 0x36, 0x36, 0x00, 0x00},
  ['='] = {0x14, 0x14, 0x14, 0x14, 0x14},
  ['A'] = {0x7e, 0x11, 0x11, 0x11, 0x7e}, ['B'] = {0x7f, 0x49, 0x49, 0x49, 0x36},
  ['C'] = {0x3e, 0x41, 0x41, 0x41, 0x22}, ['D'] = {0x7f, 0x41, 0x41, 0x22, 0x1c},
  ['E'] = {0x7f, 0x49, 0x49, 0x49, 0x41}, ['F'] = {0x7f, 0x09, 0x09, 0x09, 0x01},
  ['G'] = {0x3e, 0x41, 0x49, 0x49, 0x7a}, ['H'] = {0x7f, 0x08, 0x08, 0x08, 0x7f},
  ['I'] = {0x00, 0x41, 0x7f, 0x41, 0x00}, ['K'] = {0x7f, 0x08, 0x14, 0x22, 0x41},
  ['L'] = {0x7f, 0x40, 0x40, 0x40, 0x40}, ['M'] = {0x7f, 0x02, 0x0c, 0x02, 0x7f},
  ['N'] = {0x7f, 0x04, 0x08, 0x10, 0x7f}, ['O'] = {0x3e, 0x41, 0x41, 0x41, 0x3e},
  ['P'] = {0x7f, 0x09, 0x09, 0x09, 0x06}, ['R'] = {0x7f, 0x09, 0x19, 0x29, 0x46},
  ['S'] = {0x46, 0x49, 0x49, 0x49, 0x31}, ['T'] = {0x01, 0x01, 0x7f, 0x01, 0x01},
  ['U'] = {0x3f, 0x40, 0x40, 0x40, 0x3f}, ['V'] = {0x1f, 0x20, 0x40, 0x20, 0x1f},
  ['W'] = {0x3f, 0x40, 0x38, 0x40, 0x3f}, ['X'] = {0x63, 0x14, 0x08, 0x14, 0x63}
};

static int32_t to_decis(float v)
{
  int32_t d = (int32_t)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
  if (d > 999) d = 999;
  if (d < -999) d = -999;
  return d;
}

static void draw_label(uint8_t *pixels, const char *label)
{
  size_t length = strlen(label);
  if (length > WIDTH / 6U) length = WIDTH / 6U;
  uint32_t x = (WIDTH - (uint32_t)length * 6U) / 2U;
  for (size_t i = 0U; i < length; i++, x += 6U)
    memcpy(&pixels[x], font[(uint8_t)label[i]], 5U);
}

static void draw_big_text(uint32_t first_page, const char *text)
{
  size_t len = strlen(text);
  if (len > 6U) len = 6U;
  uint32_t x = (WIDTH - (uint32_t)len * 6U * DIGIT_SCALE) / 2U;
  for (size_t i = 0U; i < len; i++, x += 6U * DIGIT_SCALE)
    for (uint32_t col = 0U; col < 5U; col++)
    {
      uint32_t pixels = 0U;
      uint8_t source = font[(uint8_t)text[i]][col];
      for (uint32_t row = 0U; row < 7U; row++)
        if (source & (1U << row)) pixels |= 7U << (DIGIT_SCALE * row);
      uint32_t dst = x + DIGIT_SCALE * col;
      for (uint32_t row_page = 0U; row_page < DIGIT_PAGES; row_page++)
        memset(&screen_pages[first_page + row_page][dst],
               (uint8_t)(pixels >> (8U * row_page)), DIGIT_SCALE);
    }
}

static void render_screen(void)
{
  char buf[36];
  memset(screen_pages, 0, sizeof(screen_pages));

  int32_t pos_d = to_decis(ball_position_cm);
  int32_t ref_d = to_decis(ball_reference_cm);
  int32_t max_d = to_decis(ball_max_abs_err_cm);
  int32_t tilt_d = to_decis(ball_tilt_target_deg);
  uint32_t ap = (uint32_t)(pos_d < 0 ? -pos_d : pos_d);
  uint32_t ar = (uint32_t)(ref_d < 0 ? -ref_d : ref_d);
  uint32_t am = (uint32_t)(max_d < 0 ? -max_d : max_d);
  uint32_t at = (uint32_t)(tilt_d < 0 ? -tilt_d : tilt_d);

  /* Page 0: Mode header */
  if (ball_stage == BALL_FAULT)
    (void)snprintf(buf, sizeof(buf), "FAULT BERR%lu", (unsigned long)ball_error);
  else if (ball_stage == BALL_IDLE)
    (void)snprintf(buf, sizeof(buf), ball_no_ball_notice ? "NO BALL TO LOCK" : "IDLE RUN=LOCK");
  else if (ball_vision_lost == BALL_VISION_LOST_RIGHT)
    (void)snprintf(buf, sizeof(buf), "HOLD LOST RIGHT");
  else if (ball_vision_lost == BALL_VISION_LOST_LEFT)
    (void)snprintf(buf, sizeof(buf), "HOLD LOST LEFT");
  else
    (void)snprintf(buf, sizeof(buf), "HOLD ACTIVE");
  draw_label(screen_pages[0], buf);

  /* Pages 2..4: Large readout of current ball cm (or loss side) */
  if (ball_stage == BALL_HOLD_TARGET && ball_vision_lost == BALL_VISION_LOST_RIGHT)
    draw_big_text(2U, "LOSTR");
  else if (ball_stage == BALL_HOLD_TARGET && ball_vision_lost == BALL_VISION_LOST_LEFT)
    draw_big_text(2U, "LOSTL");
  else if (ball_stage == BALL_IDLE && !ball_has_valid_sample)
    draw_big_text(2U, "NOBALL");
  else
  {
    (void)snprintf(buf, sizeof(buf), "%c%u.%u",
                   pos_d < 0 ? '-' : '+', (unsigned)(ap / 10U), (unsigned)(ap % 10U));
    draw_big_text(2U, buf);
  }

  /* Page 6: Target center & live position */
  if (ball_target_locked)
    (void)snprintf(buf, sizeof(buf), "T:%c%u.%u B:%c%u.%u",
                   ref_d < 0 ? '-' : '+', (unsigned)(ar / 10U), (unsigned)(ar % 10U),
                   pos_d < 0 ? '-' : '+', (unsigned)(ap / 10U), (unsigned)(ap % 10U));
  else
    (void)snprintf(buf, sizeof(buf), vision_online ? "CAM OK  PRESS RUN" : "CAM OFFLINE");
  draw_label(screen_pages[6], buf);

  /* Page 7: Peak error & commanded beam tilt */
  (void)snprintf(buf, sizeof(buf), "MAX:%u.%u A:%c%u.%u",
                 (unsigned)(am / 10U), (unsigned)(am % 10U),
                 tilt_d < 0 ? '-' : '+', (unsigned)(at / 10U), (unsigned)(at % 10U));
  draw_label(screen_pages[7], buf);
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
      stage = OLED_READY;
    }
    return;
  }

  if (page == page_end)
  {
    if (now - refresh_at < REFRESH_MS) return;
    render_screen();
    page = 0U;
    page_end = PAGES;
    refresh_at = now;
  }
  if (send_page(page, screen_pages[page], now)) page++;
}
