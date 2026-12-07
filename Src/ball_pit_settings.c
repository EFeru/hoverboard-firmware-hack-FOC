#include "ball_pit_settings.h"

enum { PAGE_WORDS = BALL_PIT_PAGE_BYTES / 2, FIRST_ID = 1000, FIELDS = 11, ERASED_WORD = 0xffff };
typedef const volatile uint16_t *Words;

static bool erased(Words p, Words end) {
  while (p < end) if (*p++ != ERASED_WORD) return false;
  return true;
}

static bool take(Words *p, Words end, unsigned field, uint16_t row[FIELDS]) {
  if (*p == end || (*p)[1] != FIRST_ID + field) return false;
  row[field] = **p;
  *p += 2;
  return true;
}

// The donor writes the field that triggered rollover, then copies the other fields in key order.
// Only the subsequent tail of this save proves those copied values are current.
static bool rollover(Words *p, Words end, uint16_t key, uint16_t row[FIELDS]) {
  unsigned pivot = (*p)[1] - FIRST_ID;
  if (pivot >= FIELDS || !take(p, end, pivot, row)) return false;
  for (unsigned i = 0; i < FIELDS; ++i)
    if (i != pivot && !take(p, end, i, row)) return false;
  if (row[0] != key) return false;
  for (unsigned i = pivot + 1; i < FIELDS; ++i)
    if (!take(p, end, i, row)) return false;
  return true;
}

bool ball_pit_read_settings(Words flash, unsigned flash_kib, const BallPitPolicy *policy, BallPitSettings *limits) {
  if (flash_kib != BALL_PIT_FLASH_KIB || limits->current_q4 <= 0 || limits->speed_q4 < 4) return false;
  Words p0 = flash + BALL_PIT_PAGE0/2, h1 = flash + BALL_PIT_HEADER1/2;
  Words erase1 = flash + BALL_PIT_LEGACY_ERASE1/2, j1 = flash + BALL_PIT_JOURNAL1/2;
  // The pinned donor firmware used separate page-1 addresses for erase, header and journal.
  if (!erased(erase1, erase1 + PAGE_WORDS) || !erased(h1 + 1, h1 + PAGE_WORDS)) return false;
  bool second = h1[0] == 0;
  Words p, end;
  if (second) {
    if (!erased(p0, p0 + PAGE_WORDS)) return false;
    p = j1;
    end = j1 + PAGE_WORDS;
  } else {
    if (h1[0] != ERASED_WORD || !erased(j1, j1 + PAGE_WORDS)) return false;
    if (p0[0] == ERASED_WORD) return policy->allow_empty && erased(p0 + 1, p0 + PAGE_WORDS);
    if (p0[0] != 0 || p0[1] != ERASED_WORD) return false;
    p = p0 + 2;
    end = p0 + PAGE_WORDS;
  }
  while (end > p && end[-1] == ERASED_WORD && end[-2] == ERASED_WORD) end -= 2;
  if (p == end) return policy->allow_empty;

  uint16_t row[FIELDS];
  if (second && !rollover(&p, end, policy->key, row)) return false;
  while (p < end) {
    for (unsigned i = 0; i < FIELDS; ++i)
      if (!take(&p, end, i, row)) return false;
    if (row[0] != policy->key) return false;
  }
  for (unsigned i = 3; i < FIELDS; i += 4) {
    if (row[i] != BALL_PIT_UART_TYPE || row[i+1] != (uint16_t)-BALL_PIT_UART_MAX ||
        row[i+2] != 0 || row[i+3] != BALL_PIT_UART_MAX) return false;
  }
  // The FOC speed gain rounds to zero for Q4 scales below four.
  if (!row[1] || row[1] > INT16_MAX || row[2] < 4 || row[2] > INT16_MAX) return false;
  if (row[1] < limits->current_q4) limits->current_q4 = (int16_t)row[1];
  if (row[2] < limits->speed_q4) limits->speed_q4 = (int16_t)row[2];
  return true;
}
