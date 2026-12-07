// Host preflight for an explicit upload. Decode the backup with the firmware's reader.
#include "ball_pit_settings.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
  if (argc != 4) return 1;
  FILE *file = fopen(argv[1], "rb");
  if (!file) return 1;
  static uint16_t flash[BALL_PIT_FLASH_KIB * 512];
  for (unsigned i = 0; i < sizeof flash / sizeof flash[0]; ++i) {
    int lo = fgetc(file), hi = fgetc(file);
    if (lo == EOF || hi == EOF) return 1;
    flash[i] = (uint16_t)(lo | hi << 8);
  }
  if (fgetc(file) != EOF || ferror(file)) return 1;
  fclose(file);

  BallPitPolicy policy = {(uint16_t)strtoul(argv[2], NULL, 10), 0};
  bool empty_image = atoi(argv[3]) == 1;
  BallPitSettings limits = {INT16_MAX, INT16_MAX};
  if (ball_pit_read_settings(flash, BALL_PIT_FLASH_KIB, &policy, &limits)) {
    if (!empty_image) return 0;
    fputs("Saved limits found. This donor needs the saved-settings image.\n", stderr);
  } else {
    policy.allow_empty = 1;
    if (ball_pit_read_settings(flash, BALL_PIT_FLASH_KIB, &policy, &limits)) {
      if (empty_image) return 0;
      fputs("Empty settings found. The ordinary image requires saved limits.\n", stderr);
    } else {
      fputs("Unrecognised or incomplete donor settings.\n", stderr);
    }
  }
  return 1;
}
