#include <string.h>
#include "src.h"

static int (*cancel_poll)(void);   /* set only while a module loads; NULL otherwise */
static int cancelled;

void src_cancel_begin(int (*poll)(void)) { cancel_poll = poll; cancelled = 0; }
int src_cancel_end(void) { cancel_poll = 0; int c = cancelled; cancelled = 0; return c; }

int src_read(play_src_t *s, uint32_t off, void *buf, uint32_t n, UINT *got) {
  *got = 0;
  /* Esc during a load: this read and every later one fail, so the module gives up at once */
  if (cancelled || (cancel_poll && cancel_poll())) { cancelled = 1; return -1; }
  if (s->mem) {
    memcpy(buf, s->mem + off, n);
    *got = n;
    return 0;
  }
  if (!s->f) return -1;
  if (f_lseek(s->f, off) != FR_OK) return -1;
  return f_read(s->f, buf, n, got) == FR_OK ? 0 : -1;
}
