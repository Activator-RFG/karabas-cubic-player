#include <string.h>
#include <stddef.h>
#include "resume.h"
#include "fs.h"

#define RESUME_PATH  "/CUBICPL.POS"          /* 8.3: one directory entry, no LFN entries */
#define RESUME_MAGIC 0x53524350u             /* "PCRS" */
#define RESUME_VER   1u

typedef struct {
  uint32_t magic, ver, seq;
  resume_t d;
  uint32_t crc;                              /* CRC-32 of everything before it */
} rec_t;

/* 0 not tried, 1 ready, 2 no file yet (made by the first save), -1 off (no card, exFAT, a file
 * that is not ours, a failed write: nothing is written any more until a reset) */
static int state;
static LBA_t lba[FS_SLOT_N];
static int newest = -1;                      /* the slot of the newest whole record */
static rec_t cur;
static uint8_t sec[512];

static uint32_t crc32(const void *p, uint32_t n) {
  const uint8_t *b = (const uint8_t *) p;
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *b++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

uint32_t resume_hash(const char *s) { return crc32(s, (uint32_t) strlen(s)); }

static int rec_ok(const rec_t *r) {
  return r->magic == RESUME_MAGIC && r->ver == RESUME_VER &&
         r->crc == crc32(r, (uint32_t) offsetof(rec_t, crc));
}

static int init(int create) {
  if (state == 1) return 0;
  if (state < 0 || (state == 2 && !create)) return -1;
  if (state == 0 && !fs_file_exists(RESUME_PATH) && !create) { state = 2; return -1; }
  state = -1;
  if (fs_slots_open(RESUME_PATH, lba) != FS_SAVE_OK) return -1;
  for (int i = 0; i < FS_SLOT_N; i++) {
    rec_t r;
    if (fs_slot_read(lba[i], sec) != FS_SAVE_OK) return -1;
    memcpy(&r, sec, sizeof(r));
    /* the newer by the sequence, compared so that a wrap of the counter still works */
    if (rec_ok(&r) && (newest < 0 || (int32_t) (r.seq - cur.seq) > 0)) { cur = r; newest = i; }
  }
  state = 1;
  return 0;
}

int resume_get(resume_t *r) {
  memset(r, 0, sizeof(*r));
  if (init(0) != 0 || newest < 0) return 0;
  *r = cur.d;
  return 1;
}

static int store(const resume_t *d) {
  if (init(1) != 0) return -1;
  if (newest >= 0 && memcmp(d, &cur.d, sizeof(*d)) == 0) return 0;   /* stored already */
  rec_t r;
  memset(&r, 0, sizeof(r));
  r.magic = RESUME_MAGIC;
  r.ver = RESUME_VER;
  r.seq = newest >= 0 ? cur.seq + 1 : 1;
  r.d = *d;
  r.crc = crc32(&r, (uint32_t) offsetof(rec_t, crc));
  int slot = newest >= 0 ? (newest + 1) % FS_SLOT_N : 0;   /* never over the newest whole one */
  memset(sec, 0, sizeof(sec));
  memcpy(sec, &r, sizeof(r));
  if (fs_slot_write(lba[slot], sec) != FS_SAVE_OK) { state = -1; return -1; }
  cur = r;
  newest = slot;
  return 0;
}

/* init first: the parts not given come from the record on the card */
int resume_save_pos(const char *pl_path, uint32_t idx, const char *track_path) {
  if (init(1) != 0) return -1;
  resume_t d = cur.d;
  d.pl_hash = resume_hash(pl_path);
  d.idx = idx;
  d.track_hash = resume_hash(track_path);
  return store(&d);
}

int resume_save_vis(uint32_t vis) {
  if (init(1) != 0) return -1;
  resume_t d = cur.d;
  d.vis = vis;
  return store(&d);
}

int resume_save_opts(uint32_t opts) {
  if (init(1) != 0) return -1;
  resume_t d = cur.d;
  d.opts = opts;
  return store(&d);
}
