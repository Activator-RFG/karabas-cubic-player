// The system calls under newlib-nano (snprintf and friends): a heap in the free SRAM, no files.
// Also provides fast 32-bit word memset/memcpy/memmove: newlib-nano uses byte-by-byte loops,
// which are 2.5x slower on Karabas Go's write-through 16-bit async SRAM (5 cyc/sb vs 8 cyc/sw).
#include <stddef.h>
#include <stdint.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/time.h>
#include "mmio.h"

extern char __heap_start[], __heap_end[];   // link.ld: the program, the heap, the stack below the sounds
static char *brk = __heap_start;

void *memset(void *dst, int c, size_t n) {
  uint8_t *p = (uint8_t *)dst;
  uint8_t b = (uint8_t)c;
  while (n && ((uintptr_t)p & 3u)) { *p++ = b; n--; }
  if (n >= 4u) {
    uint32_t w = (uint32_t)b;
    w |= w << 8;
    w |= w << 16;
    uint32_t *w32 = (uint32_t *)p;
    while (n >= 16u) {
      w32[0] = w; w32[1] = w; w32[2] = w; w32[3] = w;
      w32 += 4;
      n -= 16u;
    }
    while (n >= 4u) {
      *w32++ = w;
      n -= 4u;
    }
    p = (uint8_t *)w32;
  }
  while (n--) *p++ = b;
  return dst;
}

void *memcpy(void *dst, const void *src, size_t n) {
  uint8_t *d = (uint8_t *)dst;
  const uint8_t *s = (const uint8_t *)src;
  if ((((uintptr_t)d ^ (uintptr_t)s) & 3u) == 0u) {
    while (n && ((uintptr_t)d & 3u)) { *d++ = *s++; n--; }
    uint32_t *d32 = (uint32_t *)d;
    const uint32_t *s32 = (const uint32_t *)s;
    while (n >= 16u) {
      uint32_t a = s32[0], b = s32[1], c = s32[2], e = s32[3];
      d32[0] = a; d32[1] = b; d32[2] = c; d32[3] = e;
      s32 += 4; d32 += 4; n -= 16u;
    }
    while (n >= 4u) { *d32++ = *s32++; n -= 4u; }
    d = (uint8_t *)d32; s = (const uint8_t *)s32;
  }
  while (n--) *d++ = *s++;
  return dst;
}

void *memmove(void *dst, const void *src, size_t n) {
  uint8_t *d = (uint8_t *)dst;
  const uint8_t *s = (const uint8_t *)src;
  if (d == s || !n) return dst;
  if (d < s || d >= s + n) return memcpy(dst, src, n);
  d += n; s += n;
  if ((((uintptr_t)d ^ (uintptr_t)s) & 3u) == 0u) {
    while (n && ((uintptr_t)d & 3u)) { *--d = *--s; n--; }
    uint32_t *d32 = (uint32_t *)d;
    const uint32_t *s32 = (const uint32_t *)s;
    while (n >= 4u) { *--d32 = *--s32; n -= 4u; }
    d = (uint8_t *)d32; s = (const uint8_t *)s32;
  }
  while (n--) *--d = *--s;
  return dst;
}

void *_sbrk(ptrdiff_t n) {
  char *p = brk;
  if (brk + n > __heap_end) { errno = ENOMEM; return (void *) -1; }
  brk += n;
  return p;
}
int _write(int fd, const char *b, int n) { (void) fd; for (int i = 0; i < n; i++) R_DBG = (uint8_t) b[i]; return n; }
int _read(int fd, char *b, int n) { (void) fd; (void) b; (void) n; return 0; }
int _open(const char *p, int f, int m) { (void) p; (void) f; (void) m; errno = ENOENT; return -1; }
int _close(int fd) { (void) fd; return -1; }
int _fstat(int fd, struct stat *st) { (void) fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void) fd; return 1; }
int _lseek(int fd, int off, int w) { (void) fd; (void) off; (void) w; return 0; }
void _exit(int c) { (void) c; for (;;) ; }
int _kill(int pid, int sig) { (void) pid; (void) sig; errno = EINVAL; return -1; }
int _getpid(void) { return 1; }

int _gettimeofday(struct timeval *tv, void *tz) {
  (void) tz;
  if (tv) { tv->tv_sec = (time_t) (R_US / 1000000u); tv->tv_usec = (suseconds_t) (R_US % 1000000u); }
  return 0;
}
