#include "ui_skin.h"

const ui_skin_t *skin_current(void) {
  return &skin_cubic;
}

int ui_list_rows(void) {
  return skin_cubic.list_rows ? skin_cubic.list_rows() : 40;
}

const char *skin_name(void) {
  return skin_cubic.name;
}
