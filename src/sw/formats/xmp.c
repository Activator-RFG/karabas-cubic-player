// Tracker format modules powered by libxmp (40+ classic DOS/Amiga/OCP formats)
#include <stddef.h>
#include "../fmt.h"
#include "../xmp_fpga.h"

static int xmp_play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return xmp_fpga_start(src, size, progress);
}
static const char *xmp_err(void) { return xmp_fpga_error(); }

#define XMP_FMT(sym, id_str, ext_str) \
  const fmt_module_t sym = { id_str, ext_str, NULL, xmp_play, xmp_err }

XMP_FMT(fmt_669,  "669",  "669");
XMP_FMT(fmt_mtm,  "mtm",  "mtm");
XMP_FMT(fmt_ult,  "ult",  "ult");
XMP_FMT(fmt_far,  "far",  "far");
XMP_FMT(fmt_okt,  "okt",  "okt");
XMP_FMT(fmt_ptm,  "ptm",  "ptm");
XMP_FMT(fmt_mdl,  "mdl",  "mdl");
XMP_FMT(fmt_med,  "med",  "med");
XMP_FMT(fmt_mmd0, "med",  "mmd0");
XMP_FMT(fmt_mmd1, "med",  "mmd1");
XMP_FMT(fmt_mmd2, "med",  "mmd2");
XMP_FMT(fmt_mmd3, "med",  "mmd3");
XMP_FMT(fmt_amf,  "amf",  "amf");
XMP_FMT(fmt_gdm,  "gdm",  "gdm");
XMP_FMT(fmt_psm,  "psm",  "psm");
XMP_FMT(fmt_j2b,  "j2b",  "j2b");
XMP_FMT(fmt_dbm,  "dbm",  "dbm");
XMP_FMT(fmt_digi, "digi", "digi");
XMP_FMT(fmt_rtm,  "rtm",  "rtm");
XMP_FMT(fmt_stx,  "stx",  "stx");
XMP_FMT(fmt_liq,  "liq",  "liq");
XMP_FMT(fmt_mgt,  "mgt",  "mgt");
XMP_FMT(fmt_sfx,  "sfx",  "sfx");
XMP_FMT(fmt_umx,  "umx",  "umx");
XMP_FMT(fmt_dtm,  "dtm",  "dtm");
XMP_FMT(fmt_emod, "emod", "emod");
XMP_FMT(fmt_fnk,  "fnk",  "fnk");
XMP_FMT(fmt_wow,  "wow",  "wow");
XMP_FMT(fmt_nst,  "nst",  "nst");
XMP_FMT(fmt_m15,  "m15",  "m15");
XMP_FMT(fmt_flt,  "flt",  "flt");
XMP_FMT(fmt_sym,  "sym",  "sym");
XMP_FMT(fmt_xmf,  "xmf",  "xmf");
XMP_FMT(fmt_ims,  "ims",  "ims");
XMP_FMT(fmt_abk,  "abk",  "abk");
XMP_FMT(fmt_ice,  "ice",  "ice");
XMP_FMT(fmt_hmn,  "hmn",  "hmn");
