// The FPGA XM (FastTracker II) player: the first version. It parses the whole file in the SRAM,
// decodes the delta samples in place and mixes 32 channels at 48 kHz into the audio FIFO.
// Now: linear frequency, volume/pan, volume envelope/fadeout, the common effects.
#include <string.h>
#ifdef HOST
#include <stdio.h>
#include <stdlib.h>
#endif
#include "fpga.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "mmio.h"
#include "analysis.h"
#include "fastmix.h"
#include "resample.h"

/* Same build flag as the IT driver (sw/Makefile HW_MIX=1): the FPGA mixes the
 * voices, the CPU runs only the XM sequencer. */
#ifndef IT_HW_MIX
#define IT_HW_MIX 0
#endif

#define XM_CH 32
#define XM_PAT 256
#define XM_INS 128
#define XM_SMP 256
#define XM_CHUNK 64
#define XM_MIXBUF 128
#define XM_RAMP 240            /* FT2: 5 ms of volume ramping at 48 kHz */
#define XM_ADPCM_MAX 4096      /* decoded ADPCM sample limit (scratch buffer) */

typedef struct {
  const uint8_t *data;
  const uint8_t *name;        // 22-byte sample name inside X.mod (NULL if none)
  const int16_t *hw_data;     // expanded 16-bit copy for the hardware mixer
  uint32_t len, loop, llen;   // in frames, 8-bit data (stereo: two blocks)
  uint8_t vol, pan, ltype;    // ltype: 0 none, 1 forward, 2 ping-pong
  uint8_t stereo;             // the XM sample type bit 5: left block then right block
  uint8_t is16;               // 16-bit XM sample: the data is native int16
  uint8_t adpcm;              // reserved 0xAD: 4-bit ModPlug ADPCM
  uint8_t hw_bidi;            // the hardware copy appends a mirrored ping-pong loop
  uint8_t hw_shift;           // the hardware copy is decimated by 1 << hw_shift
  uint32_t hw_loop, hw_llen;  // loop window of the hardware copy, in arena frames
  uint32_t hw_total;          // arena frames written for this sample
  uint8_t peak;               // max |int8| of the decoded sample (the VU base)
  int8_t ft, rel;
  uint8_t vib_type, vib_sweep, vib_depth, vib_rate;
} xsmp_t;

typedef struct {
  int nsmp, first;
  const uint8_t *name;        // 22-byte instrument name inside X.mod
  const uint8_t *keymap;
  const uint8_t *venv, *penv;
  int nvol, pnvol, vtype, ptype;
  int vsus, vls, vle, psus, pls, ple;
  uint16_t fade;
} xins_t;

typedef struct {
  const uint8_t *data;
  const int16_t *hw_data;     // set when the hardware mixer can play this voice
  uint32_t len, loop, llen, end;
  uint64_t pos;              // 16.16, 64-bit: XM samples may exceed 65535 frames
  uint32_t step;
  int note, vol, pan, active, smp, inst;
  int keyoff, notefade;
  int period, porta_dest, play_period;  // reference period units (linear: 1/64 semitone)
  int ft, rel;                          // finetune and relative tone of the playing sample
  uint8_t eff, par, volcol;
  int porta_up, porta_dn, tone_mem;     // separate FT2 memories
  int porta_reached;                    // kFT2PortaResetDirection
  int fine_porta;                       // E1x/E2x: high nibble up, low nibble down
  int vib_pos, vib_speed, vib_depth, vib_type;
  int trem_pos, trem_speed, trem_depth, trem_type;
  int av_pos, av_depth;                 // instrument auto-vibrato
  int vol_slide_mem, pan_slide_mem, glb_slide_mem, retrig_mem;
  int fine_vol;                         // EAx/EBx: high nibble up, low nibble down
  int tremor_count, tremor_param;
  int retrig_count;
  int venv_pos, penv_pos;
  int fade, dir;
  int is_stereo, ltype, is16;
  int trem_vol, tremor_off;             // per-tick modifications
  int vib_on, trem_on;
  int mix_vol, lgain, rgain;   // lgain/rgain are the per-tick targets
  int cgl, cgr;                // current gain, Q16 of the mixer's Q scale
  int tgain_l, tgain_r;        // target, also Q16
  int dgl, dgr;                // step per output frame
  int rleft;                   // ramp samples left
  int fast_ramp;               // CHN_FASTVOLRAMP: 5 ms instead of a whole tick
  int vramp;                   // CHN_VOLUMERAMP from the previous tick
  int vol_slide, pan_slide;
  int row_ins, row_note, pend_note, pend_ins, note_delay;
  int loop_row, loop_cnt;               // E6x is per channel in FT2
  /* D6 end-of-sample pop reduction (nLOfs/nROfs, MixerLoops.cpp:115): when a
     one-shot sample stops, its last output value is kept and decayed instead
     of cutting the waveform dead. */
  int ofs_l, ofs_r;
  int last_l, last_r;
} xchan_t;

typedef struct {
  const uint8_t *mod;
  uint32_t size;
  char title[21];
  int chn, song, restart, npat, nins, linear, interp, ramping, ver, empty_orders;
  int mix_mode;                   // 0 = CompatibleFT2, 1 = Compatible, 2 = Original
  int ft2;                        // FT2 quirks (playBehaviour) enabled
  int det_ft2, det_clone, det_newmp, det_pp, det_confirmed, det_cft2;  // tracker detection
  uint8_t orders[256];
  struct { const uint8_t *d, *end; int rows; } pat[XM_PAT];
  xins_t ins[XM_INS];
  xsmp_t smp[XM_SMP];
  int nsmp;
  xchan_t ch[XM_CH];
  int order, row, tick, speed, bpm, tleft, spt;
  uint32_t tickq;                 // Q16 remainder of the tick length
  int jump, brk, brow, pdelay;
  int pat_loop_row;               // E6x loop target for this row (-1 = none)
  int next_pat_start;             // kFT2LoopE60Restart: row the next pattern starts on
  int gvol;
  int active, ended, completed;   // completed: one pass of the order list played
  char err[48];
  int vol, paused;
  int32_t last_l, last_r, peak_l, peak_r;
  uint8_t vu[FMT_CHANNELS];
  uint32_t rate;
  rs_t rs;
} xm_t;

extern uint8_t shared_arena2[];
#define X (*(xm_t *)(void *)shared_arena2)
static int32_t mixbuf[XM_MIXBUF * 2];
static uint8_t mix_skip[XM_CH];
#ifdef XM_PROFILE
// host-only diagnostic: how many channels are actually mixed, not how many the module has
uint64_t xm_prof_chan_samples;
uint32_t xm_prof_peak_chan, xm_prof_blocks;
uint32_t xm_prof_out_samples;
#define XM_PROF_SEC 128
uint64_t xm_prof_sec_chan_samples[XM_PROF_SEC];
uint32_t xm_prof_sec_samples[XM_PROF_SEC], xm_prof_sec_peak[XM_PROF_SEC];
#endif

static const uint32_t semi12[13] = {
  65536, 69433, 73562, 77936, 82570, 87480, 92682, 98193, 104032, 110218, 116772, 123715, 131072
};

static const uint32_t xmlin[768] = {
  535232, 534749, 534266, 533784, 533303, 532822, 532341, 531861, 531381, 530902, 530423, 529944,
  529466, 528988, 528511, 528034, 527558, 527082, 526607, 526131, 525657, 525183, 524709, 524236,
  523763, 523290, 522818, 522346, 521875, 521404, 520934, 520464, 519994, 519525, 519057, 518588,
  518121, 517653, 517186, 516720, 516253, 515788, 515322, 514858, 514393, 513929, 513465, 513002,
  512539, 512077, 511615, 511154, 510692, 510232, 509771, 509312, 508852, 508393, 507934, 507476,
  507018, 506561, 506104, 505647, 505191, 504735, 504280, 503825, 503371, 502917, 502463, 502010,
  501557, 501104, 500652, 500201, 499749, 499298, 498848, 498398, 497948, 497499, 497050, 496602,
  496154, 495706, 495259, 494812, 494366, 493920, 493474, 493029, 492585, 492140, 491696, 491253,
  490809, 490367, 489924, 489482, 489041, 488600, 488159, 487718, 487278, 486839, 486400, 485961,
  485522, 485084, 484647, 484210, 483773, 483336, 482900, 482465, 482029, 481595, 481160, 480726,
  480292, 479859, 479426, 478994, 478562, 478130, 477699, 477268, 476837, 476407, 475977, 475548,
  475119, 474690, 474262, 473834, 473407, 472979, 472553, 472126, 471701, 471275, 470850, 470425,
  470001, 469577, 469153, 468730, 468307, 467884, 467462, 467041, 466619, 466198, 465778, 465358,
  464938, 464518, 464099, 463681, 463262, 462844, 462427, 462010, 461593, 461177, 460760, 460345,
  459930, 459515, 459100, 458686, 458272, 457859, 457446, 457033, 456621, 456209, 455797, 455386,
  454975, 454565, 454155, 453745, 453336, 452927, 452518, 452110, 451702, 451294, 450887, 450481,
  450074, 449668, 449262, 448857, 448452, 448048, 447644, 447240, 446836, 446433, 446030, 445628,
  445226, 444824, 444423, 444022, 443622, 443221, 442821, 442422, 442023, 441624, 441226, 440828,
  440430, 440033, 439636, 439239, 438843, 438447, 438051, 437656, 437261, 436867, 436473, 436079,
  435686, 435293, 434900, 434508, 434116, 433724, 433333, 432942, 432551, 432161, 431771, 431382,
  430992, 430604, 430215, 429827, 429439, 429052, 428665, 428278, 427892, 427506, 427120, 426735,
  426350, 425965, 425581, 425197, 424813, 424430, 424047, 423665, 423283, 422901, 422519, 422138,
  421757, 421377, 420997, 420617, 420237, 419858, 419479, 419101, 418723, 418345, 417968, 417591,
  417214, 416838, 416462, 416086, 415711, 415336, 414961, 414586, 414212, 413839, 413465, 413092,
  412720, 412347, 411975, 411604, 411232, 410862, 410491, 410121, 409751, 409381, 409012, 408643,
  408274, 407906, 407538, 407170, 406803, 406436, 406069, 405703, 405337, 404971, 404606, 404241,
  403876, 403512, 403148, 402784, 402421, 402058, 401695, 401333, 400970, 400609, 400247, 399886,
  399525, 399165, 398805, 398445, 398086, 397727, 397368, 397009, 396651, 396293, 395936, 395579,
  395222, 394865, 394509, 394153, 393798, 393442, 393087, 392733, 392378, 392024, 391671, 391317,
  390964, 390612, 390259, 389907, 389556, 389204, 388853, 388502, 388152, 387802, 387452, 387102,
  386753, 386404, 386056, 385707, 385359, 385012, 384664, 384317, 383971, 383624, 383278, 382932,
  382587, 382242, 381897, 381552, 381208, 380864, 380521, 380177, 379834, 379492, 379149, 378807,
  378466, 378124, 377783, 377442, 377102, 376762, 376422, 376082, 375743, 375404, 375065, 374727,
  374389, 374051, 373714, 373377, 373040, 372703, 372367, 372031, 371695, 371360, 371025, 370690,
  370356, 370022, 369688, 369355, 369021, 368688, 368356, 368023, 367691, 367360, 367028, 366697,
  366366, 366036, 365706, 365376, 365046, 364717, 364388, 364059, 363731, 363403, 363075, 362747,
  362420, 362093, 361766, 361440, 361114, 360788, 360463, 360137, 359813, 359488, 359164, 358840,
  358516, 358193, 357869, 357547, 357224, 356902, 356580, 356258, 355937, 355616, 355295, 354974,
  354654, 354334, 354014, 353695, 353376, 353057, 352739, 352420, 352103, 351785, 351468, 351150,
  350834, 350517, 350201, 349885, 349569, 349254, 348939, 348624, 348310, 347995, 347682, 347368,
  347055, 346741, 346429, 346116, 345804, 345492, 345180, 344869, 344558, 344247, 343936, 343626,
  343316, 343006, 342697, 342388, 342079, 341770, 341462, 341154, 340846, 340539, 340231, 339924,
  339618, 339311, 339005, 338700, 338394, 338089, 337784, 337479, 337175, 336870, 336566, 336263,
  335959, 335656, 335354, 335051, 334749, 334447, 334145, 333844, 333542, 333242, 332941, 332641,
  332341, 332041, 331741, 331442, 331143, 330844, 330546, 330247, 329950, 329652, 329355, 329057,
  328761, 328464, 328168, 327872, 327576, 327280, 326985, 326690, 326395, 326101, 325807, 325513,
  325219, 324926, 324633, 324340, 324047, 323755, 323463, 323171, 322879, 322588, 322297, 322006,
  321716, 321426, 321136, 320846, 320557, 320267, 319978, 319690, 319401, 319113, 318825, 318538,
  318250, 317963, 317676, 317390, 317103, 316817, 316532, 316246, 315961, 315676, 315391, 315106,
  314822, 314538, 314254, 313971, 313688, 313405, 313122, 312839, 312557, 312275, 311994, 311712,
  311431, 311150, 310869, 310589, 310309, 310029, 309749, 309470, 309190, 308911, 308633, 308354,
  308076, 307798, 307521, 307243, 306966, 306689, 306412, 306136, 305860, 305584, 305308, 305033,
  304758, 304483, 304208, 303934, 303659, 303385, 303112, 302838, 302565, 302292, 302019, 301747,
  301475, 301203, 300931, 300660, 300388, 300117, 299847, 299576, 299306, 299036, 298766, 298497,
  298227, 297958, 297689, 297421, 297153, 296884, 296617, 296349, 296082, 295815, 295548, 295281,
  295015, 294749, 294483, 294217, 293952, 293686, 293421, 293157, 292892, 292628, 292364, 292100,
  291837, 291574, 291311, 291048, 290785, 290523, 290261, 289999, 289737, 289476, 289215, 288954,
  288693, 288433, 288173, 287913, 287653, 287393, 287134, 286875, 286616, 286358, 286099, 285841,
  285583, 285326, 285068, 284811, 284554, 284298, 284041, 283785, 283529, 283273, 283017, 282762,
  282507, 282252, 281998, 281743, 281489, 281235, 280981, 280728, 280475, 280222, 279969, 279716,
  279464, 279212, 278960, 278708, 278457, 278206, 277955, 277704, 277453, 277203, 276953, 276703,
  276453, 276204, 275955, 275706, 275457, 275209, 274960, 274712, 274465, 274217, 273970, 273722,
  273476, 273229, 272982, 272736, 272490, 272244, 271999, 271753, 271508, 271263, 271018, 270774,
  270530, 270286, 270042, 269798, 269555, 269312, 269069, 268826, 268583, 268341, 268099, 267857,
};

// the FT2 Amiga period table (Tables.cpp: XMPeriodTable)
static const uint16_t xmper[104] = {
  907, 900, 894, 887, 881, 875, 868, 862, 856, 850, 844, 838,
  832, 826, 820, 814, 808, 802, 796, 791, 785, 779, 774, 768,
  762, 757, 752, 746, 741, 736, 730, 725, 720, 715, 709, 704,
  699, 694, 689, 684, 678, 675, 670, 665, 660, 655, 651, 646,
  640, 636, 632, 628, 623, 619, 614, 610, 604, 601, 597, 592,
  588, 584, 580, 575, 570, 567, 563, 559, 555, 551, 547, 543,
  538, 535, 532, 528, 524, 520, 516, 513, 509, 505, 502, 498,
  494, 491, 487, 483, 480, 477, 474, 472, 470, 468, 466, 464,
  462, 460, 458, 456, 454, 452, 450, 448
};

// the 64-step sine of Sndmix's GetVibratoDelta, in -127..127
static const int8_t modsin[64] = {
  0, 12, 25, 37, 49, 60, 71, 81, 90, 98, 106, 112, 117, 122, 125, 126,
  127, 126, 125, 122, 117, 112, 106, 98, 90, 81, 71, 60, 49, 37, 25, 12,
  0, -12, -25, -37, -49, -60, -71, -81, -90, -98, -106, -112, -117, -122, -125, -126,
  -127, -126, -125, -122, -117, -112, -106, -98, -90, -81, -71, -60, -49, -37, -25, -12
};

static const int8_t itsinus[256] = {
     0,    2,    3,    5,    6,    8,    9,   11,   12,   14,   16,   17,   19,   20,   22,   23,
    24,   26,   27,   29,   30,   32,   33,   34,   36,   37,   38,   39,   41,   42,   43,   44,
    45,   46,   47,   48,   49,   50,   51,   52,   53,   54,   55,   56,   56,   57,   58,   59,
    59,   60,   60,   61,   61,   62,   62,   62,   63,   63,   63,   64,   64,   64,   64,   64,
    64,   64,   64,   64,   64,   64,   63,   63,   63,   62,   62,   62,   61,   61,   60,   60,
    59,   59,   58,   57,   56,   56,   55,   54,   53,   52,   51,   50,   49,   48,   47,   46,
    45,   44,   43,   42,   41,   39,   38,   37,   36,   34,   33,   32,   30,   29,   27,   26,
    24,   23,   22,   20,   19,   17,   16,   14,   12,   11,    9,    8,    6,    5,    3,    2,
     0,   -2,   -3,   -5,   -6,   -8,   -9,  -11,  -12,  -14,  -16,  -17,  -19,  -20,  -22,  -23,
   -24,  -26,  -27,  -29,  -30,  -32,  -33,  -34,  -36,  -37,  -38,  -39,  -41,  -42,  -43,  -44,
   -45,  -46,  -47,  -48,  -49,  -50,  -51,  -52,  -53,  -54,  -55,  -56,  -56,  -57,  -58,  -59,
   -59,  -60,  -60,  -61,  -61,  -62,  -62,  -62,  -63,  -63,  -63,  -64,  -64,  -64,  -64,  -64,
   -64,  -64,  -64,  -64,  -64,  -64,  -63,  -63,  -63,  -62,  -62,  -62,  -61,  -61,  -60,  -60,
   -59,  -59,  -58,  -57,  -56,  -56,  -55,  -54,  -53,  -52,  -51,  -50,  -49,  -48,  -47,  -46,
   -45,  -44,  -43,  -42,  -41,  -39,  -38,  -37,  -36,  -34,  -33,  -32,  -30,  -29,  -27,  -26,
   -24,  -23,  -22,  -20,  -19,  -17,  -16,  -14,  -12,  -11,   -9,   -8,   -6,   -5,   -3,   -2,
};

// ModRandomTable (Tables.cpp): waveform type 3 of vibrato and tremolo
static const int8_t modrand[64] = {
  98, -127, -43, 88, 102, 41, -65, -94, 125, 20, -71, -86, -70, -32, -16, -96,
  17, 72, 107, -5, 116, -69, -62, -40, 10, -61, 65, 109, -18, -38, -13, -76,
  -23, 88, 21, -94, 8, 106, 21, -112, 6, 109, 20, -88, -30, 9, -127, 118,
  42, -34, 89, -4, -51, -72, 21, -29, 112, 123, 84, -101, -92, 98, -54, -95
};

// GetVibratoDelta (Sndmix.cpp:834) for the non-IT tables
static int vib_delta(int type, int pos) {
  pos &= 0x3F;
  switch (type & 3) {
    case 1: return (pos < 32 ? 0 : 255) - pos * 4;   /* ramp down */
    case 2: return pos < 32 ? 127 : -127;            /* square */
    case 3: return modrand[pos];                     /* random */
    default: return modsin[pos];                     /* sine */
  }
}

// libopenmpt's FT2 panning law (Tables.cpp XMPanningTable): 65536*sqrt(p/256).
// XM modules made by FT2 use MixLevels::CompatibleFT2, i.e. this square-root law.
static const uint16_t xmpan[256] = {
      0,  4096,  5793,  7094,  8192,  9159, 10033, 10837, 11585, 12288, 12953, 13585, 14189, 14768, 15326, 15864,
  16384, 16888, 17378, 17854, 18318, 18770, 19212, 19644, 20066, 20480, 20886, 21283, 21674, 22058, 22435, 22806,
  23170, 23530, 23884, 24232, 24576, 24915, 25249, 25580, 25905, 26227, 26545, 26859, 27170, 27477, 27780, 28081,
  28378, 28672, 28963, 29251, 29537, 29819, 30099, 30377, 30652, 30924, 31194, 31462, 31727, 31991, 32252, 32511,
  32768, 33023, 33276, 33527, 33776, 34024, 34270, 34514, 34756, 34996, 35235, 35472, 35708, 35942, 36175, 36406,
  36636, 36864, 37091, 37316, 37540, 37763, 37985, 38205, 38424, 38642, 38858, 39073, 39287, 39500, 39712, 39923,
  40132, 40341, 40548, 40755, 40960, 41164, 41368, 41570, 41771, 41972, 42171, 42369, 42567, 42763, 42959, 43154,
  43348, 43541, 43733, 43925, 44115, 44305, 44494, 44682, 44869, 45056, 45242, 45427, 45611, 45795, 45977, 46160,
  46341, 46522, 46702, 46881, 47059, 47237, 47415, 47591, 47767, 47942, 48117, 48291, 48465, 48637, 48809, 48981,
  49152, 49322, 49492, 49661, 49830, 49998, 50166, 50332, 50499, 50665, 50830, 50995, 51159, 51323, 51486, 51649,
  51811, 51972, 52134, 52294, 52454, 52614, 52773, 52932, 53090, 53248, 53405, 53562, 53719, 53874, 54030, 54185,
  54340, 54494, 54647, 54801, 54954, 55106, 55258, 55410, 55561, 55712, 55862, 56012, 56162, 56311, 56459, 56608,
  56756, 56903, 57051, 57198, 57344, 57490, 57636, 57781, 57926, 58071, 58215, 58359, 58503, 58646, 58789, 58931,
  59073, 59215, 59357, 59498, 59639, 59779, 59919, 60059, 60199, 60338, 60477, 60615, 60753, 60891, 61029, 61166,
  61303, 61440, 61576, 61712, 61848, 61984, 62119, 62254, 62388, 62523, 62657, 62790, 62924, 63057, 63190, 63323,
  63455, 63587, 63719, 63850, 63982, 64113, 64243, 64374, 64504, 64634, 64763, 64893, 65022, 65151, 65279, 65408,
};


static uint16_t le16(const uint8_t *p) { return (uint16_t) (p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) {
  return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

static uint32_t get_base_step(uint32_t rate) {
  return (uint32_t) (((uint64_t) 11418 * 48000) / rate);
}

static void set_error(const char *s) {
  int i = 0;
  for (; s[i] && i < (int) sizeof(X.err) - 1; i++) X.err[i] = s[i];
  X.err[i] = 0;
}

// Note number as FT2 stores it: 1 = C-0 .. 96 = B-7.  The reference period for
// C-4 (file note 49) is 5312 in linear mode and 1712 in Amiga mode, so the
// period is in units of 1/64 semitone (linear) or Amiga period (non-linear).
// Period index n (0 = C-0 as stored by FT2; the reference's internal period
// is our period - 704).  No upper clamp: GetPeriodFromNote accepts the note
// produced by arpeggio, which can exceed the keyboard.
static int period_from_n(int n, int ft) {
  if (n < 0) n = 0;
  if (X.linear) {
    int p;
    if (X.ft2) ft &= ~7;                             // kFT2FinetunePrecision
    p = (131 - n) * 64 - ft / 2;                     // Snd_fx.cpp:6756
    return p < 1 ? 1 : p;
  }
  {
    int rnote, roct, rfine, i, j;
    uint32_t per1, per2;
    if (X.ft2) ft &= ~7;                             // kFT2FinetunePrecision
    rnote = (n % 12) << 3;
    roct = n / 12;
    rfine = ft / 16;
    i = rnote + rfine + 8;
    if (i < 0) i = 0;
    if (i > 103) i = 103;
    per1 = xmper[i];
    if (ft < 0) { rfine--; ft = -ft; } else rfine++;
    j = rnote + rfine + 8;
    if (j < 0) j = 0;
    if (j > 103) j = 103;
    per2 = xmper[j];
    rfine = ft & 15;
    return (int) (((per1 * (16 - rfine) + per2 * rfine) << 1) >> roct);
  }
}

// A pattern note.  The reference clamps note+transpose to NOTE_MIN+11..
// NOTE_MIN+130, i.e. our index 0..119 (C-0..B-7); clamping to 11..130 played
// the bottom octave an octave too high.
static int note_period(int note0, int rel, int ft) {
  int n = note0 + rel;
  if (n < 0) n = 0;
  if (n > 119) n = 119;
  return period_from_n(n, ft);
}

// GetNoteFromPeriod (Snd_fx.cpp:6640): lowest note whose period is <= p, with
// the FT2 +64 finetune offset.  Used by the FT2 arpeggio.
static int note_from_period(int p, int ft) {
  int lo = 0, hi = 119;
  while (lo < hi) {
    int mid = (lo + hi) >> 1;
    if (period_from_n(mid, ft + 64) > p) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

// Period -> 16.16 step per output frame (Snd_fx.cpp:6766 GetFreqFromPeriod).
static uint32_t period_step(int p) {
  uint32_t base = get_base_step(X.rate);
  if (p < 1) p = 1;
  if (!X.linear) {
    // 8363 * 1712 / period
    return (uint32_t) (((uint64_t) base * 1712u) / (uint32_t) p);
  }
  {
    /* GetFreqFromPeriod's FT2 branch (Snd_fx.cpp:6757-6790): the reference's
       period l is 704 units below ours, and the frequency comes straight from
       XMLinearTable with the FT2 octave wraparound.  Approximating the table
       with a few semitone points left a ~0.5 cent bias on every period that is
       not exactly on a semitone (vibrato, slides). */
    uint32_t l = (uint32_t) (p - 704);
    uint32_t idx, div, oct;
    uint64_t v;
    if (l < 1) l = 1;
    if (l > 31999) l = 31999;
    idx = l % 768u;
    div = (9216u + 767u - l) / 768u;
    oct = (14u - div) & 0x1Fu;
    v = ((uint64_t) xmlin[idx] << 18) / X.rate;
    v >>= oct;
    if (!v) v = 1;
    if (v > 0xFFFFFFFFull) v = 0xFFFFFFFFull;
    return (uint32_t) v;
  }
}

// Decode the delta samples in place. 16-bit samples are also compacted to 8-bit: the mixer reads
// them as one byte anyway (the old mixer did >>8 per sample), and sequential 8-bit data is twice
// as cache friendly. Writing d[i] while reading d[2i], d[2i+1] is safe (i <= 2i).
static void sample_decode(xsmp_t *s, uint8_t *d, uint32_t bytes, int bits) {
  if (bits == 16) {
    /* keep the native int16 (little endian, in place): the mixer reads it
       byte-wise, so no alignment is assumed. 8-bit compaction lost the low
       byte of every frame. */
    int16_t old = 0;
    uint32_t n = bytes / 2;
    for (uint32_t i = 0; i < n; i++) {
      old = (int16_t) (old + (int16_t) (d[i * 2] | (d[i * 2 + 1] << 8)));
      d[i * 2] = (uint8_t) (uint16_t) old;
      d[i * 2 + 1] = (uint8_t) ((uint16_t) old >> 8);
    }
    (void) s;
  } else {
    int8_t old = 0;
    for (uint32_t i = 0; i < bytes; i++) {
      old = (int8_t) (old + (int8_t) d[i]);
      d[i] = (uint8_t) old;
    }
  }
}

/* Decoded ADPCM sample (XM reserved 0xAD).  The 4-bit stream is 2x smaller
   than its output, so it cannot be decoded in place; a static scratch buffer
   holds it.  Samples longer than XM_ADPCM_MAX are refused (silent). */
static uint8_t adpcm_buf[XM_ADPCM_MAX];

/* ModPlug 4-bit ADPCM (SampleIO.cpp:142): a 16-entry signed delta table, then
   low nibble / high nibble pairs that accumulate into 8-bit deltas. */
static int xm_adpcm_decode(xsmp_t *s, const uint8_t *d, uint32_t bytes) {
  const uint8_t *tab;
  const uint8_t *in;
  uint32_t n = (s->len + 1u) / 2u;
  uint8_t *out = adpcm_buf;
  int delta = 0;
  uint32_t i;
  if (!s->len || s->len > XM_ADPCM_MAX) return 0;
  if (bytes < 16u || n > bytes - 16u) n = bytes > 16u ? bytes - 16u : 0;
  tab = d;
  in = d + 16;
  for (i = 0; i < n; i++) {
    int8_t dl = (int8_t) tab[in[i] & 0x0F];
    delta = (int8_t) (delta + dl);
    if ((uint32_t) (i * 2) < s->len) out[i * 2] = (uint8_t) delta;
    dl = (int8_t) tab[(in[i] >> 4) & 0x0F];
    delta = (int8_t) (delta + dl);
    if ((uint32_t) (i * 2 + 1) < s->len) out[i * 2 + 1] = (uint8_t) delta;
  }
  s->data = adpcm_buf;
  return 1;
}

/* Peak of an 8-bit decoded sample (the VU base). */
static int xm_sample_peak(const uint8_t *d, uint32_t len) {
  int pk = 0;
  for (uint32_t q = 0; q < len; q++) {
    int v = (int8_t) d[q];
    if (v < 0) v = -v;
    if (v > pk) pk = v;
  }
  return pk > 255 ? 255 : pk;
}

static inline int smp_read(const uint8_t *d, uint32_t idx, int is16) {
  if (is16) return (int16_t) (d[idx * 2] | (d[idx * 2 + 1] << 8));
  return (int8_t) d[idx];
}

static inline int s_next(const uint8_t *d, uint32_t idx, uint32_t end,
                         uint32_t loop, uint32_t llen, int a, int is16) {
  uint32_t j = idx + 1;
  if (j < end) return smp_read(d, j, is16);
  if (!llen) return a;
  {
    uint32_t o = j - end;
    if (o >= llen) o %= llen;
    return smp_read(d, loop + o, is16);
  }
}

static const xins_t *chan_ins(const xchan_t *c) {
  return (c->inst >= 0 && c->inst < X.nins) ? &X.ins[c->inst] : 0;
}

// The XM key map holds a zero-based sample slot; a slot >= numSamples means
// "no sample" and keeps whatever was playing (XMTools.cpp:266).
static int ins_sample(const xins_t *ins, int note0) {
  int v;
  if (!ins || ins->nsmp <= 0) return -1;
  v = ins->keymap ? ins->keymap[(note0 >= 0 && note0 < 96) ? note0 : 0] : 0;
  /* an out-of-range map entry becomes slot 0 after the loader's remap
     (Load_xm.cpp: `Keyboard[k] = sampleSlots[Keyboard[k]]`) */
  if (v >= ins->nsmp) v = 0;
  return ins->first + v;
}

// Point the channel at a sample without touching volume, panning or envelopes.
static void use_sample(xchan_t *c, int smp, int reset_pos) {
  if (smp < 0 || smp >= X.nsmp) { c->active = 0; c->len = 0; c->data = 0; c->hw_data = 0; return; }
  {
    xsmp_t *s = &X.smp[smp];
    uint32_t frames = s->len;      /* the parser already halved a stereo sample */
    c->data = s->data;
    c->hw_data = s->hw_data;
    c->len = frames;
    c->loop = s->loop;
    c->llen = s->llen;
    c->end = s->llen ? s->loop + s->llen : frames;
    c->smp = smp;
    c->is_stereo = s->stereo;
    c->is16 = s->is16;
    c->ltype = s->ltype;
    c->ft = s->ft;
    c->rel = s->rel;
    if (reset_pos) { c->pos = 0; c->dir = 0; }
    c->active = frames ? 1 : 0;
  }
}

static void set_volume_pan(xchan_t *c, int smp) {
  if (smp < 0 || smp >= X.nsmp) return;
  c->vol = X.smp[smp].vol;
  c->pan = X.smp[smp].pan;
}

static void reset_envs(xchan_t *c) {
  c->venv_pos = 0;
  c->penv_pos = 0;
  c->fade = 65536;
  c->keyoff = 0;
  c->notefade = 0;
  c->av_depth = 0;
  c->av_pos = 0;
}

// One envelope point lookup, interpolated in Q16 like the reference's
// InstrumentEnvelope::GetValueFromPosition (ModInstrument.cpp:77) and scaled
// to 0..256. Integer interpolation in 0..64 lost too much at the quiet end of
// a volume envelope (2/64 instead of 1.07/64).
static int env_raw(const uint8_t *p, int n, int pos) {
  int x0 = le16(p), y0 = le16(p + 2), i;
  int32_t v;
  if (pos <= x0) v = (int32_t) y0 << 16;
  else {
    for (i = 1; i < n; i++) {
      int x1 = le16(p + i * 4), y1 = le16(p + i * 4 + 2);
      if (pos <= x1) {
        int dx = x1 - x0;
        int32_t d = ((int32_t) y1 - (int32_t) y0) << 16;
        v = ((int32_t) y0 << 16) +
            (int32_t) (((int64_t) (pos - x0) * d) / dx);
        goto done;
      }
      x0 = x1; y0 = y1;
    }
    v = (int32_t) y0 << 16;
  }
done:
  if (v < 0) v = 0;
  if (v > (64 << 16)) v = 64 << 16;
  return (int) ((v * 4 + 32768) >> 16);      /* 0..256 with rounding */
}

// Envelope position for this tick (Sndmix.cpp:1250): loop first, then sustain.
static int env_value(const xins_t *ins, int which, int pos, int keyoff) {
  const uint8_t *p = which ? ins->penv : ins->venv;
  int n = which ? ins->pnvol : ins->nvol;
  int type = which ? ins->ptype : ins->vtype;
  int ls = which ? ins->pls : ins->vls;
  int le = which ? ins->ple : ins->vle;
  int sus = which ? ins->psus : ins->vsus;
  if (!n || !(type & 1)) return -1;
  if (n > 12) n = 12;
  {
    /* kFT2EnvelopeEscape: when the sustain point is the loop end and the note
       was released, the envelope must not loop any more */
    int esc = X.ft2 && (type & 2) && keyoff && le == sus;
    if ((type & 4) && !esc && ls >= 0 && le > ls && le < n) {
      int a = le16(p + ls * 4), b = le16(p + le * 4);
      if (b > a && pos >= b) pos = a + (pos - a) % (b - a);
    }
  }
  if ((type & 2) && !keyoff && sus >= 0 && sus < n) {
    int a = le16(p + sus * 4);
    if (pos > a) pos = a;
  }
  return env_raw(p, n, pos);
}

// Advance an envelope position one tick, wrapping the loop and holding sustain.
static int env_next(const xins_t *ins, int which, int pos, int keyoff) {
  const uint8_t *p = which ? ins->penv : ins->venv;
  int n = which ? ins->pnvol : ins->nvol;
  int type = which ? ins->ptype : ins->vtype;
  int ls = which ? ins->pls : ins->vls;
  int le = which ? ins->ple : ins->vle;
  int sus = which ? ins->psus : ins->vsus;
  int last;
  if (!n || !(type & 1)) return pos;
  if (n > 12) n = 12;
  pos++;
  {
    int esc = X.ft2 && (type & 2) && keyoff && le == sus;
    if ((type & 4) && !esc && ls >= 0 && le > ls && le < n) {
      int a = le16(p + ls * 4), b = le16(p + le * 4);
      if (b > a && pos >= b) pos = a + (pos - a) % (b - a);
    }
  }
  if ((type & 2) && !keyoff && sus >= 0 && sus < n) {
    int a = le16(p + sus * 4);
    if (pos > a) pos = a;
  }
  last = le16(p + (n - 1) * 4);
  if (pos > last) pos = last;
  return pos;
}

static void vol_slide(xchan_t *ch, int par) {
  if (par & 0xF0) ch->vol += par >> 4;
  else ch->vol -= par & 15;
  if (ch->vol < 0) ch->vol = 0;
  if (ch->vol > 64) ch->vol = 64;
}

static int valid_pattern(int pat) { return pat >= 0 && pat < X.npat; }

static int pat_rows(void) {
  int pat = X.orders[X.order];
  return valid_pattern(pat) ? X.pat[pat].rows : 0;
}

static void chan_update_vol(xchan_t *ch);
static void chan_tick(xchan_t *ch, int tick);
static void tone_porta_initial(xchan_t *c);
static int tick_len(void);

static void try_volcol_porta(xchan_t *c) {
  if (c->volcol >= 0xF0) {
    int p = (c->volcol & 15) * 16;
    if (p) c->tone_mem = p;
    if (c->tone_mem) tone_porta_initial(c);
  }
}

static void apply_volume_column_slides(xchan_t *c) {
  int v = c->volcol;
  if (v >= 0x60 && v <= 0x6F) {
    if (v & 15) c->vol_slide = -(v & 15);
  } else if (v >= 0x70 && v <= 0x7F) {
    if (v & 15) c->vol_slide = v & 15;
  } else if (v >= 0xD0 && v <= 0xDF) {
    /* kFT2VolColMemory: a zero parameter on a non-first tick sets pan to 0 */
    if (v & 15) c->pan_slide = -(v & 15);
    else if (X.ft2) c->pan = 0;             /* kFT2VolColMemory */
  } else if (v >= 0xE0 && v <= 0xEF) {
    if (v & 15) c->pan_slide = v & 15;
  }
}

static void apply_volume_column(xchan_t *c, int first) {
  int v = c->volcol;
  if (v < 0x10) return;
  if (v <= 0x50) {
    c->vol = v - 0x10;
    c->fast_ramp = 1;
  } else if (v >= 0x60 && v <= 0x6F) {
    int p = v & 15;
    if (p) c->vol_slide = -p;
  } else if (v >= 0x70 && v <= 0x7F) {
    int p = v & 15;
    if (p) c->vol_slide = p;
  } else if (v >= 0x80 && v <= 0x8F) {
    if (first) { c->vol -= v & 15; if (c->vol < 0) c->vol = 0; c->fast_ramp = 1; }
  } else if (v >= 0x90 && v <= 0x9F) {
    if (first) { c->vol += v & 15; if (c->vol > 64) c->vol = 64; c->fast_ramp = 1; }
  } else if (v >= 0xA0 && v <= 0xAF) {
    c->vib_speed = v & 15;
  } else if (v >= 0xB0 && v <= 0xBF) {
    c->vib_depth = (v & 15) * 4;
  } else if (v >= 0xC0 && v <= 0xCF) {
    /* Load_xm.cpp:355: the column is scaled *4, then Panning(Pan6bit) multiplies
       by 4 again -> nPan = pan*16, i.e. 240 at the extreme, not 255. */
    c->pan = (v & 15) * 16;
  } else if (v >= 0xD0 && v <= 0xDF) {
    int p = v & 15;
    if (p) c->pan_slide = -p;
  } else if (v >= 0xE0 && v <= 0xEF) {
    int p = v & 15;
    if (p) c->pan_slide = p;
  } else if (v >= 0xF0) {
    int p = (v & 15) * 16;
    if (p) c->tone_mem = p;
  }
}

// A note or instrument cell.  `note` 97 is key-off.  Following Snd_fx.cpp:2945
// (ReadNote) and :1960 (NoteChange), with the FT2 behaviours.
static void do_note_cell(xchan_t *c, int note, int inst) {
  int is_tone = (c->eff == 0x03 || c->eff == 0x05) && note >= 1 && note <= 96;
  int n0 = note - 1;

  if (c->eff == 0x14 && c->par == 0) { note = 0; inst = 0; }  // K00 swallows the note
  if (note || inst) c->fast_ramp = 1;

  /* kFT2Transpose: FT2 ignores a note whose note+transpose leaves the
     keyboard (Snd_fx.cpp:2992).  The transpose comes from the new instrument's
     sample when an instrument number is present. */
  if (note >= 1 && note <= 96) {
    int rel = c->rel;
    if (inst > 0 && inst <= X.nins) {
      const xins_t *ni = &X.ins[inst - 1];
      int ns = ins_sample(ni, note - 1);
      if (ns >= 0) rel = X.smp[ns].rel;
    }
    if (X.ft2) {
      if ((note - 1) + rel < -1 || (note - 1) + rel > 118) note = 0;
    }
  }

  if (note == 97) {
    const xins_t *ins = chan_ins(c);
    /* XM: key-off + sample is a note cut, but only if no instrument number
       and no volume command sit in the same cell (Snd_fx.cpp:3054) */
    int has_inst = (inst > 0 && inst <= X.nins);
    int has_vol = (c->volcol >= 0x10 && c->volcol <= 0x50) || c->eff == 0x0C;
    c->keyoff = 1;
    if (!ins || !ins->nvol || !(ins->vtype & 1)) {
      if (!X.ft2 || (!has_inst && !has_vol)) {
        /* no volume envelope and a bare key-off: note cut (Snd_fx.cpp:3043).
           The cut only zeroes the volume - the fade-out volume is untouched,
           so a volume column later in the row revives the note. */
        c->vol = 0;
        c->notefade = 1;
        return;
      }
      if (has_inst) {
        /* kFT2ReloadSampleSettings: any instrument number recalls the volume
           and panning of the sample that is already playing */
        if (c->len && c->smp >= 0) set_volume_pan(c, c->smp);
        c->fast_ramp = 1;
      }
    }
    return;
  }

  if (note >= 1 && note <= 96) {
    if (is_tone) {
      // FT2: a new note in a portamento row only moves the target; the sample,
      // its volume and panning stay. An instrument number is ignored
      // (kFT2PortaIgnoreInstr), but its envelopes are reset.
      if (inst > 0 && inst <= X.nins && c->len) {
        if (c->smp >= 0) set_volume_pan(c, c->smp);
        reset_envs(c);
      }
      c->note = note;
      c->porta_dest = note_period(n0, c->rel, c->ft);
      c->porta_reached = 0;
      if (inst > 0) { c->keyoff = 0; c->notefade = 0; }  // kFT2PortaIgnoreInstr
      info_note(c - X.ch, note - 1, c->inst + 1, c->vol);
      return;
    }
    if (inst > 0 && inst <= X.nins) {
      int smp;
      c->inst = inst - 1;
      smp = ins_sample(chan_ins(c), n0);
      if (smp >= 0) {
        use_sample(c, smp, 1);
        set_volume_pan(c, smp);
      }
      reset_envs(c);
    } else {
      // note without instrument: the current instrument's key map decides the
      // sample; volume, panning and envelopes are kept (Snd_fx.cpp:1960)
      const xins_t *ins = chan_ins(c);
      int smp = ins_sample(ins, n0);
      if (smp >= 0) use_sample(c, smp, 1);
      else if (c->len) { c->pos = 0; c->dir = 0; }
      c->keyoff = 0;
      c->notefade = 0;
    }
    c->note = note;
    /* A new note restarts the vibrato/tremolo waveform unless the waveform
       type has the "no retrigger" bit (Snd_fx.cpp:2212-2226: nVibratoPos = 0
       when nVibratoType < 4, nTremoloPos = 0 likewise).  Without it the LFO
       phase of every note depended on the previous one. */
    if (!(c->vib_type & 4)) c->vib_pos = 0;
    if (!(c->trem_type & 4)) c->trem_pos = 0;
    c->period = note_period(n0, c->rel, c->ft);
    /* kFT2PortaTargetNoReset: a plain note leaves the portamento target
       alone; only a 3xx/5xx note sets it (Snd_fx.cpp:2166) */
    if (!X.ft2) c->porta_dest = c->period;
    c->pos = 0;
    c->dir = 0;
    c->active = c->len ? 1 : 0;
    c->keyoff = 0;
    c->notefade = 0;
    c->fade = 65536;
    info_note(c - X.ch, note - 1, c->inst + 1, c->vol);
    return;
  }

  // instrument without a note (retrigger): reload volume/pan and the envelopes
  if (inst > 0 && inst <= X.nins) {
    int smp;
    c->inst = inst - 1;
    smp = ins_sample(chan_ins(c), c->note ? c->note - 1 : 0);
    if (smp >= 0) {
      use_sample(c, smp, 0);
      set_volume_pan(c, smp);
      /* InstrumentChange with no last note keeps pModSample=nullptr: the
         channel does not start until a note arrives */
      if (!c->note) c->active = 0;
    } else if (c->len) {
      set_volume_pan(c, c->smp);
    }
    reset_envs(c);
  }
}

static void tone_porta(xchan_t *c, int param) {
  int d = param * 4;
  if (c->period < c->porta_dest || (X.ft2 && c->porta_reached)) {
    c->period += d;
    if (c->period > c->porta_dest) c->period = c->porta_dest;
  } else if (c->period > c->porta_dest) {
    c->period -= d;
    if (c->period < c->porta_dest) {
      c->period = c->porta_dest;
      /* kFT2PortaResetDirection: reaching the target from below makes the
         next portamentos use the other branch (Snd_fx.cpp:4859) */
      if (X.ft2) c->porta_reached = 1;
    }
  }
}

// volume-column tone portamento starts the slide immediately
static void tone_porta_initial(xchan_t *c) {
  if (c->period < c->porta_dest) {
    c->period += c->tone_mem * 4;
    if (c->period > c->porta_dest) c->period = c->porta_dest;
  } else if (c->period > c->porta_dest) {
    c->period -= c->tone_mem * 4;
    if (c->period < c->porta_dest) c->period = c->porta_dest;
  }
}

static void vol_slide_mem(xchan_t *c, int par) {
  if (par) c->vol_slide_mem = par;
  else par = c->vol_slide_mem;
  vol_slide(c, par);
}

static void global_vol_slide(xchan_t *c, int par, int first) {
  if (par) c->glb_slide_mem = par;
  else par = c->glb_slide_mem;
  if (par & 0xF0) par &= 0xF0; else par &= 0x0F;
  if (first) {
    if ((par & 0x0F) == 0x0F && (par & 0xF0)) X.gvol += par >> 4;
    else if ((par & 0xF0) == 0xF0 && (par & 0x0F)) X.gvol -= par & 0x0F;
  } else {
    if (par & 0xF0) X.gvol += par >> 4;
    else X.gvol -= par & 0x0F;
  }
  if (X.gvol < 0) X.gvol = 0;
  if (X.gvol > 64) X.gvol = 64;
}

static void pan_slide_mem(xchan_t *c, int par, int tick) {
  if (par) c->pan_slide_mem = par;
  else par = c->pan_slide_mem;
  if (par & 0xF0) par &= 0xF0; else par &= 0x0F;
  if (tick) {
    if (par & 0xF0) c->pan += par >> 4;
    else c->pan -= par & 0x0F;
    if (c->pan < 0) c->pan = 0;
    if (c->pan > 255) c->pan = 255;
  }
}

static void retrig_volume(xchan_t *c, int dv) {
  static const int8_t t1[16] = { 0,0,0,0, 0,0,10,8, 0,0,0,0, 0,0,24,32 };
  static const int8_t t2[16] = { 0,-1,-2,-4, -8,-16,0,0, 0,1,2,4, 8,16,0,0 };
  int v = c->vol;
  if (t1[dv]) v = (v * t1[dv]) / 16;
  else v += t2[dv];
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  c->vol = v;
  c->fast_ramp = 1;
}

static void do_retrig(xchan_t *c) {
  c->pos = 0;
  c->dir = 0;
  if (!c->len) return;
}

// FT2 Rxy (Snd_fx.cpp:6032): retrigger every x ticks, adjusting the volume.
static void retrig_xm(xchan_t *c, int param, int tick) {
  int speed = param & 0x0F;
  int dv = (param >> 4) & 0x0F;
  int first = (tick == 0);
  if (first && c->row_ins > 0 && (c->row_note == 0 || (c->row_note >= 1 && c->row_note <= 96)))
    c->retrig_count = 1;
  if (c->retrig_count >= speed) {
    if (!first || !(c->row_note >= 1 && c->row_note <= 96)) {
      if (dv) retrig_volume(c, dv);
      do_retrig(c);
      c->retrig_count = 0;
    }
  }
  c->retrig_count++;
}

static void tremor_tick(xchan_t *c, int tick) {
  int param = c->tremor_param;
  if (c->tremor_count & 0x80) {
    if (tick && c->eff == 0x1D) {
      c->tremor_count &= ~0x20;
      if (c->tremor_count == 0x80) c->tremor_count = (param >> 4) | 0xC0;
      else if (c->tremor_count == 0xC0) c->tremor_count = (param & 0x0F) | 0x80;
      else c->tremor_count--;
    }
    if ((c->tremor_count & 0xE0) == 0x80) c->tremor_off = 1;
  }
}

static void tremolo_tick(xchan_t *c, int tick) {
  int delta;
  if (!c->trem_depth) return;
  if ((c->trem_type & 3) == 1) {
    /* kFT2MODTremoloRampWaveform (Sndmix.cpp:931): the ramp-down waveform of
       FT2 depends on the vibrato position (copy-paste bug in FT2) */
    int ramp = (int) ((c->trem_pos * 4u) & 0x7F);
    uint32_t vib = (uint32_t) c->vib_pos;
    if (tick && c->vib_on) vib += (uint32_t) c->vib_speed;
    if ((vib & 0x3F) >= 32) ramp ^= 0x7F;
    delta = ((c->trem_pos & 0x3F) >= 32) ? -ramp : ramp;
  } else {
    delta = vib_delta(c->trem_type, c->trem_pos);
  }
  /* Sndmix.cpp:928 divides a 0..256 volume: (delta*depth)/(1<<5). Our vol is
       0..64, so the same amount is (delta*depth)/128. */
  c->trem_vol = (delta * c->trem_depth) / 128;
  if (tick) c->trem_pos = (c->trem_pos + c->trem_speed) & 63;
}

// The row command, run on every tick (Snd_fx.cpp:2732 ProcessEffects).
static void run_effect(xchan_t *c, int tick) {
  int first = (tick == 0);
  switch (c->eff) {
    case 0x01:
      if (c->par) c->porta_up = c->par;
      if (!first && c->porta_up) c->period -= 4 * c->porta_up;
      break;
    case 0x02:
      if (c->par) c->porta_dn = c->par;
      if (!first && c->porta_dn) c->period += 4 * c->porta_dn;
      break;
    case 0x03:
    case 0x05:
      if (c->par) c->tone_mem = c->par;
      if (!first && c->tone_mem) tone_porta(c, c->tone_mem);
      if (c->eff == 0x05 && !first) vol_slide_mem(c, c->par);
      break;
    case 0x04:
    case 0x06:
      if (c->par & 0x0F) c->vib_depth = (c->par & 0x0F) * 4;
      if (c->par & 0xF0) c->vib_speed = (c->par >> 4) & 15;
      if (c->eff == 0x06 && !first) vol_slide_mem(c, c->par);
      break;
    case 0x07:
      if (c->par & 0x0F) c->trem_depth = (c->par & 0x0F) * 4;
      if (c->par & 0xF0) c->trem_speed = (c->par >> 4) & 15;
      break;
    case 0x08:
      if (first) c->pan = c->par > 255 ? 255 : c->par;
      break;
    case 0x09:
      // the offset runs together with the note: on tick 0, or on the delayed
      // tick of an EDx note (Snd_fx.cpp:3698, triggerNote)
      if (tick == c->note_delay && c->par && c->row_note >= 1 && c->row_note <= 96) {
        uint32_t off = (uint32_t) c->par << 8;
        uint32_t lim = c->llen ? c->end : c->len;
        if (off >= lim) c->active = 0;      // kFT2ST3OffsetOutOfRange
        else { c->pos = (uint64_t) off << 16; c->dir = 0; }
      }
      break;
    case 0x0A:
      if (!first) vol_slide_mem(c, c->par);
      break;
    case 0x0B:
      if (first) X.jump = c->par;
      break;
    case 0x0C:
      if (first) { c->vol = c->par > 64 ? 64 : c->par; c->fast_ramp = 1; }
      break;
    case 0x0D:
      if (first) { X.brk = 1; X.brow = ((c->par >> 4) * 10) + (c->par & 15); }
      break;
    case 0x0E:
      switch (c->par >> 4) {
        case 0x1:
          if (first) {
            int p = c->par & 15;
            if (p) c->fine_porta = (c->fine_porta & 0x0F) | (p << 4);
            else p = c->fine_porta >> 4;
            if (p) c->period -= 4 * p;
          }
          break;
        case 0x2:
          if (first) {
            int p = c->par & 15;
            if (p) c->fine_porta = (c->fine_porta & 0xF0) | p;
            else p = c->fine_porta & 15;
            if (p) c->period += 4 * p;
          }
          break;
        case 0x3:
          break;                                  // glissando: not implemented
        case 0x4:
          c->vib_type = c->par & 7;
          break;
        case 0x5:
          /* E5x: set finetune from the note (Snd_fx.cpp:5341). FT2 writes the
             value as (x-8)<<4 and keeps it for the following notes. */
          if (first && c->row_note >= 1 && c->row_note <= 96) {
            c->ft = (int8_t) (uint8_t) (((c->par & 15) - 8) << 4);
            if (c->period) c->period = note_period(c->row_note - 1, c->rel, c->ft);
          }
          break;
        case 0x6:
          /* PatternLoop (Snd_fx.cpp:6511): E60 sets the start row, E6x with
             x>0 loops; both are remembered per channel (kITFT2PatternLoop). */
          if (first) {
            int p = c->par & 15;
            if (p == 0) {
              c->loop_row = X.row;
            } else {
              int go = 0;
              if (c->loop_cnt) {
                c->loop_cnt--;
                if (c->loop_cnt) go = 1;
              } else {
                c->loop_cnt = p;
                go = 1;
              }
              if (go) {
                X.next_pat_start = c->loop_row;   // FT2 E60 quirk
                if (c->loop_row >= 0) {
                  /* kFT2PatternLoopWithJumps: E6x overwrites the break row of
                     a Dxx located to its left */
                  if (X.brk) X.brow = c->loop_row;
                  X.pat_loop_row = c->loop_row;
                }
              }
            }
          }
          break;
        case 0x7:
          c->trem_type = c->par & 7;
          break;
        case 0x8:
          if (first) c->pan = (c->par & 15) * 17;
          break;
        case 0x9:
          if (first) {
            int p = c->par & 15;
            if (p == 0) do_retrig(c);
            else if (tick > 0 && (tick % p) == 0) do_retrig(c);
          }
          break;
        case 0xA:
          if (first) {
            if (c->par & 15) c->fine_vol = (c->fine_vol & 0x0F) | ((c->par & 15) << 4);
            else c->vol += c->fine_vol >> 4;
          }
          if (first) c->vol += c->par & 15;
          if (c->vol > 64) c->vol = 64;
          break;
        case 0xB:
          if (first) {
            if (c->par & 15) c->fine_vol = (c->fine_vol & 0xF0) | (c->par & 15);
            else c->vol -= c->fine_vol & 15;
          }
          if (first) c->vol -= c->par & 15;
          if (c->vol < 0) c->vol = 0;
          break;
        case 0xC:
          if (tick == (c->par & 15)) { c->vol = 0; c->fast_ramp = 1; }
          break;
        case 0xD:
          if (tick == (c->par & 15)) {
            int note = c->pend_note, ins = c->pend_ins;
            do_note_cell(c, note, ins);
            c->pend_note = c->pend_ins = 0;
          }
          break;
        case 0xE:
          if (first) X.pdelay = c->par & 15;
          break;
        case 0xF:
          break;                                  // MIDI macro
      }
      break;
    case 0x0F:
      if (first && c->par) {
        if (c->par < 32) X.speed = c->par;
        else X.bpm = c->par;
        X.spt = tick_len();
      }
      break;
    case 0x10:
      if (first) X.gvol = c->par > 64 ? 64 : c->par;
      break;
    case 0x11:
      if (!first) global_vol_slide(c, c->par, 0);
      else global_vol_slide(c, c->par, 1);
      break;
    case 0x13:
      pan_slide_mem(c, c->par, tick);
      break;
    case 0x14:
      if (tick == c->par) {
        const xins_t *ins = chan_ins(c);
        c->fast_ramp = 1;
        c->keyoff = 1;
        if (!ins || !ins->nvol || !(ins->vtype & 1)) { c->vol = 0; c->fade = 0; c->notefade = 1; }
        else c->notefade = 0;
      }
      break;
    case 0x1B:
      {
        /* Rxy effect memory is stored per nibble (Snd_fx.cpp:3717) */
        int rp = c->par;
        if (!(rp & 0xF0)) rp |= c->retrig_mem & 0xF0;
        if (!(rp & 0x0F)) rp |= c->retrig_mem & 0x0F;
        if (rp & 0xFF) c->retrig_mem = rp & 0xFF;
        retrig_xm(c, rp, tick);
      }
      break;
    case 0x1D:
      break;                    // the state machine runs in chan_tick
    case 0x1E:
      if (first) {
        if ((c->par & 0xF0) == 0x10) c->period -= (c->par & 15);
        else if ((c->par & 0xF0) == 0x20) c->period += (c->par & 15);
      }
      break;
    default:
      break;
  }
  if (c->period < 1) c->period = 1;
  if (c->period > 32703) c->period = 32703;      // l = 31999, kFT2Periods clamp
}

// One XM pattern cell.  Pattern data may be truncated (smaller packed size
// than rows*channels); libopenmpt then reads zero bytes past the end, i.e.
// every remaining cell is empty.  We must do the same and still run the
// channel's per-tick state, otherwise envelopes pause and the previous row's
// effect keeps running.
static void read_cell(const uint8_t **pp, const uint8_t *end,
                      int *note, int *ins, int *vol, int *eff, int *par) {
  const uint8_t *p = *pp;
  *note = *ins = *vol = *eff = *par = 0;
  if (p >= end) return;
  {
    uint8_t b = *p++;
    if (b & 0x80) {
      if (b & 1) { if (p >= end) { *pp = end; return; } *note = *p++; }
      if (b & 2) { if (p >= end) { *pp = end; return; } *ins = *p++; }
      if (b & 4) { if (p >= end) { *pp = end; return; } *vol = *p++; }
      if (b & 8) { if (p >= end) { *pp = end; return; } *eff = *p++; }
      if (b & 16) { if (p >= end) { *pp = end; return; } *par = *p++; }
    } else {
      if (p + 4 > end) { *pp = end; return; }
      *note = b; *ins = p[0]; *vol = p[1]; *eff = p[2]; *par = p[3];
      p += 4;
    }
  }
  *pp = p;
}

static void parse_row(void) {
  int pat = X.orders[X.order];
  const uint8_t *p, *end;
  int rows;
  X.pat_loop_row = -1;
  if (!valid_pattern(pat)) return;
  p = X.pat[pat].d;
  end = X.pat[pat].end;
  if (!p) return;
  rows = X.pat[pat].rows;
  if (X.row >= rows) return;
  for (int r = 0; r < X.row; r++) {
    for (int c = 0; c < X.chn; c++) {
      int note, inst, vol, eff, par;
      read_cell(&p, end, &note, &inst, &vol, &eff, &par);
    }
  }
  for (int c = 0; c < X.chn; c++) {
    xchan_t *ch = &X.ch[c];
    int note = 0, inst = 0, vol = 0, eff = 0, par = 0;
    read_cell(&p, end, &note, &inst, &vol, &eff, &par);
    ch->eff = (uint8_t) eff;
    ch->par = (uint8_t) par;
    ch->volcol = (uint8_t) vol;
    ch->row_note = note;
    ch->row_ins = inst;
    ch->vol_slide = 0;
    ch->pan_slide = 0;
    ch->trem_vol = 0;
    ch->tremor_off = 0;
    ch->pend_note = ch->pend_ins = 0;
    ch->retrig_count = 0;
    ch->note_delay = 0;
    ch->vib_on = (eff == 0x04 || eff == 0x06 || (vol >= 0xB0 && vol <= 0xBF));
    ch->trem_on = (eff == 0x07);
    if (eff == 0x1D) {
      ch->tremor_count |= 0x80;
      if (par) ch->tremor_param = par;
    }

    if (eff == 0x0E && (par >> 4) == 0x0D) {
      int d = par & 15;
      if (d >= X.speed) d = 0;                   // out of range: ignored
      ch->note_delay = d;
      if (d > 0) { ch->pend_note = note; ch->pend_ins = inst; }
      else do_note_cell(ch, note, inst);
    } else {
      do_note_cell(ch, note, inst);
    }
    if (ch->note_delay <= 0) {
      apply_volume_column(ch, 1);
      try_volcol_porta(ch);
    }

    run_effect(ch, 0);
    chan_tick(ch, 0);
  }
}

/* Skip orders that point past the pattern list; at the end of the order list
   FT2 wraps to the restart position (0 = stop).  Returns -1 at song end. */
static int order_exhausted;      // next_valid_order fell back to the restart order

static int next_valid_order(int o) {
  order_exhausted = 0;
  while (o < X.song && !valid_pattern(X.orders[o])) o++;
  if (o >= X.song || o < 0) {
    order_exhausted = 1;
    o = X.restart;
    while (o < X.song && !valid_pattern(X.orders[o])) o++;
    if (o >= X.song) return -1;
  }
  return o;
}

static void next_row(void) {
  int rows = pat_rows();
  int nextrow = X.row + 1;
  int neworder = X.order;
  int wrapped = 0;

  if (nextrow >= rows) { nextrow = 0; neworder = X.order + 1; wrapped = 1; }

  if ((X.brk || X.jump >= 0) && (X.ft2 || X.pat_loop_row < 0)) {
    /* kFT2PatternLoopWithJumps: Dxx/Bxx fire even while a loop runs */
    int o = next_valid_order(X.jump >= 0 ? X.jump : X.order + 1);
    if (order_exhausted) X.completed = 1;   /* the song ran past its order list */
    int r = X.brk ? X.brow : 0;
    X.jump = -1; X.brk = 0; X.brow = 0; X.pdelay = 0;
    if (o < 0) { X.active = 0; X.ended = 1; return; }
    X.order = o;
    X.row = r;
  } else if (X.pat_loop_row >= 0) {
    /* Pattern loop: repeat the same order from the loop row (Snd_fx.cpp:4110) */
    X.row = X.pat_loop_row;
    if (X.row >= rows) { X.order = X.order + 1; X.row = 0; }
  } else if (wrapped) {
    /* FT2 starts the next pattern on the row of the last E60
       (kFT2LoopE60Restart, Sndmix.cpp:818) */
    int o = next_valid_order(neworder);
    if (order_exhausted) X.completed = 1;   /* one pass of the order list is done */
    if (o < 0) { X.active = 0; X.ended = 1; return; }
    X.order = o;
    X.row = X.ft2 ? X.next_pat_start : 0;   /* kFT2LoopE60Restart */
    X.next_pat_start = 0;
  } else {
    X.row = nextrow;
  }
  if (X.row >= pat_rows()) X.row = 0;
  X.tick = 0;
  parse_row();
}

static void chan_update_vol(xchan_t *ch) {
  const xins_t *ins = chan_ins(ch);
  int c = (int) (ch - X.ch);
  int v = ch->vol + ch->trem_vol;
  int ev, pv;
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  if (ch->tremor_off) v = 0;
  if (ins) {
    ev = env_value(ins, 0, ch->venv_pos, ch->keyoff);
    if (ev >= 0) v = v * ev / 256;
    if (ch->notefade) {
      if (ins->fade) {
        ch->fade -= (int) ins->fade * 2;
        if (ch->fade < 0) ch->fade = 0;
      }
    }
  }
  v = v * X.gvol / 64;
  v = v * ch->fade / 65536;
  ch->mix_vol = v;
  {
    int pan = ch->pan;
    if (ins) {
      pv = env_value(ins, 1, ch->penv_pos, ch->keyoff);
      if (pv >= 0) {
        int ev = pv - 128;                    /* -128..128 (4x the -32..32) */
        if (pan >= 128) pan += ev * (256 - pan) / 128;
        else pan += ev * pan / 128;
      }
    }
    if (pan < 0) pan = 0;
    if (pan > 256) pan = 256;
    {
      /* level: 1.5 * v * panGain (CompatibleFT2's pre-amp and 1.5x headroom);
         the mixer applies (s * gain) >> 8.

         Mix levels (Sndmix.cpp:2556-2575):
           CompatibleFT2 (real FT2, MilkyTracker, new OpenMPT): FT2's square
             root pan law,
           Compatible (clones, PlayerPRO, unknown trackers): linear panning,
           Original (ModPlug 1.0 - 1.16): linear panning at 2/3 of the level. */
      int pl, pr;
      if (X.mix_mode == 0) {
        pl = pan > 0 ? (pan < 256 ? xmpan[256 - pan] : 0) : 65536;
        pr = pan < 256 ? xmpan[pan] : 65536;
      } else {
        pl = pan > 0 ? (pan < 256 ? (256 - pan) * 256 : 0) : 65536;
        pr = pan < 256 ? pan * 256 : 65536;
      }
      {
        int lv = (X.mix_mode == 2) ? 2 : 3;
        ch->lgain = (lv * v * pl) / 512;
        ch->rgain = (lv * v * pr) / 512;
      }
      {
        int tl = ch->lgain << 16, tr = ch->rgain << 16;
        if (tl != ch->tgain_l || tr != ch->tgain_r) {
          int ramp_ok = ch->vramp;
          int rlen;
          ch->tgain_l = tl;
          ch->tgain_r = tr;
          if (!X.ramping) ramp_ok = 0;          // kFT2VolumeRamping is >= 1.04 only
          if (!ramp_ok) {
            ch->cgl = tl;
            ch->cgr = tr;
            ch->dgl = ch->dgr = 0;
            ch->rleft = 0;
          } else {
            int base_ramp = (int)(X.rate ? (X.rate / 200u) : XM_RAMP);
            if (base_ramp < 32) base_ramp = 32;
            rlen = ch->fast_ramp ? base_ramp : X.spt;
            if (rlen < base_ramp) rlen = base_ramp;
            if (rlen > (1 << 19)) rlen = 1 << 19;
            ch->dgl = (int) (((int64_t) tl - ch->cgl) / rlen);
            ch->dgr = (int) (((int64_t) tr - ch->cgr) / rlen);
            ch->rleft = rlen;
          }
        }
      }
      ch->fast_ramp = 0;
      ch->vramp = (v != 0) || (ch->cgl | ch->cgr) != 0;
    }
  }
  {
    int vu = 0;
    if (ch->active && v && ch->data && ch->len) {
      int span = X.spt > 0 ? X.spt : 1;
      uint32_t idx = (uint32_t) (ch->pos >> 16);
      for (int k = 0; k < 4; k++) {
        uint32_t j = idx + (uint32_t) (((uint64_t) ch->step * (uint32_t) (span * k) / 4u) >> 16);
        int t;
        if (j >= ch->len) j = ch->loop < ch->len ? ch->loop : 0;
        t = smp_read(ch->data, j, ch->is16);
        if (ch->is16) t >>= 8;
        if (t < 0) t = -t;
        if (t > vu) vu = t;
      }
      vu = vu * v >> 5;
    }
    if (vu > 255) vu = 255;
    X.vu[c] = (uint8_t) vu;
  }
}

// Per-tick: effects already ran.  Vibrato/auto-vibrato/arpeggio act on a copy
// of the period; envelopes, fade and gains are evaluated here.
static void chan_tick(xchan_t *ch, int tick) {
  const xins_t *ins = chan_ins(ch);
  int p = ch->period;
  int first = (tick == 0);
  /* FT2 arpeggio runs before vibrato/auto-vibrato and works on the current
     period, not on the note (Sndmix.cpp:1551-1594) */
  if (ch->eff == 0x00 && ch->par && !first) {
    int ap = X.speed - (tick % X.speed);
    int n = 0;
    if (ap > 16) ap = 2; else if (ap == 16) ap = 0; else ap %= 3;
    if (ap == 1) n = ch->par >> 4;
    else if (ap == 2) n = ch->par & 15;
    if (ap && X.ft2) {
      int nn = note_from_period(p, ch->ft) + n;
      if (nn < 0) nn = 0;
      p = period_from_n(nn, ch->ft);
      if (nn >= 96) {                         // note >= 108 + NOTE_MIN
        int lim = period_from_n(96, 0);
        if (p < lim) p = lim;
      }
    } else if (ap) {
      /* without kFT2Arpeggio the offsets are added to the note, not to the
         slid period */
      int nn = (ch->note ? ch->note - 1 : 0) + n;
      if (nn < 0) nn = 0;
      if (nn > 119) nn = 119;
      p = period_from_n(nn, ch->ft);
    }
  }
  if (ch->vib_on && ch->vib_depth) {
    int delta;
    int type = ch->vib_type & 3;
    delta = vib_delta(type, ch->vib_pos);
    if (type == 1 && X.ft2) delta = -delta;     // FT2: ramp down is upside down
    delta = (-delta * ch->vib_depth) / 64;
    /* ProcessVibrato passes this to DoFreqSlide, which for XM does
       period -= amount (Snd_fx.cpp:6300), so the period moves the other way */
    p -= delta;
    if (!first) ch->vib_pos = (ch->vib_pos + ch->vib_speed) & 63;
  }
  if (ch->trem_on) tremolo_tick(ch, tick);
  if (ch->tremor_count & 0x80) tremor_tick(ch, tick);
  if (ins && ch->smp >= 0 && ch->smp < X.nsmp) {
    xsmp_t *s = &X.smp[ch->smp];
    if (s->vib_depth) {
      int full = s->vib_depth * 256;
      int ap;
      if (s->vib_sweep == 0) ch->av_depth = full;
      else {
        if (!ch->keyoff && ch->av_depth <= full) ch->av_depth += full / s->vib_sweep;
        if (ch->av_depth > full) ch->av_depth = full;
        else if (ch->keyoff) ch->av_depth = full / s->vib_sweep;
      }
      ch->av_pos += s->vib_rate;
      ap = ch->av_pos & 0xFF;
      {
        int vd;
        int type = s->vib_type;
        /* the XM path of ProcessSampleAutoVibrato (Sndmix.cpp:1900): the
           "Schism" branch above it is IT-only (kITVibratoTremoloPanbrello),
           and for XM the result is added to the period as n/64 */
        if (type == 4) { vd = modrand[ap & 0x3F]; ch->av_pos++; }       // VIB_RANDOM
        else if (type == 1) vd = (ap & 128) ? 64 : -64;                 // VIB_SQUARE
        else if (type == 2) vd = ((0x40 + (ap / 2)) & 0x7F) - 0x40;     // VIB_RAMP_UP
        else if (type == 3) vd = ((0x40 - (ap / 2)) & 0x7F) - 0x40;     // VIB_RAMP_DOWN
        else vd = -itsinus[ap];                                        // VIB_SINE / default
        p += ((vd * ch->av_depth) / 256) / 64;
      }
    }
  }
  ch->play_period = p;
  ch->step = period_step(p);
  chan_update_vol(ch);
#ifdef HOST
  {
    static int tr = -2;
    if (tr == -2) { const char *e = getenv("XM_TRACE_CH"); tr = e ? atoi(e) : -1; }
    if (tr >= 0 && (int) (ch - X.ch) == tr) {
      const xins_t *ti = chan_ins(ch);
      int ev = ti ? env_value(ti, 0, ch->venv_pos, ch->keyoff) : -1;
      fprintf(stderr, "T %d %d %d t%d n%d smp%d pos%u step%u vol%d env%d/%d fade%d pan%d e%02x%02x act%d\n",
              X.order, X.row, X.tick, tick, ch->note, ch->smp,
              (uint32_t) (ch->pos >> 16), ch->step, ch->vol, ev, ch->venv_pos,
              ch->fade, ch->pan, ch->eff, ch->par, ch->active);
    }
  }
#endif
  if (ins) {
    /* kFT2PanSustainRelease: XM sustain points hold the envelope value at the
       sustain point until key-off, which is exactly what the sustain clamp in
       env_next does (the reference keeps processing the instrument envelope
       through playIfPaused). */
    ch->venv_pos = env_next(ins, 0, ch->venv_pos, ch->keyoff);
    ch->penv_pos = env_next(ins, 1, ch->penv_pos, ch->keyoff);
    if ((ins->vtype & 1) && ins->nvol && !(ins->vtype & 4)) {
      int n = ins->nvol > 12 ? 12 : ins->nvol;
      if (ch->venv_pos >= le16(ins->venv + (n - 1) * 4)) {
        // end of a non-looping volume envelope: FT2 starts the fade-out when
        // the note was keyed off, and stops the channel outright when the
        // last point is silent (Sndmix.cpp:1326-1340)
        int lastv = le16(ins->venv + (n - 1) * 4 + 2);
        if (ch->keyoff) ch->notefade = 1;
        if (lastv == 0) { ch->notefade = 1; ch->fade = 0; }
      }
    }
  }
}

static void apply_tick(void) {
  for (int c = 0; c < X.chn; c++) {
    xchan_t *ch = &X.ch[c];
    ch->trem_vol = 0;
    ch->tremor_off = 0;
    ch->vol_slide = 0;
    ch->pan_slide = 0;
    // volume column slides are re-armed every tick
    apply_volume_column_slides(ch);
    if (!ch->active) { continue; }
    if (ch->note_delay > 0 && X.tick == ch->note_delay) {
      int note = ch->pend_note, ins = ch->pend_ins;
      if (note == 0) note = ch->note;      // FT2 retriggers the last note
      do_note_cell(ch, note, ins);
      ch->pend_note = ch->pend_ins = 0;
    }
    if (ch->note_delay > 0 &&
        (X.tick != ch->note_delay || (ch->row_ins == 0 && ch->volcol < 0xF0))) {
      apply_volume_column(ch, 0);
    }
    run_effect(ch, X.tick);
    if (ch->vol_slide) {
      int v = ch->vol + ch->vol_slide;
      ch->vol = v < 0 ? 0 : (v > 64 ? 64 : v);
    }
    if (ch->pan_slide) {
      int p = ch->pan + ch->pan_slide;
      ch->pan = p < 0 ? 0 : (p > 255 ? 255 : p);
    }
    chan_tick(ch, X.tick);
  }
}

/* One tick in output frames. libopenmpt's Classic tempo (Sndfile.cpp:1882)
 * computes muldiv(rate, 5*10000, tempo<<1) and Util::muldiv TRUNCATES
 * (mptBaseUtils.h:148): FT2 plays an integer number of samples per tick and
 * never carries the remainder. Carrying it (the old Q16 accumulator) made us
 * run ~0.9 samples/tick fast: 40 samples/s of drift at 110 BPM. */
static int tick_len(void) {
  uint32_t bpm = X.bpm ? (uint32_t) X.bpm : 125u;
  uint32_t spt = (uint32_t) (((uint64_t) X.rate * 5u) / ((uint64_t) bpm * 2u));
  if (spt < 1) spt = 1;
  return (int) spt;
}

static void tick_arm(void) {
  X.tleft = tick_len();
  X.tickq = 0;
}

static void next_tick(void) {
  int rows = X.speed * (X.pdelay ? X.pdelay : 1);
  if (X.tick + 1 >= rows) {
    next_row();
  } else {
    X.tick++;
    apply_tick();
  }
  tick_arm();

}


/* Minimal unsigned formatter: avoids pulling the whole printf machinery into the
 * firmware (it is linked on every page and was hurting the I-cache). */
static char *dbg_u(char *q, uint32_t v)
{
  char t[10];
  int n = 0;
  if (!v) { *q++ = '0'; return q; }
  while (v) { t[n++] = (char) ('0' + (v % 10u)); v /= 10u; }
  while (n) *q++ = t[--n];
  return q;
}

/* ------------------------------------------------------------------ hardware mixer (IT_HW_MIX)
 *
 * `make -C src/sw HW_MIX=1` (bitstream with HW_MIXER=1) makes the FPGA mix the
 * XM voices; the CPU only runs the sequencer. One voice per channel, slot =
 * channel (XM is limited to 32 channels here). Every tracker tick:
 *   - advance the software positions by the frames the engine really accepted
 *     (MIX_FRAMES 0xFC; the FPGA advances its own 16.16 pos per frame),
 *   - run next_tick() (effects, envelopes, volume/pan),
 *   - build the 8 state words of every slot and commit only the changed ones
 *     (MMIO 0xE0/0xE4/0xEC),
 *   - schedule the next tick from R_US and the BPM (fractional, no drift).
 *
 * Mapping to the RTL state words (same as it_fpga.c):
 *   W0 pos 16.16 | W1 step 16.16 | W2 {gain_r,gain_l} Q7.8 |
 *   W3 {loop_end,loop_start} | W4 {len[15:0],active,loop} |
 *   W5 {ramp[5:0],delta_r[12:0],delta_l[12:0]} |
 *   W6 {target_l,target_r} Q7.8 | W7 base[23:0] in 16-bit words.
 *
 * Gains: the software path mixes (s8 * lgain) >> 8 and scales by og >> 6.
 * With the expanded sample s16 = s8 << 8 and the RTL MAC
 * s16 * (W2 >> 7) >> 8, the matching Q16 gain is lgain * og / 64
 * (lgain = mix_vol * (255 - pan), og = the software master gain).
 *
 * A module falls back to the old fastmix path as a whole unless every sample
 * is mono, forward-loop (or one-shot), and its expanded copy fits in the SDRAM
 * arena. Samples longer than 65535 frames are decimated by a power of two (box
 * filter) and the voice step is divided by the same factor, so the pitch and
 * the length in time stay the same. 16-bit XM samples are already compacted to
 * 8-bit by the parser, so the expansion is the same (int8 << 8) for both; that
 * is exactly the precision the software mixer uses.
 */
#if IT_HW_MIX
#define XM_HW_VOICES 32
#define XM_HW_RAMP   63          /* ramp_len of word 5 is 6 bits */
#define XM_HW_POLL   1024

static int      xm_hw;                  /* this song runs on the mixer */
static uint8_t  xm_hw_reason;           /* why it does not (diagnostics) */
static int      xm_hw_ready;
static uint32_t xm_hw_shadow[XM_HW_VOICES][8];
static uint8_t  xm_hw_have[XM_HW_VOICES];
static uint8_t  xm_hw_act[XM_HW_VOICES];
static uint8_t  xm_hw_seek[XM_HW_VOICES];
static uint16_t xm_hw_gl[XM_HW_VOICES], xm_hw_gr[XM_HW_VOICES];  /* Q7.8 */
static uint32_t xm_hw_next_us;
static uint32_t xm_hw_frac16;           /* Q16 remainder of a tick length */
static uint32_t xm_hw_frames;           /* nominal frames of the tick being played */
static uint32_t xm_hw_frames_seen;      /* MIX_FRAMES value already applied to pos */
static uint64_t xm_hw_frac_us;
static int      xm_hw_tick_open;
static int      xm_hw_paused;           /* xm_hw_pause() really muted the mixer */
static int      xm_hw_batch;            /* 1 = HW MIX_BATCH (0x10C) jitter-free FIFO burst mode */
static int      xm_hw_lost_done;        /* commit_lost already retried (sticky bit) */
static uint16_t xm_hw_commits;
static uint16_t xm_hw_late;             /* ticks the sequencer ran behind the engine */

static void xm_hw_stop(void);

/* Let the engine finish the frame it is in (same rule as it_fpga.c). */
static int xm_hw_wait_idle(void)
{
  for (int i = 0; i < 2000000; i++)
    if (!(MIX_STATUS & 1u)) return 1;
  return 0;
}

/* The RTL wipes word 4 of all 32 voices on the reset/disable scan. The scan
 * advances only in idle windows, so bound it by time (~5 ms), not by a fixed
 * poll count. */
static void xm_hw_wait_clear(void)
{
  uint32_t t0 = R_US;
  while ((MIX_STATUS & 0x80u) && (uint32_t)(R_US - t0) < 5000u) { }
}

static void xm_hw_commit_word(int voice, int word, uint32_t val)
{
  int guard = XM_HW_POLL;
  MIX_IDX = (uint32_t)(voice * 8 + word);
  MIX_DATA = val;
  MIX_COMMIT = 1;
#ifdef XM_HOST_TRACE
  /* the host trace (src/sw/host/xm_hw_trace.c) has no engine that applies and
     clears the pending bit, so every commit counts as accepted there */
  guard = 1;
#else
  while ((MIX_COMMIT & 1u) && --guard) { }
#endif
  if (guard) {
    xm_hw_shadow[voice][word] = val;
    xm_hw_have[voice] |= (uint8_t)(1u << word);
    xm_hw_commits++;
  } else {
    xm_hw_have[voice] = 0;             /* the mixer did not take it: resend */
  }
}

static uint32_t xm_hw_base(const xchan_t *ch)
{
  uintptr_t a = (uintptr_t)ch->hw_data;
  if (!a || a < SDRAM_BASE || a >= SDRAM_BASE + SDRAM_FILE_MAX) return 0;
  return (uint32_t)((a - SDRAM_BASE) >> 1) & 0xFFFFFFu;
}

static int xm_hw_clamp13(int v)
{
  if (v > 4095) return 4095;
  if (v < -4096) return -4096;
  return v;
}

/* Q7.8 target gain from ch->lgain/rgain (mix_vol * pan side) and the master:
 * gain_q16 = lgain * og / 64, then the RTL's >>1 storage. */
static int xm_hw_gain(int lgain, int og)
{
  uint32_t g16;
  if (lgain < 0) lgain = 0; else if (lgain > 32766) lgain = 32766;
  if (og < 0) og = 0; else if (og > 96) og = 96;
  g16 = (uint32_t)(((uint64_t)(uint32_t)lgain * (uint32_t)og) / 64u);
  if (g16 > 0x1FFFFu) g16 = 0x1FFFFu;
  return (int)(g16 >> 1);
}

/* desired 8 state words of one channel, exactly in the mixer's format */
static void xm_hw_build(int i, uint32_t *w)
{
  xchan_t *ch = &X.ch[i];
  int active = (i < X.chn) && ch->active && ch->hw_data && ch->len;
  int k = 0;
  uint32_t len, ls, le, step;
  int loop, og, ramp, rl = 0;
  int32_t tl, tr, cur_l, cur_r, dl = 0, dr = 0;

  {
    const xsmp_t *hs = (ch->smp >= 0 && ch->smp < X.nsmp) ? &X.smp[ch->smp] : 0;
    if (hs) k = hs->hw_shift;
    if (hs && hs->hw_bidi && hs->hw_total) {
      /* the arena copy holds the forward pass and the mirrored reversal: the
         RTL loops it like any forward loop */
      len = hs->hw_total;
      ls = hs->hw_loop;
      le = hs->hw_loop + hs->hw_llen;
    } else {
      /* the arena holds ceil(len / 2^k) frames: the last one must stay playable */
      len = (ch->len + (k ? ((1u << k) - 1u) : 0u)) >> k;
      ls = ch->loop >> k;
      le = (ch->end + (k ? ((1u << k) - 1u) : 0u)) >> k;
      if (k && ch->llen) {
        /* the loop period is rounded in decimated frames, not shifted twice */
        uint32_t w = 1u << k;
        le = ls + ((ch->llen + w / 2u) >> k);
      }
    }
  }
  /* the arena copy has 1/2^k frames for the same duration: advance 1/2^k
     decimated frames per output frame to keep the pitch and the tempo */
  step = (ch->step + (k ? (1u << (k - 1)) : 0u)) >> k;

  if (len > 0xFFFFu) len = 0xFFFFu;
  if (ls > len) ls = len;
  if (le > len) le = len;
  loop = ch->llen && le > ls;

  og = X.vol;
  tl = xm_hw_gain(ch->lgain, og);
  tr = xm_hw_gain(ch->rgain, og);

  /* the current gain is the previous target unless this is a new note/seek */
  cur_l = (xm_hw_act[i] && !xm_hw_seek[i]) ? (int32_t)xm_hw_gl[i] : 0;
  cur_r = (xm_hw_act[i] && !xm_hw_seek[i]) ? (int32_t)xm_hw_gr[i] : 0;

  ramp = XM_HW_RAMP;
  if (xm_hw_frames && ramp > (int)xm_hw_frames) ramp = (int)xm_hw_frames;
  if (ramp < 1) ramp = 1;
  if (tl != cur_l || tr != cur_r) {
    dl = xm_hw_clamp13((tl - cur_l) / ramp);
    dr = xm_hw_clamp13((tr - cur_r) / ramp);
    rl = ramp;
  }
  xm_hw_gl[i] = (uint16_t)tl;
  xm_hw_gr[i] = (uint16_t)tr;

  /* the FPGA owns the running position: send W0 only when the sequencer really
     moved it (a note or a position effect) */
  w[0] = xm_hw_seek[i] ? (uint32_t)((ch->pos >> k) & 0xFFFFFFFFu) : xm_hw_shadow[i][0];
  w[1] = step;
  w[2] = ((uint32_t)(cur_r & 0xFFFF) << 16) | (uint32_t)(cur_l & 0xFFFF);
  w[3] = (le << 16) | ls;
  w[4] = (len << 16) | (active ? 1u : 0u) | (loop ? 4u : 0u);
  w[5] = ((uint32_t)(rl & 0x3F) << 26) |
         ((uint32_t)(dr & 0x1FFF) << 13) | (uint32_t)(dl & 0x1FFF);
  w[6] = ((uint32_t)(tl & 0xFFFF) << 16) | (uint32_t)(tr & 0xFFFF);
  w[7] = xm_hw_base(ch);
}

/* commit only the changed words; a new voice is written inactive-last, a dying
   voice is muted first, so no frame mixes two half-updated voices */
static void xm_hw_commit_voice(int i, const uint32_t *w)
{
  int now = (w[4] & 1u) != 0;
  int have4 = (xm_hw_have[i] >> 4) & 1;
  int need4 = !have4 || xm_hw_shadow[i][4] != w[4];
  int k;

  if (!now) {
    if (need4) xm_hw_commit_word(i, 4, w[4]);
    return;
  }
  /* New note / sample switch on an already-active voice: mute first so
     the RTL clears hold_seen and never mixes half-updated state */
  if (xm_hw_seek[i] && xm_hw_act[i]) {
    xm_hw_commit_word(i, 4, 0);
    need4 = 1;
  }
  for (k = 0; k < 8; k++) {
    if (k == 4) continue;
    if (!(xm_hw_have[i] & (1u << k)) || xm_hw_shadow[i][k] != w[k])
      xm_hw_commit_word(i, k, w[k]);
  }
  if (need4) xm_hw_commit_word(i, 4, w[4]);
}

static void xm_hw_commit(void)
{
  uint32_t w[8];
  int total = 0, retry = 0, pass;
  if (!xm_hw_batch) {
    MIX_CTRL = 5;
    xm_hw_wait_idle();
  }
  for (pass = 0; pass < 2; pass++) {
    xm_hw_commits = 0;
    for (int i = 0; i < XM_HW_VOICES; i++) {
      xm_hw_build(i, w);
      xm_hw_commit_voice(i, w);
      xm_hw_act[i] = (uint8_t)(w[4] & 1u);
    }
    total += xm_hw_commits;
    if (!(MIX_STATUS & 8u)) break;
    if (retry || xm_hw_lost_done) break;
    retry = 1;
    xm_hw_lost_done = 1;
    for (int i = 0; i < XM_HW_VOICES; i++) xm_hw_have[i] = 0;
  }
  if (!xm_hw_batch) MIX_CTRL = 1;
  xm_hw_commits = (uint16_t)(total > 0xFFFF ? 0xFFFF : total);
}

/* Advance the software position by the frames the FPGA just played.
 *
 * The RTL moves in *decimated* frames: word 1 is floor(step / 2^k) and the
 * forward wrap subtracts whole loop lengths while the position is at or past
 * the loop end (mixer_tdm_bram.v S_CALC/S_NORM).  The model below drops the
 * same low bits of the step, so that pos >> k is the RTL's position frame for
 * frame: a later seek (a new note, 9xx) then sends the exact frame, and the
 * one-shot end is detected when the RTL ends it, not earlier. */
static void xm_hw_advance(int frames)
{
  for (int c = 0; c < X.chn; c++) {
    xchan_t *ch = &X.ch[c];
    const xsmp_t *hs = 0;
    uint32_t end, loop_w, llen_w, step, idx;
    int k = 0;
    uint64_t p;

    if (!ch->active || !ch->hw_data || !ch->len) continue;
    if (ch->smp >= 0 && ch->smp < X.nsmp) {
      hs = &X.smp[ch->smp];
      k = hs->hw_shift;
    }
    end = ch->end ? ch->end : ch->len;
    loop_w = ch->loop;
    llen_w = ch->llen;
    if (hs && hs->hw_bidi && hs->hw_total) {
      /* the voice loops over the mirrored copy: the RTL wraps at loop+2*llen */
      end = hs->hw_total << k;
      loop_w = hs->hw_loop << k;
      llen_w = hs->hw_llen << k;
    } else if (k && ch->llen) {
      /* the RTL wraps at the decimated loop start/end; mirror that */
      uint32_t w = 1u << k;
      uint32_t ls = ch->loop >> k;
      uint32_t le = ls + ((ch->llen + w / 2u) >> k);
      uint32_t end_eff = le << k;
      if (end_eff > ch->len) end_eff = ch->len;
      llen_w = (le - ls) << k;
      loop_w = ls << k;
      end = end_eff;
    }
    step = ch->step;
    if (k) {
      /* word 1 is (step + half) >> k (xm_hw_build), so the RTL advances by
         that many decimated frames per output frame: the model must use the
         same rounded value, not the truncated one, or the two drift apart */
      uint32_t half = 1u << (k - 1);
      step = ((step + half) >> k) << k;
    }
    p = ch->pos + (uint64_t) step * (uint32_t) frames;
    idx = (uint32_t) (p >> 16);
    if (idx >= end) {
      if (!llen_w) {
        ch->active = 0;                    /* the FPGA reports done itself */
      } else {
        uint32_t over = idx - end;
        if (over >= llen_w) over %= llen_w;
        /* keep the fractional part: the RTL subtracts whole loop lengths from
           the 16.16 position, it does not snap to a frame */
        ch->pos = ((uint64_t) (loop_w + over) << 16) | (p & 0xFFFFu);
      }
    } else {
      ch->pos = p;
    }
  }
}

/* one tick length in Q16 frames at 48 kHz: 120000 / BPM = 2.5 * 48000 / BPM */
static uint32_t xm_hw_tick_q(void)
{
  /* the same integer samples-per-tick as the software path */
  return (uint32_t) tick_len() << 16;
}

/* Frames the engine played since the last tick, from its own counter (0xFC).
 * The mixer runs on its own; the sequencer only decides when notes change.
 * Every frame it played must reach the position model, otherwise the model
 * stays behind the mixer and the next note's seek makes the mixer jump back
 * (the same audio plays twice).  A stall of the CPU (UI, SD, display) makes
 * the sequencer late - that is counted for the diagnostics - but the model
 * still consumes the whole distance the engine covered. */
static uint32_t xm_hw_played(void)
{
  uint32_t delta = MIX_FRAMES - xm_hw_frames_seen;
  /* One service call can only be as punctual as the main loop calls it; a few
     milliseconds of jitter is not "late".  Count half a tick. */
  if (delta > xm_hw_frames + (xm_hw_frames >> 1) && xm_hw_late < 0xFFFFu) xm_hw_late++;
  xm_hw_frames_seen += delta;
  return delta;
}

/* close the previous tick, run the sequencer, commit, schedule the next one */
static void xm_hw_tick(void)
{
  uint64_t ppos[XM_HW_VOICES];
  int i, frames;

  if (xm_hw_tick_open) {
    if (xm_hw_batch) {
      xm_hw_advance((int)xm_hw_frames);
      xm_hw_frames_seen = MIX_FRAMES;
    } else {
      xm_hw_advance((int) xm_hw_played());
    }
  }

  for (i = 0; i < XM_HW_VOICES; i++) ppos[i] = X.ch[i].pos;
  next_tick();

  for (i = 0; i < XM_HW_VOICES; i++) {
    int act = (i < X.chn) && X.ch[i].active && X.ch[i].hw_data && X.ch[i].len;
    xm_hw_seek[i] = (X.ch[i].pos != ppos[i]) || (act && !xm_hw_act[i]);
    if (xm_hw_seek[i]) xm_hw_have[i] = 0;   /* a seek resends every word */
  }

  xm_hw_frac16 += xm_hw_tick_q();
  frames = (int)(xm_hw_frac16 >> 16);
  xm_hw_frac16 &= 0xFFFFu;
  if (frames < 1) frames = 1;
  xm_hw_frames = (uint32_t)frames;
  xm_hw_tick_open = 1;

  xm_hw_commit();
  if (xm_hw_batch && X.active) {
    MIX_BATCH = (uint32_t)(frames & 0xFFFF);
  }

  xm_hw_frac_us += (uint64_t)frames * 1000000u;
  xm_hw_next_us += (uint32_t)(xm_hw_frac_us / 48000u);
  xm_hw_frac_us %= 48000u;
}

static uint32_t xm_hw_late_us;          /* the worst lateness of a tick, us */

static void xm_hw_service(void)
{
  if (xm_hw_batch) {
    int guard = 0;
    while (!(MIX_BATCH & 0x1FFFFu) && audio_free() >= 4096 && guard++ < 4) {
      xm_hw_tick();
      if (!X.active) break;
    }
    if (!X.active) xm_hw_stop();
    return;
  }
  uint32_t now = R_US;
  int guard = 0;

  /* how much the sequencer was behind its own schedule when it ran */
  {
    int32_t d = (int32_t) (now - xm_hw_next_us);
    if (d > 0 && (uint32_t) d > xm_hw_late_us) xm_hw_late_us = (uint32_t) d;
  }

  while ((int32_t)(now - xm_hw_next_us) >= 0 && guard++ < 2) {
    xm_hw_tick();
    if (!X.active) break;
  }

  if (!X.active) xm_hw_stop();
}

/* probe: does this bitstream have the mixer window? */
static int xm_hw_probe(void)
{
  int ok;
  if (!audio_hw_mixer_enabled()) return 0;
  xm_hw_wait_clear();
  MIX_CTRL = 1;
  ok = (MIX_CTRL & 1u) != 0;
  MIX_CTRL = 0;
  xm_hw_wait_clear();
  return ok;
}

/* reset, wipe the voice table from the driver side, enable, arm the tick IRQ */
static void xm_hw_setup(void)
{
  int v, cleared;
  MIX_CTRL = 2;
  {
    uint32_t t0 = R_US;
    while ((uint32_t)(R_US - t0) < 1000u) { }
  }
  MIX_CTRL = 0;
  xm_hw_wait_clear();
  cleared = !(MIX_STATUS & 0x80u);
  MIX_ENGINE = 1;                        /* clear frames/dropped/sticky bits */
  {
    uint32_t t0 = R_CYCLES;
    while ((uint32_t)(R_CYCLES - t0) < 8u) { }   /* let eng_clr reach the core */
  }
  xm_hw_frames_seen = MIX_FRAMES;
  xm_hw_paused = 0;
  xm_hw_lost_done = 0;
  for (v = 0; v < XM_HW_VOICES; v++) {
    /* If the reset scan finished, W4=0 is already in every voice: mark it as
       known, so the first commit does not send 32 redundant W4 words. If it
       timed out, leave the shadow empty and mute every slot explicitly. */
    xm_hw_have[v] = (uint8_t)(cleared ? (1u << 4) : 0u);
    xm_hw_act[v] = 0;
    xm_hw_seek[v] = 0;
    xm_hw_gl[v] = xm_hw_gr[v] = 0;
    for (int k = 0; k < 8; k++) xm_hw_shadow[v][k] = 0;
  }
  xm_hw_ready = 1;
  xm_hw_batch = (MIX_BATCH & 0x80000000u) != 0;
  MIX_CTRL = 1;
  if (xm_hw_batch) MIX_BATCH = 0;
}

static void xm_hw_stop(void)
{
  if (!xm_hw_ready) return;
  xm_hw_ready = 0;
  xm_hw_paused = 0;
  xm_hw_frames_seen = 0;
  if (xm_hw_batch) {
    MIX_BATCH = 0;
    xm_hw_wait_idle();
  }
  MIX_CTRL = 0;
}

static void xm_hw_pause(int on)
{
  if (!xm_hw || !xm_hw_ready) return;
  if (on) {
    if (xm_hw_paused) return;
    xm_hw_paused = 1;
    if (xm_hw_batch) MIX_BATCH = 0;
    MIX_CTRL = 1;
    xm_hw_wait_idle();
    MIX_CTRL = 0;
    if (xm_hw_batch && xm_hw_tick_open) {
      xm_hw_advance((int)(MIX_FRAMES - xm_hw_frames_seen));
      xm_hw_tick_open = 0;
    }
    xm_hw_frames_seen = MIX_FRAMES;
  } else {
    if (!xm_hw_paused) return;
    xm_hw_paused = 0;
    MIX_CTRL = 2;
    {
      uint32_t t0 = R_US;
      while ((uint32_t)(R_US - t0) < 1000u) { }
    }
    MIX_CTRL = 0;
    xm_hw_wait_clear();
    {
      int cleared = !(MIX_STATUS & 0x80u);
      xm_hw_frames_seen = 0;
      xm_hw_lost_done = 0;
      for (int v = 0; v < XM_HW_VOICES; v++) {
        xm_hw_have[v] = (uint8_t)(cleared ? (1u << 4) : 0u);
        xm_hw_act[v] = 0;
        xm_hw_seek[v] = 1;
        xm_hw_gl[v] = xm_hw_gr[v] = 0;
        for (int k = 0; k < 8; k++) xm_hw_shadow[v][k] = 0;
      }
    }
    xm_hw_tick_open = 0;
    xm_hw_frac16 = 0;
    xm_hw_frac_us = 0;
    xm_hw_late = 0;
    xm_hw_next_us = R_US;
    MIX_CTRL = 1;
    if (xm_hw_batch) MIX_BATCH = 0;
    xm_hw_commit();
    xm_hw_frames_seen = MIX_FRAMES;
  }
}

/* Work out the hardware copy of every sample: the decimation factor, the loop
 * window in arena frames and, for a ping-pong loop, the mirrored forward copy.
 * Pure (the arena is not touched), so the diagnostics can run it again.
 * Returns 0 and sets xm_hw_reason when the module cannot use the mixer:
 * 2 stereo / unmirrorable ping-pong, 3 length (a loop that would collapse),
 * 4 address, 5 boundary, 6 no arena, 7 channels, 8 no mixer window.
 *
 * A ping-pong loop is played by the RTL as a plain forward loop over a mirrored
 * copy: the forward pass [loop, loop+llen) followed by the reversed pass
 * [loop+llen-1 ... loop], i.e. 2*llen frames (both turnaround frames are
 * played twice, exactly as the reflection does: the period of a ping-pong loop
 * is 2*llen frames, confirmed against libopenmpt on 64/32/31-frame loops).
 * The wave shape and the period are then identical to the software mixer's
 * reflection, and the RTL needs no knowledge of the direction. */
static int xm_hw_plan(uint64_t *need_out)
{
  uint64_t need = 0;
  int i;

  xm_hw_reason = 0;
  if (!X.mod || X.mod != (const uint8_t *)SDRAM_BASE || !X.size) {
    xm_hw_reason = 4;
    return 0;
  }
  if (le16(X.mod + 68) > XM_CH) { xm_hw_reason = 7; return 0; }

  for (i = 0; i < X.nsmp; i++) {
    xsmp_t *s = &X.smp[i];
    uintptr_t a;
    uint32_t nlen = 0, ls = 0, ll = 0, total = 0;
    int k = 0, bidi;

    s->hw_bidi = 0;
    s->hw_loop = s->hw_llen = s->hw_total = 0;
    if (!s->data || !s->len) continue;
    if (s->stereo) { xm_hw_reason = 2; return 0; }
    bidi = (s->ltype == 2 && s->llen > 1);
    /* the state words hold a 16-bit length: decimate only the long samples by a
       power of two and scale the voice step, so the pitch stays the same.  A
       mirrored loop needs the extra headroom of the reversed pass, so it may
       have to decimate one step more than a plain loop. */
    for (;;) {
      uint32_t w = 1u << k, half = w / 2u;
      nlen = (s->len + (w - 1u)) >> k;
      ls = ll = 0;
      if (s->llen) {
        ls = s->loop >> k;
        ll = (s->llen + half) >> k;      /* the voice step rounds the same way */
      }
      total = bidi ? ls + 2u * ll : nlen;
      if (total <= 0xFFFFu) break;
      if (++k > 8) { xm_hw_reason = bidi ? 2 : 3; return 0; }
    }
    if (s->llen) {
      if (bidi && (ll < 2 || ls + ll < 2)) { xm_hw_reason = 2; return 0; }
      if (ls + ll > nlen) { xm_hw_reason = 3; return 0; }
      if (k && ll < 2) { xm_hw_reason = 3; return 0; }   /* the loop would collapse */
    }
    a = (uintptr_t)s->data;
    /* the source bytes may be odd: they are read byte by byte and copied to an
       aligned 16-bit arena, so only the window matters here */
    if (a < SDRAM_BASE ||
        a + s->len * (s->is16 ? 2u : 1u) > SDRAM_BASE + SDRAM_FILE_MAX) { xm_hw_reason = 4; return 0; }
    s->hw_shift = (uint8_t) k;
    s->hw_bidi = (uint8_t) bidi;
    s->hw_loop = ls;
    s->hw_llen = bidi ? 2u * ll : ll;
    s->hw_total = total;
    need += (total * 2u + 7u) & ~7u;
  }
  if (need_out) *need_out = need;
  return 1;
}

/* The whole XM file lives in the SDRAM; expanded 16-bit samples go into the
 * free window after it. All-or-nothing: on a single incompatible sample the
 * module keeps the software path and the reason is shown in xm_dbg. */
static int xm_hw_compat_expand(void)
{
  uint64_t need = 0;
  uint32_t used, cur;
  int i, j;

  if (!xm_hw_plan(&need)) return 0;
  used = (X.size + 15u) & ~15u;
  if (used > SDRAM_FILE_MAX || need > SDRAM_FILE_MAX - used) {
    xm_hw_reason = 6;
    return 0;
  }
  /* the 24-bit sample address space cannot represent base+len at the very top
     (it would wrap to 0, i.e. "no limit"): keep one word of headroom */
  if (need && used + need >= SDRAM_FILE_MAX) {
    xm_hw_reason = 5;
    return 0;
  }
  cur = (uint32_t)(SDRAM_BASE + used);
  for (i = 0; i < X.nsmp; i++) {
    xsmp_t *s = &X.smp[i];
    int16_t *dst;
    uint32_t fw, ll;
    int k;
    if (!s->data || !s->len) continue;
    k = s->hw_shift;
    ll = s->hw_bidi ? s->hw_llen / 2u : s->hw_llen;   /* the forward pass length */
    /* frames taken from the source: a mirrored copy stops at the loop end, the
       rest of such a sample can never be reached through the loop */
    fw = s->hw_bidi ? s->hw_loop + ll : s->hw_total;
    cur = (cur + 7u) & ~7u;
    dst = (int16_t *)(uintptr_t)cur;
    if (!k) {
      for (j = 0; j < (int)fw; j++) {
        if (s->is16) dst[j] = (int16_t)(s->data[j * 2] | (s->data[j * 2 + 1] << 8));
        else dst[j] = (int16_t)((int)(int8_t)s->data[j] << 8);
      }
    } else {
      /* box average of 1 << k source frames: cheap anti-aliasing, and the
         step is scaled by the same factor */
      uint32_t w = 1u << k;
      for (j = 0; j < (int)fw; j++) {
        uint32_t base = (uint32_t)j * w, t;
        int sum = 0;
        for (t = 0; t < w; t++) {
          uint32_t idx = base + t;
          if (idx >= s->len) idx = s->len - 1u;
          if (s->is16) sum += smp_read(s->data, idx, 1);
          else sum += (int)(int8_t)s->data[idx];
        }
        {
          int half = (int)w / 2;
          int avg = (sum >= 0) ? (sum + half) / (int)w : (sum - half) / (int)w;
          dst[j] = s->is16 ? (int16_t) avg : (int16_t)(avg << 8);
        }
      }
    }
    if (s->hw_bidi) {
      /* the reversed pass [loop+llen-1 ... loop] (both turnaround frames
         repeat, as in the reflection): it is built from the decimated arena
         data, which is exactly what the RTL plays */
      for (j = 0; (uint32_t) j < ll; j++)
        dst[fw + (uint32_t) j] = dst[fw - 1u - (uint32_t) j];
    }
    s->hw_data = dst;
    cur += s->hw_total * 2u;
  }
  return 1;
}
#endif /* IT_HW_MIX */

static int16_t fmout[XM_MIXBUF * 2];

/* Live diagnostics for the footer, same shape as the IT engine:
 * "<audible>/<channels>v <cpu>% [H h<words> d<dropped> | r<fallback>]" */
static char xm_dbg[64];
static uint32_t xm_dbg_us, xm_dbg_cycles, xm_dbg_pcycles, xm_dbg_ocycles, xm_dbg_tcycles;
static uint32_t xm_svc_end_us, xm_svc_gap_us, xm_svc_dur_us;
uint8_t xm_loop_phase;                 /* the main-loop block that owns the CPU now */
static uint8_t xm_gap_phase;
/* g: the longest gap between the end of one service call and the start of the
 *    next (the main loop / the paint), s: the longest call itself (the tick and
 *    the MMIO commits of the mixer) - both in ms, of the last second */
static int16_t fmout_resampled[512 * 2];
static fm_voice_t fv[XM_CH];

static void emit_chunk_48k(const int32_t *buf, int n, int32_t og) {
  int32_t pkl = X.peak_l, pkr = X.peak_r;
  int32_t ll = X.last_l, lr = X.last_r;
  for (int i = 0; i < n; i++) {
    int32_t l = (buf[2 * i] * og) >> 6;
    int32_t r = (buf[2 * i + 1] * og) >> 6;
    if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
    if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
    int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
    if (al > pkl) pkl = al;
    if (ar > pkr) pkr = ar;
    ll = l; lr = r;
#ifdef HOST
    mixer_write((int16_t)l, (int16_t)r);
#else
    MMIO(0x70) = ((uint32_t)(uint16_t)(int16_t)l << 16) | (uint32_t)(uint16_t)(int16_t)r;
#endif
  }
  X.peak_l = pkl; X.peak_r = pkr;
  X.last_l = ll;  X.last_r = lr;
#ifndef HOST
  audio_note_written(n);
#endif
}

static void emit_chunk_16(const int16_t *buf, int n) {
  int32_t pkl = X.peak_l, pkr = X.peak_r;
  int32_t ll = X.last_l, lr = X.last_r;
  for (int i = 0; i < n; i++) {
    int32_t l = buf[2 * i];
    int32_t r = buf[2 * i + 1];
    int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
    if (al > pkl) pkl = al;
    if (ar > pkr) pkr = ar;
    ll = l; lr = r;
#ifdef HOST
    mixer_write((int16_t)l, (int16_t)r);
#else
    MMIO(0x70) = ((uint32_t)(uint16_t)(int16_t)l << 16) | (uint32_t)(uint16_t)(int16_t)r;
#endif
  }
  X.peak_l = pkl; X.peak_r = pkr;
  X.last_l = ll;  X.last_r = lr;
#ifndef HOST
  audio_note_written(n);
#endif
}

/* One step of the end-of-sample offset decay.  Mirrors EndChannelOfs
 * (MixerLoops.cpp:88): x = (ofs + (ofs > 0 ? 255 : 0)) >> 8, ofs -= x, so the
 * last output value fades out over ~256 frames (5 ms). */
static int ofs_decay(int ofs) {
  return ofs - ((ofs + (ofs > 0 ? 255 : 0)) >> 8);
}

/* Slow path: ping-pong loops and split-stereo samples.  Both are rare, so they
 * get a per-frame loop that mirrors Fastmix.cpp's boundary handling. */
static void mix_slow(xchan_t *ch, int n, int add) {
  int stereo = (ch->smp >= 0 && ch->smp < X.nsmp) ? X.smp[ch->smp].stereo : 0;
  int is16 = ch->is16;
  int shift = is16 ? 16 : 8;
  const uint8_t *L = ch->data;
  const uint8_t *R = ch->data + ch->len * (is16 ? 2 : 1);
  uint32_t loop = ch->loop, end = ch->end, llen = ch->llen;
  int64_t pos = (int64_t) ch->pos;
  int64_t lo64 = (int64_t) ((uint64_t) loop << 16);
  int64_t end64 = (int64_t) ((uint64_t) end << 16);
  int64_t len64 = end64 - lo64;
  int dir = ch->dir ? -1 : 1;
  int ping = (ch->ltype == 2);
  int lg = ch->lgain, rg = ch->rgain;
  int32_t last_l = ch->last_l, last_r = ch->last_r;
  int32_t *mp = mixbuf;
  uint32_t prev_idx = 0xFFFFFFFFu;
  int32_t ca = 0, cb = 0, cdiff = 0;
  int interp = X.interp;
  int i, stop = 0;


  for (i = 0; i < n; i++) {
    uint32_t idx;
    int sL, sR;
    for (;;) {
      if (!llen) {
        idx = (uint32_t) (pos >> 16);
        if (pos < 0 || idx >= ch->len) { stop = 1; break; }
        break;
      }
      if (!ping) {
        if (pos >= end64) {
          int64_t over = pos - end64;
          pos = lo64 + (len64 ? over % len64 : 0);
        }
        idx = (uint32_t) (pos >> 16);
        break;
      }
      if (dir > 0 && pos >= end64) {
        int64_t over = pos - end64;
        if (over < len64) { pos = end64 - over; dir = -1; }
        else { pos = lo64; dir = 1; }
        continue;
      }
      if (dir < 0 && pos < lo64) {
        int64_t np = 2 * lo64 - pos;
        if (np < lo64) np = lo64;

        pos = np;
        dir = 1;
        continue;
      }
      idx = (uint32_t) (pos >> 16);
      break;
    }
    if (stop) break;
    if (!stereo && interp && idx < ch->len) {
      if (idx != prev_idx) {
        if (prev_idx != 0xFFFFFFFFu && idx == prev_idx + 1u && idx + 1u < end) {
          ca = cb;
          cb = smp_read(L, idx + 1u, is16);
        } else if (prev_idx != 0xFFFFFFFFu && idx + 1u == prev_idx) {
          cb = ca;
          ca = smp_read(L, idx, is16);
        } else {
          ca = smp_read(L, idx, is16);
          if (idx + 1u < end) cb = smp_read(L, idx + 1u, is16);
          else if (!llen || ping) cb = ca;
          else cb = smp_read(L, loop + (idx + 1u - end) % llen, is16);
        }
        cdiff = cb - ca;
        prev_idx = idx;
      }
      if (is16) {
        sL = ca + ((cdiff * (int32_t)(((uint32_t)pos >> 1) & 0x7FFFu)) >> 15);
      } else {
        sL = (ca << 8) + ((cdiff * (int32_t)((uint32_t)pos & 0xFFFFu)) >> 8);
      }
      sR = sL;
      last_l = (sL * lg) >> 16;
      last_r = (sR * rg) >> 16;
    } else {
      if (interp && idx < ch->len) {
        int32_t fr = (int32_t)(((uint32_t) pos >> 1) & 0x7FFFu);
        int a = smp_read(L, idx, is16);
        int b;
        if (idx + 1 < end) b = smp_read(L, idx + 1, is16);
        else if (!llen || ping) b = a;
        else b = smp_read(L, loop + (idx + 1 - end) % llen, is16);
        sL = a + (((b - a) * fr) >> 15);
        if (stereo) {
          a = smp_read(R, idx, is16);
          if (idx + 1 < end) b = smp_read(R, idx + 1, is16);
          else if (!llen || ping) b = a;
          else b = smp_read(R, loop + (idx + 1 - end) % llen, is16);
          sR = a + (((b - a) * fr) >> 15);
        } else sR = sL;
      } else {
        sL = smp_read(L, idx, is16);
        sR = stereo ? smp_read(R, idx, is16) : sL;
      }
      last_l = (sL * lg) >> shift;
      last_r = (sR * rg) >> shift;
    }

    if (add) {
      mp[0] += last_l;
      mp[1] += last_r;
    }
    mp += 2;
    if (dir > 0) pos += ch->step;
    else pos -= ch->step;
  }
  ch->last_l = last_l;
  ch->last_r = last_r;
  if (stop) {
    /* the sample ran out: keep decaying its last value for the rest of the
       block instead of cutting the waveform (D6) */
    ch->active = 0; ch->pos = 0; ch->dir = 0;
    int32_t ol = last_l, or_ = last_r;
    for (; i < n; i++) {
      ol = ofs_decay(ol);
      or_ = ofs_decay(or_);
      if (add) {
        mp[0] += ol;
        mp[1] += or_;
      }
      mp += 2;
    }
    ch->ofs_l = ol;
    ch->ofs_r = or_;
    return;
  }
  if (llen) {
    /* The last step may leave the position just outside the loop: fold it back
       now, because ch->pos is an unsigned 16.16 value for the next block.
       A position *before* the loop start is the intro of a ping-pong sample: it
       plays forward (the hardware mirror does the same), so it must not be
       folded into the loop - that used to skip the intro on the second block. */
    if (!ping) {
      if (pos >= end64) {
        int64_t over = pos - end64;
        pos = lo64 + (len64 ? over % len64 : 0);
      }
      if (pos < lo64) pos = lo64;
    } else {
      int guard = 0;
      while (pos >= end64 && guard++ < 8) {
        int64_t over = pos - end64;
        if (over < len64) { pos = end64 - over; dir = -dir; }
        else pos = lo64;
      }
      if (pos < 0) { pos = -pos; dir = -dir; }          /* descending past 0 */
      else if (pos < lo64 && dir < 0) {                 /* past the loop start */
        pos = 2 * lo64 - pos;
        dir = -dir;
      }
    }
    if (pos >= end64) pos = end64 - 1;
  }
  ch->pos = (uint64_t) pos;
  ch->dir = (dir < 0);
}

// Next source frame for interpolation: a forward loop wraps across its start,
// so the last loop frame interpolates into the first one.
#ifdef HOST
static int xm_solo = -2;
static int xm_solo_ch(void) {
  if (xm_solo == -2) { const char *e = getenv("XM_SOLO"); xm_solo = e ? atoi(e) : -1; }
  return xm_solo;
}
#endif

/* Advance a voice that is not mixed this block: silent (volume 0) or dropped
 * by the voice limit.  The FPGA and the reference both keep the sample position
 * running, so a voice that comes back (a volume slide, a fade-in, an envelope
 * that starts at 0) must be at the frame it would have reached - otherwise it
 * restarts out of phase with the rest of the song. */
static void mix_advance(xchan_t *ch, int n)
{
  int64_t pos = (int64_t) ch->pos + (int64_t) ch->step * (int64_t) n;
  uint32_t loop = ch->loop, end = ch->end ? ch->end : ch->len, llen = ch->llen;
  int64_t lo64 = (int64_t) ((uint64_t) loop << 16);
  int64_t end64 = (int64_t) ((uint64_t) end << 16);
  int64_t len64 = end64 - lo64;
  int dir = ch->dir ? -1 : 1;

  if (!llen) {
    if (pos >= (int64_t) ((uint64_t) ch->len << 16)) {
      ch->active = 0;
      ch->pos = 0;
      ch->dir = 0;
      return;
    }
  } else if (ch->ltype != 2) {
    if (pos >= end64) {
      int64_t over = pos - end64;
      pos = lo64 + (len64 ? over % len64 : 0);
    }
  } else {
    /* ping-pong: reflect on both ends (a long silent stretch may cross the
       whole loop several times), but never fold the intro before the loop */
    int guard = 0;
    while (guard++ < 64) {
      if (dir > 0 && pos >= end64) { pos = end64 - (pos - end64); dir = -1; }
      else if (dir < 0 && pos < lo64) { pos = 2 * lo64 - pos; dir = 1; }
      else break;
    }
    if (pos < 0) { pos = -pos; dir = -dir; }
    if (pos >= end64) pos = end64 - 1;
  }
  ch->pos = (uint64_t) pos;
  ch->dir = (dir < 0);
}

static inline __attribute__((always_inline)) void xm_mix_seg(
    int32_t *mp, const void *data, int is16, int ramping, int interp,
    uint32_t *pidx, uint32_t *pfrac, uint32_t si, uint32_t sf,
    int seg, int32_t *pgl, int32_t *pgr, int32_t dl, int32_t dr,
    int32_t *plast_l, int32_t *plast_r)
{
  const int8_t * const p8 = (const int8_t *)data;
  const int16_t * const p16 = (const int16_t *)data;
  uint32_t idx = *pidx;
  uint32_t frac = *pfrac;
  int32_t gl = *pgl, gr = *pgr;
  int32_t gll = gl >> 16, grr = gr >> 16;
  int32_t last_l = *plast_l, last_r = *plast_r;

  if (!interp) {
    uint32_t prev_idx = idx;
    int32_t s = is16 ? (int32_t)p16[idx] : ((int32_t)p8[idx] << 8);
    for (int i = 0; i < seg; i++) {
      if (idx != prev_idx) {
        s = is16 ? (int32_t)p16[idx] : ((int32_t)p8[idx] << 8);
        prev_idx = idx;
      }
      if (ramping) {
        gl += dl; gr += dr;
        gll = gl >> 16; grr = gr >> 16;
      }
      last_l = (s * gll) >> 16;
      last_r = (s * grr) >> 16;
      mp[0] += last_l;
      mp[1] += last_r;
      mp += 2;
      uint32_t t = frac + sf;
      frac = t & 0xFFFFu;
      idx += si + (t >> 16);
    }
  } else {
    uint32_t prev_idx = idx;
    int32_t sa = is16 ? (int32_t)p16[idx] : (int32_t)p8[idx];
    int32_t sb = is16 ? (int32_t)p16[idx + 1u] : (int32_t)p8[idx + 1u];
    int32_t sdiff = sb - sa;

    for (int i = 0; i < seg; i++) {
      if (idx != prev_idx) {
        if (idx == prev_idx + 1u) {
          sa = sb;
          sb = is16 ? (int32_t)p16[idx + 1u] : (int32_t)p8[idx + 1u];
        } else {
          sa = is16 ? (int32_t)p16[idx] : (int32_t)p8[idx];
          sb = is16 ? (int32_t)p16[idx + 1u] : (int32_t)p8[idx + 1u];
        }
        sdiff = sb - sa;
        prev_idx = idx;
      }
      int32_t s = is16 ? (sa + ((sdiff * (int32_t)(frac >> 1)) >> 15))
                       : ((sa << 8) + ((sdiff * (int32_t)frac) >> 8));
      if (ramping) {
        gl += dl; gr += dr;
        gll = gl >> 16; grr = gr >> 16;
      }
      last_l = (s * gll) >> 16;
      last_r = (s * grr) >> 16;
      mp[0] += last_l;
      mp[1] += last_r;
      mp += 2;
      uint32_t t = frac + sf;
      frac = t & 0xFFFFu;
      idx += si + (t >> 16);
    }
  }

  *pidx = idx;
  *pfrac = frac;
  *pgl = gl;
  *pgr = gr;
  *plast_l = last_l;
  *plast_r = last_r;
}

static void mix(int n) {
  // Channel-major.  Gains ramp towards the tick's target (FT2 volume ramping,
  // 5 ms in CompatibleFT2 mode, ProcessRamping in Sndmix.cpp); without it every
  // envelope step and volume slide is a click.
  if (n > XM_MIXBUF) n = XM_MIXBUF;
  for (int i = 0; i < n; i++) { mixbuf[2 * i] = 0; mixbuf[2 * i + 1] = 0; }

  for (int c = 0; c < XM_CH; c++) mix_skip[c] = 0;
#ifdef HOST
  const int max_sw_voices = 28;
#else
  const int max_sw_voices = 16;
#endif
  if (X.chn > max_sw_voices) {
    int order[XM_CH], cnt = 0;
    for (int c = 0; c < X.chn; c++) {
      xchan_t *p = &X.ch[c];
      if (p->active && (p->lgain | p->rgain)) order[cnt++] = c;
    }
    if (cnt > max_sw_voices) {
      for (int i = 1; i < cnt; i++) {
        int v = order[i], g = X.ch[v].mix_vol, j = i - 1;
        while (j >= 0 && X.ch[order[j]].mix_vol < g) { order[j + 1] = order[j]; j--; }
        order[j + 1] = v;
      }
      for (int i = max_sw_voices; i < cnt; i++) mix_skip[order[i]] = 1;
    }
  }
#ifdef XM_PROFILE
  int prof_active = 0;
  for (int c = 0; c < X.chn; c++) {
    xchan_t *p = &X.ch[c];
    if (p->active && (p->lgain | p->rgain) && !mix_skip[c]) prof_active++;
  }
  xm_prof_chan_samples += (uint64_t) prof_active * n;
  if ((uint32_t) prof_active > xm_prof_peak_chan) xm_prof_peak_chan = prof_active;
  xm_prof_blocks++;
  uint32_t sec = xm_prof_out_samples / 48000u;
  if (sec < XM_PROF_SEC) {
    xm_prof_sec_chan_samples[sec] += (uint64_t) prof_active * n;
    xm_prof_sec_samples[sec] += (uint32_t) n;
    if ((uint32_t) prof_active > xm_prof_sec_peak[sec]) xm_prof_sec_peak[sec] = prof_active;
  }
  xm_prof_out_samples += (uint32_t) n;
#endif

  for (int c = 0; c < X.chn; c++) {
    xchan_t *ch = &X.ch[c];
    int32_t gl, gr, dl, dr;
    int rl;
    int add = 1;
    if (!ch->active && (ch->ofs_l | ch->ofs_r)) {
      /* a stopped sample still owes the mixer its decaying DC offset (D6) */
#ifdef HOST
      {
        int solo = xm_solo_ch();
        if (solo >= 0 && c != solo) add = 0;
      }
#endif
      for (int i = 0; i < n; i++) {
        ch->ofs_l = ofs_decay(ch->ofs_l);
        ch->ofs_r = ofs_decay(ch->ofs_r);
        if (add) {
          mixbuf[2 * i] += ch->ofs_l;
          mixbuf[2 * i + 1] += ch->ofs_r;
        }
      }
      continue;
    }
    if (!ch->active) continue;
    if ((ch->lgain | ch->rgain | ch->cgl | ch->cgr) == 0) {
      /* audible nothing, but the sample keeps running */
      mix_advance(ch, n);
      continue;
    }
#ifdef HOST
    /* host-only channel isolation for diagnostics: the other channels keep
       running (positions, envelopes, effects) but do not reach the output */
    {
      int solo = xm_solo_ch();
      if (solo >= 0 && c != solo) add = 0;
    }
#endif
    if (mix_skip[c]) {
      // A voice dropped by the limiter still has to keep its sample position
      // and its ramp state for the next block.
      mix_advance(ch, n);
      ch->cgl = ch->tgain_l;
      ch->cgr = ch->tgain_r;
      ch->rleft = 0;
      continue;
    }
    if (ch->is_stereo || (ch->llen && ch->ltype == 2)) {
      mix_slow(ch, n, add);
      continue;
    }
    gl = ch->cgl; gr = ch->cgr; dl = ch->dgl; dr = ch->dgr; rl = ch->rleft;
    {
      uint32_t idx = (uint32_t)(ch->pos >> 16);
      uint32_t frac = (uint32_t)(ch->pos & 0xFFFFu);
      uint32_t step = ch->step, end = ch->end, loop = ch->loop, llen = ch->llen;
      uint32_t si = step >> 16, sf = step & 0xFFFFu;
      const uint8_t *data = ch->data;
      int is16 = ch->is16;
      int32_t last_l = ch->last_l, last_r = ch->last_r;
      int32_t *mp = mixbuf;
      int rem = n;

      while (rem > 0) {
        if (idx >= end) {
          if (!llen) {
            ch->active = 0;
            int32_t ol = last_l, or_ = last_r;
            for (int k = 0; k < rem; k++) {
              ol = ofs_decay(ol);
              or_ = ofs_decay(or_);
              if (add) { mp[0] += ol; mp[1] += or_; }
              mp += 2;
            }
            ch->ofs_l = ol; ch->ofs_r = or_;
            break;
          }
          uint32_t over = idx - end;
          if (over >= llen) over %= llen;
          idx = loop + over;
        }

        if (idx + 1u >= end || !add) {
          /* Single edge / non-add frame */
          if (rl) { gl += dl; gr += dr; rl--; }
          int32_t s;
          if (X.interp) {
            int32_t a = smp_read(data, idx, is16);
            int32_t b = s_next(data, idx, end, loop, llen, a, is16);
            s = is16 ? (a + (((b - a) * (int32_t)(frac >> 1)) >> 15))
                     : ((a << 8) + (((b - a) * (int32_t)frac) >> 8));
          } else {
            int32_t a = smp_read(data, idx, is16);
            s = is16 ? a : (a << 8);
          }
          last_l = (s * (gl >> 16)) >> 16;
          last_r = (s * (gr >> 16)) >> 16;
          if (add) { mp[0] += last_l; mp[1] += last_r; }
          mp += 2;
          rem--;
          uint32_t t = frac + sf;
          frac = t & 0xFFFFu;
          idx += si + (t >> 16);
          continue;
        }

        /* Fast boundary-free segment: idx + 1 < end guaranteed for all `seg` frames! */
        int seg = rem;
        if (step != 0u) {
          uint32_t dframes = (end - 1u) - idx;
          if (dframes < 0x8000u) {
            uint32_t dist32 = (dframes << 16) - frac;
            uint32_t cnt = (dist32 + step - 1u) / step;
            if (cnt < (uint32_t)seg) seg = (int)cnt;
          } else {
            uint64_t dist64 = ((uint64_t)dframes << 16) - frac;
            uint64_t cnt = (dist64 + step - 1u) / step;
            if (cnt < (uint64_t)seg) seg = (int)cnt;
          }
        }
        if (seg < 1) seg = 1;
        int ramping = (rl > 0);
        if (ramping && seg > rl) seg = rl;

        if (X.interp) {
          if (!is16 && !ramping)
            xm_mix_seg(mp, data, 0, 0, 1, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else if (!is16 && ramping)
            xm_mix_seg(mp, data, 0, 1, 1, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else if (is16 && !ramping)
            xm_mix_seg(mp, data, 1, 0, 1, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else
            xm_mix_seg(mp, data, 1, 1, 1, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
        } else {
          if (!is16 && !ramping)
            xm_mix_seg(mp, data, 0, 0, 0, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else if (!is16 && ramping)
            xm_mix_seg(mp, data, 0, 1, 0, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else if (is16 && !ramping)
            xm_mix_seg(mp, data, 1, 0, 0, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
          else
            xm_mix_seg(mp, data, 1, 1, 0, &idx, &frac, si, sf, seg, &gl, &gr, dl, dr, &last_l, &last_r);
        }

        if (ramping) rl -= seg;
        mp += 2 * seg;
        rem -= seg;
      }
      ch->last_l = last_l;
      ch->last_r = last_r;
      ch->pos = ((uint64_t)idx << 16) | frac;
    }
    ch->cgl = gl; ch->cgr = gr;
    ch->dgl = dl; ch->dgr = dr; ch->rleft = rl;
  }
}

void fpga_xm_service(void) {
  /* how long the CPU stayed away from the sequencer: the panel paint is the
     usual block, and a gap longer than a tick makes the notes late ('l') */
  {
    uint32_t now = R_US;
    if (xm_svc_end_us) {
      uint32_t d = now - xm_svc_end_us;
      if (d > xm_svc_gap_us) { xm_svc_gap_us = d; xm_gap_phase = xm_loop_phase; }
    }
    xm_svc_end_us = now;
  }
  if (!X.active || X.paused) { xm_svc_end_us = R_US; return; }
#ifdef IT_PROFILE
  uint32_t c0 = R_CYCLES;
#endif
#if IT_HW_MIX
  if (xm_hw) {
    /* the FPGA mixes: only the sequencer tick and the MMIO commit run here */
    xm_hw_service();
  } else
#endif
  {
    int free = audio_free();
    int budget = free > 1024 ? 1024 : free;
    while (budget > 2 && X.active) {
      int n = budget > XM_CHUNK ? XM_CHUNK : budget;
      if (X.rate && X.rate < 48000) {
        int lim = (int)(((int64_t)budget * X.rate) / 48000) - 2;
        if (n > lim) n = lim;
      }
      if (n > X.tleft) n = X.tleft;
      if (n <= 0) break;
    
      int remaining = n;
      while (remaining > 0) {
        int chunk = remaining > XM_MIXBUF ? XM_MIXBUF : remaining;
        mix(chunk);
      
        const int32_t og = X.vol;
        if (X.rate == 48000 || X.rate == 0) {
          emit_chunk_48k(mixbuf, chunk, og);
          budget -= chunk;
        } else {
          int out_count = 0;
          for (int i = 0; i < chunk && out_count < 508; i++) {
            int32_t l32 = (mixbuf[2 * i] * og) >> 6;
            int32_t r32 = (mixbuf[2 * i + 1] * og) >> 6;
            if (l32 > 32767) l32 = 32767; else if (l32 < -32768) l32 = -32768;
            if (r32 > 32767) r32 = 32767; else if (r32 < -32768) r32 = -32768;
            int nout = rs_frame(&X.rs, (int16_t)l32, (int16_t)r32, (int16_t(*)[2])&fmout_resampled[2 * out_count]);
            out_count += nout;
          }
          emit_chunk_16(fmout_resampled, out_count);
          budget -= out_count;
        }
      
        remaining -= chunk;
      }
    
      X.tleft -= n;
      if (X.tleft <= 0) next_tick();
    }
  }

#ifdef IT_PROFILE
  xm_dbg_cycles += (uint32_t) (R_CYCLES - c0);
  if ((uint32_t) (R_US - xm_dbg_us) >= 1000000u) {
    uint32_t dt = (uint32_t) (R_US - xm_dbg_us);      /* the REAL window */
    xm_dbg_us = R_US;
    int voices = 0;
    for (int c = 0; c < X.chn; c++)
      if (X.ch[c].active && (X.ch[c].lgain | X.ch[c].rgain)) voices++;
    /* Percent of the CPU: 75 cycles per us at 75 MHz, divided by the real window;
     * otherwise a late service call makes the number exceed 100 %. */
    if (!dt) dt = 1;
    uint32_t pct = (uint32_t) ((uint64_t) xm_dbg_cycles * 100u / ((uint64_t) dt * 75u));
    {
      char *q = xm_dbg;
#if IT_HW_MIX
      *q++ = xm_hw ? 'H' : 'S';
      *q++ = ' ';
#endif
      q = dbg_u(q, (uint32_t) voices);
      *q++ = '/';
      q = dbg_u(q, (uint32_t) X.chn);
      *q++ = 'v'; *q++ = ' ';
      q = dbg_u(q, pct);
      *q++ = '%';
#if IT_HW_MIX
      if (xm_hw) {
        uint32_t st = MIX_STATUS;
        *q++ = ' '; *q++ = 'h'; q = dbg_u(q, xm_hw_commits);
        *q++ = ' '; *q++ = 'd'; q = dbg_u(q, (st >> 8) & 0xFFFFu);
        if (st & 0x78u) { *q++ = ' '; *q++ = 't'; q = dbg_u(q, (st >> 3) & 0xFu); }
        if (xm_hw_late) { *q++ = ' '; *q++ = 'l'; q = dbg_u(q, xm_hw_late); }
        *q++ = ' '; *q++ = 'g'; q = dbg_u(q, xm_svc_gap_us / 1000u);
        *q++ = (char) (xm_gap_phase ? xm_gap_phase : '?');
        *q++ = ' '; *q++ = 's'; q = dbg_u(q, xm_svc_dur_us / 1000u);
        *q++ = ' '; *q++ = 't'; q = dbg_u(q, xm_hw_late_us / 1000u);
        xm_svc_gap_us = 0; xm_svc_dur_us = 0; xm_gap_phase = 0; xm_hw_late_us = 0;
      } else if (xm_hw_reason) {
        *q++ = ' '; *q++ = 'r'; q = dbg_u(q, xm_hw_reason);
      }
#endif
      *q = 0;
    }
    xm_dbg_cycles = 0;
    xm_dbg_pcycles = 0;
    xm_dbg_ocycles = 0;
    xm_dbg_tcycles = 0;
  }
#endif
  {
    uint32_t now = R_US, d = now - xm_svc_end_us;
    if (d > xm_svc_dur_us) xm_svc_dur_us = d;
    xm_svc_end_us = now;
  }
}

const char *fpga_xm_debug(void) {
#ifdef IT_PROFILE
  return X.active ? xm_dbg : "";
#else
  return "";
#endif
}

/* Read the pattern headers/data; returns the offset after the last pattern,
   0 on error.  Version 1.02 stores the row count as a byte + 1. */
static uint32_t xm_read_patterns(uint32_t p, uint32_t size) {
  for (int i = 0; i < X.npat; i++) {
    if (p + 9 > size) { set_error("XM: pattern"); return 0; }
    uint32_t hl = le32(X.mod + p);
    int rows = (X.ver == 0x0102) ? (int) X.mod[p + 4] + 1
                                 : (int) le16(X.mod + p + 5);
    if (rows > 1024) rows = 1024;               // MAX_PATTERN_ROWS
    /* 1.02 stores the row count as one byte, so the packed size moves up */
    uint32_t ps = le16(X.mod + p + (X.ver == 0x0102 ? 6 : 7));
    if (hl < 9 || p + hl + ps > size) { set_error("XM: pattern data"); return 0; }
    X.pat[i].d = X.mod + p + hl;
    X.pat[i].end = X.mod + p + hl + ps;
    X.pat[i].rows = rows;
    p += hl + ps;
  }
  return p ? p : 1;
}

/* Delta-decode a sample's data in place and remember its peak. */
static void xm_finish_sample(xsmp_t *s, const uint8_t *d, uint32_t bytes) {
  int bits = s->is16 ? 16 : 8;
  if (s->adpcm) {
    if (xm_adpcm_decode(s, d, bytes)) {
      s->peak = (uint8_t) xm_sample_peak(s->data, s->len);
    } else {
      /* too long for the scratch buffer: keep the song, drop the sample */
      if (!X.err[0]) set_error("XM: ADPCM too long");
      s->data = 0;
      s->len = s->loop = s->llen = 0;
      s->peak = 0;
    }
    return;
  }
  s->data = d;
  if (s->stereo) {
    /* split stereo: delta-code each half, keep [L][R] */
    sample_decode(s, (uint8_t *) d, bytes / 2, bits);
    sample_decode(s, (uint8_t *) d + bytes / 2, bytes / 2, bits);
  } else {
    sample_decode(s, (uint8_t *) d, bytes, bits);
  }
  {
    int pk = 0;
    for (int q = 0; q < (int) s->len; q++) {
      int v;
      if (s->is16) {
        v = (int16_t) (d[q * 2] | (d[q * 2 + 1] << 8));
        v >>= 8;
      } else v = (int8_t) d[q];
      if (v < 0) v = -v;
      if (v > pk) pk = v;
    }
    s->peak = (uint8_t) (pk > 255 ? 255 : pk);
  }
}

static int parse_xm(uint32_t size) {
  if (size < 80 || memcmp(X.mod, "Extended Module: ", 17)) { set_error("XM: signature"); return -1; }
  if (X.mod[37] != 0x1A) { set_error("XM: 0x1a"); return -1; }
  uint32_t hs = le32(X.mod + 60);
  if (hs < 20 || 60 + hs > size) { set_error("XM: header"); return -1; }
  memset(X.pat, 0, sizeof(X.pat));
  memcpy(X.title, X.mod + 17, 20); X.title[20] = 0;
  for (int i = 19; i >= 0 && X.title[i] == ' '; i--) X.title[i] = 0;
  X.song = le16(X.mod + 64);
  X.empty_orders = (X.song == 0);
  X.restart = le16(X.mod + 66);
  X.chn = le16(X.mod + 68);
  X.npat = le16(X.mod + 70);
  X.nins = le16(X.mod + 72);
  X.linear = le16(X.mod + 74) & 1;
  X.ver = le16(X.mod + 58);
  X.speed = le16(X.mod + 76);
  X.bpm = le16(X.mod + 78);
  if (X.song < 1 || X.song > 256) X.song = 1;
  if (X.restart < 0 || X.restart >= X.song) X.restart = 0;
  if (X.chn < 1 || X.chn > XM_CH) X.chn = XM_CH;
  // The reference mixes at 48 kHz; keep that for every module.  Interpolation
  // stays off for very wide songs, where the nearest path is what keeps the
  // FIFO alive on the MCU.
  /* SW mixer rate: full 48 kHz + 15-bit linear interp up to 16ch;
     >16ch uses fast 24 kHz nearest-neighbor + 4-pt cubic Hermite upsampling to 48 kHz
     so dense 32-channel XM modules play smoothly with U=0 alongside 800x600 UI+FFT.
     HW mixer overrides X.rate = 48000 below when active. */
#ifdef HOST
  X.rate = 48000;
  X.interp = 1;
#else
  X.rate = (X.chn <= 16) ? 48000 : 24000;
  X.interp = (X.chn <= 16) ? 1 : 0;
#endif
  if (X.npat > XM_PAT) X.npat = XM_PAT;
  if (X.nins > XM_INS) X.nins = XM_INS;
  if (80u + 256u > size) { set_error("XM: order table"); return -1; }
  for (int i = 0; i < 256; i++) X.orders[i] = X.mod[80 + i];
  /* an empty order list means one order of pattern 0 (Load_xm.cpp:713) */
  if (X.empty_orders) { X.orders[0] = 0; X.song = 1; }

  /* Tracker detection (Load_xm.cpp:611-700).  It selects the mix levels and,
     for modules confirmed as ModPlug-made, disables every FT2 quirk. */
  {
    const uint8_t *tn = X.mod + 38;
    int ft2_generic = 0, dclone = 0, confirmed = 0, new_mp = 0, pp = 0, cft2 = 0;
    X.mix_mode = 1;                     /* Compatible while nothing is known */
    if (hs == 276 && !memcmp(tn, "FastTracker v2.00   ", 20)) {
      if (X.ver < 0x0104) {
        ft2_generic = 1;
      } else {
        int nul = -1, tail_blank = 1;
        for (int i = 0; i < 20; i++) if (X.mod[17 + i] == 0) { nul = i; break; }
        if (nul >= 0) {
          for (int i = nul + 1; i < 20; i++)
            if (X.mod[17 + i] != ' ') { tail_blank = 0; break; }
        }
        if (nul < 0) {
          ft2_generic = 1;
          new_mp = 1;
          if (!X.restart) pp = 1;
        } else if (X.restart) {
          dclone = 1; new_mp = 1;         /* FT2 clone */
        } else if (nul == 19) {
          dclone = 1; new_mp = 1; pp = 1; /* FT2 clone (PlayerPRO-ish) */
        } else if (tail_blank) {
          confirmed = 1; pp = 1;          /* PlayerPRO */
        } else {
          dclone = 1; new_mp = 1;         /* FT2 clone (MPT) */
        }
      }
    } else if (!memcmp(tn, "FastTracker v 2.00  ", 20)) {
      confirmed = 1; new_mp = 1;          /* MPT 1.0 alpha / beta */
    } else if (!memcmp(tn, "Fasttracker II clone", 20)) {
      ft2_generic = 1;
    } else if (!memcmp(tn, "MilkyTracker ", 12)) {
      if (memcmp(tn + 12, "        ", 8)) cft2 = 1;
    } else if (!memcmp(tn, "OpenMPT ", 8)) {
      /* OpenMPT >= 1.22.07.19 keeps the FT2 pan law */
      int maj = 0, min = 0, rel = 0;
      const uint8_t *v = tn + 8;
      while (*v >= '0' && *v <= '9') maj = maj * 10 + (*v++ - '0');
      if (*v == '.') v++;
      while (*v >= '0' && *v <= '9') min = min * 10 + (*v++ - '0');
      if (*v == '.') v++;
      while (*v >= '0' && *v <= '9') rel = rel * 10 + (*v++ - '0');
      if (maj > 1 || (maj == 1 && (min > 22 || (min == 22 && rel >= 7)))) cft2 = 1;
    }
    X.det_ft2 = ft2_generic;
    X.det_clone = dclone;
    X.det_newmp = new_mp;
    X.det_pp = pp;
    X.det_confirmed = confirmed;
    X.det_cft2 = cft2;
  }

  uint32_t p = 60 + hs;
  int old_xm = (X.ver < 0x0104);
  /* XM < 1.04 stores the patterns after the instruments (Load_xm.cpp:935) */
  if (!old_xm) {
    p = xm_read_patterns(p, size);
    if (!p) return -1;
  }

  X.nsmp = 0;
  memset(X.ins, 0, sizeof(X.ins));
  memset(X.smp, 0, sizeof(X.smp));
  for (int i = 0; i < X.nins; i++) {
    uint32_t isz;
    int ns;
    xins_t *ins;
    if (p + 4 > size) break;
    isz = le32(X.mod + p);
    if (isz == 0) isz = 263;                    // FT2 treats 0 as a full header
    if (isz < 29) {                             // a short/empty slot: skip it
      if (p + isz > size) break;
      p += isz;
      continue;
    }
    if (p + isz > size) break;
    ns = le16(X.mod + p + 27);
    ins = &X.ins[i];
    ins->name = X.mod + p + 4;
    ins->nsmp = 0;
    ins->keymap = 0;
    ins->venv = ins->penv = 0;
    if (ns > 0 && isz >= 33) {
      uint32_t shs = le32(X.mod + p + 29);
      if (shs < 40) shs = 40;
      ins->keymap = X.mod + p + 33;
      ins->venv = X.mod + p + 129;
      ins->penv = X.mod + p + 177;
      ins->nvol = X.mod[p + 225];
      ins->pnvol = X.mod[p + 226];
      ins->vtype = X.mod[p + 233];
      ins->ptype = X.mod[p + 234];
      ins->vsus = X.mod[p + 227];
      ins->vls = X.mod[p + 228];
      ins->vle = X.mod[p + 229];
      ins->psus = X.mod[p + 230];
      ins->pls = X.mod[p + 231];
      ins->ple = X.mod[p + 232];
      ins->fade = le16(X.mod + p + 239);
      {
        /* auto-vibrato settings live in the instrument header */
        uint8_t vt = X.mod[p + 235], vs = X.mod[p + 236];
        uint8_t vd = X.mod[p + 237], vr = X.mod[p + 238];
        (void) vt; (void) vs; (void) vd; (void) vr;
      }
      ins->first = X.nsmp;
      {
        uint32_t sh = p + isz;
        uint32_t data = sh + (uint32_t) ns * shs;
        uint32_t dpos;
        if (data > size) { set_error("XM: sample headers"); return -1; }
        dpos = data;
        for (int j = 0; j < ns; j++) {
          const uint8_t *h;
          uint32_t ln, lps, lpl, samples, ls, ll;
          int16_t ft;
          uint8_t type, bits, adpcm;
          xsmp_t *s;
          if (X.nsmp >= XM_SMP) break;
          h = X.mod + sh + (uint32_t) j * shs;
          ln = le32(h);
          lps = le32(h + 4);
          lpl = le32(h + 8);
          ft = (int8_t) h[13];
          type = h[14];
          bits = (type & 0x10) ? 16 : 8;
          /* reserved 0xAD + 8-bit mono = ModPlug 4-bit ADPCM (XMTools.cpp:419) */
          adpcm = (h[17] == 0xAD && !(type & 0x10) && !(type & 0x20));
          samples = bits == 16 ? ln / 2 : ln;
          ls = bits == 16 ? lps / 2 : lps;
          ll = bits == 16 ? lpl / 2 : lpl;
          {
            /* ADPCM stores a 16-byte table plus half the frames */
            uint32_t flen = adpcm ? 16u + (ln + 1u) / 2u : ln;
            if (!old_xm && dpos + flen > size) { set_error("XM: sample data"); return -1; }
          }
          s = &X.smp[X.nsmp];
          s->data = old_xm ? 0 : X.mod + dpos;
          s->name = (shs >= 40) ? (h + 18) : 0;
          s->stereo = (uint8_t) ((type & 0x20u) != 0);
          if (s->stereo) { samples >>= 1; ls >>= 1; ll >>= 1; }
          s->len = samples;
          s->loop = ls;
          s->llen = (type & 3) && ll > 1 ? ll : 0;
          if (s->len && s->loop + s->llen > s->len) s->llen = 0;
          s->vol = h[12] > 64 ? 64 : h[12];
          s->pan = h[15];                       // 0 is hard left, not centre
          s->ltype = (uint8_t) (type & 3u);
          s->is16 = (uint8_t) (bits == 16);
          s->adpcm = adpcm;
          /* Tracker heuristics of the sample header (Load_xm.cpp:860-900) */
          {
            int resv = h[17];
            if (resv != 0 && resv != 0xAD) X.det_newmp = 0;
            if (s->pan != 128) X.det_pp = 0;
            if ((ft & 0x0F) && ft != 127) X.det_pp = 0;
            if ((X.det_ft2 || X.det_clone || X.det_confirmed) &&
                (X.det_newmp || X.det_pp) && !X.det_confirmed) {
              int name_bad = 0;
              if (resv > 22) name_bad = 1;
              else {
                for (int k = resv; k < 22; k++)
                  if (h[18 + k] != ' ') { name_bad = 1; break; }
              }
              if (name_bad) { X.det_confirmed = 1; X.det_ft2 = 0; }
            }
          }
          if (adpcm) { s->stereo = 0; s->is16 = 0; }
          s->hw_data = 0;
          s->ft = ft;
          s->rel = (int8_t) h[16];
          s->vib_type = X.mod[p + 235];
          s->vib_sweep = X.mod[p + 236];
          s->vib_depth = X.mod[p + 237];
          s->vib_rate = X.mod[p + 238];
          if (!old_xm) xm_finish_sample(s, X.mod + dpos, ln);
          X.nsmp++;
          ins->nsmp++;
          if (!old_xm) dpos += adpcm ? 16u + (ln + 1u) / 2u : ln;
        }
        p = old_xm || ins->nsmp == 0 ? sh + (uint32_t) ns * shs : dpos;
      }
    } else {
      p += isz;
    }
  }

  /* Mix levels (Load_xm.cpp:1040-1075) */
  if (X.det_confirmed && X.det_newmp) {
    /* ModPlug 1.0 - 1.16 (and ModPlug's ADPCM packing): Original levels and
       every FT2 quirk switched off.  A PlayerPRO-only match keeps the default
       Compatible levels (Load_xm.cpp:1020-1050). */
    X.mix_mode = (X.det_ft2 || X.det_cft2) ? 0 : 2;
    X.ft2 = 0;
  } else if (X.det_ft2 || X.det_cft2) {
    X.mix_mode = 0;                     /* CompatibleFT2: FT2 pan law */
    X.ft2 = 1;
  } else {
    X.mix_mode = 1;                     /* Compatible: linear panning */
    X.ft2 = 1;
  }
  X.ramping = (X.ver >= 0x0104) && X.ft2;

  if (old_xm) {
    /* patterns, then the sample data (Load_xm.cpp:935) */
    p = xm_read_patterns(p, size);
    if (!p) return -1;
    for (int i = 0; i < X.nsmp; i++) {
      xsmp_t *s = &X.smp[i];
      uint32_t bytes = s->adpcm ? 16u + (s->len + 1u) / 2u
                                : s->len * (s->is16 ? 2u : 1u) * (s->stereo ? 2u : 1u);
      if (p + bytes > size) { set_error("XM: sample data"); return -1; }
      xm_finish_sample(s, X.mod + p, bytes);
      p += bytes;
    }
  }

#if IT_HW_MIX
  /* Decide before parse_row(): note_step() must use the 48 kHz rate when the
     FPGA mixes, so the first row already gets the right steps. */
  xm_hw = 0;
  if (xm_hw_probe()) {
    if (xm_hw_compat_expand()) {
      X.rate = 48000;
      X.interp = 0;
      xm_hw = 1;
    }
  } else {
    xm_hw_reason = audio_hw_mixer_enabled() ? 8 : 0;
  }
#endif
  memset(X.ch, 0, sizeof(X.ch));
  for (int c = 0; c < X.chn; c++) X.ch[c].pan = 128;
  X.order = 0; X.row = 0; X.tick = 0;
  if (!X.speed) X.speed = 6;
  if (!X.bpm) X.bpm = 125;
  X.spt = tick_len();
  X.tickq = 0;
  X.tleft = X.spt;
  X.jump = -1; X.brk = 0; X.brow = 0; X.pdelay = 0;
  X.pat_loop_row = -1;
  X.next_pat_start = 0;
  for (int i = 0; i < XM_CH; i++) X.ch[i].loop_row = -1, X.ch[i].loop_cnt = 0;
  X.gvol = 64;
  X.vol = 64;
  X.paused = 0;
  X.peak_l = X.peak_r = 0;
  rs_init(&X.rs, X.rate);
  memset(X.vu, 0, sizeof(X.vu));
  while (X.order < X.song && !valid_pattern(X.orders[X.order])) X.order++;
  if (X.order >= X.song) { set_error("XM: no patterns"); return -1; }
  for (int c = 0; c < X.chn; c++) {
    X.ch[c].note = 0;
    X.ch[c].inst = -1;
    X.ch[c].smp = -1;
    X.ch[c].fade = 65536;
    X.ch[c].period = 1;
    X.ch[c].vib_type = 0;
    X.ch[c].trem_type = 0;
  }
  parse_row();
  /* The reference processes the row effects (Fxx tempo/speed included) before
     it computes the length of the tick that follows (Sndmix.cpp:2126-2139:
     ProcessRow() -> m_nSamplesPerTick = GetTickDuration()), so a command in
     row 0 already governs the first tick.  Arm it here instead of before
     parse_row(): otherwise the first row is one old-length tick short. */
  tick_arm();
  X.active = 1;
  X.ended = 0;
  X.completed = 0;
  xm_dbg[0] = 0;
  xm_dbg_us = xm_dbg_cycles = xm_dbg_pcycles = xm_dbg_ocycles = xm_dbg_tcycles = 0;
  X.err[0] = 0;
  return 0;
}

#ifdef HOST
/* Host diagnostic: the sample census plus the hardware-mixer plan (would the
 * module play on the FPGA, and how are the ping-pong loops mirrored). */
const char *xm_fpga_hw_diag(void)
{
  static char b[224];
  int bidi = 0, st = 0, s16 = 0, adp = 0, nz = 0, mir = 0, kmax = 0;
  uint32_t mx = 0, lmax = 0;
  uint64_t need = 0;
  int ok;
  for (int i = 0; i < X.nsmp; i++) {
    xsmp_t *s = &X.smp[i];
    if (!s->data || !s->len) continue;
    nz++;
    if (s->ltype == 2) bidi++;
    if (s->stereo) st++;
    if (s->is16) s16++;
    if (s->adpcm) adp++;
    if (s->len > mx) mx = s->len;
  }
#if IT_HW_MIX
  ok = xm_hw_plan(&need);
  for (int i = 0; i < X.nsmp; i++) {
    xsmp_t *s = &X.smp[i];
    if (!s->data || !s->len) continue;
    if (s->hw_bidi) mir++;
    if (s->hw_shift > kmax) kmax = s->hw_shift;
    if (s->hw_total > lmax) lmax = s->hw_total;
  }
  snprintf(b, sizeof b,
           "ch=%d smp=%d/%d bidi=%d stereo=%d s16=%d adpcm=%d maxlen=%u"
           " | hw=%d r=%d mirror=%d/%d k<=%d arena=%luK need=%luK len<=%u",
           X.chn, nz, X.nsmp, bidi, st, s16, adp, (unsigned) mx,
           ok, (int) xm_hw_reason, mir, bidi, kmax,
           (unsigned long) ((X.size + 1023u) >> 10),
           (unsigned long) ((need + 1023u) >> 10), (unsigned) lmax);
#else
  snprintf(b, sizeof b, "ch=%d smp=%d/%d bidi=%d stereo=%d s16=%d adpcm=%d maxlen=%u",
           X.chn, nz, X.nsmp, bidi, st, s16, adp, (unsigned) mx);
#endif
  return b;
}
#endif

int fpga_xm_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  X.active = 0;
#if IT_HW_MIX
  xm_hw_stop();                   /* mute a previous song before touching SDRAM */
  xm_hw = 0;
#endif
  if (!src || !size) { set_error("XM: empty"); return -1; }
  if (src->f) {
    if (size > SDRAM_FILE_MAX) { set_error("XM: over 32 MB"); return -1; }
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t) (R_US - t0) > 200000u) { set_error("XM: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *) SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *) src, off, dst + off, n, &got) != 0 || got == 0) {
        set_error("XM: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    X.mod = dst;
  } else {
    X.mod = src->mem;
  }
  X.size = size;
  {
    int rc = parse_xm(size);
#if IT_HW_MIX
    if (rc != 0) xm_hw_stop();
#endif
    if (rc != 0) return rc;
  }

#if IT_HW_MIX
  if (xm_hw) {
    uint32_t q = xm_hw_tick_q();
    xm_hw_setup();
    xm_hw_next_us = R_US;
    xm_hw_frac_us = 0;
    xm_hw_frac16 = q & 0xFFFFu;
    xm_hw_frames = q >> 16;
    if (!xm_hw_frames) xm_hw_frames = 1;
    xm_hw_tick_open = 1;
    for (int i = 0; i < XM_HW_VOICES; i++) xm_hw_seek[i] = 1;
    xm_hw_commit();               /* row 0 state, all words */
    xm_hw_frames_seen = MIX_FRAMES;  /* frames before the commit were silence */
    if (xm_hw_batch) MIX_BATCH = (uint32_t)(xm_hw_frames & 0xFFFFu);
    /* row 0 starts here: the first sequencer tick is one tick period away
       (calling xm_hw_tick now would run tick 1 immediately) */
    xm_hw_frac_us = (uint64_t)xm_hw_frames * 1000000u;
    xm_hw_next_us = R_US + (uint32_t)(xm_hw_frac_us / 48000u);
    xm_hw_frac_us %= 48000u;
  }
#endif
  return 0;
}

void fpga_xm_stop(void) {
#if IT_HW_MIX
  xm_hw_stop();
  xm_hw = 0;
#endif
  X.active = 0;
  X.ended = 0;
  X.paused = 0;
  memset(&X.rs, 0, sizeof(X.rs));
}
int fpga_xm_active(void) { return X.active; }
int fpga_xm_hw_active(void) {
#if IT_HW_MIX
  return X.active && xm_hw;
#else
  return 0;
#endif
}
int fpga_xm_finished(void) { return X.ended; }
/* The order list has been played once (the reference with repeat 0 stops here);
   the player uses it to go to the next file while the module may keep looping. */
int fpga_xm_completed(void) { return X.active && X.completed && !X.ended; }
const char *fpga_xm_error(void) { return X.err; }
const char *fpga_xm_title(void) { return X.title; }

int fpga_xm_position(uint32_t *cur, uint32_t *total) {
  if (!X.active) return 0;
  *cur = (uint32_t) X.order * 64u + X.row;
  *total = (uint32_t) X.song * 64u;
  return 1;
}

void fpga_xm_info(fmt_info_t *o) {
  o->channels = X.chn;
  o->samples = X.nins > 0 ? X.nins : X.nsmp;
  o->order = X.order;
  o->pattern = (X.order >= 0 && X.order < 256) ? X.orders[X.order] : 0;
  o->row = X.row;
  o->song_len = X.song;
  o->speed = X.speed;
  o->bpm = X.bpm;
  o->size = X.size;
}

void fpga_xm_audio(fmt_audio_t *o) {
  info_channel_reset();
  for (int i = 0; i < X.chn; i++) info_channel(i, X.vu[i]);
  o->level_l = X.last_l;
  o->level_r = X.last_r;
  o->peak_l = X.peak_l;
  o->peak_r = X.peak_r;
  analysis_bands(o->bands, FMT_BANDS);   /* the tap feeds the ring in the service */
  memcpy(o->vu, X.vu, sizeof(o->vu));
  o->volume = X.vol;
  o->paused = X.paused;
  X.peak_l = X.peak_r = 0;
  memset(X.vu, 0, sizeof(X.vu));
}

int fpga_xm_get_volume(void) { return X.vol; }
int fpga_xm_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  X.vol = v;
  return X.vol;
}
int fpga_xm_pause(int on) {
  if (on < 0) X.paused = !X.paused;
  else X.paused = on ? 1 : 0;
  if (X.paused) {
#if IT_HW_MIX
    if (xm_hw) xm_hw_pause(1);         /* the FPGA keeps playing otherwise */
#endif
    memset(&X.rs, 0, sizeof(X.rs));
  } else {
#if IT_HW_MIX
    if (xm_hw) xm_hw_pause(0);         /* re-arm and resend the full state */
#endif
  }
  return X.paused;
}

int fpga_xm_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!X.active || X.order < 0 || X.order >= 256) return 0;
  int pat = X.orders[X.order];
  if (!valid_pattern(pat) || !X.pat[pat].d) return 0;
  int rows = X.pat[pat].rows;
  if (rows > max_rows) rows = max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  const uint8_t *p = X.pat[pat].d;
  const uint8_t *end = X.pat[pat].end;
  for (int r = 0; r < rows; r++) {
    for (int ch = 0; ch < X.chn; ch++) {
      int note = 0, inst = 0, vol = 0, eff = 0, par = 0;
      read_cell(&p, end, &note, &inst, &vol, &eff, &par);
      if (ch >= ch_off && ch < ch_off + max_ch) {
        fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
        if (note == 97) o->note = 255;
        else if (note >= 1 && note <= 96) o->note = (uint8_t)note;
        o->ins = (uint8_t)inst;
        if (vol >= 0x10 && vol <= 0x50) o->vol = (uint8_t)(vol - 0x10 + 1);
        if (eff || par) {
          o->eff = (uint8_t)(eff < 10 ? ('0' + eff) : eff < 36 ? ('A' + eff - 10) : '?');
          o->par = (uint8_t)par;
        }
      }
    }
  }
  return rows;
}

static int xm_copy_name(const uint8_t *src, int max_src, char *dst, int cap) {
  if (!src) { dst[0] = 0; return 0; }
  int n = max_src < cap - 1 ? max_src : cap - 1;
  int len = 0;
  for (int i = 0; i < n; i++) {
    uint8_t c = src[i];
    if (c == 0) break;
    dst[len++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  while (len > 0 && dst[len - 1] == ' ') len--;
  dst[len] = 0;
  return len;
}

int fpga_xm_inst_name(int idx1, char *dst, int cap) {
  if (!X.active || idx1 < 1 || idx1 > X.nins || cap <= 0) return 0;
  const xins_t *ins = &X.ins[idx1 - 1];
  int len = xm_copy_name(ins->name, 22, dst, cap);
  if (len == 0 && ins->nsmp > 0 && ins->first >= 0 && ins->first < X.nsmp) {
    len = xm_copy_name(X.smp[ins->first].name, 22, dst, cap);
  }
  return len;
}

static uint8_t xm_fx_kind(uint8_t eff, uint8_t par, uint8_t volcol) {
  switch (eff) {
    case 0x0: if (par) return FMT_FX_ARPEGGIO; break;
    case 0x1: return FMT_FX_PORTA_UP;
    case 0x2: return FMT_FX_PORTA_DN;
    case 0x3: return FMT_FX_PORTA_NOTE;
    case 0x4: return FMT_FX_VIBRATO;
    case 0x5: return FMT_FX_PORTA_VOL;
    case 0x6: return FMT_FX_VIB_VOL;
    case 0x7: return FMT_FX_TREMOLO;
    case 0x8: return FMT_FX_PAN;
    case 0x9: return FMT_FX_OFFSET;
    case 0xA: return (par & 0xF0) ? FMT_FX_VOLSL_UP : (par ? FMT_FX_VOLSL_DN : FMT_FX_NONE);
    case 0xB: case 0xD: return FMT_FX_JUMP;
    case 0xF: return FMT_FX_SPEED;
    case 0xE:
      switch (par >> 4) {
        case 0x1: return FMT_FX_FPORTA_UP;
        case 0x2: return FMT_FX_FPORTA_DN;
        case 0x8: return FMT_FX_PAN;
        case 0x9: return FMT_FX_RETRIG;
        case 0xA: return FMT_FX_FVOLSL_UP;
        case 0xB: return FMT_FX_FVOLSL_DN;
        case 0xC: return FMT_FX_CUT;
        case 0xD: return FMT_FX_DELAY;
        default: break;
      }
      break;
    case 21: return FMT_FX_ENVPOS;   // Lxx
    case 25: return FMT_FX_PANSLIDE; // Pxx
    case 27: return FMT_FX_RETRIG;   // Rxy
    case 29: return FMT_FX_TREMOR;   // Txy
    default: break;
  }
  // Fallback to XM volume-column effect if main effect is empty
  if (volcol >= 0x60 && volcol <= 0x6F) return FMT_FX_VOLSL_DN;
  if (volcol >= 0x70 && volcol <= 0x7F) return FMT_FX_VOLSL_UP;
  if (volcol >= 0x80 && volcol <= 0x8F) return FMT_FX_FVOLSL_DN;
  if (volcol >= 0x90 && volcol <= 0x9F) return FMT_FX_FVOLSL_UP;
  if (volcol >= 0xA0 && volcol <= 0xBF) return FMT_FX_VIBRATO;
  if (volcol >= 0xC0 && volcol <= 0xCF) return FMT_FX_PAN;
  if (volcol >= 0xD0 && volcol <= 0xEF) return FMT_FX_PANSLIDE;
  if (volcol >= 0xF0) return FMT_FX_PORTA_NOTE;
  return FMT_FX_NONE;
}

int fpga_xm_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!X.active) return 0;
  int n = X.chn < max_ch ? X.chn : max_ch;
  for (int i = 0; i < n; i++) {
    const xchan_t *c = &X.ch[i];
    out[i].active = (uint8_t)(c->active ? 1 : 0);
    int pan = c->pan;
    if (pan < 0) pan = 0; else if (pan > 255) pan = 255;
    out[i].pan = (uint8_t)pan;
    int vol = c->vol;
    if (vol < 0) vol = 0; else if (vol > 64) vol = 64;
    out[i].vol = (uint8_t)vol;
    out[i].ins = (uint8_t)(c->inst >= 0 ? c->inst + 1 : 0);
    out[i].fx_kind = xm_fx_kind(c->eff, c->par, c->volcol);
    out[i].eff = c->eff;
    out[i].par = c->par;
    out[i].pad = 0;
  }
  return n;
}

int fpga_xm_chan_scope(int ch, int16_t *dst, int n) {
  if (!X.active || ch < 0 || ch >= X.chn) return 0;
  const xchan_t *c = &X.ch[ch];
  if (!c->active || !c->data || !c->len || !c->step) return 0;
  int vol = c->vol;
  if (vol <= 0) return 0;
  if (vol > 64) vol = 64;

  uint64_t pos = c->pos;
  uint32_t step = c->step;
  uint32_t len = c->len;
  uint32_t lstart = c->loop;
  uint32_t llen = c->llen;
  uint32_t lend = lstart + llen;
  int dir = c->dir;
  for (int i = 0; i < n; i++) {
    uint32_t ip = (uint32_t)(pos >> 16);
    if (llen > 1 && c->ltype == 1) {
      if (ip >= lend) {
        ip = lstart + ((ip - lstart) % llen);
        pos = ((uint64_t)ip << 16) | (pos & 0xFFFFu);
      }
    } else if (llen > 1 && c->ltype == 2) {
      if (ip >= lend) { ip = lend - 1; dir = 1; pos = (uint64_t)ip << 16; }
      else if (dir && ip < lstart) { ip = lstart; dir = 0; pos = (uint64_t)ip << 16; }
    } else if (ip >= len) {
      for (; i < n; i++) dst[i] = 0;
      break;
    }
    int32_t s;
    if (c->is16) s = ((const int16_t *)c->data)[ip];
    else s = (int32_t)((const int8_t *)c->data)[ip] * 256;
    dst[i] = (int16_t)((s * vol) >> 6);
    if (dir) {
      if (pos >= step) pos -= step;
      else { pos = (uint64_t)lstart << 16; dir = 0; }
    } else {
      pos += step;
    }
  }
  return n;
}
