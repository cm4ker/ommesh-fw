/* Shared by the S3 FIFO and the open/CCMP encoders. Lengths exclude
 * FCS. Add 8 after each MPDU for FCS and the next length field.
 * Index 0 is the normal triple and 1 is the balanced triple. */
#ifndef MC_WIFI_LAYOUT_H
#define MC_WIFI_LAYOUT_H
#define MC_WIFI_LAYOUTS(X) \
    X(648,552) X(568,568) X(648,436) X(436,648) \
    X(436,552) X(552,436) X(552,648) X(792,552) \
    X(792,312) X(552,792) X(552,312) X(312,792) \
    X(312,552) X(792,432) X(432,792) X(432,432)
#ifdef __ASSEMBLER__
#define MC_LAYOUT_ENTRY(a,b) .short a,b ;
    .pushsection .rodata.s3_wifi_layout, "a", @progbits
    .balign 4
s3_wifi_layout:
    MC_WIFI_LAYOUTS(MC_LAYOUT_ENTRY)
    .popsection
#else
#define MC_LAYOUT_ENTRY(a,b) {a,b},
static const u16 mc_wifi_layout[16][2] = {MC_WIFI_LAYOUTS(MC_LAYOUT_ENTRY)};
#endif
#undef MC_LAYOUT_ENTRY
#undef MC_WIFI_LAYOUTS
#endif
