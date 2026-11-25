/* SoftFloat 倒数近似加修正除法，保留特殊值处理；用于和 64 位除法路径对照。 */
#define f32_div f32_div_recip
#define SOFTFLOAT_USE_RECIP_DIV 1
#include "source/f32_div.c"
