/* TC32 软浮点平台配置；仅用于 FloatProbe 诊断。 */
#ifndef SOFTFLOAT_PLATFORM_H
#define SOFTFLOAT_PLATFORM_H

#define LITTLEENDIAN 1
#define INLINE inline
#define THREAD_LOCAL
#define SOFTFLOAT_FAST_INT64 0
#define SOFTFLOAT_FAST_DIV64TO32 0

#endif
