#ifndef ZCOMPAT_TOOLCHAIN_H_
#define ZCOMPAT_TOOLCHAIN_H_

#ifndef __packed
#define __packed __attribute__((__packed__))
#endif
#ifndef __aligned
#define __aligned(x) __attribute__((__aligned__(x)))
#endif
#ifndef __unused
#define __unused __attribute__((__unused__))
#endif
#ifndef __maybe_unused
#define __maybe_unused __attribute__((__unused__))
#endif
#ifndef __used
#define __used __attribute__((__used__))
#endif
#ifndef __weak
#define __weak __attribute__((__weak__))
#endif
#ifndef __noinit
#define __noinit __attribute__((section(".noinit")))
#endif
#ifndef __fallthrough
#define __fallthrough __attribute__((fallthrough))
#endif
#ifndef __printf_like
#define __printf_like(f, a) __attribute__((format(printf, f, a)))
#endif
#ifndef FUNC_NORETURN
#define FUNC_NORETURN __attribute__((__noreturn__))
#endif
#ifndef ALWAYS_INLINE
#define ALWAYS_INLINE inline __attribute__((always_inline))
#endif
#ifndef __ramfunc
#define __ramfunc __attribute__((section(".tcm_code")))
#endif
#ifndef likely
#define likely(x) (__builtin_expect((bool)!!(x), true) != 0L)
#define unlikely(x) (__builtin_expect((bool)!!(x), false) != 0L)
#endif
#ifndef BUILD_ASSERT
#define BUILD_ASSERT(EXPR, ...) _Static_assert((EXPR), "" __VA_ARGS__)
#endif
#ifndef CODE_UNREACHABLE
#define CODE_UNREACHABLE __builtin_unreachable()
#endif
#define ARG_UNUSED(x) (void)(x)
#define compiler_barrier() __asm__ __volatile__("" ::: "memory")
#define STRINGIFY(s) _STRINGIFY(s)
#define _STRINGIFY(s) #s
#ifndef __ASSERT
#define __ASSERT(test, fmt, ...) ((void)0)
#define __ASSERT_NO_MSG(test) ((void)0)
#endif

#endif
