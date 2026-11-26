/**
 * @file umx_ev.h
 * Generic event loop C API. Independent of uORB — knows nothing about
 * topics, subscriptions, or publications.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Error codes for umx_ev operations.
 *
 * All error codes are negative so int-returning APIs like umx_ev_loop() can
 * return >= 0 for ready counts and negative umx_ev_err values on error or
 * cancellation without relying on thread-global errno.
 */
typedef enum {
  UMX_EV_OK = 0,
  UMX_EV_ERR_CANCELED = -1, /**< umx_ev_loop() interrupted by umx_ev_loopbreak() */
  UMX_EV_ERR_INVALID = -2,  /**< Invalid argument */
  UMX_EV_ERR_NO_MEM = -3,   /**< Out of memory */
  UMX_EV_ERR_BUSY = -4,     /**< Resource already bound to another event base */
} umx_ev_err;

/**
 * Convert a umx_ev_err code to a human-readable string (never NULL).
 */
const char *umx_ev_strerror(umx_ev_err err);

/**
 * Event base handle (the event loop itself).
 * Opaque handle with private void* pointer.
 */
typedef struct {
  void* _handle;
} umx_ev_t;

#define UMX_EV_INITIALIZER {NULL}

/**
 * User-defined event payload carried by umx_ev_source_t (similar to epoll_data_t).
 * Set before umx_ev_add() and returned unchanged in ready[i].data by umx_ev_loop().
 */
typedef union {
  void *ptr;
  uint32_t u32;
  uint64_t u64;
} umx_ev_data_t;

/**
 * Event source handle (anything that can signal readiness).
 * Opaque handle with private void* pointer and caller-owned user data.
 */
typedef struct {
  void *_handle;
  umx_ev_data_t data;
} umx_ev_source_t;

#define UMX_EV_SOURCE_INITIALIZER {NULL, {NULL}}

/**
 * Callback to check whether an event source has data ready.
 * @param ctx user context pointer
 * @return true if data is ready
 */
typedef bool (*umx_ev_ready_fn)(void *ctx);

/**
 * Callback invoked when the source is added to an event base (via umx_ev_add).
 * Use this to start receiving notifications (e.g., register a callback).
 * @param ctx user context pointer
 * @return true on success, false on error
 */
typedef bool (*umx_ev_register_fn)(void *ctx);

/**
 * Callback invoked when the source is removed from an event base (via umx_ev_remove).
 * Use this to stop receiving notifications and clean up.
 * @param ctx user context pointer
 * @return true on success
 */
typedef bool (*umx_ev_unregister_fn)(void *ctx);

/**
 * Callback type called when the event source is destroyed.
 * Use this to free the user context if needed.
 * @param ctx user context pointer
 */
typedef void (*umx_ev_ctx_destroy_fn)(void *ctx);

/**
 * Create an event base.
 * @param ev event base handle to initialize
 * @return UMX_EV_OK on success, negative umx_ev_err on error
 */
umx_ev_err umx_ev_create(umx_ev_t *ev);

/**
 * Destroy an event base and free all resources.
 *
 * All event sources must be removed (via umx_ev_remove()) before calling
 * this function. The required lifecycle is:
 *   umx_ev_remove(&ev, &src) -> umx_ev_source_destroy(&src) -> umx_ev_destroy(&ev)
 *
 * @param ev event base handle (may be NULL)
 */
void umx_ev_destroy(umx_ev_t *ev);

/**
 * Wait for event sources to become ready.
 *
 * @param ev         event base handle
 * @param ready      output array of ready event source handles
 * @param max_ready  max number of output handles (must be > 0)
 * @param timeout_ms timeout in ms (0: return immediately, <0: block)
 * @return number of ready sources (>= 0), UMX_EV_ERR_CANCELED on loopbreak,
 *         or negative umx_ev_err on error
 */
int umx_ev_loop(umx_ev_t *ev, umx_ev_source_t *ready, int max_ready, int timeout_ms);

/**
 * Break the current umx_ev_loop() call (non-sticky).
 *
 * Thread-safe. Causes the blocked umx_ev_loop() to return UMX_EV_ERR_CANCELED.
 * Subsequent loop calls behave normally.
 *
 * @param ev event base handle
 * @return UMX_EV_OK on success, UMX_EV_ERR_INVALID if ev is NULL
 */
umx_ev_err umx_ev_loopbreak(umx_ev_t *ev);

/**
 * Create a custom event source.
 *
 * @param src           event source handle to initialize
 * @param ready_fn      callback to check if data is ready (must not be NULL)
 * @param register_fn   callback called on umx_ev_add (may be NULL)
 * @param unregister_fn callback called on umx_ev_remove (may be NULL)
 * @param ctx_destroy_fn callback called when source is destroyed (may be NULL)
 * @param ctx           user context pointer passed to all callbacks
 * @return UMX_EV_OK on success, negative umx_ev_err on error
 */
umx_ev_err umx_ev_source_create(umx_ev_source_t *src,
                                umx_ev_ready_fn ready_fn,
                                umx_ev_register_fn register_fn,
                                umx_ev_unregister_fn unregister_fn,
                                umx_ev_ctx_destroy_fn ctx_destroy_fn,
                                void *ctx);

/**
 * Destroy an event source.
 *
 * The source must be removed from the event base (via umx_ev_remove())
 * before calling this function.
 *
 * @param src event source handle (may be NULL)
 */
void umx_ev_source_destroy(umx_ev_source_t *src);

/**
 * Signal that data is available on an event source.
 *
 * Thread-safe. Call this from any thread when new data arrives.
 * Wakes the blocked umx_ev_loop() and causes the source to be
 * reported as ready (subject to the ready callback returning true).
 *
 * @param src event source handle
 */
void umx_ev_source_notify(umx_ev_source_t *src);

/**
 * Add an event source to the event base.
 *
 * @param ev         event base handle
 * @param src        event source handle
 * @param timeout_ms per-event timeout in ms (0 = no timeout, >0 = fire after N ms)
 * @return UMX_EV_OK on success, UMX_EV_ERR_BUSY if already bound, or negative umx_ev_err
 */
umx_ev_err umx_ev_add(umx_ev_t *ev, umx_ev_source_t *src, int timeout_ms);

/**
 * Remove an event source from the event base.
 * @param ev  event base handle
 * @param src event source handle
 * @return UMX_EV_OK on success, negative umx_ev_err on error
 */
umx_ev_err umx_ev_remove(umx_ev_t *ev, umx_ev_source_t *src);

/**
 * Check if an event source is currently bound to an event base.
 * @param src event source handle
 * @return true if bound, false otherwise
 */
bool umx_ev_source_is_bound(umx_ev_source_t *src);

/**
 * Create a manual (software-triggered) event source.
 *
 * Thread-safe. Useful for waking a blocked umx_ev_loop() from another thread
 * without writing custom ready/register callbacks. Remove via umx_ev_remove()
 * and destroy via umx_ev_source_destroy().
 *
 * @param src event source handle to initialize
 * @return UMX_EV_OK on success, negative umx_ev_err on error
 */
umx_ev_err umx_ev_manual_source_create(umx_ev_source_t *src);

/**
 * Trigger a manual event source (marks ready and wakes any waiting loop).
 * Thread-safe.
 *
 * @param src manual event source handle
 * @return UMX_EV_OK on success, UMX_EV_ERR_INVALID if src is invalid or not a manual source
 */
umx_ev_err umx_ev_manual_source_trigger(umx_ev_source_t *src);

/**
 * Reset a manual event source to the not-ready state.
 * Thread-safe.
 *
 * @param src manual event source handle
 * @return UMX_EV_OK on success, UMX_EV_ERR_INVALID if src is invalid or not a manual source
 */
umx_ev_err umx_ev_manual_source_reset(umx_ev_source_t *src);

/**
 * Create a built-in monotonic timer event source (zero extra threads or OS timerfd).
 *
 * When added to an event base via umx_ev_add(), the source fires after period_ms.
 * If periodic is true, it automatically re-arms for the next period on each firing
 * (catching up if delayed to avoid callback storms). Remove via umx_ev_remove()
 * and destroy via umx_ev_source_destroy().
 *
 * @param src       event source handle to initialize
 * @param period_ms timer interval in milliseconds (must be > 0)
 * @param periodic  true for repeating timer, false for one-shot timer
 * @return UMX_EV_OK on success, negative umx_ev_err on error
 */
umx_ev_err umx_ev_timer_source_create(umx_ev_source_t *src, uint32_t period_ms, bool periodic);

#ifdef __cplusplus
}
#endif
