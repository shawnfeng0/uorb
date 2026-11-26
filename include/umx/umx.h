/**
 * @file umx.h
 * API for the UMX lightweight object request broker.
 */

#pragma once

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include <umx_ev/umx_ev.h>

#ifdef __cplusplus
#include <atomic>
#include <type_traits>
#endif

/**
 * Error codes for UMX operations.
 *
 * All error codes are negative so callers can test with `err < 0` or
 * `err != UMX_OK`. They are intentionally not mapped to errno values
 * to avoid namespace collisions with system errno.
 */
typedef enum {
  UMX_OK = 0,
  UMX_ERR_INVALID = -1,
  UMX_ERR_NO_MEM = -2,
  UMX_ERR_BUSY = -3,
  UMX_ERR_EXIST = -4,
  UMX_ERR_NO_ENTRY = -5,
} umx_err;

/**
 * Maximum number of multi topic instances (overridable at compile time;
 * all translation units must use the same value).
 */
#ifndef UMX_MULTI_MAX_INSTANCES
#define UMX_MULTI_MAX_INSTANCES 4
#endif

/**
 * Topic durability policy.
 *
 * - UMX_DURABILITY_DURABLE (default): state topics where late subscribers
 *   immediately see the most recently published sample as an update, and
 *   umx_sub_copy_once() returns the latest sample.
 * - UMX_DURABILITY_VOLATILE: event/stream topics where historical samples are
 *   not delivered to late subscribers (umx_sub_check_update() starts
 *   false until a new publication arrives, and umx_sub_copy_once()
 *   returns UMX_ERR_NO_ENTRY).
 */
typedef enum {
  UMX_DURABILITY_DURABLE = 0,
  UMX_DURABILITY_VOLATILE = 1,
} umx_durability_t;

/**
 * Object metadata.
 */
struct umx_metadata {
  const char *name;               /**< unique object name */
  const uint16_t size;            /**< object size */
  const uint16_t size_no_padding; /**< object size w/o padding (external logger contract, not used by library) */
  const char *fields;             /**< semicolon separated list of fields (with type) */
  uint16_t queue_size;            /**< maximum number of queued samples */
  uint8_t durability;             /**< umx_durability_t (default: UMX_DURABILITY_DURABLE) */
  uint32_t name_hash;             /**< compile-time FNV-1a 32-bit hash of name */
  uint32_t type_hash;             /**< compile-time FNV-1a 32-bit hash of wire layout (fields + size) */
#ifdef __cplusplus
  mutable std::atomic<void *> instances[UMX_MULTI_MAX_INSTANCES]{};
#else
  void *instances[UMX_MULTI_MAX_INSTANCES];
#endif
};

/**
 * The status of a topic
 */
struct umx_status {
  uint16_t queue_size;  // Queue size

  uint8_t subscriber_count;       // Number of tracked subscribers
  bool has_untracked_subscriber;  // Whether umx_sub_copy_once() has been used
  uint8_t publisher_count;        // Number of tracked publishers
  bool has_untracked_publisher;   // Whether umx_pub_publish_once() has been used

  uint32_t latest_data_index;     // The latest data index
  uint64_t last_publish_time_us;  // Monotonic timestamp [us] of the last Publish() (0 if never published)
};

#ifdef __cplusplus
namespace umx {
/// Compile-time FNV-1a 32-bit hash of a NUL-terminated topic name.
constexpr uint32_t topic_hash(const char *str, uint32_t h = 2166136261u) {
  return *str ? topic_hash(str + 1, (h ^ static_cast<uint8_t>(*str)) * 16777619u) : h;
}
/// Compile-time FNV-1a 32-bit hash of a topic type's wire layout (fields + size + size_no_padding).
constexpr uint32_t type_hash(const char *fields, uint16_t size, uint16_t size_no_padding) {
  return topic_hash(
      fields ? fields : "",
      (((2166136261u ^ static_cast<uint32_t>(size)) * 16777619u) ^
       static_cast<uint32_t>(size_no_padding)) *
          16777619u);
}
namespace msg {
template <const umx_metadata &>
struct TypeMap;
}
}  // namespace umx
#endif

/**
 * Generates a pointer to the UMX metadata structure for
 * a given topic.
 *
 * The topic must have been declared previously in scope
 * with UMX_DECLARE().
 *
 * @param _name		The name of the topic.
 */
#define UMX_ID(_name) __umx_##_name

/**
 * Declare (prototype) the UMX metadata for a topic (used by code generators).
 *
 * @param _name		The name of the topic.
 */
#if defined(__cplusplus)
#define UMX_DECLARE(_name, _struct)       \
  namespace umx {                        \
  namespace msg {                         \
  extern const struct umx_metadata _name; \
  template <>                             \
  struct TypeMap<_name> {                 \
    using type = _struct;                 \
  };                                      \
  }                                       \
  }                                       \
  extern "C" const struct umx_metadata *__umx_##_name
#else
#define UMX_DECLARE(_name, _struct) extern const struct umx_metadata *__umx_##_name
#endif

/**
 * Define (instantiate) the UMX metadata for a topic.
 *
 * The UMX metadata is used to help ensure that updates and
 * copies are accessing the right data.
 *
 * Note that there must be no more than one instance of this macro
 * for each topic.
 *
 * Simple topics can omit logger metadata:
 *   UMX_DEFINE(my_topic, struct my_topic_s, 1);
 *
 * Topics with logger metadata can use the full form:
 *   UMX_DEFINE(my_topic, struct my_topic_s, 12, "uint64_t timestamp;int32_t val", 1);
 *
 * @param _name		The name of the topic.
 * @param _struct	The structure the topic provides.
 * @param _size_no_padding	Struct size w/o padding at the end
 * @param _fields	All fields in a semicolon separated list
 *                      e.g: "float[3] position;bool armed"
 * @param _queue_size	The maximum number of queued samples.
 */
#ifdef __cplusplus
#define UMX_CHECK_TOPIC_TYPE(_struct)                                                             \
  static_assert(std::is_trivially_copyable<_struct>::value,                                       \
                "UMX topic type must be trivially copyable; std::string, std::vector, "          \
                "custom copy operations, and custom destructors are unsupported");                \
  static_assert(std::is_standard_layout<_struct>::value,                                          \
                "UMX topic type must use standard layout; virtual functions, mixed access "      \
                "control, and non-standard object layout are unsupported")
#define UMX_DEFINE_3(_name, _struct, _queue_size) \
  UMX_DEFINE_6(_name, _struct, 0, "", _queue_size, UMX_DURABILITY_DURABLE)
#define UMX_DEFINE_4(_name, _struct, _queue_size, _durability) \
  UMX_DEFINE_6(_name, _struct, 0, "", _queue_size, _durability)
#define UMX_DEFINE_5(_name, _struct, _size_no_padding, _fields, _queue_size) \
  UMX_DEFINE_6(_name, _struct, _size_no_padding, _fields, _queue_size, UMX_DURABILITY_DURABLE)
#define UMX_DEFINE_6(_name, _struct, _size_no_padding, _fields, _queue_size, _durability)                                    \
  UMX_CHECK_TOPIC_TYPE(_struct);                                                                                             \
  const struct umx_metadata umx::msg::_name = {                                                                             \
      #_name, sizeof(_struct), _size_no_padding, _fields, _queue_size, static_cast<uint8_t>(_durability),                    \
      umx::topic_hash(#_name), umx::type_hash(_fields, sizeof(_struct), _size_no_padding), {}};                             \
  const struct umx_metadata *__umx_##_name = &umx::msg::_name;                                                              \
  struct hack
#define UMX_DEFINE_SELECT(_1, _2, _3, _4, _5, _6, NAME, ...) NAME
#define UMX_DEFINE(...) \
  UMX_DEFINE_SELECT(__VA_ARGS__, UMX_DEFINE_6, UMX_DEFINE_5, UMX_DEFINE_4, UMX_DEFINE_3)(__VA_ARGS__)
#else
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define UMX_DEFINE(...) _Static_assert(0, "UMX_DEFINE is only supported in C++ translation units")
#else
#define UMX_DEFINE(...) typedef char UMX_DEFINE_is_only_supported_in_Cplusplus_translation_units[-1]
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Public C API index:
 *
 * - Metadata: UMX_ID(), UMX_DECLARE(), UMX_DEFINE(), umx_metadata.
 * - Publication: umx_pub_create(), umx_pub_create_multi(),
 *   umx_pub_destroy(), umx_pub_publish(), umx_pub_publish_once(),
 *   umx_pub_loan(), umx_pub_publish_loaned(), umx_pub_discard_loan().
 * - Subscription: umx_sub_create(),
 *   umx_sub_create_multi(), umx_sub_destroy(), umx_sub_copy(),
 *   umx_sub_copy_once(), umx_sub_check_update(),
 *   umx_sub_event_source().
 * - Introspection: umx_exists(), umx_group_count(),
 *   umx_get_topic_status(), umx_for_each_topic(), umx_version(), umx_strerror().
 * - Memory / RTOS: umx_set_allocator(), umx_topic_preallocate().
 * - Time: umx_absolute_time_us(), umx_elapsed_time_us().
 */

/**
 * ORB topic advertiser handle
 *
 * Opaque handle with private void* pointer.
 * Publication handles are owned by the caller. Each handle returned from
 * umx_pub_create() or umx_pub_create_multi() must be released
 * with umx_pub_destroy(). C++ publication wrappers own their handles
 * exclusively and destroy them in their destructors.
 */
typedef struct {
  void* _handle;
} umx_pub_t;

#define UMX_PUB_INITIALIZER {NULL}

/**
 * ORB topic subscriber handle
 *
 * Opaque handle with private void* pointer.
 */
typedef struct {
  void* _handle;
} umx_sub_t;

#define UMX_SUB_INITIALIZER {NULL}

/**
 * Create a publication handle for topic instance 0.
 *
 * @see umx_pub_create_multi()
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_pub_create(umx_pub_t *pub, const struct umx_metadata *meta);

/**
 * Advertise as the publisher of a topic.
 *
 * This performs the initial advertisement of a topic; it creates the topic
 * node if required and publishes the initial data.
 *
 * Any number of advertisers may publish to a topic; publications are atomic
 * but co-ordination between publishers is not provided by the ORB.
 *
 * If instance is NULL, the device is a single instance, and each call will
 * return the same instance. Otherwise, create an independent instance of the
 * topic (each instance has its own buffer), and each call will generate an
 * independent instance (up to UMX_MULTI_MAX_INSTANCES), which is useful for
 * scenarios where multiple publishers publish the same topic.
 *
 * @param meta    The UMX metadata (usually from the UMX_ID() macro) for the
 * topic.
 * @param instance  Pointer to an integer which will yield the instance ID
 * (0-based) of the publication. This is an output parameter and will be set to
 * the newly created instance, ie. 0 for the first advertiser, 1 for the next
 * and so on. If NULL, only instance 0 will be returned.
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_pub_create_multi(umx_pub_t *pub, const struct umx_metadata *meta, unsigned int *instance);

/**
 * Destroy a publication handle (idempotent; NULL-safe).
 *
 * @param pub Pointer to the publication handle; its _handle will be reset to NULL.
 */
void umx_pub_destroy(umx_pub_t *pub);

/**
 * Publish new data to a topic.
 *
 * The data is atomically published to the topic and any waiting subscribers
 * will be notified.  Subscribers that are not waiting can check the topic
 * for updates using umx_sub_check_update().
 *
 * @param pub   The publication handle (passed by value).
 * @param data  A pointer to the data to be published.
 *              The length must correspond to the topic structure.
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_pub_publish(umx_pub_t pub, const void *data);

/**
 * Borrow a pre-zeroed, topic-owned message buffer for in-place construction.
 *
 * Avoids stack allocation for large message structs on small RTOS stacks and
 * holds no DeviceNode mutex while the caller fills the buffer. At most one
 * loan per topic instance may be active at a time (returns UMX_ERR_BUSY if
 * another loan is already checked out).
 *
 * Every successful loan MUST be returned via umx_pub_publish_loaned() or
 * umx_pub_discard_loan().
 *
 * @param pub     The publication handle (passed by value).
 * @param out_msg Output pointer receiving the loaned message buffer.
 * @return UMX_OK on success, UMX_ERR_BUSY / UMX_ERR_NO_MEM / UMX_ERR_INVALID on error
 */
umx_err umx_pub_loan(umx_pub_t pub, void **out_msg);

/**
 * Publish a message buffer previously obtained from umx_pub_loan() and
 * release the loan.
 *
 * @param pub        The publication handle (passed by value).
 * @param loaned_msg The buffer pointer returned by umx_pub_loan().
 * @return UMX_OK on success, UMX_ERR_INVALID / UMX_ERR_NO_MEM on error
 */
umx_err umx_pub_publish_loaned(umx_pub_t pub, void *loaned_msg);

/**
 * Release a loaned message buffer without publishing (idempotent; NULL-safe).
 *
 * @param pub        The publication handle (passed by value).
 * @param loaned_msg The buffer pointer returned by umx_pub_loan().
 */
void umx_pub_discard_loan(umx_pub_t pub, void *loaned_msg);

/**
 * Publish data on topic instance 0 without creating a publication handle.
 *
 * This API does not contribute to the tracked publisher count. Prefer
 * umx_pub_create() + umx_pub_publish() for normal publishers.
 *
 * @param meta  The UMX metadata (usually from the UMX_ID() macro) for the
 * topic.
 * @param data @see umx_pub_publish()
 * @return @see umx_pub_publish()
 */
umx_err umx_pub_publish_once(const struct umx_metadata *meta, const void *data);

/**
 * Create a subscription handle for topic instance 0.
 *
 * @see umx_sub_create_multi()
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_sub_create(umx_sub_t *sub, const struct umx_metadata *meta);

/**
 * Subscribe to a multi-instance of a topic.
 *
 * The returned value is a subscriber handle that can be passed to
 * umx_sub_event_source() to wait for updates via umx_ev, as well as
 * umx_sub_copy() and umx_sub_check_update().
 *
 * If there were any publications of the topic prior to the subscription,
 * umx_sub_check_update() right after umx_sub_create() will return true.
 *
 * Subscription will succeed even if the topic has not been advertised;
 * in this case the topic will have a timestamp of zero, it will never
 * signal a poll() event, checking will always return false and it cannot
 * be copied. When the topic is subsequently advertised, poll, check,
 * stat and copy calls will react to the initial publication that is
 * performed as part of the advertisement.
 *
 * Subscription will fail if the topic is not known to the system, i.e.
 * there is nothing in the system that has declared the topic and thus it
 * can never be published.
 *
 * If a publisher publishes multiple instances the subscriber should
 * subscribe to each instance with umx_sub_create
 * (@see umx_pub_create_multi()).
 *
 * @note Topic nodes are persistent: once created by the first publisher or
 * subscriber, a DeviceNode lives for the lifetime of the process. This is
 * intentional for embedded use cases where topics are statically defined.
 *
 * @param sub       Pointer to the subscription handle to be created.
 * @param meta      The UMX metadata (usually from the UMX_ID() macro)
 *                  for the topic.
 * @param instance  The instance of the topic. Instance 0 matches the
 *                  topic of the umx_sub_create() call, higher indices
 *                  are for topics created with umx_pub_create_multi().
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_sub_create_multi(umx_sub_t *sub, const struct umx_metadata *meta, unsigned int instance);

/**
 * Destroy a subscription handle (idempotent; NULL-safe).
 *
 * @param sub Pointer to the subscription handle; its _handle will be reset to NULL.
 */
void umx_sub_destroy(umx_sub_t *sub);

/**
 * Fetch data from a topic.
 *
 * This is the only operation that will reset the internal marker that
 * indicates that a topic has been updated for a subscriber. Once poll
 * or umx_sub_check_update() returns indicating that an update is available, this
 * call must be used to update the subscription.
 *
 * @param sub     A handle returned from umx_sub_create (passed by value).
 * @param buffer  Pointer to the buffer receiving the data.
 *                The length must correspond to the topic structure.
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_sub_copy(umx_sub_t sub, void *buffer);

/**
 * Copy data from topic instance 0 without creating a subscription handle.
 *
 * This API does not contribute to the tracked subscriber count. Prefer
 * umx_sub_create() + umx_sub_copy() for normal subscribers.
 *
 * @param meta    The UMX metadata (usually from the UMX_ID() macro) for the
 *                topic.
 * @param buffer @see umx_sub_copy()
 * @return @see umx_sub_copy()
 */
umx_err umx_sub_copy_once(const struct umx_metadata *meta, void *buffer);

/**
 * Check whether a topic has been published to since the last umx_sub_copy.
 *
 * This check can be used to determine whether to copy the topic when
 * not using poll(), or to avoid the overhead of calling poll() when the
 * topic is likely to have updated.
 *
 * Updates are tracked on a per-handle basis; this call will continue to
 * return true until umx_sub_copy is called using the same handle.
 *
 * @param sub  A handle returned from umx_sub_create.
 * @return true if the topic has been updated since the last time it was copied
 * using this handle.
 */
bool umx_sub_check_update(umx_sub_t sub);

/**
 * Return the cumulative number of samples dropped (overrun) for this subscriber.
 *
 * Incremented whenever umx_sub_copy() detects that one or more unread samples
 * were overwritten in the ring buffer before this subscriber could consume them.
 * Thread-safe; returns 0 if sub is invalid.
 *
 * @param sub subscription handle (passed by value)
 * @return total number of dropped samples observed by this subscriber
 */
uint64_t umx_sub_dropped_count(umx_sub_t sub);

/**
 * Obtain a borrowed umx_ev_source_t view for a UMX subscriber handle.
 *
 * The returned event source is owned by the subscriber handle (zero extra
 * allocation) and can be added directly to a umx_ev loop via umx_ev_add().
 * When new data is published to the subscriber's topic, the event source is
 * woken and reported as ready in umx_ev_loop().
 *
 * Lifetime: remove the source from its umx_ev base via umx_ev_remove() before
 * calling umx_sub_destroy(). Calling umx_ev_source_destroy() on a
 * borrowed subscriber source is unnecessary (and safely ignored).
 *
 * @param sub subscription handle (passed by value)
 * @return initialized umx_ev_source_t, or UMX_EV_SOURCE_INITIALIZER if sub is invalid
 */
umx_ev_source_t umx_sub_event_source(umx_sub_t sub);

/**
 * Check if a topic has already been created and published (advertised)
 *
 * @param meta      ORB topic metadata.
 * @param instance  ORB instance
 * @return true if the topic exists, false otherwise.
 */
bool umx_exists(const struct umx_metadata *meta, unsigned int instance);

/**
 * Get the number of published instances of a topic group
 *
 * @param meta  ORB topic metadata.
 * @return      The number of published instances of this topic
 */
unsigned int umx_group_count(const struct umx_metadata *meta);

/**
 * Get the status of a topic (number of publishers, subscribers, etc.)
 *
 * @param meta      ORB topic metadata
 * @param instance  ORB instance
 * @param status    [out] The topic status.
 * @return UMX_OK on success, error code otherwise
 */
umx_err umx_get_topic_status(const struct umx_metadata *meta, unsigned int instance, struct umx_status *status);

/**
 * Visitor callback for umx_for_each_topic().
 *
 * Invoked once per instantiated topic instance with no internal locks held.
 * Return true to continue iteration, or false to stop early.
 *
 * @param meta     Topic metadata pointer
 * @param instance Topic instance index (0 .. UMX_MULTI_MAX_INSTANCES - 1)
 * @param status   Snapshot of the topic instance's current status
 * @param ctx      User context pointer passed to umx_for_each_topic()
 * @return true to continue, false to stop
 */
typedef bool (*umx_topic_visitor_fn)(const struct umx_metadata *meta,
                                     unsigned int instance,
                                     const struct umx_status *status,
                                     void *ctx);

/**
 * Iterate over all currently instantiated topic instances in the process.
 *
 * Thread-safe: snapshots the persistent node list under DeviceMaster::lock_,
 * then invokes visitor outside any internal locks so the visitor may safely
 * call other UMX APIs.
 *
 * @param visitor Callback invoked for each topic instance (must not be NULL)
 * @param ctx     User context pointer forwarded to visitor
 * @return Number of topic instances visited (0 if visitor is NULL or none exist)
 */
size_t umx_for_each_topic(umx_topic_visitor_fn visitor, void *ctx);

/**
 * Custom allocator function signatures for deterministic / RTOS memory pools.
 */
typedef void *(*umx_alloc_fn)(size_t size);
typedef void (*umx_free_fn)(void *ptr);

/**
 * Install custom allocator hooks for all internal UMX allocations
 * (DeviceNode, ring buffers, and subscriber handles).
 *
 * Must be called before creating handles (or after destroying all active
 * subscriber handles before restoring). Pass NULL for both to restore the
 * default allocator. Passing only one NULL returns UMX_ERR_INVALID.
 *
 * @param alloc_fn Allocation function (must return at least max_align_t alignment)
 * @param free_fn  Deallocation function
 * @return UMX_OK on success, UMX_ERR_INVALID otherwise
 */
umx_err umx_set_allocator(umx_alloc_fn alloc_fn, umx_free_fn free_fn);

/**
 * Pre-allocate the DeviceNode and ring buffer for a topic instance.
 *
 * Calling this during startup guarantees that subsequent umx_pub_publish()
 * calls perform zero dynamic memory allocations (deterministic RT latency).
 *
 * @param meta     Topic metadata (UMX_ID(...))
 * @param instance Topic instance (0 .. UMX_MULTI_MAX_INSTANCES - 1)
 * @return UMX_OK on success, UMX_ERR_INVALID or UMX_ERR_NO_MEM on error
 */
umx_err umx_topic_preallocate(const struct umx_metadata *meta, unsigned int instance);

/**
 * Get orb version string
 * @return version string
 */
const char *umx_version(void);

/**
 * Convert an umx_err code to a human-readable string.
 * @param err Error code
 * @return Static null-terminated description string (never NULL)
 */
const char *umx_strerror(umx_err err);

/**
 * Absolute time, in microsecond units.
 *
 * Absolute time is measured from some arbitrary epoch shortly after
 * system startup.  It should never wrap or go backwards.
 */
typedef uint64_t umx_abstime_us;

/**
 * Get absolute time in [us] (does not wrap).
 */
static inline umx_abstime_us umx_absolute_time_us(void) {
  struct timespec ts = {0, 0};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (umx_abstime_us)(ts.tv_sec) * 1000000 + ts.tv_nsec / 1000;
}

/**
 * Compute the delta between a timestamp taken in the past and now.
 */
static inline umx_abstime_us umx_elapsed_time_us(const umx_abstime_us then) {
  return umx_absolute_time_us() - then;
}

#ifdef __cplusplus
}

namespace umx {

/**
 * Type-safe C++ convenience wrapper around umx_pub_publish_once().
 */
template <const umx_metadata &meta>
inline umx_err publish(const typename msg::TypeMap<meta>::type &data) {
  return umx_pub_publish_once(&meta, &data);
}

/**
 * Type-safe C++ convenience wrapper around umx_sub_copy_once().
 */
template <const umx_metadata &meta>
inline umx_err copy(typename msg::TypeMap<meta>::type &out) {
  return umx_sub_copy_once(&meta, &out);
}

}  // namespace umx
#endif
