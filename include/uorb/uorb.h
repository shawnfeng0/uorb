/**
 * @file uorb.h
 * API for the uORB lightweight object request broker.
 */

#pragma once

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <uevent/uevent.h>

#ifdef __cplusplus
#include <atomic>
#include <type_traits>
#endif

/**
 * Error codes for uORB operations.
 *
 * All error codes are negative so callers can test with `err < 0` or
 * `err != ORB_OK`. They are intentionally not mapped to errno values
 * to avoid namespace collisions with system errno.
 */
typedef enum {
  ORB_OK = 0,
  ORB_ERR_INVALID = -1,
  ORB_ERR_NO_MEM = -2,
  ORB_ERR_BUSY = -3,
  ORB_ERR_EXIST = -4,
  ORB_ERR_NO_ENTRY = -5,
  ORB_ERR_SIZE = -6,
} orb_err;

/**
 * Maximum number of multi topic instances (overridable at compile time;
 * all translation units must use the same value).
 */
#ifndef ORB_MULTI_MAX_INSTANCES
#define ORB_MULTI_MAX_INSTANCES 4
#endif

/**
 * Topic durability policy.
 *
 * - ORB_DURABILITY_DURABLE (default): state topics where late subscribers
 *   immediately see the most recently published sample as an update, and
 *   orb_sub_copy_once() returns the latest sample.
 * - ORB_DURABILITY_VOLATILE: event/stream topics where historical samples are
 *   not delivered to late subscribers (orb_sub_check_update() starts
 *   false until a new publication arrives, and orb_sub_copy_once()
 *   returns ORB_ERR_NO_ENTRY).
 */
typedef enum {
  ORB_DURABILITY_DURABLE = 0,
  ORB_DURABILITY_VOLATILE = 1,
} orb_durability_t;

/**
 * Object metadata.
 */
#ifdef __cplusplus
using orb_instance_slot_t = std::atomic<void *>;
#else
typedef void *orb_instance_slot_t;
#endif

struct orb_metadata {
  const char *o_name;               /**< unique object name */
  const char *o_fields;             /**< semicolon separated list of fields (with type) */
  orb_instance_slot_t *o_instances; /**< mutable runtime instance table in .bss (length = o_max_instances) */
  uint32_t o_name_hash;             /**< compile-time FNV-1a 32-bit hash of o_name */
  uint32_t o_queue_size;            /**< fixed: max queued samples (1..65535); bytes: aligned ring capacity in bytes */
  const uint16_t o_size;            /**< object size (0 for variable-length byte-stream topics) */
  uint8_t o_durability;             /**< orb_durability_t (default: ORB_DURABILITY_DURABLE) */
  uint8_t o_max_instances;          /**< capacity of o_instances (1..ORB_MULTI_MAX_INSTANCES) */
};

/**
 * Returns true if meta describes a variable-length byte-stream topic (defined with ORB_DEFINE_BYTES).
 */
static inline bool orb_meta_is_bytes(const struct orb_metadata *meta) {
  return meta != NULL && meta->o_size == 0u;
}

/**
 * Returns the byte ring capacity in bytes for a byte-stream topic, or 0 for fixed-size topics.
 */
static inline uint32_t orb_meta_bytes_capacity(const struct orb_metadata *meta) {
  return orb_meta_is_bytes(meta) ? meta->o_queue_size : 0u;
}

/**
 * The status of a topic
 */
struct orb_status {
  uint16_t queue_size;  // Queue size

  uint8_t subscriber_count;       // Number of tracked subscribers
  bool has_untracked_subscriber;  // Whether orb_sub_copy_once() has been used
  uint8_t publisher_count;        // Number of tracked publishers
  bool has_untracked_publisher;   // Whether orb_pub_publish_once() has been used

  uint32_t latest_data_index;     // The latest data index
  uint64_t last_publish_time_us;  // Monotonic timestamp [us] of the last Publish() (0 if disabled or never published)
};

#ifdef __cplusplus
namespace uorb {
/// Compile-time FNV-1a 32-bit hash of a NUL-terminated topic name.
constexpr uint32_t topic_hash(const char *str, uint32_t h = 2166136261u) {
  return *str ? topic_hash(str + 1, (h ^ static_cast<uint8_t>(*str)) * 16777619u) : h;
}
namespace msg {
template <const orb_metadata &>
struct TypeMap;
}
}  // namespace uorb
#endif

/**
 * Generates a pointer to the uORB metadata structure for
 * a given topic.
 *
 * The topic must have been declared previously in scope
 * with ORB_DECLARE().
 *
 * @param _name		The name of the topic.
 */
#define ORB_ID(_name) __orb_##_name

/**
 * Declare (prototype) the uORB metadata for a topic (used by code generators).
 *
 * @param _name		The name of the topic.
 */
#if defined(__cplusplus)
#define ORB_DECLARE(_name, _struct)       \
  namespace uorb {                        \
  namespace msg {                         \
  extern const struct orb_metadata _name; \
  template <>                             \
  struct TypeMap<_name> {                 \
    using type = _struct;                 \
  };                                      \
  }                                       \
  }                                       \
  extern "C" const struct orb_metadata *const __orb_##_name
#else
#define ORB_DECLARE(_name, _struct) extern const struct orb_metadata *const __orb_##_name
#endif

/**
 * Declare (prototype) a variable-length byte-stream topic.
 *
 * Byte-stream topics carry variable-length raw payloads (0 .. cap_bytes - 4 bytes)
 * in a contiguous overwrite ring buffer with writer-side zero-copy Loan + shrink-on-send.
 */
#if defined(__cplusplus)
#define ORB_DECLARE_BYTES(_name)          \
  namespace uorb {                        \
  namespace msg {                         \
  extern const struct orb_metadata _name; \
  }                                       \
  }                                       \
  extern "C" const struct orb_metadata *const __orb_##_name
#else
#define ORB_DECLARE_BYTES(_name) extern const struct orb_metadata *const __orb_##_name
#endif

/**
 * Define (instantiate) the uORB metadata for a fixed-size POD struct topic.
 *
 * Note that there must be no more than one instance of this macro
 * for each topic.
 *
 * Forms (each shorter form is a prefix of the full form):
 *   ORB_DEFINE(name, struct, queue_size);
 *   ORB_DEFINE(name, struct, queue_size, durability);
 *   ORB_DEFINE(name, struct, queue_size, durability, max_instances);
 *   ORB_DEFINE(name, struct, queue_size, durability, max_instances, fields);
 *
 * @param _name          The name of the topic.
 * @param _struct        The structure the topic provides.
 * @param _queue_size    The maximum number of queued samples (1..65535).
 * @param _durability    ORB_DURABILITY_DURABLE (default) or ORB_DURABILITY_VOLATILE.
 * @param _max_instances Maximum concurrent instances (1..ORB_MULTI_MAX_INSTANCES).
 * @param _fields        Optional semicolon-separated field list for reflection/listener tools
 *                       e.g. "uint64_t timestamp;int32_t val" (default: "").
 */
#ifdef __cplusplus
#define ORB_CHECK_TOPIC_TYPE(_struct)                                                             \
  static_assert(std::is_trivially_copyable<_struct>::value,                                       \
                "uORB topic type must be trivially copyable; std::string, std::vector, "          \
                "custom copy operations, and custom destructors are unsupported");                \
  static_assert(std::is_standard_layout<_struct>::value,                                          \
                "uORB topic type must use standard layout; virtual functions, mixed access "      \
                "control, and non-standard object layout are unsupported")
#define ORB_DEFINE_3(_name, _struct, _queue_size) \
  ORB_DEFINE_6(_name, _struct, _queue_size, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES, "")
#define ORB_DEFINE_4(_name, _struct, _queue_size, _durability) \
  ORB_DEFINE_6(_name, _struct, _queue_size, _durability, ORB_MULTI_MAX_INSTANCES, "")
#define ORB_DEFINE_5(_name, _struct, _queue_size, _durability, _max_instances) \
  ORB_DEFINE_6(_name, _struct, _queue_size, _durability, _max_instances, "")
#define ORB_DEFINE_6(_name, _struct, _queue_size, _durability, _max_instances, _fields) \
  ORB_CHECK_TOPIC_TYPE(_struct);                                                        \
  static_assert(sizeof(_struct) >= 1 && sizeof(_struct) <= 65535,                       \
                "uORB fixed topic struct size must be in [1, 65535]");                  \
  static_assert((_queue_size) >= 1 && (_queue_size) <= 65535,                           \
                "uORB topic queue_size must be in [1, 65535]");                         \
  static_assert((_max_instances) >= 1 && (_max_instances) <= ORB_MULTI_MAX_INSTANCES && \
                    (_max_instances) <= 255,                                            \
                "uORB topic max_instances must be in [1, ORB_MULTI_MAX_INSTANCES]");    \
  static orb_instance_slot_t __orb_instances_##_name[_max_instances]{};                 \
  const struct orb_metadata uorb::msg::_name = {                                        \
      #_name,                                                                           \
      _fields,                                                                          \
      __orb_instances_##_name,                                                          \
      uorb::topic_hash(#_name),                                                         \
      static_cast<uint32_t>(_queue_size),                                               \
      static_cast<uint16_t>(sizeof(_struct)),                                           \
      static_cast<uint8_t>(_durability),                                                \
      static_cast<uint8_t>(_max_instances)};                                            \
  extern "C" const struct orb_metadata *const __orb_##_name = &uorb::msg::_name;        \
  struct hack
#define ORB_DEFINE_SELECT(_1, _2, _3, _4, _5, _6, NAME, ...) NAME
#define ORB_DEFINE(...) \
  ORB_DEFINE_SELECT(__VA_ARGS__, ORB_DEFINE_6, ORB_DEFINE_5, ORB_DEFINE_4, ORB_DEFINE_3)(__VA_ARGS__)

/**
 * Define (instantiate) a variable-length byte-stream topic.
 *
 * Forms:
 *   ORB_DEFINE_BYTES(name, cap_bytes);
 *   ORB_DEFINE_BYTES(name, cap_bytes, durability);
 *   ORB_DEFINE_BYTES(name, cap_bytes, durability, max_instances);
 *
 * cap_bytes is rounded up to a 4-byte multiple and must be in [8, 256 MiB].
 * Each frame occupies align_up4(4 + payload_len) bytes in the ring; the maximum
 * single-frame payload is (aligned_cap_bytes - 4) bytes.
 */
#define ORB_DEFINE_BYTES_2(_name, _cap_bytes) \
  ORB_DEFINE_BYTES_4(_name, _cap_bytes, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES)
#define ORB_DEFINE_BYTES_3(_name, _cap_bytes, _durability) \
  ORB_DEFINE_BYTES_4(_name, _cap_bytes, _durability, ORB_MULTI_MAX_INSTANCES)
#define ORB_DEFINE_BYTES_4(_name, _cap_bytes, _durability, _max_instances)              \
  static_assert(static_cast<uint64_t>(_cap_bytes) >= 8ULL &&                            \
                    static_cast<uint64_t>(_cap_bytes) <= 0x10000000ULL,                 \
                "uORB byte-stream capacity must be in [8, 256 MiB]");                   \
  static_assert((_max_instances) >= 1 && (_max_instances) <= ORB_MULTI_MAX_INSTANCES && \
                    (_max_instances) <= 255,                                            \
                "uORB topic max_instances must be in [1, ORB_MULTI_MAX_INSTANCES]");    \
  static orb_instance_slot_t __orb_instances_##_name[_max_instances]{};                 \
  const struct orb_metadata uorb::msg::_name = {                                        \
      #_name,                                                                           \
      "",                                                                               \
      __orb_instances_##_name,                                                          \
      uorb::topic_hash(#_name),                                                         \
      ((static_cast<uint32_t>(_cap_bytes) + 3u) & ~3u),                                 \
      0u,                                                                               \
      static_cast<uint8_t>(_durability),                                                \
      static_cast<uint8_t>(_max_instances)};                                            \
  extern "C" const struct orb_metadata *const __orb_##_name = &uorb::msg::_name;        \
  struct hack
#define ORB_DEFINE_BYTES_SELECT(_1, _2, _3, _4, NAME, ...) NAME
#define ORB_DEFINE_BYTES(...) \
  ORB_DEFINE_BYTES_SELECT(__VA_ARGS__, ORB_DEFINE_BYTES_4, ORB_DEFINE_BYTES_3, ORB_DEFINE_BYTES_2)(__VA_ARGS__)
#else
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define ORB_DEFINE(...) _Static_assert(0, "ORB_DEFINE is only supported in C++ translation units")
#define ORB_DEFINE_BYTES(...) _Static_assert(0, "ORB_DEFINE_BYTES is only supported in C++ translation units")
#else
#define ORB_DEFINE(...) typedef char ORB_DEFINE_is_only_supported_in_Cplusplus_translation_units[-1]
#define ORB_DEFINE_BYTES(...) typedef char ORB_DEFINE_BYTES_is_only_supported_in_Cplusplus_translation_units[-1]
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Public C API index:
 *
 * - Metadata: ORB_ID(), ORB_DECLARE(), ORB_DEFINE(), ORB_DECLARE_BYTES(),
 *   ORB_DEFINE_BYTES(), orb_meta_is_bytes(), orb_meta_bytes_capacity().
 * - Publication (fixed): orb_pub_create(), orb_pub_create_multi(),
 *   orb_pub_destroy(), orb_pub_publish(), orb_pub_publish_once().
 * - Publication (bytes): orb_pub_publish_bytes(), orb_pub_publish_bytes_once(),
 *   orb_pub_loan_bytes(), orb_pub_loan_send(), orb_pub_loan_cancel().
 * - Subscription (fixed): orb_sub_create(), orb_sub_create_multi(),
 *   orb_sub_destroy(), orb_sub_copy(), orb_sub_copy_once(),
 *   orb_sub_check_update(), orb_sub_event_source().
 * - Subscription (bytes): orb_sub_copy_bytes(), orb_sub_copy_bytes_once().
 * - Introspection: orb_exists(), orb_group_count(),
 *   orb_get_topic_status(), orb_for_each_topic(), orb_version(), orb_strerror().
 * - Memory / RTOS: orb_set_allocator(), orb_topic_preallocate().
 * - Time: orb_absolute_time_us(), orb_elapsed_time_us().
 */

/**
 * ORB topic advertiser handle
 *
 * Opaque handle with private void* pointer.
 * Publication handles are owned by the caller. Each handle returned from
 * orb_pub_create() or orb_pub_create_multi() must be released
 * with orb_pub_destroy(). C++ publication wrappers own their handles
 * exclusively and destroy them in their destructors.
 */
typedef struct {
  void* _handle;
} orb_pub_t;

#define ORB_PUB_INITIALIZER {NULL}

/**
 * ORB topic subscriber handle
 *
 * Opaque handle with private void* pointer.
 */
typedef struct {
  void* _handle;
} orb_sub_t;

#define ORB_SUB_INITIALIZER {NULL}

/**
 * Writer-side zero-copy reservation handle for variable-length byte-stream topics.
 *
 * Obtained via orb_pub_loan_bytes() and finalized with orb_pub_loan_send(actual_len)
 * (which shrinks the ring allocation to actual_len with zero wasted tail bytes) or
 * aborted with orb_pub_loan_cancel(). Caller-owned stack struct (zero heap allocation).
 */
typedef struct {
  void *_dev;          /**< internal DeviceNode pointer (NULL when inactive) */
  void *data;          /**< writable contiguous payload buffer inside ring */
  size_t capacity;     /**< reserved payload capacity in bytes */
  uint32_t _frame_pos; /**< internal frame start position */
  uint32_t _skip_pos;  /**< internal wrap-SKIP start position */
  uint32_t _skip_len;  /**< internal wrap-SKIP length (0 if no wrap) */
} orb_bytes_loan_t;

#define ORB_BYTES_LOAN_INITIALIZER {NULL, NULL, 0, 0, 0, 0}

/**
 * Create a publication handle for topic instance 0.
 *
 * @see orb_pub_create_multi()
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_pub_create(orb_pub_t *pub, const struct orb_metadata *meta);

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
 * independent instance (up to ORB_MULTI_MAX_INSTANCES), which is useful for
 * scenarios where multiple publishers publish the same topic.
 *
 * @param meta    The uORB metadata (usually from the ORB_ID() macro) for the
 * topic.
 * @param instance  Pointer to an integer which will yield the instance ID
 * (0-based) of the publication. This is an output parameter and will be set to
 * the newly created instance, ie. 0 for the first advertiser, 1 for the next
 * and so on. If NULL, only instance 0 will be returned.
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_pub_create_multi(orb_pub_t *pub, const struct orb_metadata *meta, unsigned int *instance);

/**
 * Destroy a publication handle (idempotent; NULL-safe).
 *
 * @param pub Pointer to the publication handle; its _handle will be reset to NULL.
 */
void orb_pub_destroy(orb_pub_t *pub);

/**
 * Publish new data to a topic.
 *
 * The data is atomically published to the topic and any waiting subscribers
 * will be notified.  Subscribers that are not waiting can check the topic
 * for updates using orb_sub_check_update().
 *
 * @param pub   The publication handle (passed by value).
 * @param data  A pointer to the data to be published.
 *              The length must correspond to the topic structure.
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_pub_publish(orb_pub_t pub, const void *data);

/**
 * Publish data on topic instance 0 without creating a publication handle.
 *
 * This API does not contribute to the tracked publisher count. Prefer
 * orb_pub_create() + orb_pub_publish() for normal publishers.
 *
 * @param meta  The uORB metadata (usually from the ORB_ID() macro) for the
 * topic.
 * @param data @see orb_pub_publish()
 * @return @see orb_pub_publish()
 */
orb_err orb_pub_publish_once(const struct orb_metadata *meta, const void *data);

/**
 * Publish a variable-length byte frame to a byte-stream topic (defined with ORB_DEFINE_BYTES).
 *
 * Lock-free overwrite ring: slow readers never block writers. Returns ORB_ERR_SIZE
 * if len exceeds (orb_meta_bytes_capacity(meta) - 4), ORB_ERR_BUSY on concurrent
 * write collision on the same instance, or ORB_ERR_INVALID if pub is not a bytes topic.
 * A zero-length frame (len == 0) is valid (data may be NULL when len == 0).
 */
orb_err orb_pub_publish_bytes(orb_pub_t pub, const void *data, size_t len);

/**
 * Publish a variable-length byte frame on instance 0 without creating a publication handle.
 */
orb_err orb_pub_publish_bytes_once(const struct orb_metadata *meta, const void *data, size_t len);

/**
 * Reserve a contiguous writable payload buffer of up to max_len bytes inside a byte-stream ring.
 *
 * Enables zero-copy serialization directly into the ring buffer. Finalize with
 * orb_pub_loan_send(loan, actual_len) to commit and shrink the reservation to actual_len
 * (zero wasted tail bytes), or abort with orb_pub_loan_cancel(loan).
 *
 * While a loan is active on an instance, concurrent publishes/loans on the same instance
 * return ORB_ERR_BUSY; readers remain lock-free and unaffected.
 */
orb_err orb_pub_loan_bytes(orb_pub_t pub, size_t max_len, orb_bytes_loan_t *loan);

/**
 * Commit a loaned byte frame with its actual written length (actual_len <= loan->capacity).
 *
 * Shrinks the ring advance to actual_len (unused tail bytes remain available for the next
 * publish), wakes waiting subscribers, and clears the loan handle. Returns ORB_ERR_SIZE if
 * actual_len > loan->capacity (leaving the loan active so the caller may retry or cancel).
 */
orb_err orb_pub_loan_send(orb_bytes_loan_t *loan, size_t actual_len);

/**
 * Abort an active byte-frame loan without publishing data or waking subscribers.
 *
 * Idempotent and NULL-safe.
 */
void orb_pub_loan_cancel(orb_bytes_loan_t *loan);

/**
 * Create a subscription handle for topic instance 0.
 *
 * @see orb_sub_create_multi()
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_sub_create(orb_sub_t *sub, const struct orb_metadata *meta);

/**
 * Subscribe to a multi-instance of a topic.
 *
 * The returned value is a subscriber handle that can be passed to
 * orb_sub_event_source() to wait for updates via uevent, as well as
 * orb_sub_copy() and orb_sub_check_update().
 *
 * If there were any publications of the topic prior to the subscription,
 * orb_sub_check_update() right after orb_sub_create() will return true.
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
 * subscribe to each instance with orb_sub_create
 * (@see orb_pub_create_multi()).
 *
 * @note Topic nodes are persistent: once created by the first publisher or
 * subscriber, a DeviceNode lives for the lifetime of the process. This is
 * intentional for embedded use cases where topics are statically defined.
 *
 * @param sub       Pointer to the subscription handle to be created.
 * @param meta      The uORB metadata (usually from the ORB_ID() macro)
 *                  for the topic.
 * @param instance  The instance of the topic. Instance 0 matches the
 *                  topic of the orb_sub_create() call, higher indices
 *                  are for topics created with orb_pub_create_multi().
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_sub_create_multi(orb_sub_t *sub, const struct orb_metadata *meta, unsigned int instance);

/**
 * Destroy a subscription handle (idempotent; NULL-safe).
 *
 * @param sub Pointer to the subscription handle; its _handle will be reset to NULL.
 */
void orb_sub_destroy(orb_sub_t *sub);

/**
 * Fetch data from a topic.
 *
 * This is the only operation that will reset the internal marker that
 * indicates that a topic has been updated for a subscriber. Once poll
 * or orb_sub_check_update() returns indicating that an update is available, this
 * call must be used to update the subscription.
 *
 * @param sub     A handle returned from orb_sub_create (passed by value).
 * @param buffer  Pointer to the buffer receiving the data.
 *                The length must correspond to the topic structure.
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_sub_copy(orb_sub_t sub, void *buffer);

/**
 * Copy data from topic instance 0 without creating a subscription handle.
 *
 * This API does not contribute to the tracked subscriber count. Prefer
 * orb_sub_create() + orb_sub_copy() for normal subscribers.
 *
 * @param meta    The uORB metadata (usually from the ORB_ID() macro) for the
 *                topic.
 * @param buffer @see orb_sub_copy()
 * @return @see orb_sub_copy()
 */
orb_err orb_sub_copy_once(const struct orb_metadata *meta, void *buffer);

/**
 * Copy the next unread variable-length byte frame from a byte-stream subscription.
 *
 * Lock-free optimistic copy: if slow readers fall behind the ring capacity, older
 * frames are automatically skipped to the oldest intact frame boundary.
 *
 * If buffer_cap is smaller than the next frame's length, *out_len (if non-NULL) is
 * set to the required byte count, the subscriber cursor is NOT advanced, and
 * ORB_ERR_SIZE is returned. Returns ORB_ERR_NO_ENTRY if no unread frame is available.
 *
 * @param sub         Subscription handle for a byte-stream topic.
 * @param buffer      Destination buffer (may be NULL only when buffer_cap == 0).
 * @param buffer_cap  Capacity of buffer in bytes.
 * @param out_len     Optional output receiving copied length (or required length on ORB_ERR_SIZE).
 * @return ORB_OK, ORB_ERR_NO_ENTRY, ORB_ERR_SIZE, or ORB_ERR_INVALID.
 */
orb_err orb_sub_copy_bytes(orb_sub_t sub, void *buffer, size_t buffer_cap, size_t *out_len);

/**
 * Copy the latest variable-length byte frame from instance 0 without a subscription handle.
 *
 * Returns ORB_ERR_NO_ENTRY for ORB_DURABILITY_VOLATILE or unpublished byte-stream topics.
 */
orb_err orb_sub_copy_bytes_once(const struct orb_metadata *meta, void *buffer, size_t buffer_cap, size_t *out_len);

/**
 * Check whether a topic has been published to since the last orb_sub_copy.
 *
 * This check can be used to determine whether to copy the topic when
 * not using poll(), or to avoid the overhead of calling poll() when the
 * topic is likely to have updated.
 *
 * Updates are tracked on a per-handle basis; this call will continue to
 * return true until orb_sub_copy is called using the same handle.
 *
 * @param sub  A handle returned from orb_sub_create.
 * @return true if the topic has been updated since the last time it was copied
 * using this handle.
 */
bool orb_sub_check_update(orb_sub_t sub);

/**
 * Obtain a borrowed uevent_source_t view for a uORB subscriber handle.
 *
 * The event source attachment is lazily allocated on first call (using the
 * custom allocator installed via orb_set_allocator(), if any), cached and
 * owned by the subscriber handle until orb_sub_destroy(), and can be added
 * directly to a uevent loop via uevent_add(). When new data is published to
 * the subscriber's topic, the event source is woken and reported as ready in
 * uevent_loop().
 *
 * Lifetime: remove the source from its uevent base via uevent_remove() before
 * calling orb_sub_destroy(). Calling uevent_source_destroy() on a
 * borrowed subscriber source is unnecessary (and safely ignored).
 *
 * @param sub subscription handle (passed by value)
 * @return initialized uevent_source_t, or UEVENT_SOURCE_INITIALIZER if sub is
 *         invalid or event-source attachment allocation fails (out of memory)
 */
uevent_source_t orb_sub_event_source(orb_sub_t sub);

/**
 * Check if a topic has already been created and published (advertised)
 *
 * @param meta      ORB topic metadata.
 * @param instance  ORB instance
 * @return true if the topic exists, false otherwise.
 */
bool orb_exists(const struct orb_metadata *meta, unsigned int instance);

/**
 * Get the number of published instances of a topic group
 *
 * @param meta  ORB topic metadata.
 * @return      The number of published instances of this topic
 */
unsigned int orb_group_count(const struct orb_metadata *meta);

/**
 * Get the status of a topic (number of publishers, subscribers, etc.)
 *
 * @param meta      ORB topic metadata
 * @param instance  ORB instance
 * @param status    [out] The topic status.
 * @return ORB_OK on success, error code otherwise
 */
orb_err orb_get_topic_status(const struct orb_metadata *meta, unsigned int instance, struct orb_status *status);

/**
 * Visitor callback for orb_for_each_topic().
 *
 * Invoked once per instantiated topic instance with no internal locks held.
 * Return true to continue iteration, or false to stop early.
 *
 * @param meta     Topic metadata pointer
 * @param instance Topic instance index (0 .. ORB_MULTI_MAX_INSTANCES - 1)
 * @param status   Snapshot of the topic instance's current status
 * @param ctx      User context pointer passed to orb_for_each_topic()
 * @return true to continue, false to stop
 */
typedef bool (*orb_topic_visitor_fn)(const struct orb_metadata *meta,
                                     unsigned int instance,
                                     const struct orb_status *status,
                                     void *ctx);

/**
 * Iterate over all currently instantiated topic instances in the process.
 *
 * Thread-safe: snapshots the persistent node list under DeviceMaster::lock_,
 * then invokes visitor outside any internal locks so the visitor may safely
 * call other uORB APIs.
 *
 * @param visitor Callback invoked for each topic instance (must not be NULL)
 * @param ctx     User context pointer forwarded to visitor
 * @return Number of topic instances visited (0 if visitor is NULL or none exist)
 */
size_t orb_for_each_topic(orb_topic_visitor_fn visitor, void *ctx);

/**
 * Custom allocator function signatures for deterministic / RTOS memory pools.
 */
typedef void *(*orb_alloc_fn)(size_t size);
typedef void (*orb_free_fn)(void *ptr);

/**
 * Install custom allocator hooks for all internal uORB allocations
 * (DeviceNode, ring buffers, subscriber handles, and EventLoop / AsyncDispatcher
 * entries), and forward the same hooks to uevent_set_allocator().
 *
 * Must be called before creating handles (or after destroying all active
 * subscriber handles before restoring). Pass NULL for both to restore the
 * default allocator. Passing only one NULL returns ORB_ERR_INVALID. Callers that
 * need a separate allocator for uevent may call uevent_set_allocator() afterwards.
 *
 * @param alloc_fn Allocation function (must return at least max_align_t alignment)
 * @param free_fn  Deallocation function
 * @return ORB_OK on success, ORB_ERR_INVALID otherwise
 */
orb_err orb_set_allocator(orb_alloc_fn alloc_fn, orb_free_fn free_fn);

/**
 * Pre-allocate the DeviceNode and ring buffer for a topic instance.
 *
 * Calling this during startup guarantees that subsequent orb_pub_publish()
 * calls perform zero dynamic memory allocations (deterministic RT latency).
 *
 * @param meta     Topic metadata (ORB_ID(...))
 * @param instance Topic instance (0 .. ORB_MULTI_MAX_INSTANCES - 1)
 * @return ORB_OK on success, ORB_ERR_INVALID or ORB_ERR_NO_MEM on error
 */
orb_err orb_topic_preallocate(const struct orb_metadata *meta, unsigned int instance);

/**
 * Get orb version string
 * @return version string
 */
const char *orb_version(void);

/**
 * Convert an orb_err code to a human-readable string.
 * @param err Error code
 * @return Static null-terminated description string (never NULL)
 */
const char *orb_strerror(orb_err err);

/**
 * Absolute time, in microsecond units.
 *
 * Absolute time is measured from some arbitrary epoch shortly after
 * system startup.  It should never wrap or go backwards.
 */
typedef uint64_t orb_abstime_us;

/**
 * Get absolute time in [us] (monotonic, does not wrap).
 */
orb_abstime_us orb_absolute_time_us(void);

/**
 * Compute the delta between a timestamp taken in the past and now.
 */
static inline orb_abstime_us orb_elapsed_time_us(const orb_abstime_us then) {
  return orb_absolute_time_us() - then;
}

#ifdef __cplusplus
}

namespace uorb {

namespace detail {
void *Alloc(size_t size);
void Free(void *ptr);
}  // namespace detail

/**
 * Type-safe C++ convenience wrapper around orb_pub_publish_once().
 */
template <const orb_metadata &meta>
inline orb_err publish(const typename msg::TypeMap<meta>::type &data) {
  return orb_pub_publish_once(&meta, &data);
}

/**
 * Type-safe C++ convenience wrapper around orb_sub_copy_once().
 */
template <const orb_metadata &meta>
inline orb_err copy(typename msg::TypeMap<meta>::type &out) {
  return orb_sub_copy_once(&meta, &out);
}

/**
 * C++ convenience wrapper around orb_pub_publish_bytes_once().
 */
template <const orb_metadata &meta>
inline orb_err publish_bytes(const void *data, size_t len) {
  return orb_pub_publish_bytes_once(&meta, data, len);
}

/**
 * C++ convenience wrapper around orb_sub_copy_bytes_once().
 */
template <const orb_metadata &meta>
inline orb_err copy_bytes(void *out, size_t cap, size_t *out_len) {
  return orb_sub_copy_bytes_once(&meta, out, cap, out_len);
}

}  // namespace uorb
#endif
