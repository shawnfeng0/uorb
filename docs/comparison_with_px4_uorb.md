# Difference from uORB of PX4 Autopilot

The main difference lies in the implementation of the bottom layer, and the application program interface changes relatively little. It also passed the uORB unit test of PX4 Autopilot.

## API interface difference(v1.11)

* Unified publication and subscription type: `orb_pub_t*` and `orb_sub_t*`
* Pass pointers when unpublishing and unsubscribing to avoid wild pointers(Reference from zmq)
* Use ``bool`` type (include in ``<stdbool.h>``) to indicate whether the operation is successful
* Add independent `uevent` event loop library (`uevent/uevent.h`, `uevent_*` APIs), instead of `px4_poll` in PX4 Autopilot
* Add `EventLoop` / `AsyncDispatcher` APIs (`uorb/event_loop.h`, `uorb/async_dispatcher.h`) and zero-allocation `orb_sub_event_source()` for event-loop style dispatch without raw synchronous publish callbacks
* Configure the topic's queue size in the topic's metadata, not at the time of publishing, which is good for a single topic with multiple publishers.
* Multi-instance indexing (`*_multi`) is intentionally omitted in favor of explicit 1:1 named topics (`ORB_DEFINE` / `.msg` `# TOPICS` aliases), reducing per-topic `.bss` to a single `o_node` pointer and simplifying publisher/subscription APIs.

| PX4 uORB                                                     | Current uORB                                                 |
| :----------------------------------------------------------- | :----------------------------------------------------------- |
| ~~orb_advert_t orb_advertise(const struct orb_metadata \*meta, const void \*data)~~ |                                                              |
| **orb_advert_t** orb_advertise_queue(const struct orb_metadata \*meta, const void \*data~~, unsigned int queue_size~~) | **orb_pub_t** \*orb_pub_create(const struct orb_metadata \*meta) |
| ~~orb_advert_t orb_advertise_multi(const struct orb_metadata \*meta, const void \*data, int \*instance)~~ |                                                              |
| **orb_advert_t** orb_advertise_multi_queue(const struct orb_metadata \*meta, ~~const void \*data~~, int \*instance~~, unsigned queue_size~~) | Removed — define separate named topics (`ORB_DEFINE` / `# TOPICS`) |
| **int** orb_pub_publish(~~const struct orb_metadata \*meta,~~ orb_advert_t handle, const void \*data) | **bool** orb_pub_publish(**orb_pub_t \*handle**, const void *data) |
| **int** orb_unadvertise(orb_advert_t **handle**)             | **bool** orb_pub_destroy(**orb_pub_t \*\*handle_ptr**) |
| **int** orb_subscribe(const struct orb_metadata \*meta)      | **orb_sub_t ***orb_sub_create(const struct orb_metadata *meta) |
| **int** orb_subscribe_multi(const struct orb_metadata \*meta, unsigned instance) | Removed — define separate named topics (`ORB_DEFINE` / `# TOPICS`) |
| **int** orb_unsubscribe(**int handle**)                      | bool orb_sub_destroy(**orb_sub_t handle_ptr\*\***) |
| **int** orb_sub_copy(~~const struct orb_metadata \*meta,~~ **int handle**, void \*buffer) | **bool** orb_sub_copy(**orb_sub_t *handle**, void *buffer) |
| **int** orb_check(**int handle** ~~, bool \*updated~~)       | **bool** orb_sub_check_update(**orb_sub_t *handle**)    |
| ~~int orb_set_interval(int handle, unsigned interval)~~      |                                                              |
| ~~int orb_get_interval(int handle, unsigned \*interval)~~    |                                                              |
| int px4_poll(**px4_pollfd_struct_t** \*fds, unsigned int nfds, int timeout) | uevent_* APIs (`uevent_create`, `uevent_add`, `uevent_loop`, etc.) |

## Difference in implementation

* Delete the ``o_id ``(``ORB_ID enum``) field in ``orb_metadata``. This field has no meaning and is very redundant. It is newly added in PX4-v1.11. 
* In C++, ``orb_metadata`` can be obtained directly through the orb message type, which can simplify the constructors of ``PublicationData`` and ``SubscriptionData``, and there is no need to pass in parameters such as ``ORB_ID(msg_name)`` to simplify the code and avoid errors.
