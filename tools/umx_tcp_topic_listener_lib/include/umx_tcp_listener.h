//
// Created by shawnfeng on 2021/9/30.
//

#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Callback function to return theme metadata
 */
typedef const struct umx_metadata *const *(*umx_get_topics_callback)(
    size_t *size);

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start a tcp shell for the umx topic
 *
 * @param callback @see umx_get_topics_callback
 * @param port tcp listener port
 *
 * Use the following script to connect:
 *   stty -echo -icanon && nc localhost 10924
 */
void umx_tcp_listener_init(umx_get_topics_callback callback, uint16_t port);

#ifdef __cplusplus
}
#endif
