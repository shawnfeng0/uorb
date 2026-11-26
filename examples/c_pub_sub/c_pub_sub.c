#include <stdio.h>
//
// Created by fs on 2020-01-15.
//

#include <pthread.h>
#include <unistd.h>

#include "umx_ev/umx_ev.h"
#include "umx/topics/example_string.h"

void *thread_publisher(void *arg) {
  (void)arg;
  struct example_string_s example_string;
  umx_pub_t pub_example_string = UMX_PUB_INITIALIZER;
  umx_pub_create(&pub_example_string, UMX_ID(example_string));

  for (int i = 0; i < 10; i++) {
    snprintf((char *)example_string.str, EXAMPLE_STRING_STRING_LENGTH, "%d: %s",
             i, "This is a string message.");

    if (umx_pub_publish(pub_example_string, &example_string) != UMX_OK) {
      printf("Publish error\n");
    }
    usleep(1 * 1000 * 1000);
  }

  umx_pub_destroy(&pub_example_string);
  printf("Publication over.\n");

  return NULL;
}

void *thread_subscriber(void *unused) {
  (void)unused;
  umx_sub_t sub_example_string = UMX_SUB_INITIALIZER;
  umx_sub_create(&sub_example_string, UMX_ID(example_string));

  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);
  umx_ev_source_t src = umx_sub_event_source(sub_example_string);
  umx_ev_add(&poll, &src, 0);
  int timeout = 2000;

  while (true) {
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    if (0 < umx_ev_loop(&poll, ready, 1, timeout)) {
      struct example_string_s example_string;
      umx_sub_copy(sub_example_string, &example_string);
      printf("Receive msg: \"%s\"\n", example_string.str);
    } else {
      printf("Got no data within %d milliseconds\n", timeout);
      break;
    }
  }

  umx_ev_remove(&poll, &src);
  umx_ev_destroy(&poll);
  umx_sub_destroy(&sub_example_string);

  printf("subscription over\n");
  return NULL;
}

int main() {
  printf("UMX version: %s\n", umx_version());

  // One publishing thread, three subscription threads
  pthread_t pthread_id;
  pthread_create(&pthread_id, NULL, thread_publisher, NULL);
  pthread_detach(pthread_id);
  pthread_create(&pthread_id, NULL, thread_subscriber, NULL);
  pthread_detach(pthread_id);
  pthread_create(&pthread_id, NULL, thread_subscriber, NULL);
  pthread_detach(pthread_id);
  pthread_create(&pthread_id, NULL, thread_subscriber, NULL);
  pthread_detach(pthread_id);

  // Detached threads will exit when they complete their work.
  // pthread_exit(NULL) exits the calling thread (main), allowing
  // the detached threads to continue running until they finish.
  pthread_exit(NULL);
}
