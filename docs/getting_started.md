# Add UMX to your project

There are two common ways to use UMX in your project:

* [**Build and install UMX**](#build-and-install-umx). Use this when you want to consume installed headers and libraries from another project.

* [**Build UMX from source**](#build-umx-from-source). Use this when you want to vendor UMX as a subdirectory and debug it together with your project.

## Build and install UMX

It is recommended that you build UMX outside of the source directory, so generated files stay in the build tree:

```shell
mkdir umx-build
cd umx-build
cmake -DCMAKE_C_COMPILER=clang     \
        -DCMAKE_CXX_COMPILER=clang++ \
        -DCMAKE_INSTALL_PREFIX=./install \
        $HOME/umx                         # we're assuming this is where umx is.
make
make install
```

The `./install` directory contains a lib directory and an include directory, link the libraries in the lib directory, and then add the include folder to the include path of your project.

Or refer to the x.toolchain.cmake file in the toolchain directory to write a cmake toolchain file for your corresponding platform.

## Build UMX from source

The best way to build from source code is as a subdirectory of the cmake project:

Add the source code to your project.

```shell
git submodule add https://github.com/ShawnFeng0/umx.git # If you don't use git, just download the source code and unzip it.
```

Link the UMX library in the CMakeLists.txt of your own project.

```cmake
# UMX library
add_subdirectory(umx)
target_link_libraries(${PROJECT_NAME} PRIVATE umx) # Link the umx library and add the include path of umx
```

This is an example of using this method (**recommended**): [umx-examples](https://github.com/ShawnFeng0/umx-examples.git).

# Using UMX

UMX communicates based on topics, not data streams, and each topic has a corresponding structure.

The C interface of UMX is defined in umx/umx.h.

## Create UMX topic

The topic is defined by the following macros and needs to include the topic name and the structure corresponding to the topic.

```C++
// umx/umx.h
// To declare a topic, usually declare a topic in the header file.
#define UMX_DECLARE(_name, _struct) ...
```

```C++
// umx/umx.h
// Define a topic, usually define a topic in the source file, can only be defined once and need to be compiled in the C++ source file (*.cpp/*.cc)
#define UMX_DEFINE(_name, _struct, _queue_size) ...
```

### Use tools to manage UMX topics

In order to manage and modify topics in a unified way, UMX provides a message generation tool. Topics are described with compact `.msg` files and generated into C/C++ headers plus topic metadata sources during the CMake build.

#### Add UMX topics

First, create a folder to store `.msg` topic definitions. Each `.msg` file is generated into a topic header and source file during the CMake build.

```
# msg/example_string.msg

uint64 timestamp # required: time since system start (microseconds)

uint32 STRING_LENGTH = 128
char[128] str

uint16 UMX_QUEUE_SIZE = 3 # optional: queued samples per subscription
```

For the `.msg` format, start with the examples in this project and keep one topic per file.

Use the message generation tool in the `tools/msg` directory of this project to generate `*.h` and `*.cc` topic source files from `*.msg` files. The generated files should be written to the CMake binary directory, not committed into the source tree. It is recommended to follow the `msg/CMakeLists.txt` files under [examples](../examples) and [tests](../tests).

Make sure `tools_root` points at this repository's message generator. If CMake fails during generation, first verify Python dependencies with `pip3 install -r tools/msg/tools/requirements.txt`.

```Cmake
# Need to specify the path of generator and message template, they are in the tools/msg directory of this project.
set(tools_root ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/msg)
```

#### Add UMX topic as a dependency

Add the following statement to `CMakeLists.txt` at the level of the msg directory you created to use the topic library as a dependency.

```cmake
# Generate orb message
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/msg)
target_link_libraries(${PROJECT_NAME} PRIVATE umx_examples_msgs)

# The topic library exposes its generated binary include directory, so consumers
# can include generated headers such as <umx/topics/example_string.h>.
```

### Manually manage UMX topics

Although it is not recommended, we also support directly using macros to manually define topics, which may be good for beginners. You need to make sure to declare `UMX_DECLARE` in the topic header file, and define `UMX_DEFINE` in the `C++` source file.

#### Declare UMX topics

Just include the `umx/umx.h` header file in your topic header file and declare the topic directly.

```C++
// umx_topic.h
#pragma once

#include "umx/umx.h"

struct umx_example_struct_str {
  char str[30];
  int32_t index;
};

UMX_DECLARE(example_struct_str, umx_example_struct_str);

struct umx_example_struct_number {
  int16_t num_int16;
  int32_t num_int32;
  int64_t num_int64;
};

UMX_DECLARE(example_struct_number, umx_example_struct_number);
```

#### Define UMX topics

Similar to the declaration, define UMX topics in the source file after including umx/umx.h.

```C++
// umx_topic.cc
#include "umx_topic.h"

UMX_DEFINE(example_struct_str, umx_example_struct_str, 1);

UMX_DEFINE(example_struct_number, umx_example_struct_number, 1);
```

## Publish UMX topic

Include the UMX publication header:

```C++
#include "umx/publication.h"
```

Include the header file of the topic you want to post:

```c++
// Header file generated by topic generation tool
#include "umx/topics/example_string.h"

// Or include manually defined topic header files
#include "umx_topic.h"
```

Define a data type for publishing, use `umx::msg::{topic_name}` to specify the message name (`*.msg` file name or topic name declared with `UMX_DECLARE`):

```c++
umx::PublicationData<umx::msg::example_string> pub_example_string;
```

Fill data:

```C++
auto &data = pub_example_string.data();

data.timestamp = umx_absolute_time_us();
snprintf(reinterpret_cast<char *>(data.str), example_string_s::STRING_LENGTH,
         "%d: %s", i, "This is a string message.");
```
Publish data:

```c++
pub_example_string.Publish();
```

Please refer to the complete routine: [examples/cpp_pub_sub/cpp_pub_sub.cc](../examples/cpp_pub_sub/cpp_pub_sub.cc) 

## Subscribe to UMX topic

Include the UMX subscription header:

```c++
#include "umx/subscription.h"
```

Define variables of the subscription data type:

```c++
umx::SubscriptionData<umx::msg::example_string> sub_example_string;
```

Polling for updates:

```c++
if (sub_example_string.Update()) {
  // Data processing...
}
```

Or use the `uevent` API with `sub.event_source()` (or `umx_sub_event_source()` in C), which provides zero-allocation event-driven dispatch (recommended):

```c++
#include <uevent/uevent.h>
#include <umx/subscription.h>

uevent_t base = UEVENT_INITIALIZER;
uevent_create(&base);
uevent_source_t src = sub_example_string.event_source();
uevent_add(&base, &src, 0);

uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
if (0 < uevent_loop(&base, ready, 1, timeout_ms)) {
  if (sub_example_string.Update()) {
    // Data processing...
  }
}

// Cleanup (remove from uevent base before destroying subscription)
uevent_remove(&base, &src);
uevent_destroy(&base);
```

Get updated data and processing:

```c++
auto data = sub_example_string.data();
printf("timestamp: %" PRIu64 "[us], Receive msg: \"%s\"\n", data.timestamp,
       data.str);
```

Please refer to the complete routine: [examples/cpp_pub_sub/cpp_pub_sub.cc](../examples/cpp_pub_sub/cpp_pub_sub.cc)

## Callback-based subscription with `EventLoop`

In addition to manual polling / `uevent` API, UMX ships a small C++ event loop, `umx::EventLoop` (zero threads, caller-driven) and `umx::AsyncDispatcher` (dedicated worker thread via explicit `Start()`).

Include the header:

```c++
#include <umx/event_loop.h>       // single-threaded, caller-driven
// or #include <umx/async_dispatcher.h>  // background worker thread
```

### Registering a callback

Use `Subscribe<Topic>(callback)`. The `EventLoop` creates and holds the subscription internally, and destroys it when the loop is destroyed.

```c++
umx::EventLoop loop;
loop.Subscribe<umx::msg::example_string>(
    [](const example_string_s &msg) {
      // handle message
    });
```

### Driving the loop

* `RunOnce(timeout_ms)` blocks for at most `timeout_ms` milliseconds and dispatches the ready callbacks once; `timeout_ms = -1` blocks until either an event arrives or `Quit()` is called. Returns the number of events dispatched; `-1` on error or when `Quit()` has been requested; `0` when there are no registered subscriptions.
* `Run()` calls `RunOnce(-1)` in a loop until `Quit()` is requested (returns `true`) or it sees an error / an empty loop (returns `false`).
* `Quit()` is **thread-safe** and may be called from any thread to request loop shutdown. It is not permanent: `Run()` resets the quit flag at the start of each invocation, so the `EventLoop` can be restarted by calling `Run()` again after `Quit()`.

### Threading model

* `Quit()` may be called from any thread.
* All other member functions (`Subscribe` / `RunOnce` / `Run`) must be invoked from a single thread — typically the thread that runs the loop.

### Full examples

See [examples/cpp_pub_sub/cpp_pub_sub_event_loop.cc](../examples/cpp_pub_sub/cpp_pub_sub_event_loop.cc) for a runnable example covering `Subscribe<>()`, multi-threaded publishers, and a cross-thread `Quit()`.

## Additional examples

* [C event poll](../examples/c_pub_sub/c_event_poll.c): waits on multiple C subscriptions with `uevent_*` API.
* [C++ multi-instance publishing](../examples/cpp_pub_sub/cpp_pub_sub_multi.cc): publishes the same topic type on independent instances.
* [C++ subscription interval](../examples/cpp_pub_sub/cpp_subscription_interval.cc): throttles a fast publisher with `SubscriptionInterval`.
