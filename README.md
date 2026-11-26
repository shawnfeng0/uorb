# UMX

![Tests](https://github.com/ShawnFeng0/umx/actions/workflows/tests.yml/badge.svg)

English | [中文](README_CN.md)

The UMX is an asynchronous publish() / subscribe() messaging API used for inter-thread communication. "UMX" is the
abbreviation of Micro Object Request Broker.

UMX was originally a messaging middleware in PX4 Autopilot, run on Nuttx rtos or Linux:

* [Introduction of UMX in PX4](https://dev.px4.io/master/en/middleware/uorb.html)

The project was re-implemented based on POSIX based on the original API, some redundant software layers were removed,
and only most of the core functions were retained. Some of these improvements and fixes have been merged upstream of
PX4.

* [Comparison with PX4 uORB](docs/comparison_with_px4_uorb.md)

## Features

* Based on POSIX, good compatibility
* Real-time response mechanism similar to poll() function
* A flexible and easy-to-use C++ interface, which can operate topics like local structures

## Dependencies

Compiling the umx library requires C++14 support, and most modern compilers are currently supported.

Officially supported build environments are POSIX platforms (Linux/macOS) with GCC/Clang.
Native Windows/MSVC builds are currently not supported.

We have a message generator that can easily generate message meta-data. These libraries are needed to make it work:

```shell
pip3 install -r tools/msg/tools/requirements.txt
```

## Documentation

* [Getting Started Guide](docs/getting_started.md)
* Public C API: [include/umx/umx.h](include/umx/umx.h)
* C++ wrappers: [include/umx](include/umx)
* [Changelog](CHANGELOG.md)

## Examples

* [C publish/subscribe examples](examples/c_pub_sub)
* [C++ publish/subscribe examples](examples/cpp_pub_sub)
* [TCP topic listener example](examples/tcp_topic_listener)


## Tools

### umx topic listener

umx also has a [topic listener library](tools/umx_tcp_topic_listener_lib). It is responsible for starting a tcp server, which is convenient for developers to monitor umx topic data in real time outside the process.

Here is an [example](examples/tcp_topic_listener) of using this listener.
