---
name: host-test
description: Run or extend the native host tests of rs_core (Unity + CTest, no ESP-IDF). Use when changing anything in components/rs_core, porting a module from rb-esp, reproducing a bug without hardware, or asked to test.
---

# Host tests

```sh
cmake -S test/host -B build/host-tests && cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Sanitized, where any report fails the test: the same with `-B build/host-asan -DRS_SANITIZE=ON`.
Run it for parsers and anything that indexes an array.

Add a suite: `test/host/test_<name>.c`, and its name in the `foreach` of `test/host/CMakeLists.txt`.
`test_node` runs the whole node against the simulated GY-91 (`components/rs_sim`); `RS_TEST_VERBOSE=1`
prints its log. `build/host-tests/rb11_sim` is the same node live on a pseudo terminal, for
`tools/rb11.py`. `core_is_pure` fails if `rs_core` includes an ESP-IDF, FreeRTOS or
`BuildMachine.h` header.

When porting from `../rb-esp`, port its tests and fixtures too, and take expected values from the
datasheet or the recorded flight, never from the new code's output.
