CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror
PYTHON ?= python

BLDC_DIR := px4_modules/bldc_motor_control
BUILD_DIR := build

CORE_SRCS := \
	$(BLDC_DIR)/src/pid_controller.cpp \
	$(BLDC_DIR)/src/throttle_ramp.cpp \
	$(BLDC_DIR)/src/safety_monitor.cpp \
	$(BLDC_DIR)/src/bldc_controller.cpp

TEST_BIN := $(BUILD_DIR)/test_bldc_control
DEMO_BIN := $(BUILD_DIR)/bldc_bench_demo

.PHONY: all build test test-cpp test-py demo clean

all: build

build: $(TEST_BIN) $(DEMO_BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(TEST_BIN): $(CORE_SRCS) $(BLDC_DIR)/tests/test_bldc_control.cpp $(BLDC_DIR)/sim/motor_plant.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -I$(BLDC_DIR)/include -I$(BLDC_DIR)/sim $(CORE_SRCS) $(BLDC_DIR)/tests/test_bldc_control.cpp -o $@

$(DEMO_BIN): $(CORE_SRCS) $(BLDC_DIR)/sim/demo_bench_test.cpp $(BLDC_DIR)/sim/motor_plant.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -I$(BLDC_DIR)/include -I$(BLDC_DIR)/sim $(CORE_SRCS) $(BLDC_DIR)/sim/demo_bench_test.cpp -o $@

test: test-cpp test-py

test-cpp: $(TEST_BIN)
	./$(TEST_BIN)

test-py:
	$(PYTHON) -m unittest discover -s navigation/tests -v

demo: $(DEMO_BIN)
	./$(DEMO_BIN)
	$(PYTHON) -m navigation.square_mission --dry-run --side 10 --speed 2.5 --altitude 5

clean:
	rm -rf $(BUILD_DIR)
