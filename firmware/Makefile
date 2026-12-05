# Host build of the firmware cores (software-in-the-loop).
#   make            -> build/libauto_core.so build/libmanual_core.so
#   make test       -> build + run the joint unit test, the 2-D SIL tests (sim/sil2d) and the tracked bot's tests
#   make test_joints -> servo joint mapping unit test only (firmware/tests)
#   make arduino    -> compile both sketches for the Mega 2560 with arduino-cli
CXX      ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra -fPIC
BUILD    := build
ARDUINO_CLI ?= $(HOME)/tools/arduino-cli/arduino-cli
FQBN     := arduino:avr:mega

AUTO_SRC   := $(wildcard auto_bot/src/*.cpp)
MANUAL_SRC := $(wildcard manual_bot/src/*.cpp)

all: $(BUILD)/libauto_core.so $(BUILD)/libmanual_core.so

$(BUILD)/libauto_core.so: $(AUTO_SRC) $(wildcard auto_bot/src/*.h) | $(BUILD)
	$(CXX) $(CXXFLAGS) -shared -o $@ $(AUTO_SRC)

$(BUILD)/libmanual_core.so: $(MANUAL_SRC) $(wildcard manual_bot/src/*.h) | $(BUILD)
	$(CXX) $(CXXFLAGS) -shared -o $@ $(MANUAL_SRC)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_servo_joint: tests/test_servo_joint.cpp auto_bot/src/servo_joint.h manual_bot/src/servo_joint.h \
		auto_bot/src/joints_auto.h manual_bot/src/joints_manual.h auto_bot/src/auto_config.h | $(BUILD)
	$(CXX) -std=c++11 -O1 -Wall -Wextra -o $@ tests/test_servo_joint.cpp

test_joints: $(BUILD)/test_servo_joint
	./$(BUILD)/test_servo_joint

test: all test_joints
	python3 ../sim/sil2d/test_manual_core.py --no-build
	python3 ../sim/sil2d/test_auto_core.py --no-build
	python3 ../sim/sil2d/run_sil.py --no-build
	$(MAKE) -C tracked_bot test

arduino:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --warnings default auto_bot
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --warnings default manual_bot
	$(MAKE) -C tracked_bot arduino

clean:
	rm -rf $(BUILD)

.PHONY: all test test_joints arduino clean
