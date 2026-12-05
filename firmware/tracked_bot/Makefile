# TRACKED bot: host build of the core (software-in-the-loop), unit tests, Arduino compile.
#   make -C firmware/tracked_bot            -> firmware/build/libtracked_core.so
#   make -C firmware/tracked_bot test       -> build + servo_joint.h copy check + joint spec test
#                                              + host unit tests (sim/tracked/test_tracked_core.py)
#   make -C firmware/tracked_bot arduino    -> compile this sketch for the Mega 2560 with arduino-cli
# (kept separate from firmware/Makefile so the ATMoBOT / manual-bot builds are untouched)
CXX      ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra -fPIC
BUILD    := ../build
ARDUINO_CLI ?= $(HOME)/tools/arduino-cli/arduino-cli
FQBN     := arduino:avr:mega
SRC      := $(wildcard src/*.cpp)

all: $(BUILD)/libtracked_core.so

$(BUILD)/libtracked_core.so: $(SRC) $(wildcard src/*.h)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -shared -o $@ $(SRC)

$(BUILD)/test_joints_tracked: tests/test_joints_tracked.cpp src/joints_tracked.h src/servo_joint.h src/tracked_config.h
	mkdir -p $(BUILD)
	$(CXX) -std=c++11 -O1 -Wall -Wextra -o $@ tests/test_joints_tracked.cpp

test: all $(BUILD)/test_joints_tracked
	cmp src/servo_joint.h ../auto_bot/src/servo_joint.h
	./$(BUILD)/test_joints_tracked
	python3 ../../sim/tracked/test_tracked_core.py --no-build

arduino:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --warnings all .

.PHONY: all test arduino
