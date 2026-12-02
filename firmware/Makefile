# Host build of the firmware cores (software-in-the-loop).
#   make            -> build/libauto_core.so build/libmanual_core.so
#   make test       -> build + run the 2-D SIL tests (sim/sil2d)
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

test: all
	python3 ../sim/sil2d/test_manual_core.py --no-build
	python3 ../sim/sil2d/test_auto_core.py --no-build
	python3 ../sim/sil2d/run_sil.py --no-build

arduino:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --warnings default auto_bot
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --warnings default manual_bot

clean:
	rm -rf $(BUILD)

.PHONY: all test arduino clean
