# Host build of the controller logic: unit tests + kart sim. Compile only; nothing here touches hardware.
#   make test   run the unit tests
#   make sim    run the braking/steering sim and print the table
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -I../src
CORE = ../src/control.cpp

all: test sim

build/test_control: test_control.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ test_control.cpp $(CORE)

build/sim: sim.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ sim.cpp $(CORE)

test: build/test_control
	./build/test_control

sim: build/sim
	./build/sim

.PHONY: all test sim
