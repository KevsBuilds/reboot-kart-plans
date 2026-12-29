# Host build of the controller logic: unit tests + kart sim. Compile only; nothing here touches hardware.
#   make test   run the unit tests (ride + bench builds) and the bench-flag refusal check
#   make sim    run the braking/steering sim and print the table
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -I../src
CORE = ../src/control.cpp

all: test sim

build/test_control: test_control.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ test_control.cpp $(CORE)

build/test_bench: test_bench.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -DBENCH_BUILD=1 -DBENCH_REGEN_OFF=1 -o $@ test_bench.cpp $(CORE)

build/test_pads: test_pads.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ test_pads.cpp $(CORE)

build/sim: sim.cpp $(CORE) ../src/control.h ../src/limits.h ../src/params.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ sim.cpp $(CORE)

test: build/test_control build/test_bench build/test_pads flags-test
	./build/test_control
	./build/test_bench
	./build/test_pads

# The bench regen-off flag must refuse to compile without BENCH_BUILD or inside a ride build.
flags-test:
	@! $(CXX) $(CXXFLAGS) -fsyntax-only -DBENCH_REGEN_OFF=1 $(CORE) 2>/dev/null
	@! $(CXX) $(CXXFLAGS) -fsyntax-only -DBENCH_REGEN_OFF=1 -DBENCH_BUILD=1 -DREKART_RIDE_BUILD=1 $(CORE) 2>/dev/null
	@! $(CXX) $(CXXFLAGS) -fsyntax-only -DBENCH_REGEN_OFF=1 -DREKART_RIDE_BUILD=1 $(CORE) 2>/dev/null
	@echo "flags-test: BENCH_REGEN_OFF refused outside the bench build (3/3)"

sim: build/sim
	./build/sim

.PHONY: all test sim flags-test
