CXX ?= g++
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -I../../lib/mecanum_protocol -I../../lib/mecanum_core

all: test_core sim_esp32

test_core: test_core.cpp ../../lib/mecanum_core/*.h ../../lib/mecanum_protocol/*.h
	$(CXX) $(CXXFLAGS) -o $@ test_core.cpp

sim_esp32: sim_esp32.cpp ../../lib/mecanum_core/*.h ../../lib/mecanum_protocol/*.h
	$(CXX) $(CXXFLAGS) -o $@ sim_esp32.cpp

test: test_core
	./test_core

sim: sim_esp32

clean:
	rm -f test_core sim_esp32
