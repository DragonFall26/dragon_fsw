CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wno-format -Wno-unused-variable
INC      = -I. -Imocks -I../../dragon_flight
SRC      = main.cpp mocks.cpp plant.cpp gps_mock.cpp ../../dragon_flight/control.cpp ../../dragon_flight/guidance.cpp
DEPS     = $(SRC) $(wildcard *.h mocks/*.h) ../../dragon_flight/dragon_flight.ino ../../dragon_flight/control.h ../../dragon_flight/guidance.h

build/sil: $(DEPS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INC) $(SRC) -o $@

clean:
	rm -rf build out

.PHONY: clean
