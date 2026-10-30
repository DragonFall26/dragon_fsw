CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wno-format -Wno-unused-variable
INC      = -I. -Imocks -I..
SRC      = main.cpp mocks.cpp plant.cpp gps_mock.cpp ../control.cpp ../guidance.cpp
DEPS     = $(SRC) $(wildcard *.h mocks/*.h) ../dragon_flight.ino ../control.h ../guidance.h

build/sil: $(DEPS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INC) $(SRC) -o $@

clean:
	rm -rf build out

.PHONY: clean
