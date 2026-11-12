CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wno-format -Wno-unused-variable
# eigen for MPC.cpp: the copy pio downloads for the flight env (pio pkg install -e flight)
EIGEN   ?= ../../.pio/libdeps/flight/ArduinoEigen/ArduinoEigen
INC      = -I. -Imocks -I../../dragon_flight -isystem $(EIGEN)
SRC      = main.cpp mocks.cpp plant.cpp gps_mock.cpp ../../dragon_flight/MPC.cpp ../../dragon_flight/guidance.cpp
DEPS     = $(SRC) $(wildcard *.h mocks/*.h) ../../dragon_flight/dragon_flight.ino ../../dragon_flight/control.h ../../dragon_flight/guidance.h

build/sil: $(DEPS)
	@test -d $(EIGEN) || { echo "no eigen at $(EIGEN): run pio pkg install -e flight"; exit 1; }
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INC) $(SRC) -o $@

clean:
	rm -rf build out

.PHONY: clean
