# What runs on this computer. PlatformIO builds the firmware: pio run -d mcu
#
#   make simulate   build/simulate tools/robots.txt all
#   make test       checks what decides whether the motors turn
LIB := mcu/lib/balancio
SRC := $(shell find $(LIB)/src mcu/src/plugins -name '*.cpp')
HEADERS := $(shell find mcu tools -name '*.h' -not -path '*/.pio/*')
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -I$(LIB)/include -Imcu/src
# After a refactor, to compare results exactly: make -B simulate FP=-ffp-contract=off
FP :=

.PHONY: simulate test
simulate: build/simulate
test: build/test
	build/test

build/model.o: $(LIB)/src/control/mpc/model.c
	@mkdir -p build
	$(CC) -O2 $(FP) -c $< -o $@

build/simulate: tools/simulate.cpp $(SRC) build/model.o $(HEADERS)
	$(CXX) $(CXXFLAGS) $(FP) $(filter %.cpp %.o,$^) -o $@

build/test: mcu/test/test.cpp mcu/src/runner.cpp $(SRC) build/model.o $(HEADERS)
	$(CXX) $(CXXFLAGS) -g -fsanitize=address,undefined -Imcu/test/fake $(filter %.cpp %.o,$^) -o $@
