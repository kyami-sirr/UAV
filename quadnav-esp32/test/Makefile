CXX      ?= g++
CXXFLAGS  = -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -I../quadnav -I.
SRCS      = $(wildcard ../quadnav/fc_*.cpp) $(wildcard test_*.cpp) $(wildcard sim/*.cpp)

all: run_tests
	./run_tests

run_tests: $(SRCS) $(wildcard ../quadnav/fc_*.h check.h sim/*.h)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $@

clean:
	rm -f run_tests

.PHONY: all clean
