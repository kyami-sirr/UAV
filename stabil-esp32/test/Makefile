CXX      ?= g++
BASE      = -std=c++17 -O2 -Wall -Wextra -Werror -I../stabil -I. -Isim
CORE      = $(wildcard ../stabil/sb_*.cpp)
HDRS      = $(wildcard ../stabil/sb_*.h *.h sim/*.h)
SRCS      = $(CORE) $(wildcard test_*.cpp) $(wildcard sim/*.cpp)

all: run_tests
	./run_tests

run_tests: $(SRCS) $(HDRS)
	$(CXX) $(BASE) -fsanitize=address,undefined $(SRCS) -o $@

clean:
	rm -f run_tests

.PHONY: all clean
